//! kw1281_logger - KWP1281 (VAG KW1281) measuring-block logger.
//!
//! Talks to an FTDI-based K-line interface over the D2XX driver (no COM port
//! required). Two transports:
//!   - raw (default): dumb KKL cable; 5-baud init bit-banged via the FTDI break
//!   - --smart-cable: HEX-USB-style interface with an onboard MCU. Host link is
//!     115200 8N1, DTR/RTS low. Command frames are
//!       host  -> cable: 0x53 'S', len, cmd, payload.., xor
//!       cable -> host : 0x4D 'M', len, cmd, payload.., xor
//!     (len counts the whole frame, xor covers every byte before it).
//!     cmd 0x84 [addr, 0x1E, 0x03] makes the MCU do the 5-baud init and the
//!     key-byte handshake itself; it answers [baud_lo, baud_hi, 0, 0, kb1, kb2]
//!     and then becomes a transparent K-line pipe that echoes host bytes. A
//!     ~1 ms USB break returns it to command mode; cmd 0x08 is acked with 0xFE.
//!     Learned from a USB capture of the cable on our own car; no vendor code.
//!
//! Protocol layer (shared):
//!   - 5-baud slow init (raw transport: bit-banged via the FTDI break line)
//!   - key-byte exchange + complement handshake
//!   - keep-alive ACK blocks
//!   - cyclic measuring-group polling (block title 0x29 -> 0xE7)
//!   - full 0xE7 value-formula decode to engineering units
//!   - CSV + live console logging
//!
//! Target: 1996 VW Cabrio ADY / Simos (OBD-I K-line). Read-only.

use std::collections::VecDeque;
use std::thread::sleep;
use std::time::{Duration, Instant};

use anyhow::{anyhow, bail, Context, Result};
use clap::Parser;
use libftd2xx::{list_devices, BitsPerWord, Ftdi, FtdiCommon, FtStatus, Parity, StopBits};

// ---- block titles -----------------------------------------------------------
const T_ACK: u8 = 0x09;
const T_END: u8 = 0x06;
const T_GROUP: u8 = 0x29;
const T_E7: u8 = 0xE7;
const T_ASCII: u8 = 0xF6;

// ---- smart-cable (HEX-USB style MCU) command layer -----------------------------
const SMART_BAUD: u32 = 115_200;
const SM_HOST: u8 = 0x53; // 'S'
const SM_CABLE: u8 = 0x4D; // 'M'
const SM_VERSION: u8 = 0x02;
const SM_IDLE: u8 = 0x08;
const SM_KW1281_INIT: u8 = 0x84;
const SM_ACK: u8 = 0xFE;
const SM_ERR: u8 = 0xFF;
/// Second/third init parameters exactly as observed on the wire.
const SM_INIT_P1: u8 = 0x1E;
const SM_INIT_P2: u8 = 0x03;

fn xor_all(b: &[u8]) -> u8 {
    b.iter().fold(0u8, |a, &x| a ^ x)
}

/// Build a host->cable command frame.
fn smart_frame(cmd: u8, payload: &[u8]) -> Vec<u8> {
    let mut f = Vec::with_capacity(payload.len() + 4);
    f.push(SM_HOST);
    f.push((payload.len() + 4) as u8);
    f.push(cmd);
    f.extend_from_slice(payload);
    f.push(xor_all(&f));
    f
}

fn ft(e: FtStatus) -> anyhow::Error {
    anyhow!("ftdi error: {:?}", e)
}

// ---- measurement decode -----------------------------------------------------
enum Val {
    Num(f64),
    Text(String),
    None,
}

struct Measurement {
    id: u8,
    value: Val,
    unit: &'static str,
    raw: String,
}

fn fmt_num(x: f64) -> String {
    let s = format!("{:.3}", x);
    let s = s.trim_end_matches('0').trim_end_matches('.');
    s.to_string()
}

impl Measurement {
    fn display(&self) -> String {
        match &self.value {
            Val::Num(x) => format!("{}{}", fmt_num(*x), self.unit),
            Val::Text(t) => format!("{}{}", t, self.unit),
            Val::None => format!("[id{} {}]", self.id, self.raw),
        }
    }
    fn csv_value(&self) -> String {
        match &self.value {
            Val::Num(x) => fmt_num(*x),
            Val::Text(t) => t.clone(),
            Val::None => String::new(),
        }
    }
}

/// 0xE7 value formulas (a = byte2, b = byte3).
fn decode(id: u8, ab: u8, bb: u8) -> Measurement {
    let a = ab as f64;
    let b = bb as f64;
    let raw = format!("a={} b={}", ab, bb);
    let (value, unit): (Val, &'static str) = match id {
        1 => (Val::Num(a * 0.2 * b), "rpm"),
        2 => (Val::Num(a * 0.002 * b), "%"),
        3 => (Val::Num(a * 0.002 * b), "deg"),
        4 => (Val::Num((b - 127.0).abs() * 0.01 * a), "deg"),
        5 => (Val::Num(0.1 * a * b - 10.0 * a), "degC"),
        6 => (Val::Num(0.001 * a * b), "V"),
        7 => (Val::Num(0.01 * a * b), "km/h"),
        8 => (Val::Num(0.1 * a * b), ""),
        9 => (Val::Num((b - 127.0) * 0.02 * a), "deg"),
        10 => (Val::Text(if bb != 0 { "WARM" } else { "COLD" }.into()), ""),
        11 => (Val::Num(0.0001 * a * (b - 128.0) + 1.0), ""),
        12 => (Val::Num(0.001 * a * b), "Ohm"),
        13 => (Val::Num((b - 127.0) * 0.001 * a), "mm"),
        14 => (Val::Num(0.005 * a * b), "bar"),
        15 => (Val::Num(0.01 * a * b), "ms"),
        17 => (Val::Text(format!("{}{}", ab as char, bb as char)), ""),
        18 => (Val::Num(0.04 * a * b), "mbar"),
        19 => (Val::Num(a * b * 0.01), "L"),
        20 => (Val::Num(a * (b - 128.0) / 128.0), "%"),
        21 => (Val::Num(0.001 * a * b), "V"),
        22 => (Val::Num(0.001 * a * b), "ms"),
        23 => (Val::Num((b / 256.0) * a), "%"),
        24 => (Val::Num(0.001 * a * b), "A"),
        25 => (Val::Num(((b * 256.0) + a) / 182.0), "g/s"),
        26 => (Val::Num(b - a), "degC"),
        27 => (Val::Num((b - 128.0).abs() * 0.01 * a), "deg"),
        28 => (Val::Num(b - a), ""),
        30 => (Val::Num((b / 12.0) * a), "deg k/w"),
        31 => (Val::Num((b / 2560.0) * a), "degC"),
        32 => (Val::Num(if b > 128.0 { b - 256.0 } else { b }), ""),
        33 => (Val::Num(if ab != 0 { 100.0 * b / a } else { 100.0 * b }), "%"),
        34 => (Val::Num((b - 128.0) * 0.01 * a), "deg kW"),
        35 => (Val::Num(0.01 * a * b), "l/h"),
        36 => (Val::Num(b * 10.0 + a * 2560.0), "km"),
        38 => (Val::Num((b - 128.0) * 0.001 * a), "deg k/w"),
        39 => (Val::Num((b / 256.0) * a), "mg/h"),
        40 => (Val::Num(b * 0.1 + 25.5 * a - 400.0), "A"),
        41 => (Val::Num(b + a * 255.0), "Ah"),
        42 => (Val::Num(b * 0.1 + 25.5 * a - 400.0), "kW"),
        43 => (Val::Num(b * 0.1 + 25.5 * a), "V"),
        44 => (Val::Text(format!("{}:{:02}", ab, bb)), "h"),
        45 => (Val::Num(0.1 * a * b / 100.0), ""),
        46 => (Val::Num((a * b - 3200.0) * 0.0027), "deg k/w"),
        47 => (Val::Num((b - 128.0) * a), "ms"),
        48 => (Val::Num(b + a * 255.0), ""),
        49 => (Val::Num((b / 4.0) * a), "mg/h"),
        50 => (
            Val::Num(if ab != 0 { (b - 128.0) / (0.01 * a) } else { (b - 128.0) / 0.01 }),
            "mbar",
        ),
        51 => (Val::Num(((b - 128.0) / 255.0) * a), "mg/h"),
        52 => (Val::Num(b * 0.02 * a - a), "Nm"),
        53 => (Val::Num((b - 128.0) * 1.4222 + 0.006 * a), "g/s"),
        54 => (Val::Num(a * 256.0 + b), "count"),
        55 => (Val::Num(a * b / 200.0), "s"),
        56 => (Val::Num(a * 256.0 + b), "WSC"),
        57 => (Val::Num(a * 256.0 + b + 65536.0), "WSC"),
        58 => (Val::Num(if b <= 128.0 { 1.0225 * b } else { 1.0225 * (256.0 - b) }), ""),
        59 => (Val::Num((a * 256.0 + b) / 32768.0), ""),
        60 => (Val::Num((a * 256.0 + b) * 0.01), "sec"),
        61 => (Val::Num(if ab != 0 { (b - 128.0) / a } else { b - 128.0 }), ""),
        62 => (Val::Num(0.256 * a * b), "s"),
        64 => (Val::Num(a + b), "Ohm"),
        65 => (Val::Num(0.01 * a * (b - 127.0)), "mm"),
        66 => (Val::Num((a * b) / 511.12), "V"),
        67 => (Val::Num(640.0 * a + b * 2.5), "deg"),
        68 => (Val::Num((256.0 * a + b) / 7.365), "deg/s"),
        69 => (Val::Num((256.0 * a + b) * 0.3254), "bar"),
        70 => (Val::Num((256.0 * a + b) * 0.192), "m/s2"),
        _ => (Val::None, ""),
    };
    Measurement { id, value, unit, raw }
}

// ---- protocol ---------------------------------------------------------------
struct Kw1281 {
    dev: Ftdi,
    echo: bool,
    invert_init: bool,
    smart: bool,
    byte_timeout: Duration,
    counter: u8,
    key_bytes: (u8, u8),
    /// Host-side receive buffer. Reads only ever ask the driver for bytes the
    /// queue reports as present: tiny timed FT_Reads through the Ross-Tech
    /// driver were seen to report a byte without filling the buffer.
    rx: VecDeque<u8>,
}

impl Kw1281 {
    fn new(dev: Ftdi, echo: bool, invert_init: bool, smart: bool) -> Self {
        Kw1281 {
            dev,
            // the smart cable always echoes host bytes in pass-through mode
            echo: echo || smart,
            invert_init,
            smart,
            byte_timeout: Duration::from_millis(600),
            counter: 0,
            key_bytes: (0, 0),
            rx: VecDeque::new(),
        }
    }

    // ---- buffered receive ------------------------------------------------------
    fn rx_pump(&mut self) -> Result<()> {
        let q = self.dev.queue_status().map_err(ft)?;
        if q > 0 {
            let mut buf = vec![0u8; q];
            let n = self.dev.read(&mut buf).map_err(ft)?;
            self.rx.extend(&buf[..n]);
        }
        Ok(())
    }

    /// Next received byte, or None if nothing arrives within `timeout`.
    fn rx_byte(&mut self, timeout: Duration) -> Result<Option<u8>> {
        let deadline = Instant::now() + timeout;
        loop {
            if let Some(b) = self.rx.pop_front() {
                return Ok(Some(b));
            }
            self.rx_pump()?;
            if self.rx.is_empty() {
                if Instant::now() >= deadline {
                    return Ok(None);
                }
                sleep(Duration::from_millis(1));
            }
        }
    }

    fn purge_in(&mut self) -> Result<()> {
        self.dev.purge_rx().map_err(ft)?;
        self.rx.clear();
        Ok(())
    }

    fn purge_both(&mut self) -> Result<()> {
        self.dev.purge_all().map_err(ft)?;
        self.rx.clear();
        Ok(())
    }

    // ---- smart-cable transport ------------------------------------------------
    fn smart_open(&mut self) -> Result<()> {
        self.dev.reset().map_err(ft)?;
        self.dev.set_baud_rate(SMART_BAUD).map_err(ft)?;
        self.dev
            .set_data_characteristics(BitsPerWord::Bits8, StopBits::Bits1, Parity::No)
            .map_err(ft)?;
        self.dev.set_flow_control_none().map_err(ft)?;
        if self.dev.set_latency_timer(Duration::from_millis(1)).is_err() {
            self.dev.set_latency_timer(Duration::from_millis(2)).map_err(ft)?;
        }
        // No break here: in command mode a break upsets the MCU's replies
        // (first live test: header byte arrived as 0x00). smart_init only
        // sends one if the cable does not answer (left in pass-through).
        self.dev.clear_dtr().map_err(ft)?;
        self.dev.clear_rts().map_err(ft)?;
        // The capture shows the vendor host idling ~250 ms after setting
        // DTR/RTS low before its first frame (the MCU appears to restart on
        // those lines). Give it the same settle time.
        sleep(Duration::from_millis(300));
        self.purge_both()?;
        Ok(())
    }

    /// Read one cable->host frame within `wait`. Returns (cmd, payload).
    fn smart_read_frame(&mut self, wait: Duration) -> Result<(u8, Vec<u8>)> {
        let deadline = Instant::now() + wait;
        let left = |d: Instant| d.saturating_duration_since(Instant::now());
        let mut skipped: Vec<u8> = Vec::new();
        // sync on the 'M' header
        loop {
            match self.rx_byte(left(deadline))? {
                Some(SM_CABLE) => break,
                Some(b) => skipped.push(b),
                None => bail!("smart cable: no reply frame (skipped {:02X?})", skipped),
            }
        }
        let mut frame = vec![SM_CABLE];
        while frame.len() < 2 || frame.len() < frame[1] as usize {
            match self.rx_byte(left(deadline))? {
                Some(b) => {
                    frame.push(b);
                    if frame.len() == 2 && frame[1] < 4 {
                        bail!("smart cable: bad frame length {:02X?}", frame);
                    }
                }
                None => bail!("smart cable: truncated frame {:02X?}", frame),
            }
        }
        if !skipped.is_empty() {
            log::debug!("smart: skipped before frame {:02X?}", skipped);
        }
        let (body, ck) = frame.split_at(frame.len() - 1);
        if xor_all(body) != ck[0] {
            bail!("smart cable: checksum mismatch in {:02X?}", frame);
        }
        log::debug!("smart <- {:02X?}", frame);
        Ok((frame[2], frame[3..frame.len() - 1].to_vec()))
    }

    fn smart_command(&mut self, cmd: u8, payload: &[u8], wait: Duration) -> Result<(u8, Vec<u8>)> {
        let f = smart_frame(cmd, payload);
        log::debug!("smart -> {:02X?}", f);
        // One byte per USB write, as the vendor host does.
        for &b in &f {
            if self.dev.write(&[b]).map_err(ft)? != 1 {
                bail!("smart cable: short write in {:02X?}", f);
            }
        }
        self.smart_read_frame(wait)
    }

    /// Ask the cable MCU for its version (cheap link check).
    fn smart_version(&mut self) -> Result<Vec<u8>> {
        let (cmd, data) = self.smart_command(SM_VERSION, &[], Duration::from_millis(500))?;
        if cmd != SM_VERSION {
            bail!("smart cable: version query answered with cmd 0x{:02X} {:02X?}", cmd, data);
        }
        Ok(data)
    }

    /// MCU-driven 5-baud init + key-byte exchange; leaves the cable in
    /// transparent pass-through mode.
    fn smart_init(&mut self, address: u8) -> Result<()> {
        let mut last_err = None;
        for attempt in 1..=4 {
            match self.smart_version() {
                Ok(v) => {
                    log::info!("smart cable: firmware reply {:02X?}", v);
                    last_err = None;
                    break;
                }
                Err(e) => {
                    log::debug!("smart cable: version attempt {} failed: {}", attempt, e);
                    last_err = Some(e);
                    if attempt == 2 {
                        // Maybe left in pass-through by a killed run: break out.
                        log::debug!("smart cable: sending break to leave pass-through");
                        let _ = self.dev.set_break_on();
                        sleep(Duration::from_millis(2));
                        let _ = self.dev.set_break_off();
                    }
                    sleep(Duration::from_millis(250));
                    let _ = self.purge_both();
                }
            }
        }
        if let Some(e) = last_err {
            bail!("smart cable not answering on the command channel: {}", e);
        }
        log::info!("smart cable: KW1281 init to 0x{:02X}", address);
        let (cmd, data) = self.smart_command(
            SM_KW1281_INIT,
            &[address, SM_INIT_P1, SM_INIT_P2],
            Duration::from_secs(6),
        )?;
        match cmd {
            SM_KW1281_INIT if data.len() >= 6 => {
                let baud = u16::from_le_bytes([data[0], data[1]]);
                self.key_bytes = (data[4], data[5]);
                log::info!(
                    "smart cable: ECU at ~{} baud, key bytes 0x{:02X} 0x{:02X}",
                    baud,
                    data[4],
                    data[5]
                );
                Ok(())
            }
            SM_ERR => bail!(
                "smart cable refused init: error {:02X?} (needs host authentication first, or ECU silent)",
                data
            ),
            _ => bail!("smart cable: unexpected init reply cmd 0x{:02X} {:02X?}", cmd, data),
        }
    }

    /// Leave pass-through (USB break pulse) and park the cable in idle.
    fn smart_close(&mut self) {
        let _ = self.dev.set_break_on();
        sleep(Duration::from_millis(2));
        let _ = self.dev.set_break_off();
        let _ = self.purge_in();
        match self.smart_command(SM_IDLE, &[], Duration::from_millis(500)) {
            Ok((SM_ACK, _)) => log::debug!("smart cable: back in command mode"),
            Ok((c, d)) => log::debug!("smart cable: idle reply 0x{:02X} {:02X?}", c, d),
            Err(e) => log::debug!("smart cable: idle not acknowledged: {}", e),
        }
    }

    fn set_read_timeout(&mut self, t: Duration) -> Result<()> {
        self.dev
            .set_timeouts(t, Duration::from_millis(1000))
            .map_err(ft)
    }

    fn read_byte(&mut self) -> Result<u8> {
        match self.rx_byte(self.byte_timeout)? {
            Some(b) => Ok(b),
            None => bail!("read timeout"),
        }
    }

    fn write_byte(&mut self, byte: u8) -> Result<()> {
        let n = self.dev.write(&[byte]).map_err(ft)?;
        if n != 1 {
            bail!("short write ({} of 1)", n);
        }
        if self.echo {
            let e = self.read_byte()?; // discard cable TX echo
            if e != byte {
                log::debug!("echo mismatch: sent 0x{:02X} echoed 0x{:02X}", byte, e);
            }
        }
        Ok(())
    }

    fn slow_init(&mut self, address: u8, parity_odd: bool) -> Result<()> {
        log::debug!("slow init: address 0x{:02X} odd={}", address, parity_odd);
        let bit_time = Duration::from_millis(200); // 5 baud
        let nbits = if parity_odd { 7 } else { 8 };
        let mut bits: Vec<u8> = (0..nbits).map(|i| (address >> i) & 1).collect();
        if parity_odd {
            let ones: u32 = bits.iter().map(|&x| x as u32).sum();
            bits.push(if ones % 2 == 1 { 0 } else { 1 }); // make total ones odd
        }
        let mut frame = vec![0u8]; // start bit
        frame.extend(bits);
        frame.push(1u8); // stop bit

        self.dev.set_break_off().map_err(ft)?;
        sleep(bit_time);
        for bit in frame {
            // bit==0 => drive line low (start/0). --invert-init flips this for
            // cables whose transceiver inverts TX->K.
            let drive_low = (bit == 0) != self.invert_init;
            if drive_low {
                self.dev.set_break_on().map_err(ft)?;
            } else {
                self.dev.set_break_off().map_err(ft)?;
            }
            sleep(bit_time);
        }
        self.dev.set_break_off().map_err(ft)?;
        self.purge_in()?;
        Ok(())
    }

    fn read_keybytes(&mut self, address: u8, parity_odd: bool, baud: u32) -> Result<()> {
        self.slow_init(address, parity_odd)?;
        self.dev.set_baud_rate(baud).map_err(ft)?;
        self.dev
            .set_data_characteristics(BitsPerWord::Bits8, StopBits::Bits1, Parity::No)
            .map_err(ft)?;
        self.set_read_timeout(Duration::from_millis(200))?;

        let deadline = Instant::now() + Duration::from_secs(3);
        let mut seen: Vec<u8> = Vec::new();
        let mut sync = false;
        while Instant::now() < deadline {
            if let Some(b) = self.rx_byte(Duration::from_millis(200))? {
                seen.push(b);
                if b == 0x55 {
                    sync = true;
                    break;
                }
            }
        }
        log::info!("init RX: {} byte(s) = {:02X?}", seen.len(), seen);
        if !sync {
            bail!(
                "no 0x55 sync. raw RX = {:02X?} (empty => line silent / init not reaching K-line; non-empty => ECU responding at a different baud)",
                seen
            );
        }
        self.set_read_timeout(self.byte_timeout)?;
        let kb1 = self.read_byte()?;
        let kb2 = self.read_byte()?;
        self.key_bytes = (kb1, kb2);
        log::info!("key bytes: 0x{:02X} 0x{:02X}", kb1, kb2);
        sleep(Duration::from_millis(30)); // W4
        self.write_byte(!kb2)?;
        Ok(())
    }

    /// Returns (title, data).
    fn read_block(&mut self) -> Result<(u8, Vec<u8>)> {
        let length = self.read_byte()?;
        self.write_byte(!length)?;
        let mut body: Vec<u8> = Vec::with_capacity(length as usize);
        for i in 0..length {
            let byte = self.read_byte()?;
            body.push(byte);
            if (i as usize) < (length as usize - 1) {
                self.write_byte(!byte)?;
            }
        }
        if body.len() < 3 {
            bail!("short block: {} bytes", body.len());
        }
        let counter = body[0];
        let title = body[1];
        let data = body[2..body.len() - 1].to_vec();
        if *body.last().unwrap() != 0x03 {
            log::warn!("block missing 0x03 end (got 0x{:02X})", body.last().unwrap());
        }
        self.counter = counter;
        log::debug!("<- ctr={} title=0x{:02X} data={:02X?}", counter, title, data);
        Ok((title, data))
    }

    fn write_block(&mut self, title: u8, data: &[u8]) -> Result<()> {
        self.counter = self.counter.wrapping_add(1);
        let mut payload = vec![self.counter, title];
        payload.extend_from_slice(data);
        payload.push(0x03);
        let length = payload.len() as u8;
        let mut seq = vec![length];
        seq.extend_from_slice(&payload);
        let last = seq.len() - 1;
        for (i, &byte) in seq.iter().enumerate() {
            self.write_byte(byte)?;
            if i < last {
                let ack = self.read_byte()?;
                if ack != !byte {
                    bail!(
                        "bad ack: sent 0x{:02X} want 0x{:02X} got 0x{:02X}",
                        byte,
                        !byte,
                        ack
                    );
                }
            }
        }
        log::debug!("-> ctr={} title=0x{:02X} data={:02X?}", self.counter, title, data);
        Ok(())
    }

    fn ack(&mut self) -> Result<()> {
        self.write_block(T_ACK, &[])
    }

    fn connect(&mut self, address: u8, parity_odd: bool, baud: u32) -> Result<()> {
        if self.smart {
            self.smart_open()?;
            self.smart_init(address)?;
            self.set_read_timeout(self.byte_timeout)?;
        } else {
            self.read_keybytes(address, parity_odd, baud)?;
        }
        loop {
            let (title, data) = self.read_block()?;
            if title == T_ASCII {
                if let Ok(s) = std::str::from_utf8(&data) {
                    log::info!("ECU: {}", s.trim());
                }
            }
            if title == T_ACK {
                break;
            }
            self.ack()?;
        }
        log::info!("connected");
        Ok(())
    }

    fn request_group(&mut self, group: u8) -> Result<Vec<Measurement>> {
        self.write_block(T_GROUP, &[group])?;
        let (title, data) = self.read_block()?;
        if title != T_E7 {
            log::debug!("group {} -> title 0x{:02X} (not 0xE7)", group, title);
            return Ok(vec![]);
        }
        let n = data.len() - data.len() % 3;
        let mut fields = Vec::new();
        let mut i = 0;
        while i < n {
            fields.push(decode(data[i], data[i + 1], data[i + 2]));
            i += 3;
        }
        Ok(fields)
    }

    fn disconnect(&mut self) {
        let _ = self.write_block(T_END, &[]);
        if self.smart {
            self.smart_close();
        }
    }
}

// ---- CLI --------------------------------------------------------------------
#[derive(Parser)]
#[command(about = "KWP1281 measuring-block logger (FTDI D2XX)")]
struct Args {
    /// Comms baud after init (try 9600, then 10400)
    #[arg(short, long, default_value_t = 9600)]
    baud: u32,
    /// ECU address for slow init (hex ok, e.g. 0x01)
    #[arg(short, long, default_value = "0x01")]
    address: String,
    /// Comma list of measuring groups to poll
    #[arg(short, long, default_value = "1,2,3")]
    groups: String,
    /// CSV output path
    #[arg(short, long, default_value = "kw1281_log.csv")]
    out: String,
    /// Slow-init byte format: odd (7O1) or none (8N1)
    #[arg(long, default_value = "odd")]
    init_parity: String,
    /// Cable echoes TX on RX; discard it
    #[arg(long)]
    echo: bool,
    /// Flip 5-baud init polarity (for cables that invert TX->K)
    #[arg(long)]
    invert_init: bool,
    /// Cable has an onboard MCU (clone HEX-USB): drive it with its command
    /// protocol at 115200 instead of bit-banging the K-line
    #[arg(long)]
    smart_cable: bool,
    /// Extra seconds between poll cycles
    #[arg(long, default_value_t = 0.0)]
    interval: f64,
    /// List FTDI devices and exit
    #[arg(long)]
    list_ports: bool,
    /// Verbose (debug) logging
    #[arg(short, long)]
    verbose: bool,
}

fn parse_u8(s: &str) -> Result<u8> {
    let s = s.trim();
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Ok(u8::from_str_radix(hex, 16)?)
    } else {
        Ok(s.parse::<u8>()?)
    }
}

fn main() -> Result<()> {
    let args = Args::parse();
    env_logger::Builder::new()
        .filter_level(if args.verbose {
            log::LevelFilter::Debug
        } else {
            log::LevelFilter::Info
        })
        .format_timestamp_secs()
        .init();

    if args.list_ports {
        let devices = list_devices().map_err(ft)?;
        if devices.is_empty() {
            println!("No FTDI (D2XX) devices found.");
        } else {
            println!("Found {} FTDI device(s):", devices.len());
            for (i, d) in devices.iter().enumerate() {
                println!("  [{}] {:?}", i, d);
            }
        }
        return Ok(());
    }

    let address = parse_u8(&args.address).context("bad --address")?;
    let parity_odd = args.init_parity == "odd";
    let groups: Vec<u8> = args
        .groups
        .split(',')
        .filter(|s| !s.trim().is_empty())
        .map(parse_u8)
        .collect::<Result<_>>()
        .context("bad --groups")?;

    let dev = Ftdi::new()
        .map_err(ft)
        .context("open FTDI device (cable connected? not held open by other software?)")?;

    let mut ecu = Kw1281::new(dev, args.echo, args.invert_init, args.smart_cable);
    ecu.connect(address, parity_odd, args.baud)
        .context("connect failed")?;

    let mut wtr = csv::Writer::from_path(&args.out)
        .with_context(|| format!("open {} failed", args.out))?;
    wtr.write_record(["timestamp", "group", "field", "id", "value", "unit", "raw"])?;
    wtr.flush()?;
    log::info!("logging to {} | groups {:?} | Ctrl+C to stop", args.out, groups);

    let result = (|| -> Result<()> {
        loop {
            for &g in &groups {
                match ecu.request_group(g) {
                    Ok(fields) => {
                        let ts =
                            chrono::Local::now().format("%Y-%m-%dT%H:%M:%S%.3f").to_string();
                        let mut shown = Vec::new();
                        for (idx, f) in fields.iter().enumerate() {
                            wtr.write_record([
                                &ts,
                                &g.to_string(),
                                &(idx + 1).to_string(),
                                &f.id.to_string(),
                                &f.csv_value(),
                                f.unit,
                                &f.raw,
                            ])?;
                            shown.push(f.display());
                        }
                        wtr.flush()?;
                        log::info!(
                            "G{:<3} {}",
                            g,
                            if shown.is_empty() {
                                "(no data)".into()
                            } else {
                                shown.join("  ")
                            }
                        );
                    }
                    Err(e) => {
                        log::warn!("group {} read failed: {}", g, e);
                        let _ = ecu.ack();
                    }
                }
            }
            if args.interval > 0.0 {
                sleep(Duration::from_secs_f64(args.interval));
            }
        }
    })();

    ecu.disconnect();
    result
}
