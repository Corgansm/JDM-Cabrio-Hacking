//! kw1281_logger library - KWP1281 (VAG KW1281) K-line protocol stack.
//!
//! Shared by every binary in this crate (the logger, `group_sweep`,
//! `rom_probe`). It owns the FTDI D2XX transport (raw + smart-cable), the
//! KW1281 block layer, the measuring-group decode, and the memory/fault
//! commands.
//!
//! Two transports:
//!   - raw (default): dumb KKL cable; 5-baud init bit-banged via the FTDI break
//!   - smart cable: HEX-USB-style interface with an onboard MCU. Host link is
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
//! Target: 1996 VW Cabrio ADY / Simos 4S (OBD-I K-line). Read-only except the
//! deliberate fault-clear command.

use std::collections::{HashMap, VecDeque};
use std::thread::sleep;
use std::time::{Duration, Instant};

use anyhow::{anyhow, bail, Context, Result};
use libftd2xx::{
    list_devices, BitsPerWord, DeviceInfo, Ftdi, FtdiCommon, FtStatus, Parity, StopBits,
};

// ---- block titles -----------------------------------------------------------
// Request titles (host -> ECU)
pub const T_ACK: u8 = 0x09;
pub const T_NAK: u8 = 0x0A;
pub const T_END: u8 = 0x06;
pub const T_GROUP: u8 = 0x29;
pub const T_READ_RAM: u8 = 0x01;
pub const T_READ_ROM: u8 = 0x03; // ROM / EPROM / EEPROM read
pub const T_FAULTS_DELETE: u8 = 0x05;
pub const T_FAULTS_READ: u8 = 0x07;
pub const T_READ_EEPROM: u8 = 0x19; // serial EEPROM read
pub const T_LOGIN: u8 = 0x2B; // login / unlock request
pub const T_READ_IDENT: u8 = 0x00; // controller identification request
pub const T_WRITE_RAM: u8 = 0x02; // RAM write (host -> ECU), acked
pub const T_WRITE_ROM: u8 = 0x0C; // ROM/EPROM/EEPROM write (non-volatile!)
pub const T_WRITE_EEPROM: u8 = 0x1A; // serial EEPROM write (non-volatile!)

// Response titles (ECU -> host)
pub const T_E7: u8 = 0xE7;
pub const T_ASCII: u8 = 0xF6;
pub const T_FAULTS_RESP: u8 = 0xFC;
pub const T_READ_ROM_RESP: u8 = 0xFD;
pub const T_READ_RAM_RESP: u8 = 0xFE;
pub const T_READ_EEPROM_RESP: u8 = 0xEF;
/// Header+body group reading: first 0x29 answered with a 0x02 header that
/// describes each field, then each further 0x29 with a 0xF4 value block.
pub const T_GROUP_HEADER: u8 = 0x02;
pub const T_GROUP_BODY: u8 = 0xF4;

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

pub fn xor_all(b: &[u8]) -> u8 {
    b.iter().fold(0u8, |a, &x| a ^ x)
}

/// Build a host->cable command frame.
pub fn smart_frame(cmd: u8, payload: &[u8]) -> Vec<u8> {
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

// ---- device helpers ---------------------------------------------------------
/// Open the first FTDI (D2XX) device.
pub fn open_device() -> Result<Ftdi> {
    Ftdi::new()
        .map_err(ft)
        .context("open FTDI device (cable connected? not held open by other software?)")
}

/// List FTDI (D2XX) devices.
pub fn list_ftdi() -> Result<Vec<DeviceInfo>> {
    list_devices().map_err(ft)
}

/// Print the FTDI device list (used by every bin's --list-ports).
pub fn print_devices() -> Result<()> {
    let devices = list_ftdi()?;
    if devices.is_empty() {
        println!("No FTDI (D2XX) devices found.");
    } else {
        println!("Found {} FTDI device(s):", devices.len());
        for (i, d) in devices.iter().enumerate() {
            println!("  [{}] {:?}", i, d);
        }
    }
    Ok(())
}

// ---- argument parsing -------------------------------------------------------
/// Parse a u8 in decimal or `0x`-prefixed hex.
pub fn parse_u8(s: &str) -> Result<u8> {
    let s = s.trim();
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Ok(u8::from_str_radix(hex, 16)?)
    } else {
        Ok(s.parse::<u8>()?)
    }
}

/// Parse a u16 in decimal or `0x`-prefixed hex.
pub fn parse_u16(s: &str) -> Result<u16> {
    let s = s.trim();
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Ok(u16::from_str_radix(hex, 16)?)
    } else {
        Ok(s.parse::<u16>()?)
    }
}

/// Parse a group list: either a range `"A-B"` or a comma list `"1,2,5"`.
pub fn parse_group_set(s: &str) -> Result<Vec<u8>> {
    let s = s.trim();
    if let Some((a, b)) = s.split_once('-') {
        let (a, b) = (parse_u8(a)?, parse_u8(b)?);
        if a > b {
            bail!("bad range '{}': start > end", s);
        }
        Ok((a..=b).collect())
    } else {
        s.split(',')
            .filter(|x| !x.trim().is_empty())
            .map(parse_u8)
            .collect()
    }
}

// ---- fault codes ------------------------------------------------------------
/// One stored diagnostic trouble code from a 0xFC block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FaultCode {
    pub dtc: u16,
    pub status: u8,
}

impl FaultCode {
    /// The no-fault padding sentinel (0xFFFF / 0x88).
    pub fn is_padding(&self) -> bool {
        self.dtc == 0xFFFF && self.status == 0x88
    }

    /// VCDS-style "DDDDD - SS-SS" rendering of the code and status nibbles.
    pub fn describe(&self) -> String {
        let s1 = self.status & 0x7F;
        let s2 = (self.status >> 7) * 10;
        format!("{:05} - {:02}-{:02}", self.dtc, s1, s2)
    }
}

/// Result of a memory-read command.
#[derive(Clone, Debug)]
pub enum ReadOutcome {
    /// The ECU returned bytes.
    Data(Vec<u8>),
    /// The ECU answered the request but gave no data body.
    Empty,
    /// The ECU rejected the request (NAK) — typically a permission/security gate.
    Denied,
}

// ---- measurement decode -----------------------------------------------------
#[derive(Clone, Debug)]
pub enum Val {
    Num(f64),
    Text(String),
    None,
}

#[derive(Clone, Debug)]
pub struct Measurement {
    pub id: u8,
    pub value: Val,
    pub unit: &'static str,
    pub raw: String,
}

fn fmt_num(x: f64) -> String {
    let s = format!("{:.3}", x);
    let s = s.trim_end_matches('0').trim_end_matches('.');
    s.to_string()
}

impl Measurement {
    pub fn display(&self) -> String {
        match &self.value {
            Val::Num(x) => format!("{}{}", fmt_num(*x), self.unit),
            Val::Text(t) => format!("{}{}", t, self.unit),
            Val::None => format!("[id{} {}]", self.id, self.raw),
        }
    }
    pub fn csv_value(&self) -> String {
        match &self.value {
            Val::Num(x) => fmt_num(*x),
            Val::Text(t) => t.clone(),
            Val::None => String::new(),
        }
    }
    /// True when the formula produced no interpretable value.
    pub fn is_unknown(&self) -> bool {
        matches!(self.value, Val::None)
    }
}

/// 0xE7 value formulas (a = byte2, b = byte3).
pub fn decode(id: u8, ab: u8, bb: u8) -> Measurement {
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

/// One field description from a 0x02 group header: [formula][NWb][len][table..]
#[derive(Clone, Debug)]
pub struct HeaderField {
    pub formula: u8,
    pub nwb: u8,
    pub table: Vec<u8>,
}

pub fn parse_group_header(data: &[u8]) -> Result<Vec<HeaderField>> {
    let mut out = Vec::new();
    let mut i = 0;
    while i + 3 <= data.len() {
        let (formula, nwb, len) = (data[i], data[i + 1], data[i + 2] as usize);
        i += 3;
        if i + len > data.len() {
            bail!("group header truncated at field {}: {:02X?}", out.len() + 1, data);
        }
        out.push(HeaderField { formula, nwb, table: data[i..i + len].to_vec() });
        i += len;
    }
    if i != data.len() {
        bail!("group header has {} stray byte(s): {:02X?}", data.len() - i, data);
    }
    Ok(out)
}

/// Piecewise-linear map through a 17-point table supplied in the header.
fn table_map(table: &[u8], mwb: u8) -> Option<f64> {
    if table.len() != 17 {
        return None;
    }
    let seg = (mwb as usize / 16).min(15);
    let lo = table[seg] as f64;
    let hi = table[seg + 1] as f64;
    Some(lo + (hi - lo) * ((mwb as usize % 16) as f64) / 16.0)
}

/// Decode one field of a header+body reading. Formulas below 0x80 use the
/// same math as 0xE7 readings (decode(id, NWb, MWb)).
pub fn decode_header_field(h: &HeaderField, mwb: u8) -> Measurement {
    let nw = h.nwb as f64;
    let mw = mwb as f64;
    let raw = format!("f=0x{:02X} nw={} mw={}", h.formula, h.nwb, mwb);
    if h.formula < 0x80 {
        let mut m = decode(h.formula, h.nwb, mwb);
        m.raw = raw;
        return m;
    }
    let num = |v: f64, unit: &'static str| (Val::Num(v), unit);
    let (value, unit): (Val, &'static str) = match h.formula {
        0x80 => num(mw * nw, "rpm"),
        0x81 => num(mw * nw / 256.0, "%"),
        0x82 => num(mw * nw / 2560.0, "A"),
        0x83 => num(mw * nw * 0.5 - 30.0, "deg"),
        0x84 => num(mw * nw * 0.5, "deg"),
        0x85 => num(mw * nw / 256.0, "V"),
        0x86 => num(mw * nw, "km/h"),
        0x87 => num(mw * nw, ""),
        0x88 => (Val::Text(format!("{:08b}", mwb & h.nwb)), ""),
        0x89 => num(mw * nw * 0.01, "ms"),
        0x8A => num(mw * nw * 0.001, "V"),
        0x8B => match table_map(&h.table, mwb) {
            Some(v) => num(v * nw, "rpm"),
            None => (Val::None, ""),
        },
        0x8C => match table_map(&h.table, mwb) {
            Some(v) => num(v - nw, "degC"),
            None => (Val::None, ""),
        },
        0x8D => {
            let words: Vec<&[u8]> = h.table.split(|&c| c == 0x03).collect();
            match words.get(mwb as usize) {
                Some(w) => (Val::Text(String::from_utf8_lossy(w).trim().to_string()), ""),
                None => (Val::None, ""),
            }
        }
        0x8E => (Val::Text(format!("{}{}", h.nwb as char, mwb as char)), ""),
        0x8F => num((mw - 128.0) * nw * 0.01, "deg"),
        0x90 => num(mw * nw * 0.01, "l/h"),
        0x91 => num(mw * nw * 0.01, ""),
        0x92 => num(1.0 + (mw - 128.0) * nw * 0.0001, ""),
        0x93 => match table_map(&h.table, mwb) {
            Some(v) => num(v - nw, "%"),
            None => (Val::None, ""),
        },
        0x94 => num((mw - 128.0) * nw * 0.25, "rpm"),
        0x95 => num((mw - 100.0) * nw * 0.1, "degC"),
        0x96 => num((256.0 * mw + nw) / 180.0, "g/s"),
        0x97 => num((mw - 128.0) * nw * 0.01, "kW"),
        0x98 => num(nw * mw * 0.025, "mg/h"),
        _ => (Val::None, ""),
    };
    Measurement { id: h.formula, value, unit, raw }
}

// ---- protocol ---------------------------------------------------------------
pub struct Kw1281 {
    dev: Ftdi,
    echo: bool,
    invert_init: bool,
    smart: bool,
    byte_timeout: Duration,
    counter: u8,
    key_bytes: (u8, u8),
    /// Cached 0x02 group headers (header+body ECUs such as Simos 4S).
    headers: HashMap<u8, Vec<HeaderField>>,
    /// ASCII identification lines the ECU volunteered during connect.
    idents: Vec<String>,
    /// Host-side receive buffer. Reads only ever ask the driver for bytes the
    /// queue reports as present: tiny timed FT_Reads through the Ross-Tech
    /// driver were seen to report a byte without filling the buffer.
    rx: VecDeque<u8>,
}

impl Kw1281 {
    pub fn new(dev: Ftdi, echo: bool, invert_init: bool, smart: bool) -> Self {
        Kw1281 {
            dev,
            // the smart cable always echoes host bytes in pass-through mode
            echo: echo || smart,
            invert_init,
            smart,
            byte_timeout: Duration::from_millis(600),
            counter: 0,
            key_bytes: (0, 0),
            headers: HashMap::new(),
            idents: Vec::new(),
            rx: VecDeque::new(),
        }
    }

    /// ASCII identification lines the ECU volunteered during connect
    /// (part number, component, coding, workshop code).
    pub fn idents(&self) -> &[String] {
        &self.idents
    }

    /// Key bytes learned during init (0 until connected).
    pub fn key_bytes(&self) -> (u8, u8) {
        self.key_bytes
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

    pub fn connect(&mut self, address: u8, parity_odd: bool, baud: u32) -> Result<()> {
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
                    let s = s.trim().to_string();
                    log::info!("ECU: {}", s);
                    if !s.is_empty() {
                        self.idents.push(s);
                    }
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

    pub fn request_group(&mut self, group: u8) -> Result<Vec<Measurement>> {
        // A header+body ECU answers with a 0x02 header whenever the group
        // changes; ask again (bounded) until the 0xF4 values arrive.
        for _ in 0..3 {
            self.write_block(T_GROUP, &[group])?;
            let (title, data) = self.read_block()?;
            match title {
                T_E7 => {
                    let n = data.len() - data.len() % 3;
                    let mut fields = Vec::new();
                    let mut i = 0;
                    while i < n {
                        fields.push(decode(data[i], data[i + 1], data[i + 2]));
                        i += 3;
                    }
                    return Ok(fields);
                }
                T_GROUP_HEADER => {
                    let hdr = parse_group_header(&data)?;
                    log::debug!("group {} header: {:?}", group, hdr);
                    self.headers.insert(group, hdr);
                }
                T_GROUP_BODY => {
                    let hdr = match self.headers.get(&group) {
                        Some(h) => h.clone(),
                        None => {
                            log::debug!("group {}: 0xF4 without a cached header, re-requesting", group);
                            continue;
                        }
                    };
                    if hdr.len() != data.len() {
                        log::warn!(
                            "group {}: header has {} fields but body has {} values",
                            group,
                            hdr.len(),
                            data.len()
                        );
                    }
                    return Ok(hdr
                        .iter()
                        .zip(data.iter())
                        .map(|(h, &mw)| decode_header_field(h, mw))
                        .collect());
                }
                other => {
                    log::debug!("group {} -> title 0x{:02X} {:02X?}", group, other, data);
                    return Ok(vec![]);
                }
            }
        }
        bail!("group {}: no value block after 3 requests", group)
    }

    /// Read a run of ECU blocks, acking each, until the ECU returns an ACK
    /// (idle) or a NAK (refusal). Returns every non-ACK block it saw.
    fn receive_blocks(&mut self) -> Result<Vec<(u8, Vec<u8>)>> {
        let mut out = Vec::new();
        for _ in 0..8192 {
            let (title, data) = self.read_block()?;
            match title {
                T_ACK => return Ok(out),
                T_NAK => {
                    out.push((title, data));
                    return Ok(out);
                }
                _ => {
                    out.push((title, data));
                    self.ack()?;
                }
            }
        }
        bail!("receive_blocks: no ACK terminator after 8192 blocks")
    }

    /// Read all stored fault codes (request title 0x07, 0xFC responses).
    pub fn read_fault_codes(&mut self) -> Result<Vec<FaultCode>> {
        self.write_block(T_FAULTS_READ, &[])?;
        let blocks = self.receive_blocks()?;
        Ok(Self::collect_faults(blocks))
    }

    /// Clear stored fault codes (request title 0x05). Deliberate write to the
    /// ECU. Returns any codes still present in the reply.
    pub fn clear_fault_codes(&mut self) -> Result<Vec<FaultCode>> {
        self.write_block(T_FAULTS_DELETE, &[])?;
        let blocks = self.receive_blocks()?;
        Ok(Self::collect_faults(blocks))
    }

    fn collect_faults(blocks: Vec<(u8, Vec<u8>)>) -> Vec<FaultCode> {
        let mut faults = Vec::new();
        for (title, data) in &blocks {
            if *title != T_FAULTS_RESP {
                continue;
            }
            let mut i = 0;
            while i + 3 <= data.len() {
                let fc = FaultCode {
                    dtc: ((data[i] as u16) << 8) | data[i + 1] as u16,
                    status: data[i + 2],
                };
                if !fc.is_padding() {
                    faults.push(fc);
                }
                i += 3;
            }
        }
        faults
    }

    /// Build the 5-byte Login (0x2B) payload: 2-byte login code + 3-byte
    /// workshop code, both big-endian.
    pub fn login_payload(code: u16, workshop: u32) -> [u8; 5] {
        [
            (code >> 8) as u8,
            (code & 0xFF) as u8,
            (workshop >> 16) as u8,
            (workshop >> 8) as u8,
            workshop as u8,
        ]
    }

    /// Send a KW1281 Login block (title 0x2B) to raise access before a gated
    /// memory read. Returns true if the ECU accepted it (no NAK). Many VAG
    /// ECUs gate ROM/EEPROM reads behind this; the login code is ECU-specific
    /// (and the workshop code often does not matter for a read login).
    pub fn login(&mut self, code: u16, workshop: u32) -> Result<bool> {
        self.write_block(T_LOGIN, &Self::login_payload(code, workshop))?;
        let blocks = self.receive_blocks()?;
        Ok(!blocks.iter().any(|(t, _)| *t == T_NAK))
    }

    /// Read `count` bytes from program store via ROM/EPROM/EEPROM read
    /// (request title 0x03, response 0xFD). A NAK means the ECU gated the
    /// read behind security access.
    pub fn read_rom_eeprom(&mut self, address: u16, count: u8) -> Result<ReadOutcome> {
        self.memory_read(T_READ_ROM, T_READ_ROM_RESP, address, count)
    }

    /// Read `count` bytes from RAM (request title 0x01, response 0xFE).
    pub fn read_ram(&mut self, address: u16, count: u8) -> Result<ReadOutcome> {
        self.memory_read(T_READ_RAM, T_READ_RAM_RESP, address, count)
    }

    /// Read `count` bytes from serial EEPROM (request title 0x19, response 0xEF).
    pub fn read_eeprom(&mut self, address: u16, count: u8) -> Result<ReadOutcome> {
        self.memory_read(T_READ_EEPROM, T_READ_EEPROM_RESP, address, count)
    }

    /// Generic KW1281 memory read: request `[count, addrHi, addrLo]` under
    /// `req_title`, collect the response body carried by `resp_title`.
    pub fn memory_read(
        &mut self,
        req_title: u8,
        resp_title: u8,
        address: u16,
        count: u8,
    ) -> Result<ReadOutcome> {
        self.write_block(req_title, &[count, (address >> 8) as u8, (address & 0xFF) as u8])?;
        let blocks = self.receive_blocks()?;
        if blocks.iter().any(|(t, _)| *t == T_NAK) {
            return Ok(ReadOutcome::Denied);
        }
        let mut bytes = Vec::new();
        for (t, d) in &blocks {
            if *t == resp_title {
                bytes.extend_from_slice(d);
            } else {
                log::debug!("memory_read: unexpected block title 0x{:02X} {:02X?}", t, d);
            }
        }
        if bytes.is_empty() {
            Ok(ReadOutcome::Empty)
        } else {
            Ok(ReadOutcome::Data(bytes))
        }
    }

    /// Send a keep-alive ACK block (public wrapper for error-recovery paths).
    pub fn ack_keepalive(&mut self) -> Result<()> {
        self.ack()
    }

    /// Write `data` to memory. Block body is [count, addrHi, addrLo, data..]
    /// under `req_title` (RAM = 0x02, ROM/EEPROM = 0x0C, serial EEPROM = 0x1A).
    /// Returns true if the ECU did not NAK the write. RAM writes are volatile
    /// (gone at key-off); the ROM/EEPROM titles are non-volatile — handle with
    /// care.
    pub fn memory_write(&mut self, req_title: u8, address: u16, data: &[u8]) -> Result<bool> {
        let mut body = Vec::with_capacity(data.len() + 3);
        body.push(data.len() as u8);
        body.push((address >> 8) as u8);
        body.push((address & 0xFF) as u8);
        body.extend_from_slice(data);
        self.write_block(req_title, &body)?;
        let blocks = self.receive_blocks()?;
        Ok(!blocks.iter().any(|(t, _)| *t == T_NAK))
    }

    pub fn disconnect(&mut self) {
        let _ = self.write_block(T_END, &[]);
        if self.smart {
            self.smart_close();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn num(m: &Measurement) -> f64 {
        match m.value {
            Val::Num(x) => x,
            _ => panic!("not numeric: {}", m.display()),
        }
    }

    #[test]
    fn smart_frames_match_capture() {
        assert_eq!(smart_frame(0x02, &[]), vec![0x53, 0x04, 0x02, 0x55]);
        assert_eq!(smart_frame(0x08, &[]), vec![0x53, 0x04, 0x08, 0x5F]);
        assert_eq!(
            smart_frame(0x84, &[0x01, 0x1E, 0x03]),
            vec![0x53, 0x07, 0x84, 0x01, 0x1E, 0x03, 0xCC]
        );
        // cable reply checksum covers header..payload
        let r = [0x4D, 0x0A, 0x84, 0x41, 0x25, 0x00, 0x00, 0x01, 0x8A];
        assert_eq!(xor_all(&r), 0x2C);
    }

    /// Simos 4S (037906025A) group 1: header read live by the logger, body
    /// taken from the vendor-tool USB capture of the same car at idle.
    #[test]
    fn simos_group1_header_body() {
        let header = [
            0x80, 0x20, 0x00, 0x8C, 0x28, 0x11, 0x00, 0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70,
            0x80, 0x90, 0xA0, 0xB0, 0xC0, 0xD0, 0xE0, 0xF0, 0xFF, 0x85, 0x05, 0x00, 0x88, 0xFF,
            0x00,
        ];
        let hdr = parse_group_header(&header).unwrap();
        assert_eq!(hdr.len(), 4);
        let body = [0x19, 0x84, 0x13, 0x82];
        let m: Vec<Measurement> = hdr.iter().zip(body).map(|(h, b)| decode_header_field(h, b)).collect();
        assert_eq!(num(&m[0]), 800.0); // rpm
        assert!((num(&m[1]) - 92.0).abs() < 1e-9); // coolant degC
        assert!((num(&m[2]) - 95.0 / 256.0).abs() < 1e-9); // O2 sensor V
        assert_eq!(m[3].display(), "10000010"); // switch bits
    }

    #[test]
    fn header_rejects_truncation() {
        assert!(parse_group_header(&[0x8C, 0x28, 0x11, 0x00]).is_err());
        assert!(parse_group_header(&[0x80, 0x20, 0x00, 0x01]).is_err());
    }

    #[test]
    fn fault_code_decode() {
        // 0x11 0x30 = 04400, status 0x24 -> 36-00
        let fc = FaultCode { dtc: 0x1130, status: 0x24 };
        assert_eq!(fc.dtc, 4400);
        assert!(!fc.is_padding());
        assert_eq!(fc.describe(), "04400 - 36-00");
        // padding sentinel is filtered
        assert!(FaultCode { dtc: 0xFFFF, status: 0x88 }.is_padding());
    }

    #[test]
    fn login_block_payload() {
        // code 0x1234, workshop 0x0A0B0C -> big-endian 2 + 3 bytes
        assert_eq!(Kw1281::login_payload(0x1234, 0x0A0B0C), [0x12, 0x34, 0x0A, 0x0B, 0x0C]);
        assert_eq!(Kw1281::login_payload(0, 0), [0, 0, 0, 0, 0]);
        // "DELCO" radio-login derivation from the reference: code = O*256+C
        let s = b"DELCO";
        let code = (s[4] as u16) * 256 + (s[3] as u16);
        assert_eq!(code, 0x4F43);
        assert_eq!(Kw1281::login_payload(code, 0)[0..2], [0x4F, 0x43]);
    }

    #[test]
    fn group_set_parsing() {
        assert_eq!(parse_group_set("1,2,3").unwrap(), vec![1, 2, 3]);
        assert_eq!(parse_group_set("1-4").unwrap(), vec![1, 2, 3, 4]);
        assert_eq!(parse_group_set("5-5").unwrap(), vec![5]);
        assert!(parse_group_set("9-2").is_err());
    }
}
