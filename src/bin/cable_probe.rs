//! cable_probe - black-box probe of an FTDI-based K-line interface.
//!
//! Used to characterise the clone HEX-USB (FT232R, PID 0xFA24) without any
//! vendor software. Read-only toward the FTDI EEPROM (never programs it).
//!
//! Modes (combine freely, run in this order):
//!   --info        device info, raw EEPROM words, decoded 232R EEPROM, modem lines
//!                 under every DTR/RTS combination
//!   --echo        write test bytes at several bauds for every DTR/RTS combo and
//!                 log anything that comes back (K-line pass-through echoes TX)
//!   --init        5-baud init to --address for every DTR/RTS combo, both
//!                 polarities, listening at 9600 and 10400 (needs ignition on)
//!   --sweep BAUD  send every byte 0x00..0xFF at BAUD under --dtr/--rts and log
//!                 any response (MCU command discovery)
//!   --cbus MASK   before the tests, drive CBUS bit-bang with MASK (hex, upper
//!                 nibble = direction, lower nibble = level); reset after
//!
//! Every line of output is also appended to --log (default cable_probe.log).

use std::fs::OpenOptions;
use std::io::Write as _;
use std::thread::sleep;
use std::time::{Duration, Instant};

use anyhow::{anyhow, Context, Result};
use clap::Parser;
use libftd2xx::{
    list_devices, BitMode, BitsPerWord, Ft232r, Ftdi, FtdiCommon, FtdiEeprom, FtStatus, Parity,
    StopBits,
};

fn ft(e: FtStatus) -> anyhow::Error {
    anyhow!("ftdi error: {:?}", e)
}

#[derive(Parser)]
#[command(about = "Black-box probe for FTDI K-line interfaces (clone HEX-USB)")]
struct Args {
    /// Device serial number (default: first device)
    #[arg(long)]
    serial: Option<String>,
    /// Dump device info, EEPROM and modem lines
    #[arg(long)]
    info: bool,
    /// Echo / pass-through test across bauds and DTR/RTS combos
    #[arg(long)]
    echo: bool,
    /// 5-baud init test across DTR/RTS combos and polarities (ignition on)
    #[arg(long)]
    init: bool,
    /// Byte sweep 0x00..0xFF at this baud
    #[arg(long)]
    sweep: Option<u32>,
    /// DTR level for --sweep (0/1)
    #[arg(long, default_value_t = 1)]
    dtr: u8,
    /// RTS level for --sweep (0/1)
    #[arg(long, default_value_t = 0)]
    rts: u8,
    /// CBUS bit-bang mask applied before tests (hex, e.g. 0xF0)
    #[arg(long)]
    cbus: Option<String>,
    /// ECU address for --init
    #[arg(long, default_value = "0x01")]
    address: String,
    /// Listen window per test in ms
    #[arg(long, default_value_t = 300)]
    listen_ms: u64,
    /// Log file (appended)
    #[arg(long, default_value = "cable_probe.log")]
    log: String,
}

struct Out {
    file: std::fs::File,
    t0: Instant,
}

impl Out {
    fn line(&mut self, s: &str) {
        let stamped = format!("[{:8.3}] {}", self.t0.elapsed().as_secs_f64(), s);
        println!("{}", stamped);
        let _ = writeln!(self.file, "{}", stamped);
        let _ = self.file.flush();
    }
}

fn parse_u8(s: &str) -> Result<u8> {
    let s = s.trim();
    if let Some(h) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Ok(u8::from_str_radix(h, 16)?)
    } else {
        Ok(s.parse::<u8>()?)
    }
}

fn open(serial: &Option<String>) -> Result<Ftdi> {
    match serial {
        Some(sn) => Ftdi::with_serial_number(sn).map_err(ft),
        None => Ftdi::new().map_err(ft),
    }
    .context("open FTDI device (cable plugged in? VCDS closed?)")
}

fn set_lines(dev: &mut Ftdi, dtr: bool, rts: bool) -> Result<()> {
    if dtr { dev.set_dtr() } else { dev.clear_dtr() }.map_err(ft)?;
    if rts { dev.set_rts() } else { dev.clear_rts() }.map_err(ft)?;
    Ok(())
}

fn uart(dev: &mut Ftdi, baud: u32) -> Result<()> {
    dev.set_baud_rate(baud).map_err(ft)?;
    dev.set_data_characteristics(BitsPerWord::Bits8, StopBits::Bits1, Parity::No)
        .map_err(ft)?;
    dev.set_flow_control_none().map_err(ft)?;
    dev.set_latency_timer(Duration::from_millis(2)).map_err(ft)?;
    dev.set_timeouts(Duration::from_millis(20), Duration::from_millis(500))
        .map_err(ft)?;
    Ok(())
}

/// Read everything that arrives within `window`.
fn listen(dev: &mut Ftdi, window: Duration) -> Result<Vec<u8>> {
    let deadline = Instant::now() + window;
    let mut got = Vec::new();
    let mut buf = [0u8; 256];
    while Instant::now() < deadline {
        let n = dev.read(&mut buf).map_err(ft)?;
        if n > 0 {
            got.extend_from_slice(&buf[..n]);
        }
    }
    Ok(got)
}

fn modem(dev: &mut Ftdi) -> Result<String> {
    let m = dev.modem_status().map_err(ft)?;
    Ok(format!(
        "CTS={} DSR={} RI={} DCD={} (modem=0x{:02X} line=0x{:02X})",
        m.clear_to_send() as u8,
        m.data_set_ready() as u8,
        m.ring_indicator() as u8,
        m.data_carrier_detect() as u8,
        m.modem_status(),
        m.line_status()
    ))
}

const COMBOS: [(bool, bool); 4] = [(false, false), (true, false), (false, true), (true, true)];

fn info(o: &mut Out, serial: &Option<String>) -> Result<()> {
    o.line("== INFO ==");
    for (i, d) in list_devices().map_err(ft)?.iter().enumerate() {
        o.line(&format!("dev[{}] {:?}", i, d));
    }
    // EEPROM (read-only).
    let sn = match serial {
        Some(s) => s.clone(),
        None => {
            let devs = list_devices().map_err(ft)?;
            devs.first()
                .map(|d| d.serial_number.clone())
                .ok_or_else(|| anyhow!("no device"))?
        }
    };
    match Ft232r::with_serial_number(&sn) {
        Ok(mut r) => {
            let mut words = Vec::new();
            for off in 0..0x40u32 {
                match r.eeprom_word_read(off) {
                    Ok(w) => words.push(w),
                    Err(e) => {
                        o.line(&format!("eeprom_word_read(0x{:02X}) failed: {:?}", off, e));
                        break;
                    }
                }
            }
            for (row, chunk) in words.chunks(8).enumerate() {
                let s: Vec<String> = chunk.iter().map(|w| format!("{:04X}", w)).collect();
                o.line(&format!("eeprom[0x{:02X}] {}", row * 8, s.join(" ")));
            }
            match r.eeprom_read() {
                Ok((ee, strings)) => {
                    o.line(&format!("eeprom232r {:?}", ee));
                    o.line(&format!("eeprom strings {:?}", strings));
                }
                Err(e) => o.line(&format!("eeprom_read failed: {:?}", e)),
            }
            match r.eeprom_user_size() {
                Ok(n) => o.line(&format!("eeprom user area: {} bytes", n)),
                Err(e) => o.line(&format!("eeprom_user_size failed: {:?}", e)),
            }
            match r.bit_mode() {
                Ok(b) => o.line(&format!("instantaneous pins (bit_mode) = 0x{:02X}", b)),
                Err(e) => o.line(&format!("bit_mode failed: {:?}", e)),
            }
        }
        Err(e) => o.line(&format!("not opened as FT232R: {:?}", e)),
    }
    let mut dev = open(serial)?;
    uart(&mut dev, 10400)?;
    for (dtr, rts) in COMBOS {
        set_lines(&mut dev, dtr, rts)?;
        sleep(Duration::from_millis(150));
        let rx = listen(&mut dev, Duration::from_millis(150))?;
        o.line(&format!(
            "DTR={} RTS={} -> {} | idle RX {:02X?}",
            dtr as u8,
            rts as u8,
            modem(&mut dev)?,
            rx
        ));
    }
    Ok(())
}

fn echo(o: &mut Out, serial: &Option<String>, window: Duration) -> Result<()> {
    o.line("== ECHO / PASS-THROUGH ==");
    let mut dev = open(serial)?;
    let pattern = [0x55u8, 0xA5, 0x0F, 0xF0];
    for baud in [10400u32, 9600, 4800, 19200, 38400, 57600, 115200, 125000, 250000, 500000] {
        uart(&mut dev, baud)?;
        for (dtr, rts) in COMBOS {
            set_lines(&mut dev, dtr, rts)?;
            sleep(Duration::from_millis(50));
            dev.purge_all().map_err(ft)?;
            dev.write(&pattern).map_err(ft)?;
            let rx = listen(&mut dev, window)?;
            let tag = if rx.is_empty() {
                "silent"
            } else if rx.starts_with(&pattern) {
                "ECHO (pass-through)"
            } else {
                "RESPONSE"
            };
            o.line(&format!(
                "baud={:<6} DTR={} RTS={} -> {:<20} {:02X?}",
                baud, dtr as u8, rts as u8, tag, rx
            ));
        }
    }
    set_lines(&mut dev, true, false)?;
    Ok(())
}

fn five_baud(dev: &mut Ftdi, address: u8, invert: bool) -> Result<()> {
    let bit = Duration::from_millis(200);
    let mut bits: Vec<u8> = (0..7).map(|i| (address >> i) & 1).collect();
    let ones: u32 = bits.iter().map(|&b| b as u32).sum();
    bits.push(if ones % 2 == 1 { 0 } else { 1 });
    let mut frame = vec![0u8];
    frame.extend(bits);
    frame.push(1);
    dev.set_break_off().map_err(ft)?;
    sleep(bit);
    for b in frame {
        let low = (b == 0) != invert;
        if low { dev.set_break_on() } else { dev.set_break_off() }.map_err(ft)?;
        sleep(bit);
    }
    dev.set_break_off().map_err(ft)?;
    Ok(())
}

fn init(o: &mut Out, serial: &Option<String>, address: u8) -> Result<()> {
    o.line(&format!("== 5-BAUD INIT to 0x{:02X} ==", address));
    let mut dev = open(serial)?;
    for (dtr, rts) in COMBOS {
        for invert in [false, true] {
            for baud in [10400u32, 9600] {
                uart(&mut dev, baud)?;
                set_lines(&mut dev, dtr, rts)?;
                sleep(Duration::from_millis(300));
                dev.purge_all().map_err(ft)?;
                five_baud(&mut dev, address, invert)?;
                let rx = listen(&mut dev, Duration::from_millis(2500))?;
                let tag = if rx.contains(&0x55) { "SYNC 0x55!" } else if rx.is_empty() { "silent" } else { "bytes" };
                o.line(&format!(
                    "DTR={} RTS={} invert={} baud={:<5} -> {:<10} {:02X?}",
                    dtr as u8, rts as u8, invert as u8, baud, tag, rx
                ));
                // ECU needs W5 (>300 ms) idle and typically ~2 s before re-init.
                sleep(Duration::from_millis(2500));
            }
        }
    }
    set_lines(&mut dev, true, false)?;
    Ok(())
}

fn sweep(o: &mut Out, serial: &Option<String>, baud: u32, dtr: bool, rts: bool) -> Result<()> {
    o.line(&format!("== SWEEP baud={} DTR={} RTS={} ==", baud, dtr as u8, rts as u8));
    let mut dev = open(serial)?;
    uart(&mut dev, baud)?;
    set_lines(&mut dev, dtr, rts)?;
    sleep(Duration::from_millis(100));
    let mut hits = 0;
    for b in 0u16..=255 {
        let b = b as u8;
        dev.purge_all().map_err(ft)?;
        dev.write(&[b]).map_err(ft)?;
        let rx = listen(&mut dev, Duration::from_millis(60))?;
        if !rx.is_empty() && rx != [b] {
            hits += 1;
            o.line(&format!("TX {:02X} -> {:02X?}", b, rx));
        } else if rx == [b] {
            o.line(&format!("TX {:02X} -> echo", b));
        }
    }
    o.line(&format!("sweep done, {} non-echo response(s)", hits));
    Ok(())
}

fn main() -> Result<()> {
    let args = Args::parse();
    let file = OpenOptions::new()
        .create(true)
        .append(true)
        .open(&args.log)
        .with_context(|| format!("open log {}", args.log))?;
    let mut o = Out { file, t0: Instant::now() };
    o.line(&format!(
        "cable_probe start {}",
        chrono::Local::now().format("%Y-%m-%d %H:%M:%S")
    ));

    let window = Duration::from_millis(args.listen_ms);
    let mut cbus_dev: Option<Ftdi> = None;
    if let Some(m) = &args.cbus {
        let mask = parse_u8(m).context("bad --cbus")?;
        let mut d = open(&args.serial)?;
        d.set_bit_mode(mask, BitMode::CbusBitbang).map_err(ft)?;
        o.line(&format!("CBUS bit-bang mask 0x{:02X} applied", mask));
        // Keep the handle so the CBUS state persists; tests reuse it.
        cbus_dev = Some(d);
    }

    let mut ran = false;
    // When CBUS is held, the probe reuses that handle by closing it first only
    // at the end; D2XX allows one handle per device, so tests run on it.
    let serial = args.serial.clone();
    let run = |o: &mut Out| -> Result<()> {
        if args.info {
            info(o, &serial)?;
        }
        if args.echo {
            echo(o, &serial, window)?;
        }
        if args.init {
            init(o, &serial, parse_u8(&args.address)?)?;
        }
        if let Some(b) = args.sweep {
            sweep(o, &serial, b, args.dtr != 0, args.rts != 0)?;
        }
        Ok(())
    };

    if let Some(mut d) = cbus_dev.take() {
        // Single handle: CBUS state stays while we run UART tests on it.
        // Tests open their own handle, so hand this one back by running the
        // echo test inline on it.
        uart(&mut d, 10400)?;
        for (dtr, rts) in COMBOS {
            set_lines(&mut d, dtr, rts)?;
            sleep(Duration::from_millis(50));
            d.purge_all().map_err(ft)?;
            d.write(&[0x55, 0xA5, 0x0F, 0xF0]).map_err(ft)?;
            let rx = listen(&mut d, window)?;
            o.line(&format!(
                "[cbus] DTR={} RTS={} -> {} {:02X?}",
                dtr as u8,
                rts as u8,
                modem(&mut d)?,
                rx
            ));
        }
        d.set_bit_mode(0, BitMode::Reset).map_err(ft)?;
        o.line("CBUS bit-bang reset");
        ran = true;
    }

    if args.info || args.echo || args.init || args.sweep.is_some() {
        run(&mut o)?;
        ran = true;
    }
    if !ran {
        o.line("nothing to do: pass --info, --echo, --init, --sweep BAUD or --cbus MASK");
    }
    o.line("cable_probe end");
    Ok(())
}
