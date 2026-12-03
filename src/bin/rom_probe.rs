//! rom_probe - test and use the KWP1281 memory-read primitive.
//!
//! The wire-only route to a stock backup: KW1281 has ROM/EPROM/EEPROM read
//! (block title 0x03, response 0xFD), RAM read (0x01 -> 0xFE) and serial-EEPROM
//! read (0x19 -> 0xEF). If this ECU honours them we can stream memory out the
//! K-line with no opening and no code injection.
//!
//! Default run does ONE small read and reports the outcome:
//!   - data  -> the read is open; bytes are printed (and a dump can follow)
//!   - NAK   -> the ECU gated the read behind security access (login/seed-key)
//!   - empty -> the ECU answered but returned no bytes
//!
//! With --len it dumps that many bytes to a file, `--count` bytes per block,
//! flushing as it goes so Ctrl+C keeps whatever was read.
//!
//! KW1281 addresses are 16-bit, so one pass covers a 64 KiB window
//! (0x0000-0xFFFF); larger stores need bank/segment selection (ECU-specific,
//! TBD from the map). Read-only.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::time::Duration;

use anyhow::{bail, Context, Result};
use clap::Parser;

use kw1281_logger::{
    open_device, parse_u16, parse_u8, print_devices, Kw1281, ReadOutcome, T_READ_EEPROM,
    T_READ_EEPROM_RESP, T_READ_RAM, T_READ_RAM_RESP, T_READ_ROM, T_READ_ROM_RESP, T_WRITE_RAM,
};

#[derive(Parser)]
#[command(about = "Probe/dump KWP1281 memory reads: ROM/EEPROM (0x03), RAM (0x01), serial EEPROM (0x19)")]
struct Args {
    /// Memory space: rom (ROM/EPROM/EEPROM, 0x03), ram (0x01) or eeprom (serial, 0x19)
    #[arg(short, long, default_value = "rom")]
    kind: String,
    /// Start address (hex ok, e.g. 0x8000)
    #[arg(long, default_value = "0x0000")]
    addr: String,
    /// Bytes per read block (KW1281 ROM reads come in 8-byte blocks)
    #[arg(short, long, default_value_t = 8)]
    count: u8,
    /// Total bytes to dump to --out. Omit for a single probe read.
    #[arg(short, long)]
    len: Option<u32>,
    /// Output file for a dump (binary)
    #[arg(short, long, default_value = "rom_dump.bin")]
    out: String,
    /// Send a KW1281 Login (0x2B) to unlock gated reads before probing (hex ok)
    #[arg(long)]
    login: Option<String>,
    /// Workshop code for --login (decimal)
    #[arg(long, default_value_t = 0)]
    wsc: u32,
    /// Consecutive read failures to tolerate (resync + retry) before giving up
    #[arg(long, default_value_t = 8)]
    retries: u32,
    /// Milliseconds to wait between reads during a dump
    #[arg(long, default_value_t = 15)]
    gap_ms: u64,
    /// RAM-write test: write these hex bytes to --addr, then read back to see if
    /// the write took, was ignored, or got overwritten. RAM only (volatile).
    /// Example: --write A55AC33CDEADBEEF
    #[arg(long)]
    write: Option<String>,
    /// Comms baud after init (raw transport)
    #[arg(short, long, default_value_t = 9600)]
    baud: u32,
    /// ECU address for slow init (hex ok, e.g. 0x01)
    #[arg(short, long, default_value = "0x01")]
    address: String,
    /// Slow-init byte format: odd (7O1) or none (8N1)
    #[arg(long, default_value = "odd")]
    init_parity: String,
    /// Cable echoes TX on RX; discard it
    #[arg(long)]
    echo: bool,
    /// Flip 5-baud init polarity
    #[arg(long)]
    invert_init: bool,
    /// Cable has an onboard MCU (clone HEX-USB)
    #[arg(long)]
    smart_cable: bool,
    /// List FTDI devices and exit
    #[arg(long)]
    list_ports: bool,
    /// Verbose (debug) logging
    #[arg(short, long)]
    verbose: bool,
}

fn titles_for(kind: &str) -> Result<(u8, u8, &'static str)> {
    match kind.to_ascii_lowercase().as_str() {
        "rom" => Ok((T_READ_ROM, T_READ_ROM_RESP, "ROM/EPROM/EEPROM (0x03)")),
        "ram" => Ok((T_READ_RAM, T_READ_RAM_RESP, "RAM (0x01)")),
        "eeprom" => Ok((T_READ_EEPROM, T_READ_EEPROM_RESP, "serial EEPROM (0x19)")),
        other => bail!("unknown --kind '{}': use rom, ram or eeprom", other),
    }
}

fn parse_hex(s: &str) -> Result<Vec<u8>> {
    let clean: String = s.chars().filter(|c| !c.is_whitespace()).collect();
    if clean.len() % 2 != 0 {
        bail!("hex string must have an even number of digits");
    }
    (0..clean.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&clean[i..i + 2], 16).map_err(|e| anyhow::anyhow!(e)))
        .collect()
}

fn hexstr(b: &[u8]) -> String {
    if b.is_empty() {
        "(none)".into()
    } else {
        b.iter().map(|x| format!("{:02X}", x)).collect::<Vec<_>>().join(" ")
    }
}

fn read_bytes(ecu: &mut Kw1281, addr: u16, n: u8) -> Result<Vec<u8>> {
    match ecu.read_ram(addr, n)? {
        ReadOutcome::Data(b) => Ok(b),
        ReadOutcome::Empty | ReadOutcome::Denied => Ok(vec![]),
    }
}

fn hexdump(base: u16, bytes: &[u8]) {
    for (row, chunk) in bytes.chunks(16).enumerate() {
        let addr = base as usize + row * 16;
        let hex: Vec<String> = chunk.iter().map(|b| format!("{:02X}", b)).collect();
        let ascii: String = chunk
            .iter()
            .map(|&b| if (0x20..0x7F).contains(&b) { b as char } else { '.' })
            .collect();
        println!("  {:04X}  {:<48}  {}", addr, hex.join(" "), ascii);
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
        return print_devices();
    }

    if args.count == 0 {
        bail!("--count must be >= 1");
    }

    let (req_title, resp_title, kind_desc) = titles_for(&args.kind)?;
    let start = parse_u16(&args.addr).context("bad --addr")?;
    let address = parse_u8(&args.address).context("bad --address")?;
    let parity_odd = args.init_parity == "odd";

    let dev = open_device()?;
    let mut ecu = Kw1281::new(dev, args.echo, args.invert_init, args.smart_cable);
    ecu.connect(address, parity_odd, args.baud)
        .context("connect failed")?;

    if let Some(code_s) = &args.login {
        let code = parse_u16(code_s).context("bad --login")?;
        println!("Sending Login 0x{:04X} (workshop {}) ...", code, args.wsc);
        match ecu.login(code, args.wsc) {
            Ok(true) => println!("Login accepted."),
            Ok(false) => {
                println!("Login REJECTED (NAK): wrong code. The read will probably stay denied.")
            }
            Err(e) => {
                ecu.disconnect();
                return Err(e).context("login failed (session may have dropped)");
            }
        }
    }

    // RAM-write test: before -> write -> read-back (twice) to tell whether the
    // write took, was ignored, or got overwritten by the running firmware.
    if let Some(wh) = &args.write {
        if args.kind.to_ascii_lowercase() != "ram" {
            ecu.disconnect();
            bail!("--write is RAM-only for safety (volatile); refusing to write {}", kind_desc);
        }
        let bytes = parse_hex(wh).context("bad --write hex")?;
        if bytes.is_empty() {
            ecu.disconnect();
            bail!("--write needs at least one byte");
        }
        let n = bytes.len() as u8;
        println!("RAM-write test at 0x{:04X}, {} byte(s):", start, bytes.len());
        let before = read_bytes(&mut ecu, start, n)?;
        println!("  before : {}", hexstr(&before));
        let ok = ecu.memory_write(T_WRITE_RAM, start, &bytes)?;
        println!("  wrote  : {}   (ECU {})", hexstr(&bytes), if ok { "accepted" } else { "NAK'd" });
        let after1 = read_bytes(&mut ecu, start, n)?;
        println!("  after  : {}", hexstr(&after1));
        std::thread::sleep(Duration::from_millis(1200));
        let after2 = read_bytes(&mut ecu, start, n)?;
        println!("  +1.2s  : {}", hexstr(&after2));
        ecu.disconnect();

        let verdict = if !ok {
            "REJECTED - ECU NAK'd the write (RAM write gated or unsupported)."
        } else if after1 == bytes && after2 == bytes {
            "STUCK - bytes written and held static. RAM write works; location is safe scratch."
        } else if after1 == bytes && after2 != bytes {
            "OVERWRITTEN - write took, then the firmware rewrote it (live region)."
        } else if after1 == before {
            "NO EFFECT - write acknowledged but bytes did not land (unmapped/ignored)."
        } else {
            "PARTIAL/OTHER - compare the bytes above."
        };
        println!("VERDICT: {}", verdict);
        return Ok(());
    }

    println!("Probing {} at 0x{:04X}, {} byte(s)...", kind_desc, start, args.count);
    let probe = ecu.memory_read(req_title, resp_title, start, args.count);

    let first = match probe {
        Ok(ReadOutcome::Data(b)) => {
            println!("ACCEPTED - ECU returned {} byte(s):", b.len());
            hexdump(start, &b);
            b
        }
        Ok(ReadOutcome::Denied) => {
            println!("DENIED (NAK) - this read is gated behind access control.");
            println!("Retry with a Login: rom_probe --login <code> [--wsc <n>] ...");
            println!("The read primitive exists; it just wants an unlock first. If the login");
            println!("code is unknown, the workshop/coding from `kw1281_logger --ident` is the");
            println!("first clue; a login scan is the fallback.");
            ecu.disconnect();
            return Ok(());
        }
        Ok(ReadOutcome::Empty) => {
            println!("EMPTY - the ECU answered but returned no data for this space/address.");
            ecu.disconnect();
            return Ok(());
        }
        Err(e) => {
            ecu.disconnect();
            return Err(e).context("probe read failed");
        }
    };

    let total = match args.len {
        None => {
            println!("Probe only (no --len). The read path is open; pass --len N to dump.");
            ecu.disconnect();
            return Ok(());
        }
        Some(n) => n,
    };

    // Dump: the probe already read the first block; continue from there.
    let file = File::create(&args.out).with_context(|| format!("create {}", args.out))?;
    let mut w = BufWriter::new(file);

    let mut written: u32 = 0;
    let take = (first.len() as u32).min(total);
    w.write_all(&first[..take as usize])?;
    w.flush()?;
    written += take;
    let mut addr: u32 = start as u32 + first.len() as u32;

    let mut fails = 0u32;
    let mut resyncs = 0u32;
    let mut stop_reason: Option<String> = None;
    let mut io_err: Option<anyhow::Error> = None;

    while written < total {
        if addr > 0xFFFF {
            stop_reason = Some(format!(
                "reached 0xFFFF (end of 16-bit window) after {} byte(s); larger stores need bank selection",
                written
            ));
            break;
        }
        let want = (total - written).min(args.count as u32) as u8;
        match ecu.memory_read(req_title, resp_title, addr as u16, want) {
            Ok(ReadOutcome::Data(b)) if !b.is_empty() => {
                fails = 0;
                let take = (b.len() as u32).min(total - written);
                if let Err(e) = w.write_all(&b[..take as usize]).and_then(|_| w.flush()) {
                    io_err = Some(anyhow::Error::from(e));
                    break;
                }
                written += take;
                addr += b.len() as u32;
                if written % 1024 == 0 || written == total {
                    log::info!("dumped {}/{} byte(s) (next 0x{:04X}, {} resync(s))", written, total, addr, resyncs);
                }
                std::thread::sleep(Duration::from_millis(args.gap_ms));
            }
            // Any fault mid-dump (byte-slip desync, empty, or a spurious NAK) is
            // treated as transient: re-init the session and retry the SAME
            // address. A fresh 5-baud init puts the block handshake back in step.
            other => {
                fails += 1;
                match &other {
                    Err(e) => log::warn!("read error at 0x{:04X}: {} (resync {}/{})", addr, e, fails, args.retries),
                    Ok(ReadOutcome::Denied) => log::warn!("spurious NAK at 0x{:04X} (resync {}/{})", addr, fails, args.retries),
                    Ok(_) => log::warn!("empty/short at 0x{:04X} (resync {}/{})", addr, fails, args.retries),
                }
                if fails > args.retries {
                    stop_reason = Some(format!(
                        "gave up at 0x{:04X} after {} consecutive failures ({} byte(s) saved)",
                        addr, fails, written
                    ));
                    break;
                }
                resyncs += 1;
                ecu.disconnect();
                std::thread::sleep(Duration::from_millis(400));
                if let Err(e) = ecu.connect(address, parity_odd, args.baud) {
                    log::warn!("reconnect failed: {} (will retry)", e);
                    std::thread::sleep(Duration::from_millis(600));
                }
            }
        }
    }

    w.flush().ok();
    ecu.disconnect();

    if let Some(e) = io_err {
        return Err(e).context("writing dump file");
    }
    if let Some(r) = stop_reason {
        println!("{}", r);
    }
    let last = (start as u32 + written).saturating_sub(1).min(0xFFFF);
    println!(
        "Wrote {} byte(s) to {} (0x{:04X}..0x{:04X}), {} resync(s).",
        written, args.out, start, last as u16, resyncs
    );
    Ok(())
}
