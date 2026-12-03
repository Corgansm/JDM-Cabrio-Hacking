//! kw1281_logger - KWP1281 (VAG KW1281) measuring-block logger.
//!
//! Cyclically polls measuring groups off the ECU and writes engineering-unit
//! values to CSV and the console. Also reads (and, deliberately, clears) stored
//! fault codes. The KW1281 protocol stack lives in the crate library
//! (`src/lib.rs`), shared with `group_sweep` and `rom_probe`.
//!
//! Target: 1996 VW Cabrio ADY / Simos 4S (OBD-I K-line). Read-only except the
//! explicit `--clear-faults` command.

use std::thread::sleep;
use std::time::Duration;

use anyhow::{Context, Result};
use clap::Parser;

use kw1281_logger::{open_device, parse_group_set, parse_u8, print_devices, Kw1281};

#[derive(Parser)]
#[command(about = "KWP1281 measuring-block logger (FTDI D2XX)")]
struct Args {
    /// Comms baud after init (try 9600, then 10400)
    #[arg(short, long, default_value_t = 9600)]
    baud: u32,
    /// ECU address for slow init (hex ok, e.g. 0x01)
    #[arg(short, long, default_value = "0x01")]
    address: String,
    /// Comma list or range of measuring groups to poll (e.g. 1,2,3 or 1-9)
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
    /// Print the controller identification the ECU volunteers (part number,
    /// coding, workshop code) and exit
    #[arg(long)]
    ident: bool,
    /// Read stored fault codes (DTCs) and exit (no logging loop)
    #[arg(long)]
    faults: bool,
    /// Clear stored fault codes and exit. Deliberate write to the ECU; only
    /// runs when passed explicitly.
    #[arg(long)]
    clear_faults: bool,
    /// List FTDI devices and exit
    #[arg(long)]
    list_ports: bool,
    /// Verbose (debug) logging
    #[arg(short, long)]
    verbose: bool,
}

fn print_faults(label: &str, faults: &[kw1281_logger::FaultCode]) {
    if faults.is_empty() {
        println!("{}: no fault codes stored.", label);
        return;
    }
    println!("{}: {} fault code(s):", label, faults.len());
    for f in faults {
        println!("  {}   (raw dtc=0x{:04X} status=0x{:02X})", f.describe(), f.dtc, f.status);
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

    let address = parse_u8(&args.address).context("bad --address")?;
    let parity_odd = args.init_parity == "odd";
    let groups = parse_group_set(&args.groups).context("bad --groups")?;

    let dev = open_device()?;
    let mut ecu = Kw1281::new(dev, args.echo, args.invert_init, args.smart_cable);
    ecu.connect(address, parity_odd, args.baud)
        .context("connect failed")?;

    // Identification mode short-circuits the logging loop.
    if args.ident {
        let (kb1, kb2) = ecu.key_bytes();
        let idents: Vec<String> = ecu.idents().to_vec();
        ecu.disconnect();
        println!("ECU address 0x{:02X}, key bytes 0x{:02X} 0x{:02X}", address, kb1, kb2);
        if idents.is_empty() {
            println!("No identification lines volunteered (try -v to see the raw handshake).");
        } else {
            println!("Controller identification ({} line(s)):", idents.len());
            for s in &idents {
                println!("  {}", s);
            }
        }
        return Ok(());
    }

    // Fault-code modes short-circuit the logging loop.
    if args.clear_faults {
        println!("Clearing stored fault codes on ECU 0x{:02X} ...", address);
        let before = ecu.read_fault_codes().unwrap_or_default();
        print_faults("Before clear", &before);
        let remaining = ecu.clear_fault_codes();
        ecu.disconnect();
        match remaining {
            Ok(r) => {
                print_faults("After clear", &r);
                if r.is_empty() {
                    println!("Clear acknowledged.");
                } else {
                    println!("Some codes remain (condition still present, or not clearable).");
                }
                return Ok(());
            }
            Err(e) => return Err(e).context("clear fault codes failed"),
        }
    }

    if args.faults {
        let faults = ecu.read_fault_codes();
        ecu.disconnect();
        let faults = faults.context("read fault codes failed")?;
        print_faults("Fault codes", &faults);
        return Ok(());
    }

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
                        let _ = ecu.ack_keepalive();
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
