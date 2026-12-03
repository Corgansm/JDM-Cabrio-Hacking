//! group_sweep - map every KWP1281 measuring block the ECU exposes.
//!
//! Polls each measuring group across a range (default 1-255) once, records
//! which groups return data and every field's formula id, decoded value and
//! unit, and writes it all to a CSV. This is the full map of what the ECU will
//! tell us over the K-line - the reference for choosing which groups to log and
//! for correlating fields against the flash dump later.
//!
//! Read-only. Uses the shared KW1281 stack in the crate library.

use std::time::Duration;

use anyhow::{Context, Result};
use clap::Parser;

use kw1281_logger::{open_device, parse_group_set, parse_u8, print_devices, Kw1281};

#[derive(Parser)]
#[command(about = "Sweep KWP1281 measuring groups and map every field (FTDI D2XX)")]
struct Args {
    /// Comms baud after init (raw transport)
    #[arg(short, long, default_value_t = 9600)]
    baud: u32,
    /// ECU address for slow init (hex ok, e.g. 0x01)
    #[arg(short, long, default_value = "0x01")]
    address: String,
    /// Groups to sweep: range "A-B" or comma list "1,2,5"
    #[arg(short, long, default_value = "1-255")]
    groups: String,
    /// CSV output path
    #[arg(short, long, default_value = "simos4s_groups.csv")]
    out: String,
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
    /// Stop after this many consecutive failed groups (session likely desynced)
    #[arg(long, default_value_t = 12)]
    max_consecutive_errors: u32,
    /// List FTDI devices and exit
    #[arg(long)]
    list_ports: bool,
    /// Verbose (debug) logging
    #[arg(short, long)]
    verbose: bool,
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

    let mut wtr = csv::Writer::from_path(&args.out)
        .with_context(|| format!("open {} failed", args.out))?;
    wtr.write_record(["group", "status", "field", "formula_id", "value", "unit", "raw"])?;
    wtr.flush()?;

    log::info!(
        "sweeping {} group(s) [{}..={}] -> {}",
        groups.len(),
        groups.first().copied().unwrap_or(0),
        groups.last().copied().unwrap_or(0),
        args.out
    );

    let mut with_data: Vec<(u8, usize)> = Vec::new();
    let mut consecutive_errors = 0u32;
    let mut stopped_early = false;

    for &g in &groups {
        match ecu.request_group(g) {
            Ok(fields) if !fields.is_empty() => {
                consecutive_errors = 0;
                with_data.push((g, fields.len()));
                for (idx, f) in fields.iter().enumerate() {
                    wtr.write_record([
                        &g.to_string(),
                        "data",
                        &(idx + 1).to_string(),
                        &format!("0x{:02X}", f.id),
                        &f.csv_value(),
                        f.unit,
                        &f.raw,
                    ])?;
                }
                wtr.flush()?;
                let shown: Vec<String> = fields.iter().map(|f| f.display()).collect();
                log::info!("G{:<3} {} field(s): {}", g, fields.len(), shown.join("  "));
            }
            Ok(_) => {
                consecutive_errors = 0;
                wtr.write_record([&g.to_string(), "empty", "", "", "", "", ""])?;
                wtr.flush()?;
                log::debug!("G{:<3} no data block", g);
            }
            Err(e) => {
                consecutive_errors += 1;
                wtr.write_record([
                    &g.to_string(),
                    "error",
                    "",
                    "",
                    "",
                    "",
                    &e.to_string(),
                ])?;
                wtr.flush()?;
                log::warn!("G{:<3} error: {}", g, e);
                // Try to keep the session alive and resynced for the next group.
                if ecu.ack_keepalive().is_err() {
                    log::warn!("keep-alive after G{} failed; session may be dead", g);
                }
                if consecutive_errors >= args.max_consecutive_errors {
                    log::error!(
                        "{} consecutive errors - stopping sweep (session desynced)",
                        consecutive_errors
                    );
                    stopped_early = true;
                    break;
                }
            }
        }
        // Small gap so a slow ECU keeps up during a long sweep.
        std::thread::sleep(Duration::from_millis(20));
    }

    ecu.disconnect();

    println!();
    println!("Sweep complete. {} group(s) returned data:", with_data.len());
    for (g, n) in &with_data {
        println!("  group {:>3}: {} field(s)", g, n);
    }
    if stopped_early {
        println!("(stopped early after repeated errors - rerun a narrower --groups range to finish)");
    }
    println!("Full map written to {}", args.out);
    Ok(())
}
