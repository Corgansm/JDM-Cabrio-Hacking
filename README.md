# JDM Cabrio Reversing Tool

Reverse-engineering and diagnostics tooling for a **1996 VW Cabrio (ADY / Simos, OBD-I)**,
talking to the factory ECU over an FTDI-based K-line cable.

This is a personal project on an owned vehicle: reading live engine data and mapping
the ECU for custom tuning. Written in Rust.

Verified on the car: ECU `037906025A` / `SIMOS 4S` / `1823`, live data over a clone
Ross-Tech HEX-USB with no vendor software running.

## Hardware & driver

Two kinds of FTDI-based K-line interface are supported. The tool talks to the chip through
the **FTDI D2XX** driver, so it does **not** need a virtual COM port — it opens the FTDI
device directly.

- **Dumb KKL / VAG 409.1 cable** — FTDI wired straight to a K-line transceiver. Default
  (raw) transport: the tool bit-bangs the 5-baud init itself.
- **Clone Ross-Tech HEX-USB** (FT232R, `VID 0403 / PID FA24`) — has a microcontroller
  between the FTDI and the K-line that ignores raw line toggling. Use `--smart-cable`;
  the tool then drives the MCU with its own command protocol (see below).

Driver notes:

- Install the FTDI D2XX driver bound to the cable's `VID_0403` device (on the HEX-USB clone
  that is the "Ross-Tech Direct USB Interface" driver).
- On clone cables, stay on an older, clone-safe FTDI driver (≤ 2.10.00) and never let
  Windows Update "upgrade" it — newer FTDI drivers can brick counterfeit chips.
- Close any other diagnostic software first; only one program can hold the cable.
- `--list-ports` lists the FTDI devices D2XX can see, with VID/PID, serial and description.

## Build

Requires a Rust toolchain ([rustup](https://rustup.rs)). The FTDI library is linked
statically, so each build produces self-contained binaries.

```
cargo build --release
cargo test --release
```

Binaries land in `target/release/` (`.exe` on Windows):

- `kw1281_logger` — the logger (default for `cargo run`)
- `cable_probe` — black-box diagnostics for unknown K-line cables

## Usage

Confirm the cable is visible:

```
cargo run --release -- --list-ports
```

Log live engine data (key on, engine running is fine):

```
# clone HEX-USB
cargo run --release -- --smart-cable -g 1,2

# dumb KKL cable
cargo run --release -- -g 1,2
```

Groups confirmed on this Simos 4S:

| Group | Field 1 | Field 2 | Field 3 | Field 4 |
|-------|---------|---------|---------|---------|
| **1** | RPM | coolant temp (°C) | O2 sensor (V) | status bits |
| **2** | RPM | injection time (ms) | battery (V) | intake air temp (°C, likely) |

At warm idle: 800 rpm, 92 °C coolant, O2 swinging ~0.4–1.0 V, ~3 ms injection,
~13 V battery.

Output is written to `kw1281_log.csv` (timestamp, group, field, id, value, unit, raw).
The CSV flushes every cycle, so Ctrl+C stops it with no data loss. With `--smart-cable`,
a run stopped with Ctrl+C leaves the cable in pass-through; the next run resets it
automatically.

## Options

| Flag | Default | Purpose |
|------|---------|---------|
| `--smart-cable` | off | drive an MCU-based cable (clone HEX-USB) via its command protocol |
| `-b, --baud` | `9600` | comms baud after init (raw transport) |
| `-a, --address` | `0x01` | ECU address for slow init (`0x01` = engine) |
| `-g, --groups` | `1,2,3` | comma list of measuring groups |
| `-o, --out` | `kw1281_log.csv` | CSV output path |
| `--init-parity` | `odd` | slow-init byte format (`odd` = 7O1, `none` = 8N1), raw transport |
| `--invert-init` | off | flip 5-baud init polarity, raw transport |
| `--echo` | off | discard TX echo if the cable loops it back (always on with `--smart-cable`) |
| `--interval` | `0` | extra seconds between poll cycles |
| `--list-ports` | — | list FTDI (D2XX) devices and exit |
| `-v, --verbose` | off | debug logging (frames, blocks, headers) |

## Tuning the connection (raw transport)

If a connect with a dumb cable doesn't lock on, adjust in this order:

- `--baud 10400` — if no `0x55` sync at the default 9600
- `--init-parity none` — if the key-byte exchange never completes (8N1 instead of 7O1)
- `--echo` — if every byte shows doubled / acks mismatch (cable echoes TX on RX)
- `--invert-init` — if the init never reaches the ECU (cable inverts TX → K)

If **nothing at all** comes back on any setting while other software works on the same
cable, it is probably an MCU-based cable: use `--smart-cable`.

Run with `-v` the first time to watch the init and key-byte exchange.

## Smart-cable protocol (clone HEX-USB)

Learned from a USB capture (USBPcap) of the cable on this car; no vendor code or firmware
was used. Host side of the FTDI link:

- **115200 baud, 8N1, DTR and RTS low.** The MCU appears to restart when DTR/RTS change;
  wait ~300 ms before the first frame.
- **Command frames:** host → cable `0x53 'S'`, cable → host `0x4D 'M'`, then
  `len` (whole frame), `cmd`, payload, and an XOR checksum of every preceding byte.

| Cmd | Payload | Reply | Meaning |
|-----|---------|-------|---------|
| `0x02` | — | `0x02 [01 60 46]` | firmware/version query (used as a link check) |
| `0x84` | `[addr, 0x1E, 0x03]` | `0x84 [baud_lo, baud_hi, 00, 00, kb1, kb2]` | MCU performs the 5-baud init and key-byte handshake |
| `0x08` | — | `0xFE` (ack) | return to idle |

- After the `0x84` reply the MCU is a **transparent K-line pipe**: ECU bytes arrive raw, host
  bytes are sent raw and **echoed back**. The KWP1281 block layer runs unchanged on top.
- A **~1–2 ms USB break** returns the MCU from pass-through to command mode.
- The vendor software also runs its own authentication exchange with the cable; this tool
  does not, and does not need to — the cable answers `0x84` straight from power-on.

Driver quirk: through the Ross-Tech D2XX driver, small timed `FT_Read` calls were seen to
report a byte without filling the buffer. All reads go through a buffer that only requests
the byte count `FT_GetQueueStatus` reports.

## KWP1281 protocol notes

KWP1281 is the VAG-proprietary K-line protocol used on OBD-I / early OBD-II VAG ECUs:

- 5-baud slow init with the ECU address (`0x01` = engine)
- ECU replies `0x55` sync + two key bytes (`0x01 0x8A` on this ECU, ~9600 baud)
- every byte is acknowledged by its bitwise complement, except the `0x03` block end
- a shared block counter increments on every block from either side
- the session must be kept alive with ACK blocks (title `0x09`)
- measuring groups are requested with block title `0x29`. ECUs answer in one of two forms:
  - **`0xE7`** — three bytes per field: `[formula][NWb][MWb]`
  - **header + body** (this Simos 4S) — the first request for a group returns a **`0x02`
    header** of `[formula][NWb][len][table…]` per field; repeat requests return **`0xF4`**
    blocks with one `MWb` per field. Formulas `0x8B`/`0x8C`/`0x93` map the value through the
    17-point table from the header. The tool caches headers per group.

## cable_probe

Read-only black-box diagnostics for an unknown FTDI K-line cable (never writes the EEPROM):

```
cable_probe --info          # device info, raw EEPROM, CBUS config, modem lines per DTR/RTS
cable_probe --echo          # pass-through test across bauds and DTR/RTS combos
cable_probe --init          # 5-baud init matrix (ignition on)
cable_probe --sweep 10400   # send 0x00..0xFF, log any reply
```

Results are appended to `cable_probe.log`.

## Status

- [x] KWP1281 live logging (FTDI D2XX, no COM port required)
- [x] Clone HEX-USB support (`--smart-cable`), protocol documented above
- [x] Header + body (`0x02` / `0xF4`) group readings — Simos 4S
- [ ] Group 1–255 sweep: map every measuring block the ECU exposes
- [ ] Fault code read (`0x07`)
- [ ] Flash dump via C167 bootstrap loader
- [ ] Map identification
- [ ] ESP32 control box integration
