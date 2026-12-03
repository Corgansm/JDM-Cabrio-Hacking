# JDM Cabrio Reversing Tool

Reverse-engineering and diagnostics tooling for a **1996 VW Cabrio (ADY / Simos 4S, OBD-I)**,
talking to the factory ECU over an FTDI-based K-line cable.

This is a personal project on an owned vehicle: reading live engine data and mapping
the ECU for custom tuning. Written in Rust.

Verified on the car: ECU `037906025A` / `SIMOS 4S` / `1823`, live data over a clone
Ross-Tech HEX-USB with no vendor software running.

## Layout

The KWP1281 protocol stack (transport, block layer, measuring-group decode, memory and
fault commands) lives in a crate **library** (`src/lib.rs`). Every binary shares it:

- `kw1281_logger` (`src/main.rs`) — the live logger, plus fault read/clear
- `group_sweep` (`src/bin/group_sweep.rs`) — map every measuring group the ECU exposes
- `rom_probe` (`src/bin/rom_probe.rs`) — test/use the KW1281 memory-read primitive
- `cable_probe` (`src/bin/cable_probe.rs`) — black-box diagnostics for unknown K-line cables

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

Binaries land in `target/release/` (`.exe` on Windows): `kw1281_logger`, `group_sweep`,
`rom_probe`, `cable_probe`.

## Usage — logger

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

`--groups` accepts a comma list (`1,2,3`) or a range (`1-9`).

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

## Usage — identification

Print the controller identification the ECU volunteers at connect (part number,
component, software coding, workshop code) and exit:

```
cargo run --release -- --smart-cable --ident
```

The coding/workshop shown here is also the first clue for a read Login (see
`rom_probe` below).

## Usage — fault codes

Read stored DTCs (request block `0x07`, `0xFC` responses) and exit:

```
cargo run --release -- --smart-cable --faults
```

Each code prints VCDS-style as `DDDDD - SS-SS` plus the raw `dtc`/`status` bytes. The
no-fault padding (`FFFF`/`88`) is filtered out.

Clearing is a **separate, deliberate** command (request block `0x05`, a write to the
ECU). It only runs when passed explicitly and prints the codes before and after:

```
cargo run --release -- --smart-cable --clear-faults
```

## Usage — group_sweep

Map every measuring block the ECU answers (read-only). Polls each group once over a range
(default `1-255`), recording which return data and every field's formula id, decoded value
and unit, to `simos4s_groups.csv`:

```
cargo run --release --bin group_sweep -- --smart-cable
cargo run --release --bin group_sweep -- --smart-cable -g 1-50   # narrower range
```

It keeps the session alive across groups that error and stops if too many fail in a row
(`--max-consecutive-errors`, default 12), so a desync near the end doesn't discard the map.

## Usage — rom_probe

Test and use the KW1281 memory-read primitive — the wire-only route to a stock backup with
no opening and no code injection.

A default run does **one** small read and reports the outcome:

```
cargo run --release --bin rom_probe -- --smart-cable --addr 0x0000
```

- **ACCEPTED** — the read is open; the bytes are hex-dumped. The dump route is real.
- **DENIED (NAK)** — the ECU gated the read behind security access (Login `0x2B` /
  SecurityAccess). The read primitive exists; it wants an unlock first. That's the next
  tool to build.
- **EMPTY** — the ECU answered but returned no bytes for that space/address.

To dump once the probe succeeds (`--len` total bytes, `--count` bytes per block, binary
`--out`, flushes as it goes so Ctrl+C keeps what was read):

```
cargo run --release --bin rom_probe -- --smart-cable --addr 0x0000 --len 65536 --out stock.bin
```

`--kind` selects the space: `rom` (ROM/EPROM/EEPROM, `0x03`→`0xFD`, default), `ram`
(`0x01`→`0xFE`) or `eeprom` (serial, `0x19`→`0xEF`). KW1281 addresses are 16-bit, so one
pass covers a 64 KiB window; a larger flash needs bank/segment selection (ECU-specific,
to be worked out from the map).

If the probe comes back **DENIED (NAK)**, the read is gated behind a KW1281 Login
(block `0x2B` = 2-byte login code + 3-byte workshop code). Unlock and retry in one go:

```
cargo run --release --bin rom_probe -- --smart-cable --login 0x1234 --wsc 0 --addr 0x0000
```

The login code is ECU-specific and not yet known for this Simos 4S. The coding/workshop
from `--ident` is the first clue; a login scan is the fallback. A read login usually does
not need a correct workshop code (`--wsc` defaults to 0).

## Options (logger)

| Flag | Default | Purpose |
|------|---------|---------|
| `--smart-cable` | off | drive an MCU-based cable (clone HEX-USB) via its command protocol |
| `-b, --baud` | `9600` | comms baud after init (raw transport) |
| `-a, --address` | `0x01` | ECU address for slow init (`0x01` = engine) |
| `-g, --groups` | `1,2,3` | comma list or range of measuring groups |
| `-o, --out` | `kw1281_log.csv` | CSV output path |
| `--ident` | — | print controller identification (part number, coding, workshop) and exit |
| `--faults` | — | read stored fault codes and exit |
| `--clear-faults` | — | clear stored fault codes (deliberate ECU write) and exit |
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

### Memory read / fault blocks

Request / response block titles used by the fault and memory commands (from the KW1281
block-title table; confirmed against the `gmenounos/kw1281test` reference implementation):

| Operation | Request title | Request payload | Response title |
|-----------|---------------|-----------------|----------------|
| Fault codes read | `0x07` | — | `0xFC` (3 bytes/fault: `dtcHi dtcLo status`) |
| Fault codes clear | `0x05` | — | `0xFC` / ACK |
| RAM read | `0x01` | `[count, addrHi, addrLo]` | `0xFE` |
| ROM/EPROM/EEPROM read | `0x03` | `[count, addrHi, addrLo]` | `0xFD` |
| serial EEPROM read | `0x19` | `[count, addrHi, addrLo]` | `0xEF` |

A lone **NAK (`0x0A`)** in response to a memory read means the ECU gated it behind security
access — the primitive is present but locked. Fault DTC = `dtcHi*256 + dtcLo`; status renders
as `(status & 0x7F)` / `(status >> 7)*10`.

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

Latest session (2026-12-03, live on the car) — see `HANDOFF.md` for the full writeup:

- **Reads are wide open**, no login: ROM (`0x03`), RAM (`0x01`), EEPROM (`0x19`) all answer.
- **Dumped 8 KB** of ROM (`0x0000–0x1FFF`) cleanly with resync-and-resume (~20–30 B/s).
  Contents: index table, a rising linearization curve, dense calibration tables, and
  C166/C167-looking code from `0x1000`. No strings.
- **Writes are login-gated.** RAM write (`0x02`) is refused with a structured NAK
  (`0x0A`/`0F`) at every address and value; the Login (`0x2B`) mechanism is live (wrong
  code → NAK). A correct login should unlock writes.
- **Next:** finish the 64 KB window dump + an EEPROM dump, then reverse-engineer the login
  code (and the maps) out of the firmware offline. 16-bit read-address = 64 KB window only;
  reaching the rest of flash needs a bank-select method (unsolved).

Checklist:

- [x] Live logging, clone HEX-USB (`--smart-cable`), header+body groups, fault read/clear
- [x] Memory read + stable dump (`rom_probe`, resync-and-resume); `--ident`
- [x] Login (`0x2B`) and RAM-write test (`--login`, `--write`) wired in
- [x] Confirmed on car: reads open, writes login-gated (8 KB stock sample captured)
- [ ] Full 64 KB window dump + EEPROM dump
- [ ] Offline: find login code + fuel/timing maps in the firmware; read-addr→flash mapping
- [ ] Unlock writes (login) → per-session RAM inject + execution hijack
- [ ] ESP32 control box integration
