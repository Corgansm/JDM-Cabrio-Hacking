# JDM Cabrio Reversing Tool

Reverse-engineering and diagnostics tooling for a **1996 VW Cabrio (ADY / Simos, OBD-I)**,
talking to the factory ECU over a cheap KKL / VAG 409.1 K-line cable.

This is a personal project on an owned vehicle: reading live engine data and mapping
the ECU for custom tuning.

## Contents

| File | What it does |
|------|--------------|
| `kw1281_logger.py` | KWP1281 (KW1281) measuring-block logger — slow-init, handshake, group polling, decoded units, CSV out |
| `portid.py` | Lists serial ports and identifies the USB-serial chip behind an OBD cable |

## Requirements

```
pip install pyserial
```

## Usage

Find the cable's COM port:

```
python portid.py
```

Log live engine data (key on, engine running is fine):

```
python kw1281_logger.py --list-ports
python kw1281_logger.py -p COM3 -g 1,2,3 -v
```

Groups on the ADY/Simos worth polling:

- **1** — RPM, coolant temp, lambda control
- **2** — RPM, engine load
- **3** — RPM, injection / EGR data

Output is written to `kw1281_log.csv` (timestamp, group, field, id, value, unit, raw).

## Tuning the connection

If the first run doesn't lock on, adjust in this order:

- `--baud 10400` — if no `0x55` sync at the default 9600
- `--init-parity none` — if the key-byte exchange never completes (8N1 instead of 7O1)
- `--echo` — if every byte shows doubled / acks mismatch (cable echoes TX on RX)

Run with `-v` the first time to watch the init and key-byte exchange.

## Protocol notes

KWP1281 is the VAG-proprietary K-line protocol used on OBD-I / early OBD-II VAG ECUs:

- 5-baud slow init with the ECU address (`0x01` = engine)
- ECU replies `0x55` sync + two key bytes
- every byte is acknowledged by its bitwise complement, except the `0x03` block end
- a shared block counter increments on every block from either side
- the session must be kept alive with ACK blocks (title `0x09`)
- measuring groups are requested with block title `0x29`; the ECU answers with title `0xE7`,
  three bytes per field: `[formula id][a][b]`, decoded to engineering units

## Status

- [x] KWP1281 live logging
- [ ] Flash dump via C167 bootstrap loader (next)
- [ ] Map identification
- [ ] ESP32 control box integration
