# Handoff — Reverse-engineering the "smart" clone cable's protocol

Status date: 2026-12-03. This note is written so a cold session (or a human) can
pick the project up with zero prior context.

## Objective

Reverse-engineer the ECU in a **1996 VW Cabrio (ADY engine, Simos, OBD-I)** over
its K-line, to read live measuring blocks (RPM, coolant, lambda, load, timing,
etc.) and eventually map the ECU for custom tuning. The read side is a Rust tool,
`kw1281_logger`, that speaks **KWP1281** (the VAG KW1281 protocol).

## Where we are (what already works)

- `kw1281_logger` is built and its KWP1281 stack is complete: 5-baud slow init,
  key-byte exchange, the byte-complement block handshake, ACK keep-alive, group
  polling (block `0x29` -> `0xE7`), and full `0xE7` formula decode to engineering
  units. Source: `src/main.rs`. Repo: `github.com/Corgansm/JDM-Cabrio-Hacking`.
- It talks to the cable over **FTDI D2XX** (crate `libftd2xx`, `static` feature) —
  no COM port needed. `--list-ports` enumerates FTDI devices.
- A full remote build/run loop is in place (see "Environment" below): edit on the
  desktop, push to GitHub, pull+build on the laptop at the car, run over a remote
  shell.

## The blocker (why this handoff exists)

On the live car (engine running, VCDS confirmed working on the same cable), the
logger's 5-baud init gets **zero bytes back** from the K-line. Diagnostics added
and tested:

- `init RX: 0 byte(s)` — nothing comes back, ever.
- Tried both init polarities (`--invert-init`), both comms bauds (9600 / 10400),
  both init parities (7O1 / 8N1). All silent.
- VCDS drives this exact cable + car fine, so the car, the K-line, and the cable
  are physically good.

**Conclusion: the cable is a "smart" interface.** It is a clone Ross-Tech HEX-USB
with an onboard microcontroller between the FTDI chip and the K-line. VCDS works
because it speaks the MCU's own command protocol over USB. Our tool toggles the
FTDI's line directly (break-based bit-bang), but the MCU owns the K-line and
ignores raw toggling — so the wire stays silent. Raw FTDI D2XX (break, bit-bang,
or plain UART) **cannot** drive the K-line through this cable.

Two ways forward were identified. A plain/dumb KKL 409.1 cable (~$8, FTDI wired
straight to a K-line transceiver, no MCU) would make the existing logger work
unchanged. This handoff is for the other path: **reverse-engineer the cable's own
protocol** so our tool drives the MCU the way VCDS does.

## Hardware details

- Cable: clone **Ross-Tech HEX-USB**. Enumerates as:
  `FT232R, VID 0x0403, PID 0xFA24, serial "RT000001", desc "Ross-Tech HEX-USB"`.
- Driver in use: the FTDI/Ross-Tech **D2XX** ("Ross-Tech Direct USB Interface").
- The genuine HEX-USB (PID FA24) is the original FTDI-based Ross-Tech interface; a
  clone that full VCDS accepts must emulate the genuine MCU command protocol.
- Car: 1996 VW Cabrio, ADY, Simos, OBD-I, single upstream lambda. KWP1281 ECU.
- Connector: HEX-USB has a 16-pin OBD-II plug; the OBD-I car may need a 2x2->OBD-II
  adapter to mate.

## The plan: reverse-engineer the cable's USB protocol

### Phase 1 — Capture VCDS <-> cable USB traffic
Goal: record exactly what VCDS sends the cable (and gets back) for a known
operation, so the MCU command set can be decoded.

- Tooling: **USBPcap + Wireshark** (free) on the machine with the cable. A software
  serial/USB sniffer that can see FTDI bulk transfers also works.
- Procedure: start the capture, launch VCDS, do the smallest meaningful op first —
  connect to the engine controller (KWP1281), then read **measuring block group 1**
  (RPM / coolant / lambda). Stop the capture. Repeat for a couple of groups so the
  "read group N" command can be isolated by diffing.
- Save each capture (`.pcapng`) with a note of exactly what VCDS did.

### Phase 2 — Decode the MCU command protocol
- FTDI D2XX bulk-IN transfers are prefixed by a **2-byte modem/line status** on
  every read packet — strip those two bytes before analysis.
- Separate OUT (host->cable) from IN (cable->host). Find:
  - the init command (VCDS telling the cable to do the 5-baud wake to address `0x01`
    and return the `0x55` + key bytes),
  - the "send these bytes on K" command,
  - the "read K" responses,
  - framing: length/opcode/checksum, and how a measuring-block read maps onto it.
- The KW1281 payload inside (0x55, key bytes `0x01 0x8A` typical, blocks with the
  byte-complement handshake, title `0x29` request / `0xE7` response) is already
  understood — see "KWP1281 reference" below. The unknown is only the MCU wrapper
  around it.

### Phase 3 — Reimplement in `kw1281_logger`
- Keep the existing KWP1281 state machine and `0xE7` decode untouched.
- Replace the **transport layer** only: today `slow_init` / `read_byte` /
  `write_byte` drive the FTDI line raw. Swap them for functions that send the
  cable's MCU commands via D2XX `write()` and parse its responses via `read()` —
  i.e. ask the MCU to do the init and to move each byte, instead of toggling the
  line ourselves.
- Gate it behind a flag (e.g. `--smart-cable`) so a dumb KKL cable still uses the
  raw path.

## Environment & remote build loop (how to pick this up)

- **Desktop** `DESKTOP-9II3NJ1` (LAN 10.0.0.217): has the repo working copy at
  `C:\Users\Corgan\Desktop\JDM Cabrio Reversing Tool` with GitHub push creds.
  Edit + commit + push from here.
- **Laptop** `DESKTOP-UE0TFB3` (LAN 10.0.0.117): the machine at the car. Clone at
  `C:\Users\Corgan\Desktop\JDM-Cabrio-Hacking`. Reached over the self-hosted
  remote shell (the separate `Remote-SSH` project / `remote-shell` MCP, target
  `ue0tfb3`). The cable + FTDI D2XX driver are installed here and `--list-ports`
  sees the device.
- The remote serve runs as an **elevated scheduled task** with a **minimal PATH**,
  so always use full tool paths on the laptop:
  - git: `C:\PROGRA~1\Git\cmd\git.exe`
  - cargo: `C:\Users\Corgan\.cargo\bin\cargo.exe`
- Build/run loop:
  1. Edit `src/main.rs` on the desktop; `git commit` + `git push`.
  2. On the laptop: `git -C <clone> pull` then
     `cargo build --release --manifest-path <clone>\Cargo.toml`.
  3. Run bounded (the logger loops forever when connected), e.g. `start /b` the exe,
     `timeout /t 8`, then `taskkill /im kw1281_logger.exe /f`, read the CSV.
- Remote-shell command gotcha: the shell intercepts a leading `cd`, so don't start
  a command with `cd` — use absolute paths / `git -C` / `--manifest-path`.

## Logger architecture (orientation for the code)

- `decode(id, a, b)` — the `0xE7` value-formula table (RPM, temp, lambda, etc.).
- `Kw1281` struct — transport + protocol:
  - `slow_init` — 5-baud wake via FTDI break (THIS is what a smart cable ignores).
  - `read_keybytes` — reads `0x55` + key bytes; has the raw-RX diagnostic logging.
  - `read_block` / `write_block` — the byte-complement block handshake.
  - `request_group` — sends `0x29 <group>`, decodes the `0xE7` reply.
- CLI flags: `--baud`, `--address`, `--groups`, `--init-parity {odd,none}`,
  `--echo`, `--invert-init`, `--list-ports`, `-v`.

## KWP1281 reference (the payload, already handled)

- 5-baud slow init with ECU address `0x01` (engine).
- ECU replies `0x55` sync + two key bytes.
- Every byte is acked by its bitwise complement, except the `0x03` block end.
- A shared block counter increments on every block from either side.
- Keep-alive with ACK blocks (title `0x09`).
- Measuring group request: block title `0x29` + group number; reply title `0xE7`,
  three bytes per field `[formula id][a][b]`. Formula table source:
  gist `mnaberez/453fb349a9a46283ac4f789181b792ac`.

## Open questions / unknowns

- Exact MCU command framing (opcode/length/checksum) — the whole point of Phase 2.
- Whether the clone's MCU is a faithful genuine-HEX emulation or a partial one
  (affects how much VCDS behavior must be replicated).
- Whether the init address/baud VCDS uses differs from our assumptions (the capture
  will show it).

## References / prior art to check

- Ross-Tech interface protocol reverse-engineering threads (VAG forums, nefmoto).
- VCDS-Lite 1.2 (the last version for dumb/clone cables) — contrast its behavior.
- FTDI AN_232R (bit-bang) and the D2XX programmer's guide (read-packet status bytes).
- The existing KW1281 open implementations for the payload layer.
