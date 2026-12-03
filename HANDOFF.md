# Handoff — Cabrio Simos 4S K-line reversing

Status date: 2026-12-03. Written so a cold session (or a human) can pick the
project up with zero prior context.

## Objective

Reverse-engineer the ECU in a **1996 VW Cabrio (ADY engine, Simos 4S, OBD-I)**
over its K-line: read live data (done), map the ECU, back up the stock flash,
and eventually run custom code for a per-session tune. The read tooling is Rust,
speaking **KWP1281**.

ECU identified on the car: `037906025A` / **SIMOS 4S** / `1823`, key bytes
`01 8A`, ~9600 baud.

## Where we are (what works now)

- **Live logging works end to end.** `kw1281_logger` connects through the clone
  Ross-Tech HEX-USB with `--smart-cable` and logs measuring groups to CSV. The
  earlier "cable stays silent" blocker is **solved** — see "Smart-cable" below.
- **Protocol stack is now a library** (`src/lib.rs`), shared by all binaries.
- Groups 1 and 2 decoded and sane at warm idle (800 rpm, 92 °C, ~13 V, ~3 ms).
- New tooling added this session, built and unit-tested (not yet run on the car):
  - `group_sweep` — polls groups 1–255, writes `simos4s_groups.csv`.
  - `kw1281_logger --faults` / `--clear-faults` — DTC read (0x07) and deliberate
    clear (0x05).
  - `rom_probe` — KW1281 memory-read primitive (ROM 0x03, RAM 0x01, EEPROM 0x19):
    one probe read reports ACCEPTED / DENIED(NAK) / EMPTY, then `--len` dumps.

## The smart-cable solution (was the old blocker)

The clone HEX-USB has an MCU between the FTDI chip and the K-line; raw FTDI line
toggling never reaches the wire (which is why the first logger got zero bytes).
Fix: drive the MCU's own command protocol over USB at 115200, captured with
USBPcap from the vendor tool on this car. Frames: host `0x53 'S'`, cable
`0x4D 'M'`, `len/cmd/payload/xor`; cmd `0x84 [addr,1E,03]` makes the MCU do the
5-baud init and returns the key bytes, then the cable is a transparent K-line
pipe. Full detail in README "Smart-cable protocol". No vendor code is used; the
cable answers from power-on with no authentication.

## Tomorrow on the car (engine running) — in order

Everything here is read-only except `--clear-faults` (never run unless asked).

1. **Identify + faults.** `kw1281_logger --smart-cable --ident` (part number,
   coding, workshop code — the coding/workshop feeds a read Login), then
   `kw1281_logger --smart-cable --faults` to clear the picture before poking around.
2. **Group sweep.** `group_sweep --smart-cable` → `simos4s_groups.csv`. The full
   map of what the ECU exposes; reference for correlating against a flash dump.
3. **ROM-probe — the decisive 60 seconds.**
   `rom_probe --smart-cable --addr 0x0000` (one 8-byte read).
   - **ACCEPTED** → the flash/ROM is readable over the wire with no opening and no
     code injection. Then `rom_probe --len 65536 --out stock.bin` to back it up.
   - **DENIED (NAK)** → reads are gated behind a KW1281 Login (0x2B). The unlock is
     already wired in: `rom_probe --smart-cable --login <code> [--wsc <n>]`. The login
     code is the only unknown — use the `--ident` coding/workshop as the first clue;
     a login scan is the fallback if a single code does not take.
   Also worth a quick `--kind ram` and `--kind eeprom` probe to see which spaces
   answer.

## The two real unknowns (what the probe answers)

1. **Is memory-read security-gated?** `rom_probe` answers this directly: a NAK
   means yes (try `--login`; the unlock mechanism is built, only the code is
   unknown); data means no (dump immediately).
   This replaces the earlier "C167 bootstrap loader" assumption — a wire-only
   KW1281 ROM read (title 0x03), if open, backs up the stock map with no BSL, no
   pin-pulling, no opening the ECU.
2. **Program-store type / permanence.** Whether "run our code" can be made
   permanent depends on the Simos 4S store (masked ROM vs internal/external
   flash). Per the agreed plan we are NOT chasing permanence: the per-session
   path (inject into RAM, execute, gone at key-off) is the safe route and "go
   back to stock" is just a power cycle. The flash **write** step is the only one
   treated carefully: verified backup first, tested recovery path before any
   modified write. Reading and analysing the dump is all safe desk work.

## Environment & remote build loop

- **Desktop** `desktop-9ii3nj1`: repo working copy at
  `C:\Users\Corgan\Desktop\JDM Cabrio Reversing Tool`, GitHub push creds, Rust
  toolchain (cargo 1.100). Edit + commit + push here. Remote `origin` =
  `github.com/Corgansm/JDM-Cabrio-Hacking`.
- **Laptop** `desktop-ue0tfb3`: the machine at the car, reached over the
  self-hosted `remote-shell` MCP (target `ue0tfb3`). Clone at
  `C:\Users\Corgan\Desktop\JDM-Cabrio-Hacking`. Cable + FTDI D2XX driver live
  here. Minimal PATH on its elevated scheduled task — use full tool paths:
  - git: `C:\PROGRA~1\Git\cmd\git.exe`
  - cargo: `C:\Users\Corgan\.cargo\bin\cargo.exe`
- Loop: edit + commit + push on desktop → on laptop `git -C <clone> pull` then
  `cargo build --release --manifest-path <clone>\Cargo.toml` → run bounded
  (`start /b` the exe, `timeout`, `taskkill`), read the CSV. The remote shell
  intercepts a leading `cd`, so use absolute paths / `git -C` / `--manifest-path`.

## Code orientation

- `src/lib.rs` — the KW1281 stack: `Kw1281` (transport + block layer), `decode`
  (0xE7/header formulas), `request_group`, `read_fault_codes`/`clear_fault_codes`,
  `memory_read`/`read_rom_eeprom`/`read_ram`/`read_eeprom`, `receive_blocks`.
- `src/main.rs` — logger CLI + fault modes.
- `src/bin/group_sweep.rs`, `src/bin/rom_probe.rs`, `src/bin/cable_probe.rs`.
- Block titles and the memory/fault request formats are in README "KWP1281
  protocol notes". Formula table source: gist
  `mnaberez/453fb349a9a46283ac4f789181b792ac`; block-title reference:
  `gmenounos/kw1281test`.
```
