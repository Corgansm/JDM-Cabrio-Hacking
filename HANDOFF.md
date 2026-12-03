# Handoff — Cabrio Simos 4S K-line reversing

Status date: 2026-12-03 (overnight live session on the car). Written so a cold
session (or a human) can pick up with zero prior context.

## Objective

Reverse-engineer the ECU in a **1996 VW Cabrio (ADY engine, Simos 4S, OBD-I)**
over its K-line: read live data, map the ECU, back up the stock flash, and
(goal) run custom code per-session for a tune. Read tooling is Rust speaking
**KWP1281**. ECU on the car: `037906025A` / **SIMOS 4S** / `1823`, key bytes
`01 8A`, ~9537 baud. Repo: `github.com/Corgansm/JDM-Cabrio-Hacking`, HEAD
`1c400fe`.

## TL;DR of what we proved live tonight

1. **Reads are WIDE OPEN — no login needed.** ROM/EPROM/EEPROM read (title
   `0x03`→`0xFD`) and RAM read (`0x01`→`0xFE`) both work at any address, straight
   from power-on. `rom_probe --addr 0x0000` → ACCEPTED, data flows.
2. **The dumper is stable.** `rom_probe` now has resync-and-resume; it dumped a
   clean 8 KB over a sustained run (2 byte-slips, both auto-recovered). Rate
   ~20–30 B/s.
3. **WRITES ARE GATED.** Every RAM write (`0x02`) is refused with a structured
   NAK (`0x0A`, payload `0F`) — the same at every address and for every value,
   including a no-op write of `00`. Not a mapping, value, or format problem: the
   ECU recognizes the write and refuses it.
4. **It's a LOGIN gate.** The Login block (`0x2B`) is live — a guessed code came
   back "wrong code" (NAK), not "don't understand." So writes are almost
   certainly login-gated: the right login code should unlock them. (Not yet
   proven a correct login *fully* unlocks writes; small chance writes need
   bench/boot mode.)
5. **Plan: get the login code from the flash dump (option #2), not brute-force.**
   Zero risk (pure reads; brute-force risks an anti-brute-force lockout on the
   only Cabrio), deterministic, and it's the same firmware analysis needed to
   find the maps and the injection hijack point anyway.

## Current artifacts (on the laptop `ue0tfb3`)

- `stock_8k.bin` — 8 KB ROM read, `0x0000–0x1FFF`. SHA256
  `61B04777CBF2BB90FC9BF38DC17333B9CDDC4EFC282E8C2E16A115D456061E79`.
- `ram_a.bin` (`0x0000–0x00FF`) — mostly live engine variables.
- `ram_1000.bin` — 64 bytes at RAM `0x1000`, all zero (likely unmapped/unused).

### What the 8 KB contains (read-address `0x0000–0x1FFF`)
- `0x0000–0x00AF`: sparse descriptor/index table (`02 xx xx` records padded with
  `FF`) — pointers/headers, not a map itself.
- `0x00F4` onward: a smooth monotonically-rising 16-bit LE table — a
  linearization curve / breakpoint axis.
- `0x0100–0x0E00`: dense packed calibration tables (two ramp tables ~`0x0400`).
- `0x1000–0x1FFF`: looks like **C166/C167 code** (`85 xx` patterns), not calibration.
- No ASCII strings.

## The address-space problem (important)

KW1281 memory-read addresses are **16-bit** → directly-readable window is **64 KB**
(`0x0000–0xFFFF`). We have 8 KB. The full Simos flash is almost certainly several
× 64 KB; reaching past `0xFFFF` needs a bank/segment-select trick that is
**unknown/unsolved**, and how this 16-bit read-address maps to physical flash is
also unknown. Both matter — the login routine and the maps may sit outside the
readable window.

## Next steps (in order)

1. **Finish the 64 KB window dump** (car running, ~50 min), backgrounded+polled:
   `rom_probe --smart-cable --addr 0x0000 --len 65536 --out stock_full.bin`
2. **Quick EEPROM dump** while connected (probe first with no `--len`):
   `rom_probe --smart-cable --kind eeprom --addr 0x0000 --len 2048 --out eeprom.bin`
3. **Offline:** disassemble (C166/C167), find the Login (`0x2B`) handler, read the
   expected login code (+ whether a workshop code is needed). Locate the
   fuel/timing maps; work out read-address→flash mapping and how to reach beyond
   64 KB.
4. **Then write/injection:** with the login code, re-test `rom_probe --kind ram
   --login <code> --write <bytes>`. If writes open, build RAM inject + find an
   execution-hijack vector from the disassembly. Per-session only; NEVER flash
   write (`0x0C`/`0x1A`) without a verified backup + tested recovery path.
5. **Fallback for the login code only:** brute-force `0x2B` (0–65535). A failed
   login did not drop our session, so an in-session scan may be ~1 h — but watch
   for lockout, and a required workshop code would explode the space.

## Tools (built, tested, pushed — HEAD `1c400fe`)

Shared KWP1281 stack in `src/lib.rs`; binaries reuse it.
- `kw1281_logger` — live group logger. `--ident`, `--faults`, `--clear-faults`,
  `--smart-cable`, `-g` (list or range).
- `group_sweep` — poll groups 1–255 → `simos4s_groups.csv` (not run on car yet).
- `rom_probe` — memory read/dump + write test: `--kind rom|ram|eeprom`, `--addr`,
  `--count`, `--len`, `--out`, resync (`--retries`,`--gap-ms`), `--login <code>
  [--wsc]`, `--write <hex>` (RAM-only before→write→read-back×2).
- `cable_probe` — FTDI cable diagnostics.

### Known DTC
- `00515 - 16-00` (raw `0x0203`/`0x10`) — one stored, minor. Left as-is.

## Protocol reference (confirmed on this ECU)

- Read: `[count, addrHi, addrLo]` under `0x01`(RAM)/`0x03`(ROM)/`0x19`(EEPROM) →
  `0xFE`/`0xFD`/`0xEF`.
- Write: `[count, addrHi, addrLo, data..]` under `0x02`(RAM)/`0x0C`(ROM)/`0x1A`
  (EEPROM). RAM write (`0x02`) currently → NAK `0x0A` payload `0F`.
- Login: `0x2B` `[codeHi, codeLo, wscHi, wscMid, wscLo]`; wrong code → NAK.
- Faults: read `0x07`→`0xFC` (3 bytes/fault); clear `0x05`.
- Refs: block titles `gmenounos/kw1281test`; formula table gist
  `mnaberez/453fb349a9a46283ac4f789181b792ac`.

## Environment & remote build loop

- **Desktop** `desktop-9ii3nj1`: repo at `C:\Users\Corgan\Desktop\JDM Cabrio
  Reversing Tool`, push creds, Rust (cargo 1.100). Edit + commit + push here.
- **Laptop** `ue0tfb3` (10.0.0.117, remote-shell target `ue0tfb3`): at the car.
  Clone at `C:\Users\Corgan\Desktop\JDM-Cabrio-Hacking`. Clone HEX-USB (FT232R
  PID FA24 serial `RT000001`) + D2XX installed. Minimal PATH — full paths:
  git `C:\PROGRA~1\Git\cmd\git.exe`, cargo `C:\Users\Corgan\.cargo\bin\cargo.exe`.
- Loop: edit+commit+push on desktop → laptop `git -C <clone> pull --ff-only
  origin main` → `cargo build --release --manifest-path <clone>\Cargo.toml` → run.

### Remote quirks (bit us tonight)
- `remote-shell` call times out ~60 s, but a process it started keeps running.
  Long dump: launch with PowerShell `Start-Process ... -PassThru -WindowStyle
  Hidden` to a file, then poll size + the redirected stderr log in short calls.
  Don't foreground anything over ~45 s.
- Remote shell is **cmd**, not PowerShell — chain with `&`; `2>nul` drops INFO
  logs (stderr); test output (ACCEPTED/VERDICT/hexdump) is stdout.

## Code orientation

- `src/lib.rs` — `Kw1281` (transport + block layer), `decode`, `request_group`,
  `read_fault_codes`/`clear_fault_codes`, `memory_read`/`read_rom_eeprom`/
  `read_ram`/`read_eeprom`, `memory_write`, `login`, `receive_blocks`, `idents()`.
- `src/main.rs` — logger CLI + ident/fault modes.
- `src/bin/{group_sweep,rom_probe,cable_probe}.rs`.
