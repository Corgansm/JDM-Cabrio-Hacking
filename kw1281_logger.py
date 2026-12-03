#!/usr/bin/env python3
"""
kw1281_logger.py - KWP1281 (VAG KW1281) measuring-block logger.

Drives a KKL/VAG 409.1-style K-line cable over a USB serial port:
  - 5-baud slow init (bit-banged via the break condition)
  - key-byte exchange + complement handshake
  - keep-alive ACK blocks
  - cyclic measuring-group polling (block title 0x29 -> 0xE7)
  - full 0xE7 value-formula decode to engineering units
  - CSV + live console logging

Target: 1996 VW Cabrio ADY / Simos (OBD-I K-line). Read-only.

Tuning knobs if the first run is silent or garbled:
  --baud        comms baud after init (try 9600, then 10400)
  --init-parity init byte format (odd = 7O1 default, none = 8N1)
  --echo        enable if you see every byte doubled (cable echoes TX)
Run with -v the first time.
"""

import sys
import csv
import time
import argparse
import logging
from datetime import datetime

# ---- 0xE7 measuring-block value formulas (a = byte2, b = byte3) -------------
# value(a, b) -> float|str ; unit string. Unknown ids fall through to raw.
def _f(fn, unit):
    return (fn, unit)

DECODERS = {
    1:  _f(lambda a, b: a * 0.2 * b,                 "rpm"),
    2:  _f(lambda a, b: a * 0.002 * b,               "%"),
    3:  _f(lambda a, b: a * 0.002 * b,               "deg"),
    4:  _f(lambda a, b: abs(b - 127) * 0.01 * a,     "deg"),   # ATDC if b>127 else BTDC
    5:  _f(lambda a, b: 0.1 * a * b - 10 * a,        "degC"),
    6:  _f(lambda a, b: 0.001 * a * b,               "V"),
    7:  _f(lambda a, b: 0.01 * a * b,                "km/h"),
    8:  _f(lambda a, b: 0.1 * a * b,                 ""),
    9:  _f(lambda a, b: (b - 127) * 0.02 * a,        "deg"),
    10: _f(lambda a, b: "WARM" if b else "COLD",     ""),
    11: _f(lambda a, b: 0.0001 * a * (b - 128) + 1,  ""),
    12: _f(lambda a, b: 0.001 * a * b,               "Ohm"),
    13: _f(lambda a, b: (b - 127) * 0.001 * a,       "mm"),
    14: _f(lambda a, b: 0.005 * a * b,               "bar"),
    15: _f(lambda a, b: 0.01 * a * b,                "ms"),
    17: _f(lambda a, b: f"{chr(a)}{chr(b)}",         ""),
    18: _f(lambda a, b: 0.04 * a * b,                "mbar"),
    19: _f(lambda a, b: a * b * 0.01,                "L"),
    20: _f(lambda a, b: a * (b - 128) / 128.0,       "%"),
    21: _f(lambda a, b: 0.001 * a * b,               "V"),
    22: _f(lambda a, b: 0.001 * a * b,               "ms"),
    23: _f(lambda a, b: (b / 256.0) * a,             "%"),
    24: _f(lambda a, b: 0.001 * a * b,               "A"),
    25: _f(lambda a, b: ((b * 256) + a) / 182.0,     "g/s"),
    26: _f(lambda a, b: b - a,                       "degC"),
    27: _f(lambda a, b: abs(b - 128) * 0.01 * a,     "deg"),
    28: _f(lambda a, b: b - a,                       ""),
    30: _f(lambda a, b: (b / 12.0) * a,              "deg k/w"),
    31: _f(lambda a, b: (b / 2560.0) * a,            "degC"),
    32: _f(lambda a, b: b - 256 if b > 128 else b,   ""),
    33: _f(lambda a, b: (100.0 * b / a) if a else 100.0 * b, "%"),
    34: _f(lambda a, b: (b - 128) * 0.01 * a,        "deg kW"),
    35: _f(lambda a, b: 0.01 * a * b,                "l/h"),
    36: _f(lambda a, b: b * 10 + a * 2560,           "km"),
    38: _f(lambda a, b: (b - 128) * 0.001 * a,       "deg k/w"),
    39: _f(lambda a, b: (b / 256.0) * a,             "mg/h"),
    40: _f(lambda a, b: b * 0.1 + 25.5 * a - 400,    "A"),
    41: _f(lambda a, b: b + a * 255,                 "Ah"),
    42: _f(lambda a, b: b * 0.1 + 25.5 * a - 400,    "kW"),
    43: _f(lambda a, b: b * 0.1 + 25.5 * a,          "V"),
    44: _f(lambda a, b: f"{a}:{b:02d}",              "h"),
    45: _f(lambda a, b: 0.1 * a * b / 100.0,         ""),
    46: _f(lambda a, b: (a * b - 3200) * 0.0027,     "deg k/w"),
    47: _f(lambda a, b: (b - 128) * a,               "ms"),
    48: _f(lambda a, b: b + a * 255,                 ""),
    49: _f(lambda a, b: (b / 4.0) * a,               "mg/h"),
    50: _f(lambda a, b: (b - 128) / (0.01 * a) if a else (b - 128) / 0.01, "mbar"),
    51: _f(lambda a, b: ((b - 128) / 255.0) * a,     "mg/h"),
    52: _f(lambda a, b: b * 0.02 * a - a,            "Nm"),
    53: _f(lambda a, b: (b - 128) * 1.4222 + 0.006 * a, "g/s"),
    54: _f(lambda a, b: a * 256 + b,                 "count"),
    55: _f(lambda a, b: a * b / 200.0,               "s"),
    56: _f(lambda a, b: a * 256 + b,                 "WSC"),
    57: _f(lambda a, b: a * 256 + b + 65536,         "WSC"),
    58: _f(lambda a, b: 1.0225 * b if b <= 128 else 1.0225 * (256 - b), ""),
    59: _f(lambda a, b: (a * 256 + b) / 32768.0,     ""),
    60: _f(lambda a, b: (a * 256 + b) * 0.01,        "sec"),
    61: _f(lambda a, b: (b - 128) / a if a else (b - 128), ""),
    62: _f(lambda a, b: 0.256 * a * b,               "s"),
    64: _f(lambda a, b: a + b,                       "Ohm"),
    65: _f(lambda a, b: 0.01 * a * (b - 127),        "mm"),
    66: _f(lambda a, b: (a * b) / 511.12,            "V"),
    67: _f(lambda a, b: 640 * a + b * 2.5,           "deg"),
    68: _f(lambda a, b: (256 * a + b) / 7.365,       "deg/s"),
    69: _f(lambda a, b: (256 * a + b) * 0.3254,      "bar"),
    70: _f(lambda a, b: (256 * a + b) * 0.192,       "m/s2"),
}

# Block titles
T_ACK   = 0x09
T_END   = 0x06
T_GROUP = 0x29
T_E7    = 0xE7
T_ASCII = 0xF6


class KW1281Error(Exception):
    pass


class KW1281:
    def __init__(self, ser, echo=False, inter_byte=0.004,
                 byte_timeout=0.6, log=logging.getLogger("kw1281")):
        self.ser = ser
        self.echo = echo
        self.inter_byte = inter_byte
        self.byte_timeout = byte_timeout
        self.log = log
        self.counter = 0
        self.key_bytes = (0, 0)

    # ---- low level ----------------------------------------------------------
    def _read(self, n=1):
        self.ser.timeout = self.byte_timeout
        data = self.ser.read(n)
        if len(data) < n:
            raise KW1281Error(f"timeout: wanted {n} byte(s), got {len(data)}")
        return data

    def _write(self, byte):
        self.ser.write(bytes([byte & 0xFF]))
        self.ser.flush()
        if self.echo:
            self._read(1)  # discard the cable's TX echo

    def _slow_init(self, address, parity):
        """Bit-bang the wake address at 5 baud using the break condition."""
        self.log.debug("slow init: address 0x%02X (%s)", address, parity)
        bit_time = 0.2  # 5 baud
        # build bit list: start(0), 7 data LSB-first, odd-parity(optional), stop(1)
        nbits = 7 if parity == "odd" else 8
        bits = [(address >> i) & 1 for i in range(nbits)]
        if parity == "odd":
            bits.append(0 if (sum(bits) % 2) else 1)  # make total ones odd
        frame = [0] + bits + [1]  # start + data(+parity) + stop
        self.ser.break_condition = False
        time.sleep(bit_time)
        for bit in frame:
            self.ser.break_condition = (bit == 0)  # break asserts logic 0
            time.sleep(bit_time)
        self.ser.break_condition = False
        self.ser.reset_input_buffer()

    def _read_keybytes(self, address, parity, baud):
        """After slow init, read 0x55 sync + two key bytes, send ~KB2."""
        self._slow_init(address, parity)
        self.ser.baudrate = baud
        self.ser.timeout = 1.5
        # skip a possible echo of the address, find the 0x55 sync
        deadline = time.time() + 2.0
        sync = None
        while time.time() < deadline:
            b = self.ser.read(1)
            if b and b[0] == 0x55:
                sync = 0x55
                break
        if sync is None:
            raise KW1281Error("no 0x55 sync after slow init "
                              "(try other --baud / --init-parity / --echo)")
        kb1 = self._read(1)[0]
        kb2 = self._read(1)[0]
        self.key_bytes = (kb1, kb2)
        self.log.info("key bytes: 0x%02X 0x%02X", kb1, kb2)
        time.sleep(0.03)  # W4
        self._write((~kb2) & 0xFF)

    # ---- block layer --------------------------------------------------------
    def read_block(self):
        length = self._read(1)[0]
        self._write((~length) & 0xFF)
        body = []
        for i in range(length):
            byte = self._read(1)[0]
            body.append(byte)
            if i < length - 1:            # everything but the final 0x03 is acked
                self._write((~byte) & 0xFF)
        counter, title, data = body[0], body[1], body[2:-1]
        if body[-1] != 0x03:
            self.log.warning("block missing 0x03 end (got 0x%02X)", body[-1])
        self.counter = counter
        self.log.debug("<- block ctr=%d title=0x%02X data=%s",
                       counter, title, bytes(data).hex())
        return title, data

    def write_block(self, title, data=()):
        self.counter = (self.counter + 1) & 0xFF
        payload = [self.counter, title, *data, 0x03]
        length = len(payload)
        seq = [length] + payload
        for i, byte in enumerate(seq):
            self._write(byte)
            if i < len(seq) - 1:          # read partner complement, skip after 0x03
                ack = self._read(1)[0]
                if ack != ((~byte) & 0xFF):
                    raise KW1281Error(
                        f"bad ack: sent 0x{byte:02X} want 0x{(~byte)&0xFF:02X} "
                        f"got 0x{ack:02X}")
        self.log.debug("-> block ctr=%d title=0x%02X data=%s",
                       self.counter, title, bytes(data).hex())

    def ack(self):
        self.write_block(T_ACK)

    # ---- session ------------------------------------------------------------
    def connect(self, address, parity, baud):
        self._read_keybytes(address, parity, baud)
        # consume ECU id/ascii blocks until it hands control back with an ACK
        while True:
            title, data = self.read_block()
            if title == T_ASCII:
                try:
                    self.log.info("ECU: %s", bytes(data).decode("latin-1").strip())
                except Exception:
                    pass
            if title == T_ACK:
                break
            self.ack()
        self.log.info("connected")

    def request_group(self, group):
        self.write_block(T_GROUP, [group & 0xFF])
        title, data = self.read_block()
        if title != T_E7:
            # ECU sent something else (ACK/ASCII); keep session moving
            self.log.debug("group %d -> title 0x%02X (not 0xE7)", group, title)
            return []
        fields = []
        for i in range(0, len(data) - len(data) % 3, 3):
            fid, a, b = data[i], data[i + 1], data[i + 2]
            fields.append(self._decode(fid, a, b))
        return fields

    @staticmethod
    def _decode(fid, a, b):
        dec = DECODERS.get(fid)
        if dec is None:
            return {"id": fid, "value": None, "unit": "",
                    "raw": f"a={a} b={b}"}
        fn, unit = dec
        try:
            val = fn(a, b)
        except Exception:
            val = None
        if isinstance(val, float):
            val = round(val, 3)
        return {"id": fid, "value": val, "unit": unit, "raw": f"a={a} b={b}"}

    def disconnect(self):
        try:
            self.write_block(T_END)
        except Exception:
            pass


def list_ports():
    from serial.tools import list_ports as lp
    for p in lp.comports():
        print(f"{p.device:12} {p.description}")


def main():
    ap = argparse.ArgumentParser(description="KWP1281 measuring-block logger.")
    ap.add_argument("-p", "--port", help="serial port (e.g. COM3, /dev/ttyUSB0)")
    ap.add_argument("-b", "--baud", type=int, default=9600,
                    help="comms baud after init (9600 default; try 10400)")
    ap.add_argument("-a", "--address", type=lambda x: int(x, 0), default=0x01,
                    help="ECU address for slow init (0x01 engine)")
    ap.add_argument("-g", "--groups", default="1,2,3",
                    help="comma list of measuring groups to poll")
    ap.add_argument("-o", "--out", default="kw1281_log.csv", help="CSV output path")
    ap.add_argument("--init-parity", choices=["odd", "none"], default="odd",
                    help="slow-init byte format (odd=7O1 default, none=8N1)")
    ap.add_argument("--echo", action="store_true",
                    help="cable echoes TX on RX; discard it")
    ap.add_argument("--interval", type=float, default=0.0,
                    help="extra seconds between poll cycles")
    ap.add_argument("--list-ports", action="store_true", help="list ports and exit")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s",
                        datefmt="%H:%M:%S")
    log = logging.getLogger("kw1281")

    if args.list_ports:
        list_ports()
        return 0
    if not args.port:
        log.error("no --port. Use --list-ports to find it.")
        return 2

    try:
        import serial
    except ImportError:
        log.error("pyserial missing. Run: pip install pyserial")
        return 1

    groups = [int(g) for g in args.groups.split(",") if g.strip()]

    try:
        ser = serial.Serial(args.port, baudrate=args.baud, bytesize=serial.EIGHTBITS,
                            parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                            timeout=1.0)
    except serial.SerialException as e:
        log.error("open %s failed: %s", args.port, e)
        return 1

    ecu = KW1281(ser, echo=args.echo, log=log)
    csv_f = None
    try:
        ecu.connect(args.address, args.init_parity, args.baud)

        csv_f = open(args.out, "w", newline="")
        writer = csv.writer(csv_f)
        writer.writerow(["timestamp", "group", "field", "id", "value", "unit", "raw"])
        log.info("logging to %s | groups %s | Ctrl+C to stop", args.out, groups)

        while True:
            for g in groups:
                try:
                    fields = ecu.request_group(g)
                except KW1281Error as e:
                    log.warning("group %d read failed: %s", g, e)
                    ecu.ack()  # try to keep the session alive
                    continue
                ts = datetime.now().isoformat(timespec="milliseconds")
                shown = []
                for idx, f in enumerate(fields, 1):
                    writer.writerow([ts, g, idx, f["id"], f["value"], f["unit"], f["raw"]])
                    if f["value"] is not None:
                        shown.append(f"{f['value']}{f['unit']}")
                    else:
                        shown.append(f"[id{f['id']} {f['raw']}]")
                csv_f.flush()
                log.info("G%-3d %s", g, "  ".join(shown) if shown else "(no data)")
            if args.interval:
                time.sleep(args.interval)
    except KW1281Error as e:
        log.error("protocol error: %s", e)
        return 1
    except KeyboardInterrupt:
        log.info("stopping")
    finally:
        ecu.disconnect()
        if csv_f:
            csv_f.close()
        ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
