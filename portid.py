#!/usr/bin/env python3
"""
portid.py - Identify USB-serial / OBD cables on this machine.
Lists all serial ports, decodes VID:PID, and guesses the UART chip.
"""

import sys
import argparse
import logging

VID_MAP = {
    0x0403: ("FTDI", {0x6001: "FT232R", 0x6010: "FT2232", 0x6015: "FT230X"}),
    0x1A86: ("WCH (CH34x)", {0x7523: "CH340", 0x5523: "CH341", 0x55D4: "CH9102"}),
    0x10C4: ("Silicon Labs", {0xEA60: "CP2102", 0xEA70: "CP2105"}),
    0x067B: ("Prolific", {0x2303: "PL2303"}),
}


def identify(vid, pid):
    if vid is None:
        return "unknown (no VID)"
    vendor, pids = VID_MAP.get(vid, (f"VID 0x{vid:04X}", {}))
    chip = pids.get(pid, f"PID 0x{pid:04X}") if pid is not None else "?"
    return f"{vendor} / {chip}"


def main():
    ap = argparse.ArgumentParser(description="Identify serial/OBD USB cables.")
    ap.add_argument("-v", "--verbose", action="store_true", help="Debug output.")
    args = ap.parse_args()

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(levelname)s: %(message)s",
    )

    try:
        from serial.tools import list_ports
    except ImportError:
        logging.error("pyserial not installed. Run: pip install pyserial")
        return 1

    ports = list(list_ports.comports())
    if not ports:
        logging.warning("No serial ports found. Is the cable plugged in?")
        return 0

    print(f"\nFound {len(ports)} serial port(s):\n")
    for p in ports:
        vid = getattr(p, "vid", None)
        pid = getattr(p, "pid", None)
        print(f"  Port:   {p.device}")
        print(f"  Name:   {p.description}")
        print(f"  Chip:   {identify(vid, pid)}")
        if vid is not None:
            print(f"  VID:PID 0x{vid:04X}:0x{pid:04X}" if pid else f"  VID 0x{vid:04X}")
        if p.serial_number:
            print(f"  Serial: {p.serial_number}")
        logging.debug("hwid=%s", p.hwid)
        print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
