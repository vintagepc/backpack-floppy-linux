#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
RAM loader for the EZ-USB (AN21xx / CY7C646xx) in the Backpack USB cable.

Writes an Intel HEX image into internal RAM with vendor request 0xA0 while
the 8051 is held in reset (CPUCS 0x7F92 bit 0), then releases reset.
Only internal RAM below 0x1B40 is written; the I2C boot EEPROM is never
accessed. Images that touch other addresses are rejected.
"""

import argparse
import sys

import usb.core

VID_DEFAULT = 0x0AC9
PID_DEFAULT = 0x0000

REQ_FIRMWARE_LOAD = 0xA0
CPUCS = 0x7F92
RAM_END = 0x1B40
CHUNK = 64
SIG_ADDR = 0x17F0           # firmware identification block (firmware/ppfw.c)
SIG_LEN = 8


def parse_ihx(path):
    """Returns a list of (address, bytes) records from an Intel HEX file."""
    records = []
    with open(path) as f:
        for lineno, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            if not line.startswith(':'):
                raise ValueError(f'{path}:{lineno}: not an Intel HEX record')
            raw = bytes.fromhex(line[1:])
            count, addr, rtype = raw[0], (raw[1] << 8) | raw[2], raw[3]
            data = raw[4:4 + count]
            if (sum(raw) & 0xFF) != 0:
                raise ValueError(f'{path}:{lineno}: checksum error')
            if rtype == 0x00:
                records.append((addr, data))
            elif rtype == 0x01:
                break
            else:
                raise ValueError(f'{path}:{lineno}: unsupported record type {rtype}')
    return records


def coalesce(records):
    """Merges adjacent records and splits the result into CHUNK-sized writes."""
    records = sorted(records)
    merged = []
    for addr, data in records:
        if merged and merged[-1][0] + len(merged[-1][1]) == addr:
            merged[-1] = (merged[-1][0], merged[-1][1] + data)
        else:
            merged.append((addr, bytes(data)))
    out = []
    for addr, data in merged:
        for off in range(0, len(data), CHUNK):
            out.append((addr + off, data[off:off + CHUNK]))
    return out


def write_ram(dev, addr, data):
    n = dev.ctrl_transfer(0x40, REQ_FIRMWARE_LOAD, addr, 0, data, timeout=1000)
    if n != len(data):
        raise IOError(f'short write at 0x{addr:04x}: {n}/{len(data)}')


def read_ram(dev, addr, length):
    return bytes(dev.ctrl_transfer(0xC0, REQ_FIRMWARE_LOAD, addr, 0, length, timeout=1000))


def set_reset(dev, hold):
    write_ram(dev, CPUCS, bytes([1 if hold else 0]))


def load(dev, path, verify=True):
    chunks = coalesce(parse_ihx(path))
    for addr, data in chunks:
        if addr + len(data) > RAM_END:
            raise ValueError(f'record at 0x{addr:04x} exceeds internal RAM')
    set_reset(dev, True)
    for addr, data in chunks:
        write_ram(dev, addr, data)
    if verify:
        for addr, data in chunks:
            back = read_ram(dev, addr, len(data))
            if back != data:
                raise IOError(f'verify mismatch at 0x{addr:04x}')
    set_reset(dev, False)
    return sum(len(d) for _, d in chunks)


def image_signature(path):
    """Returns the SIG_LEN bytes the image places at SIG_ADDR, or None."""
    for addr, data in coalesce(parse_ihx(path)):
        if addr <= SIG_ADDR and SIG_ADDR + SIG_LEN <= addr + len(data):
            off = SIG_ADDR - addr
            return data[off:off + SIG_LEN]
    return None


def signature_valid(sig):
    return len(sig) == SIG_LEN and sig[:4] == b'BPPE' and ((~sum(sig[:7])) & 0xFF) == sig[7]


def find_device(vid, pid):
    dev = usb.core.find(idVendor=vid, idProduct=pid)
    if dev is None:
        raise SystemExit(f'device {vid:04x}:{pid:04x} not found')
    return dev


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    ap.add_argument('image', help='Intel HEX firmware image')
    ap.add_argument('--vid', type=lambda s: int(s, 16), default=VID_DEFAULT)
    ap.add_argument('--pid', type=lambda s: int(s, 16), default=PID_DEFAULT)
    ap.add_argument('--no-verify', action='store_true')
    ap.add_argument('--force', action='store_true',
                    help='load even if the running firmware carries the same signature')
    args = ap.parse_args()

    dev = find_device(args.vid, args.pid)
    want = image_signature(args.image)
    if want is not None and not args.force:
        have = read_ram(dev, SIG_ADDR, SIG_LEN)
        if have == want and signature_valid(have):
            print(f'firmware {have[4]}.{have[5]} already running; not loading (use --force)')
            return 0
    n = load(dev, args.image, verify=not args.no_verify)
    print(f'loaded {n} bytes into {args.vid:04x}:{args.pid:04x}')


if __name__ == '__main__':
    sys.exit(main())
