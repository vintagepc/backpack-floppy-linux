#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Disk-change line (DIR bit 7) characterisation. Selects a drive with its motor
on, samples DIR, optionally issues step pulses (seek out and back), samples
again. No read or write commands are issued.
"""

import argparse
import sys
import time

import ppusb
import bp50772
from fdread import Floppy


def sample(d, n, interval):
    vals = []
    for _ in range(n):
        vals.append(d.read_reg(bp50772.REG_FDC_DIR)[0])
        time.sleep(interval)
    return vals


def summary(vals):
    bit7 = [v >> 7 for v in vals]
    return f'bit7 {"".join(str(b) for b in bit7)}  values {sorted(set(f"{v:02x}" for v in vals))}'


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    ap.add_argument('--code', type=int, default=43)
    ap.add_argument('--drive', type=int, default=0)
    ap.add_argument('--step', action='store_true', help='seek 0 -> 2 -> 0 between samples')
    ap.add_argument('--samples', type=int, default=20)
    ap.add_argument('--motor', type=int, default=1, help='1 = motor on while sampling')
    args = ap.parse_args()

    e = ppusb.Engine()
    d = bp50772.BP50772(e, args.code)
    if not d.connect():
        print('connect failed')
        return 1
    fl = Floppy(d, args.drive, '720k')
    try:
        # Select the drive without the recalibrate that Floppy.start() performs,
        # so the first samples reflect the line before any step pulse.
        fl.reset()
        dor = 0x0C | args.drive | ((0x10 << args.drive) if args.motor else 0)
        d.write_reg(bp50772.REG_FDC_DOR, dor)
        time.sleep(0.5)
        print(f'DOR {dor:02x}, before step: {summary(sample(d, args.samples, 0.1))}')
        if args.step:
            d.fdc_command([0x07, args.drive])
            d.wait_irq()
            d.fdc_command([0x08])
            for c in (2, 0):
                d.fdc_command([0x0F, args.drive, c])
                d.wait_irq()
                d.fdc_command([0x08])
            print(f'after step:  {summary(sample(d, args.samples, 0.1))}')
            d.write_reg(bp50772.REG_FDC_DOR, 0x0C | args.drive)
            time.sleep(0.2)
            print(f'motor off, still selected: {summary(sample(d, 5, 0.1))}')
            d.write_reg(bp50772.REG_FDC_DOR, 0x0C | (1 - args.drive))
            time.sleep(0.2)
            print(f'other drive selected:      {summary(sample(d, 5, 0.1))}')
    finally:
        try:
            d.write_reg(bp50772.REG_FDC_DOR, 0x0C)
        finally:
            d.disconnect()
    return 0


if __name__ == '__main__':
    sys.exit(main())
