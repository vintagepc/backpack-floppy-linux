#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Writes an image to a floppy through the Backpack board, then reads every
cylinder back and compares. Destroys the previous disk contents.

Per cylinder: seek, buffer load + DMA set-up, multi-track WRITE DATA (both
heads), interrupt wait, result check.
"""

import argparse
import sys
import time

import ppusb
import bp50772
from fdread import Floppy, GEOMETRY


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    ap.add_argument('image')
    ap.add_argument('--code', type=int, default=43)
    ap.add_argument('--drive', type=int, default=0)
    ap.add_argument('--geometry', choices=sorted(GEOMETRY), default='720k')
    ap.add_argument('--settle', type=int, default=4)
    ap.add_argument('--step', type=int, help='override the geometry step multiplier')
    ap.add_argument('--no-verify', action='store_true')
    args = ap.parse_args()

    img = open(args.image, 'rb').read()
    cyls, heads, spt = GEOMETRY[args.geometry][:3]
    cyl_bytes = heads * spt * 512
    if len(img) != cyls * cyl_bytes:
        raise SystemExit(f'image size {len(img)} does not match {args.geometry}')

    e = ppusb.Engine()
    d = bp50772.BP50772(e, args.code)
    if not d.connect():
        print('connect failed')
        return 1
    fl = Floppy(d, args.drive, args.geometry, args.settle)
    if args.step:
        fl.step = args.step
    errors = []
    bad = []
    try:
        fl.start()
        t0 = time.monotonic()
        for c in range(cyls):
            res = fl.write_cylinder(c, img[c * cyl_bytes:(c + 1) * cyl_bytes])
            if res[0] & 0xC0 or res[1] or res[2]:
                errors.append((c, res))
                print(f'cyl {c}: FDC result {" ".join(f"{b:02x}" for b in res)}')
        dt = time.monotonic() - t0
        print(f'wrote {len(img)} bytes in {dt:.1f} s ({len(img) / dt / 1024:.1f} KiB/s), '
              f'{len(errors)} FDC errors')
        if not args.no_verify:
            t0 = time.monotonic()
            for c in range(cyls):
                _, data = fl.read_cylinder(c)
                ref = img[c * cyl_bytes:(c + 1) * cyl_bytes]
                for s in range(heads * spt):
                    if data[s * 512:(s + 1) * 512] != ref[s * 512:(s + 1) * 512]:
                        bad.append(c * heads * spt + s)
            dt = time.monotonic() - t0
            print(f'verify: {len(bad)} mismatched sectors {bad[:16]} ({dt:.1f} s)')
    finally:
        try:
            fl.stop()
        finally:
            d.disconnect()
    return 1 if errors or bad else 0


if __name__ == '__main__':
    sys.exit(main())
