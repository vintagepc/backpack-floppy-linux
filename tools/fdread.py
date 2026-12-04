#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Reads a whole floppy through the Backpack board and optionally compares it
with a reference image. Read-only on the media.

Per cylinder: seek, buffer DMA set-up, multi-track READ DATA (both heads),
interrupt wait, result phase, buffer pointer rewind, buffer stream-out.
"""

import argparse
import sys
import time

import ppusb
import bp50772

GEOMETRY = {
    # name: (cylinders, heads, sectors, DCR rate, GPL, SPECIFY bytes, step multiplier)
    '720k': (80, 2, 9, 0x02, 0x2A, (0xDF, 0x02), 1),
    '1440k': (80, 2, 18, 0x00, 0x1B, (0xCF, 0x02), 1),
    '1200k': (80, 2, 15, 0x00, 0x1B, (0xDF, 0x02), 1),
    # 360K media in an 80-track 1.2M drive: 300 kbps at 360 rpm, double-stepped.
    '360k': (40, 2, 9, 0x01, 0x2A, (0xDF, 0x02), 2),
}


class Floppy:
    def __init__(self, board, drive=0, geometry='720k', settle=4, fast_fdc=True):
        self.fast_fdc = fast_fdc   # FDC command/result phases in firmware (OP_FDC50772)
        self.d = board
        self.drive = drive
        (self.cyls, self.heads, self.spt, self.rate, self.gpl, self.spec,
         self.step) = GEOMETRY[geometry]
        self.settle = settle

    def reset(self):
        """FDC reset via DOR bit 2, then the four post-reset SENSE INTERRUPTs."""
        self.d.write_reg(bp50772.REG_FDC_DOR, 0x08)
        time.sleep(0.001)
        self.d.write_reg(bp50772.REG_FDC_DOR, 0x0C)
        self.d.wait_irq()
        for _ in range(4):
            self.d.fdc_command([0x08])

    def start(self):
        self.reset()
        self.d.fdc_command([0x03, *self.spec])
        self.d.write_reg(bp50772.REG_FDC_DCR, self.rate)
        self.d.write_reg(bp50772.REG_FDC_DOR, 0x0C | (0x10 << self.drive) | self.drive)
        time.sleep(0.5)
        self.d.fdc_command([0x07, self.drive])
        self.d.wait_irq()
        st0, pcn = self.d.fdc_command([0x08])
        if st0 & 0xF0 != 0x20 or pcn != 0:
            raise IOError(f'recalibrate failed: ST0 {st0:02x} PCN {pcn}')

    def stop(self):
        self.d.write_reg(bp50772.REG_FDC_DOR, 0x0C)

    def seek(self, cyl):
        """Seeks to logical cylinder `cyl` (physical cyl * step)."""
        phys = cyl * self.step
        if self.fast_fdc:
            _, (st0, pcn) = self.d.fdc_fast_seq([([0x0F, self.drive, phys], True), ([0x08], False)])
        else:
            self.d.fdc_command([0x0F, self.drive, phys])
            self.d.wait_irq()
            st0, pcn = self.d.fdc_command([0x08])
        if pcn != phys:
            raise IOError(f'seek to {phys} ended at {pcn} (ST0 {st0:02x})')

    def transfer(self, cyl, head, sector, count, data=None):
        """
        READ DATA (data is None) or WRITE DATA of `count` sectors starting at
        (cyl, head, sector). With head 0 and count > spt the transfer continues
        on head 1 (multi-track). Returns (result bytes, data read or None).
        """
        n = count * 512
        multi = head == 0 and count > self.spt
        eot = self.spt if multi else sector + count - 1
        if eot > self.spt or (multi and count != 2 * self.spt):
            raise ValueError('transfer must stay within one track or one cylinder')
        self.seek(cyl)
        if data is None:
            self.d.dma_setup_read(n)
            op = 0x46
        else:
            if len(data) != n:
                raise ValueError('data length mismatch')
            self.d.dma_setup_write(data)
            op = 0x45
        cmd = [op | (0x80 if multi else 0), (head << 2) | self.drive, cyl, head, sector, 2,
               eot, self.gpl, 0xFF]
        if self.fast_fdc:
            res = self.d.fdc_fast(cmd, timeout_ms=3000)
        else:
            for b in cmd:
                self.d.fdc_wait(want_dio=False)
                self.d.write_reg(bp50772.REG_FDC_DATA, b, _helper=True)
            self.d.wait_irq()
            res = self.d.fdc_command([])
        self.d.dma_disable()
        if data is not None:
            return res, None
        self.d.buffer_seek(0)
        return res, self.d.read_buffer(n, fast=True, settle=self.settle)

    def read_cylinder(self, cyl):
        """Returns (result bytes, data) for both heads of a cylinder."""
        return self.transfer(cyl, 0, 1, self.heads * self.spt)

    def write_cylinder(self, cyl, data):
        return self.transfer(cyl, 0, 1, self.heads * self.spt, data)[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    ap.add_argument('--code', type=int, default=43)
    ap.add_argument('--drive', type=int, default=0)
    ap.add_argument('--geometry', choices=sorted(GEOMETRY), default='720k')
    ap.add_argument('--settle', type=int, default=4)
    ap.add_argument('--step', type=int, help='override the geometry step multiplier')
    ap.add_argument('--ref', help='reference image to compare against')
    ap.add_argument('--out', help='write the read image here')
    ap.add_argument('--cyls', help='cylinder range a-b (default: all)')
    args = ap.parse_args()

    ref = open(args.ref, 'rb').read() if args.ref else None
    e = ppusb.Engine()
    d = bp50772.BP50772(e, args.code)
    if not d.connect():
        print('connect failed')
        return 1
    fl = Floppy(d, args.drive, args.geometry, args.settle)
    if args.step:
        fl.step = args.step
    first, last = 0, fl.cyls - 1
    if args.cyls:
        first, last = (int(x) for x in args.cyls.split('-'))
    out = bytearray()
    bad_sectors = []
    t0 = time.monotonic()
    try:
        fl.start()
        cyl_bytes = fl.heads * fl.spt * 512
        for c in range(first, last + 1):
            res, data = fl.read_cylinder(c)
            if res[0] & 0xC0 or res[1] or res[2]:
                print(f'cyl {c}: FDC result {" ".join(f"{b:02x}" for b in res)}')
            out += data
            if ref:
                r = ref[c * cyl_bytes:(c + 1) * cyl_bytes]
                for s in range(len(data) // 512):
                    if data[s * 512:(s + 1) * 512] != r[s * 512:(s + 1) * 512]:
                        bad_sectors.append(c * fl.heads * fl.spt + s)
    finally:
        try:
            fl.stop()
        finally:
            d.disconnect()
    dt = time.monotonic() - t0
    print(f'read cylinders {first}-{last}: {len(out)} bytes in {dt:.1f} s '
          f'({len(out) / dt / 1024:.1f} KiB/s), settle {args.settle}')
    if ref:
        print(f'compare: {len(bad_sectors)} mismatched sectors {bad_sectors[:16]}')
    if args.out:
        with open(args.out, 'wb') as f:
            f.write(out)
    return 1 if bad_sectors else 0


if __name__ == '__main__':
    sys.exit(main())
