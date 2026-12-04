#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Backpack floppy bring-up probe: configuration EEPROM (READ only) and FDC
identification. No motor, seek, or media access.

Sequence: connect; read EEPROM words; DOR = 0x0C (FDC out of reset, DMA/IRQ
gate enabled, no motors); service the post-reset interrupt with SENSE
INTERRUPT STATUS; VERSION; DUMPREG; disconnect.
"""

import argparse
import sys
import time

import ppusb
import bp50772

# Drive type codes (low nibble of EEPROM words 3/4), per protocol-50772.md.
DRIVE_TYPES = {0: '360K', 1: '720K', 2: '1.2M', 3: '1.2M', 4: '8"', 5: '720K',
               6: '720K 2X', 7: '1.44M', 8: '2.88M'}

CMD_SENSE_INT = 0x08
CMD_VERSION = 0x10
CMD_DUMPREG = 0x0E


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    ap.add_argument('--code', type=int, default=43)
    ap.add_argument('--no-fdc', action='store_true', help='stop after the EEPROM read')
    args = ap.parse_args()

    e = ppusb.Engine()
    print('engine firmware %d.%d' % e.ident())
    d = bp50772.BP50772(e, args.code)
    if not d.connect():
        print('connect failed', d.last_connect)
        return 1
    try:
        t0 = time.monotonic()
        words = d.eeprom_read()
        print(f'EEPROM ({time.monotonic() - t0:.1f} s):')
        for i in range(0, len(words), 8):
            print(f'  {i:02d}: ' + ' '.join(f'{w:04x}' for w in words[i:i + 8]))
        for unit, w in ((0, words[3]), (1, words[4])):
            lo = w & 0xFF
            if lo == 0xFF:
                print(f'  unit {unit}: not present (word {3 + unit} = {w:04x})')
            else:
                print(f'  unit {unit}: type {lo & 0x0F} = {DRIVE_TYPES.get(lo & 0x0F, "?")} '
                      f'(word {3 + unit} = {w:04x})')
        if args.no_fdc:
            return 0

        print(f'before DOR: MSR {d.msr():02x}  reg0B {d.read_reg(0x0B)[0]:02x}')
        d.write_reg(bp50772.REG_FDC_DOR, 0x0C)
        time.sleep(0.01)
        print(f'after DOR:  MSR {d.msr():02x}  reg0B {d.read_reg(0x0B)[0]:02x}  '
              f'DIR {d.read_reg(0x47)[0]:02x}')
        if d.irq_pending():
            for drive in range(4):
                r = d.fdc_command([CMD_SENSE_INT])
                print(f'  SENSE INT {drive}: ' + ' '.join(f'{b:02x}' for b in r))
            print(f'  reg0B {d.read_reg(0x0B)[0]:02x}', end='')
            if d.irq_pending():
                print(f', ack reg0F -> {d.irq_ack():02x}, reg0B {d.read_reg(0x0B)[0]:02x}')
            else:
                print()
        else:
            print('  no interrupt pending after reset release')
        r = d.fdc_command([CMD_VERSION])
        print('VERSION:', ' '.join(f'{b:02x}' for b in r))
        r = d.fdc_command([CMD_DUMPREG])
        print('DUMPREG:', ' '.join(f'{b:02x}' for b in r))
        print(f'final MSR {d.msr():02x}  reg0B {d.read_reg(0x0B)[0]:02x}')
    finally:
        d.disconnect()
    return 0


if __name__ == '__main__':
    sys.exit(main())
