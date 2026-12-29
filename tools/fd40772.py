#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Floppy access through a 40772 Backpack unit. The write actions (write,
format, writeimg) destroy disk contents and need --scratch.

  id      FDC reset, SPECIFY, data rate, motor on, RECALIBRATE, then
          READ ID on both heads of cylinder 0.
  sector  As id, then READ DATA of one sector by buffer DMA and a hex dump.
  wprobe  Buffer-to-FDC DMA start with the FDC idle (16 zero bytes): shows
          whether the transfer waits for DRQ. No media access.
  write   WRITE DATA of --count sectors from --chs with a test pattern, then
          read back and compare.
  format  FORMAT TRACK on both heads of the --cyls range, then READ ID and a
          read of each formatted cylinder (expect filler F6).
  writeimg  Write --image to the --cyls range, then read back and compare.
  status  Drive line check: SENSE DRIVE STATUS (ST3: track 0, write protect,
          ready, two-sided) and DIR at track 0, after a seek to cylinder 10
          and after a recalibrate. Runs even if the recalibrate fails.
  motor   FDC reset, drive select and motor on (DOR), held until Enter or
          --seconds, then motor off. No other FDC command; no media access.
  memtest Buffer DRAM test, no FDC or media access: a short walking-bit
          check, an address-derived pattern and its complement (read back
          after --hold s) over 32 KiB in 64K x 4 addressing, then the size
          probe: the pattern over 128 KiB in 256K x 4 addressing (opcode F
          bit 4), which only passes with a 256K x 4 DRAM fitted.
  read    Whole cylinders (both heads, multi-track READ DATA), optionally
          written to an image file and compared with a reference image.
"""

import argparse
import sys
import time
import zlib

import ppusb
import bp40772
import fdread


# MO2 (DOR bit 6) drives cable pin 2, the drive's density select (R169).
DOR_DENSEL_LOW = 0x40


def hexdump(data):
    for off in range(0, len(data), 16):
        row = data[off:off + 16]
        text = ''.join(chr(b) if 32 <= b < 127 else '.' for b in row)
        print(f'  {off:04x}  {" ".join(f"{b:02x}" for b in row):<47}  {text}')


def fmt(res):
    return ' '.join(f'{b:02x}' for b in res)


def read_id(fl, head):
    d = fl.d
    for b in (0x4A, (head << 2) | fl.drive):
        d.fdc_wait(want_dio=False)
        d.write_reg(bp40772.REG_FDC_DATA, b, _helper=True)
    d.wait_irq(timeout=2.0)
    return d.fdc_command([])


FORMAT_GAP = {'720k': 0x50, '1440k': 0x54}


def pattern(c, h, r):
    """512 test bytes: C, H, R, then a sequence that differs per sector."""
    seed = (101 * c + 31 * h + 7 * r) & 0xFF
    return bytes([c, h, r]) + bytes((seed + i) & 0xFF for i in range(509))


def cyl_range(spec, cyls):
    if not spec:
        return 0, cyls - 1
    first, last = (int(x) for x in spec.split('-'))
    return first, last


def format_track(fl, cyl, head):
    d = fl.d
    chrn = b''.join(bytes([cyl, head, r, 2]) for r in range(1, fl.spt + 1))
    fl.seek(cyl)
    d.dma_setup_write(chrn)
    for b in (0x4D, (head << 2) | fl.drive, 2, fl.spt, FORMAT_GAP[fl.name], 0xF6):
        d.fdc_wait(want_dio=False)
        d.write_reg(bp40772.REG_FDC_DATA, b, _helper=True)
    d.wait_irq()
    res = d.fdc_command([])
    d.dma_disable()
    return res


def st3_text(st3):
    names = ((0x80, 'FAULT'), (0x40, 'WP'), (0x20, 'RDY'), (0x10, 'T0'), (0x08, 'TWO-SIDED'))
    return f'{st3:02x} ' + (' '.join(n for m, n in names if st3 & m) or '-')


def mem_pattern(size, invert=False):
    """Address-derived pattern (as bpdiag): neighbouring cells, rows and banks differ."""
    x = 0xFF if invert else 0x00
    return bytes(((a ^ ((a >> 8) * 0x3B) ^ ((a >> 16) * 0xA7)) & 0xFF) ^ x
                 for a in range(size))


def mem_compare(exp, got):
    """Returns (bad count, data-bit mask, description of the first errors)."""
    errs = [a for a in range(len(exp)) if exp[a] != got[a]]
    bits = 0
    for a in errs:
        bits |= exp[a] ^ got[a]
    first = ', '.join(f'{a:05x}: {exp[a]:02x}->{got[a]:02x}' for a in errs[:6])
    return len(errs), bits, first


def memtest(d, hold):
    """Returns (ok, size in bytes or None)."""
    ok = True
    d.set_dram_mode(bp40772.DRAM_64K)
    walk = bytes([1 << i for i in range(8)] + [0xFF ^ (1 << i) for i in range(8)])
    d.write_buffer(walk)
    d.buffer_seek(0)
    got = d.read_buffer(len(walk))
    bad, bits, _ = mem_compare(walk, got)
    print(f'data bus walking 1/0: {"ok" if not bad else f"FAIL, data bits {bits:02x}"}')
    ok = ok and not bad
    # Usable size: a 16-bit LFSR address sequence repeats after 65535 nibbles, so the
    # last nibble of a 32768-byte fill can land on the first (unit 68, R199).
    n = bp40772.BUFFER_BYTES - 1
    for inv in (False, True):
        p = mem_pattern(n, inv)
        t0 = time.monotonic()
        d.write_buffer(p)
        if inv and hold:
            time.sleep(hold)
        d.buffer_seek(0)
        got = d.read_buffer(len(p))
        bad, bits, first = mem_compare(p, got)
        name = 'complement after hold' if inv else 'pattern'
        print(f'{n} bytes, {name}: ' + ('ok' if not bad else
              f'FAIL, {bad} bad bytes, data bits {bits:02x}; first {first}')
              + f' ({time.monotonic() - t0:.1f} s)')
        ok = ok and not bad
    size = bp40772.BUFFER_BYTES if ok else None
    if ok:
        # Wrap check: fill all 32768 bytes; does the last nibble overwrite byte 0?
        p = mem_pattern(bp40772.BUFFER_BYTES)
        d.write_buffer(p)
        d.buffer_seek(0)
        got = d.read_buffer(2)
        if got[0] == p[0]:
            print('32768-byte fill: byte 0 intact (address sequence of at least 65536 nibbles)')
        elif got[0] == (p[0] & 0xF0) | (p[-1] >> 4):
            print('32768-byte fill: byte 0 low nibble = last byte\'s high nibble: the '
                  'address sequence repeats after 65535 nibbles (usable 32767 bytes)')
            size = bp40772.BUFFER_BYTES - 1
        else:
            print(f'32768-byte fill: byte 0 reads {got[0]:02x}, expected {p[0]:02x}: unexplained')
    d.set_dram_mode(bp40772.DRAM_256K)
    p = mem_pattern(bp40772.MAX_BUFFER_BYTES)
    d.write_buffer(p)
    d.buffer_seek(0)
    got = d.read_buffer(len(p))
    bad, bits, first = mem_compare(p, got)
    d.set_dram_mode(bp40772.DRAM_64K)
    if not bad:
        print('128 KiB pattern in 256K x 4 addressing: ok: 256K x 4 DRAM (128 KiB)')
        size = bp40772.MAX_BUFFER_BYTES
    else:
        print(f'128 KiB pattern in 256K x 4 addressing: {bad} of {len(p)} bytes differ: '
              f'no 256K x 4 DRAM' + (' (64K x 4)' if size else ''))
    return ok, size


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    ap.add_argument('action', choices=('id', 'sector', 'read', 'wprobe', 'write', 'format',
                                       'writeimg', 'memtest', 'status', 'motor'))
    ap.add_argument('--seconds', type=float, default=0,
                    help='motor: run time in seconds (default 0: until Enter)')
    ap.add_argument('--hold', type=float, default=2.0,
                    help='memtest: seconds between writing and reading the complement pattern')
    ap.add_argument('--port', metavar='DEV',
                    help='native parallel port through ppdev, e.g. /dev/parport0 (default: USB cable)')
    ap.add_argument('--code', type=int, default=44, help='select code (decimal)')
    ap.add_argument('--drive', type=int, default=1, help='FDC drive select (EEPROM slot)')
    ap.add_argument('--geometry', choices=sorted(fdread.GEOMETRY), default='1440k')
    ap.add_argument('--chs', nargs=3, type=int, default=(0, 0, 1), metavar=('C', 'H', 'R'),
                    help='sector: cylinder, head, sector (default 0 0 1)')
    ap.add_argument('--count', type=int, default=1,
                    help='sector: number of sectors from R (head 0 R1 with 2*spt = one cylinder)')
    ap.add_argument('--holdoff', type=int, default=5, metavar='MS',
                    help='minimum wait before the first FDC poll after a command (default 5 ms; '
                         'after a DMA command the wait covers the whole transfer)')
    ap.add_argument('--ctrl-extra', type=lambda v: int(v, 0), default=0, metavar='BITS',
                    help='experiment: extra opcode-E bits with the DMA start (0x04-0x10, 0x40, 0x80)')
    ap.add_argument('--dram-mode', type=lambda v: int(v, 0), metavar='VAL',
                    help='opcode-F value: bits 0-2 = /DACK length 3 + n x 83.3 ns, bit 4 = '
                         '256K DRAM (default: 0x04 at 300/250 kbit/s, 0x01 at 500 kbit/s)')
    ap.add_argument('--f-seq', metavar='V,V,...',
                    help='sector: repeat the transfer once per opcode-F value, in this order, '
                         'in one session (e.g. 0,0x80,0)')
    ap.add_argument('--reroll', choices=('none', 'dcr', 'hwreset'), default='none',
                    help='with --f-seq, before each transfer after the first: dcr = DCR to '
                         '500k and back; hwreset = opcode-E bit 6 pulse (FDC RESET, R173) '
                         'and full re-initialisation')
    ap.add_argument('--pre-wr', type=lambda v: int(v, 0), action='append', default=[], metavar='VAL',
                    help='experiment: opcode-B register write before the DMA start (repeatable)')
    ap.add_argument('--cyls', help='read, format, writeimg: cylinder range a-b (default: all)')
    ap.add_argument('--image', help='writeimg: image file of the geometry\'s size')
    ap.add_argument('--scratch', action='store_true',
                    help='confirms a scratch disk: required by write, format and writeimg')
    ap.add_argument('--out', help='read: write the image here')
    ap.add_argument('--ref', help='read: reference image to compare against')
    ap.add_argument('--rate', type=int, choices=(0, 1, 2),
                    help='override the DCR data rate (0 = 500, 1 = 300, 2 = 250 kbit/s)')
    ap.add_argument('--dor-or', type=lambda v: int(v, 0), choices=(0, 0x40, 0x80, 0xC0),
                    metavar='{0,0x40,0x80,0xc0}',
                    help='extra DOR bits while the motor runs: 0x40 = MO2 (drive pin 2, density '
                         'select: asserted = low density), 0x80 = MO3. Default: 0x40 at '
                         '300/250 kbit/s, 0 at 500 kbit/s')
    ap.add_argument('--buf-delay', type=int, default=0, metavar='US',
                    help='delay after each toggle in the buffer read-back (default 0)')
    ap.add_argument('--watch-status', action='store_true',
                    help='sector: sample STATUS (reads only) while the DMA runs and print '
                         'every change, to find an FDC interrupt indication')
    ap.add_argument('--no-status-irq', action='store_true',
                    help='wait the full computed DMA time instead of ending at STATUS bit 3')
    ap.add_argument('--select-pulses', type=int, default=bp40772.SELECT_PULSES, choices=(1, 2, 3, 4),
                    help='AUTOFD pulses with the code in the select (default 3: selects '
                         '40772A and 40772 units)')
    ap.add_argument('--delay', type=int, default=bp40772.TINY_DELAY_US, metavar='US',
                    help='delay after every port step in us (default 50)')
    args = ap.parse_args()
    if not 0 <= args.drive <= 3:
        ap.error('--drive: 0-3')
    if args.action in ('write', 'format', 'writeimg') and not args.scratch:
        ap.error(f'{args.action} destroys disk contents: add --scratch for a scratch disk')
    if args.action == 'writeimg' and not args.image:
        ap.error('writeimg needs --image')
    if args.action == 'format' and not args.cyls:
        ap.error('format needs --cyls')
    if args.ctrl_extra & ~bp40772.CTRL_EXTRA_ALLOWED:
        ap.error('--ctrl-extra: only bits 0x04, 0x08, 0x10, 0x40, 0x80')
    if args.dram_mode is not None and not 0 <= args.dram_mode <= 0xFF or any(not 0 <= v <= 0xFF for v in args.pre_wr):
        ap.error('byte values only')

    f_seq = []
    if args.f_seq:
        try:
            f_seq = [int(v, 0) for v in args.f_seq.split(',')]
        except ValueError:
            ap.error('--f-seq: comma-separated byte values')
        if any(not 0 <= v <= 0xFF for v in f_seq):
            ap.error('--f-seq: byte values only')

    if args.port:
        import ppnative
        e = ppnative.Engine(args.port)
    else:
        e = ppusb.Engine()
    d = bp40772.BP40772(e, args.code, args.delay, args.select_pulses)
    if not d.connect():
        print('select failed: no status change')
        return 1
    d.holdoff = args.holdoff / 1000
    d.ctrl_extra = args.ctrl_extra
    d.dram_mode = args.dram_mode
    d.pre_writes = tuple((0xB, v) for v in args.pre_wr)
    d.buf_delay_us = args.buf_delay
    d.watch_status = args.watch_status
    d.status_irq = not args.no_status_irq
    fl = fdread.Floppy(d, args.drive, args.geometry, fast_fdc=False)
    fl.name = args.geometry
    if args.rate is not None:
        fl.rate = args.rate
    def setup():
        """FDC reset, SPECIFY, data rate, motor on, RECALIBRATE."""
        fl.reset()
        print(f'reset: MSR {d.msr():02x}')
        d.fdc_command([0x03, *fl.spec])
        d.write_reg(bp40772.REG_FDC_DCR, fl.rate)
        extra = args.dor_or
        if extra is None:
            extra = DOR_DENSEL_LOW if fl.rate in (1, 2) else 0
        dor = 0x0C | (0x10 << fl.drive) | fl.drive | extra
        d.write_reg(bp40772.REG_FDC_DOR, dor)
        time.sleep(0.5)
        print(f'motor on (DOR {dor:02x}): MSR {d.msr():02x}  DIR {d.read_reg(bp40772.REG_FDC_DIR)[0]:02x}')
        for attempt in (1, 2):
            d.fdc_command([0x07, fl.drive])
            t = d.wait_irq()
            st0, pcn = d.fdc_command([0x08])
            print(f'recalibrate #{attempt}: ST0 {st0:02x} PCN {pcn} ({t * 1000:.0f} ms)')
            if st0 & 0xF0 == 0x20 and pcn == 0:
                return True
        print('recalibrate failed (drive not at track 0, or not connected)')
        return False

    rc = 0
    if args.action == 'motor':
        try:
            fl.reset()
            d.write_reg(bp40772.REG_FDC_DCR, fl.rate)
            extra = args.dor_or
            if extra is None:
                extra = DOR_DENSEL_LOW if fl.rate in (1, 2) else 0
            dor = 0x0C | (0x10 << fl.drive) | fl.drive | extra
            d.write_reg(bp40772.REG_FDC_DOR, dor)
            print(f'motor on (DOR {dor:02x}), DIR {d.read_reg(bp40772.REG_FDC_DIR)[0]:02x}')
            if args.seconds:
                time.sleep(args.seconds)
            else:
                input('press Enter to stop the motor ')
            return 0
        finally:
            try:
                fl.stop()
                print('motor off')
            finally:
                d.disconnect()
    if args.action == 'memtest':
        try:
            ok, size = memtest(d, args.hold)
            print(f'DRAM: {"ok" if ok else "ERRORS"}; usable size '
                  + (f'{size} bytes' if size else 'unknown'))
            return 0 if ok else 1
        finally:
            d.disconnect()
    try:
        print(f'MSR {d.msr():02x}  DIR {d.read_reg(bp40772.REG_FDC_DIR)[0]:02x}')
        if not setup() and args.action != 'status':
            return 1
        print(f'DIR {d.read_reg(bp40772.REG_FDC_DIR)[0]:02x}')

        if args.action == 'status':
            def show(label):
                st3 = d.fdc_command([0x04, fl.drive])[0]
                print(f'{label:24} ST3 {st3_text(st3)}   DIR {d.read_reg(bp40772.REG_FDC_DIR)[0]:02x}')
            show('after recalibrate')
            try:
                d.fdc_command([0x0F, fl.drive, 10])
                d.wait_irq()
                st0, pcn = d.fdc_command([0x08])
                print(f'seek to 10: ST0 {st0:02x} PCN {pcn}')
            except TimeoutError as ex:
                print(f'seek to 10: {ex}')
            show('at cylinder 10')
            d.fdc_command([0x07, fl.drive])
            d.wait_irq()
            st0, pcn = d.fdc_command([0x08])
            print(f'recalibrate: ST0 {st0:02x} PCN {pcn}')
            show('after recalibrate')

        elif args.action == 'id':
            for head in range(fl.heads):
                try:
                    t = time.monotonic()
                    res = read_id(fl, head)
                    print(f'READ ID head {head}: {fmt(res)} '
                          f'({(time.monotonic() - t) * 1000:.0f} ms)')
                except TimeoutError as ex:
                    print(f'READ ID head {head}: {ex}')
                    rc = 1
                    fl.reset()
                    break

        elif args.action == 'sector' and args.f_seq:
            c, h, r = args.chs
            for i, v in enumerate(f_seq):
                d.dram_mode = v
                if i and args.reroll == 'dcr':
                    d.write_reg(bp40772.REG_FDC_DCR, 0)
                    time.sleep(0.001)
                    d.write_reg(bp40772.REG_FDC_DCR, fl.rate)
                elif i and args.reroll == 'hwreset':
                    d.fdc_hw_reset()
                    print(f'hardware reset: MSR {d.msr():02x}')
                    if not setup():
                        rc = 1
                        break
                try:
                    res, data = fl.transfer(c, h, r, args.count)
                except TimeoutError as ex:
                    print(f'F={v:02x}: {ex}')
                    fl.reset()
                    rc = 1
                    break
                ok = not (res[0] & 0xC0 or res[1] or res[2])
                print(f'F={v:02x}: result {fmt(res)}  {"ok  " if ok else "FAIL"} '
                      f'data crc32 {zlib.crc32(data):08x}')
                rc = rc or (0 if ok else 1)

        elif args.action == 'sector':
            c, h, r = args.chs
            try:
                res, data = fl.transfer(c, h, r, args.count)
            except TimeoutError as ex:
                print(f'READ DATA: {ex}')
                fl.reset()
                return 1
            print(f'READ DATA C{c} H{h} R{r} x{args.count}: result {fmt(res)}')
            if args.watch_status:
                log = d.status_log
                print(f'STATUS during the DMA wait, INIT {"high" if d.watch_init_hi else "low"} '
                      f'({len(log)} values, ms after the command):')
                for t, v in log[:40]:
                    print(f'  {t:9.3f}  {v:02x}')
                if len(log) > 40:
                    print(f'  ... {len(log) - 40} more; last {log[-1][0]:.3f} {log[-1][1]:02x}')
                for bit in range(3, 8):
                    m = 1 << bit
                    edges = [t for (t, v), (_, p) in zip(log[1:], log) if (v ^ p) & m]
                    if edges:
                        gaps = [b - a for a, b in zip(edges, edges[1:])]
                        span = f', spacing {min(gaps):.3f}-{max(gaps):.3f} ms' if gaps else ''
                        print(f'  bit {bit}: {len(edges)} changes, first {edges[0]:.3f}, '
                              f'last {edges[-1]:.3f} ms{span}')
            if args.count == 1:
                hexdump(data)
            else:
                with open('sector.bin', 'wb') as f:
                    f.write(data)
                print('  data written to sector.bin')
            if res[0] & 0xC0 or res[1] or res[2]:
                rc = 1

        elif args.action == 'wprobe':
            st0 = d.e.status()
            d.dma_setup_write(bytes(16))
            st1 = d.e.status()
            time.sleep(0.3)
            st2 = d.e.status()
            m = d.msr()
            print(f'STATUS before {st0:02x}, after start {st1:02x}, after 300 ms {st2:02x}; '
                  f'MSR {m:02x}')
            if m & 0xC0 == 0xC0:
                print(f'  FDC in result phase: it took DMA bytes without a command '
                      f'(result {fmt(d.fdc_command([]))}): the transfer does not wait for DRQ')
                rc = 1
            elif st2 & 0x80:
                print('  STATUS bit 7 still set: no DMA cycle, the transfer waits for DRQ')
            else:
                print('  STATUS bit 7 cleared: a DMA cycle ran; check the analyzer')
                rc = 1
            d.dma_disable()

        elif args.action == 'write':
            c, h, r = args.chs
            data = b''.join(pattern(c, h + (r - 1 + i) // fl.spt, (r - 1 + i) % fl.spt + 1)
                            for i in range(args.count))
            res, _ = fl.transfer(c, h, r, args.count, data)
            print(f'WRITE DATA C{c} H{h} R{r} x{args.count}: result {fmt(res)}')
            if res[0] & 0xC0 or res[1] or res[2]:
                return 1
            res, back = fl.transfer(c, h, r, args.count)
            bad = [i for i in range(args.count)
                   if back[i * 512:(i + 1) * 512] != data[i * 512:(i + 1) * 512]]
            print(f'read back: result {fmt(res)}, {len(bad)} mismatched sectors {bad[:16]}')
            if bad:
                i = bad[0]
                print('first mismatched sector, read back:')
                hexdump(back[i * 512:i * 512 + 64])
            rc = 1 if bad or res[0] & 0xC0 or res[1] or res[2] else 0

        elif args.action == 'format':
            first, last = cyl_range(args.cyls, fl.cyls)
            for cyl in range(first, last + 1):
                for head in range(fl.heads):
                    res = format_track(fl, cyl, head)
                    ok = not (res[0] & 0xC0 or res[1] or res[2])
                    rid = read_id(fl, head)
                    print(f'cyl {cyl} head {head}: FORMAT {fmt(res)} {"ok" if ok else "FAIL"}; '
                          f'READ ID {fmt(rid)}')
                    rc = rc or (0 if ok else 1)
                res, data = fl.read_cylinder(cyl)
                fill = sum(1 for b in data if b != 0xF6)
                print(f'cyl {cyl}: read {fmt(res)}, {fill} bytes other than F6')
                if fill or res[0] & 0xC0 or res[1] or res[2]:
                    rc = 1

        elif args.action == 'writeimg':
            img = open(args.image, 'rb').read()
            cyl_bytes = fl.heads * fl.spt * 512
            if len(img) != fl.cyls * cyl_bytes:
                print(f'image size {len(img)} does not match {args.geometry}')
                return 1
            first, last = cyl_range(args.cyls, fl.cyls)
            t0 = time.monotonic()
            for cyl in range(first, last + 1):
                res = fl.write_cylinder(cyl, img[cyl * cyl_bytes:(cyl + 1) * cyl_bytes])
                if res[0] & 0xC0 or res[1] or res[2]:
                    print(f'cyl {cyl}: write result {fmt(res)}')
                    rc = 1
            dt = time.monotonic() - t0
            n = (last - first + 1) * cyl_bytes
            print(f'wrote cylinders {first}-{last}: {n} bytes in {dt:.1f} s '
                  f'({n / dt / 1024:.1f} KiB/s)')
            bad = []
            for cyl in range(first, last + 1):
                res, data = fl.read_cylinder(cyl)
                if res[0] & 0xC0 or res[1] or res[2]:
                    print(f'cyl {cyl}: read result {fmt(res)}')
                    rc = 1
                ref = img[cyl * cyl_bytes:(cyl + 1) * cyl_bytes]
                bad += [cyl * fl.heads * fl.spt + s for s in range(fl.heads * fl.spt)
                        if data[s * 512:(s + 1) * 512] != ref[s * 512:(s + 1) * 512]]
            print(f'verify: {len(bad)} mismatched sectors {bad[:16]}')
            rc = rc or (1 if bad else 0)

        else:
            ref = open(args.ref, 'rb').read() if args.ref else None
            first, last = 0, fl.cyls - 1
            if args.cyls:
                first, last = (int(x) for x in args.cyls.split('-'))
            out = bytearray()
            bad = []
            cyl_bytes = fl.heads * fl.spt * 512
            t0 = time.monotonic()
            for cyl in range(first, last + 1):
                res, data = fl.read_cylinder(cyl)
                if res[0] & 0xC0 or res[1] or res[2]:
                    print(f'cyl {cyl}: FDC result {fmt(res)}')
                    rc = 1
                out += data
                if ref:
                    rr = ref[cyl * cyl_bytes:(cyl + 1) * cyl_bytes]
                    for s in range(len(data) // 512):
                        if data[s * 512:(s + 1) * 512] != rr[s * 512:(s + 1) * 512]:
                            bad.append(cyl * fl.heads * fl.spt + s)
            dt = time.monotonic() - t0
            n_cyl = last - first + 1
            hit, miss, early = d.irq_stats
            print(f'DMA waits: {hit} ended at STATUS bit 3, {miss} timed out, '
                  f'{early} with bit 3 already set')
            print(f'per cylinder: {dt / n_cyl * 1000:.0f} ms, of which buffer read-back '
                  f'{d.t_buf / n_cyl * 1000:.0f} ms')
            print(f'read cylinders {first}-{last}: {len(out)} bytes in {dt:.1f} s '
                  f'({len(out) / dt / 1024:.1f} KiB/s)')
            if ref:
                print(f'compare: {len(bad)} mismatched sectors {bad[:16]}')
                rc = rc or (1 if bad else 0)
            if args.out:
                with open(args.out, 'wb') as f:
                    f.write(out)
    finally:
        try:
            d.dma_disable()
            fl.stop()
        finally:
            d.disconnect()
    return rc


if __name__ == '__main__':
    sys.exit(main())
