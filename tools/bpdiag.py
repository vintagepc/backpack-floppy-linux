#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Backpack floppy board diagnostic: 50772 connect, configuration EEPROM (READ
only) and buffer DRAM test. Usable with the FDC removed; no FDC command is
issued and no media is accessed.

Checks, in order:
  1. Connect handshake at the select code, with negative controls at
     neighbouring codes, or a scan of --scan-range (default 0-99) with --scan;
     status pairs that differ from the idle level are listed. --delay sets
     the step delay; several values repeat the scan once per value.
  2. Side-effect-free register reads (0x00, 0x0B; 0x44 MSR and 0x47 DIR are
     printed for information and float when the FDC is absent).
  3. EEPROM: two complete READ passes, compared with each other and
     optionally with a reference dump (--ref).
  4. DRAM, through the host-side buffer pointer (0x28) and the buffer port
     (0x80) with DMA disabled (0x04 = 0):
       a. data bus: walking ones and zeros at offset 0;
       b. address lines: a distinct marker at offset 0 and at each
          power-of-two offset; a stuck or bridged address line makes two
          markers share a cell. The marker at the buffer size (--buf-size)
          is informational: it aliases offset 0 when the size is right;
       c. full pattern: an address-derived pattern and its complement over
          the buffer size, the complement read back after --hold seconds to
          exercise refresh.

Writes are limited to the bp50772 allow-list (0x04, 0x28, 0x80); the EEPROM
helper can only emit the READ instruction.
"""

import argparse
import sys
import time

import ppusb
import bp50772

BUF_KIB = 128               # HY534256: 256K x 4 = 128 KiB; KM41C464: 64K x 4 = 32 KiB
BUF_SIZE = BUF_KIB * 1024   # set from --buf-size
ADDR_BITS = 17              # byte address bits covered by BUF_SIZE
SETTLE = 4                  # strobe-to-sample delay units, as in fdread.py


def pattern(size, invert=False):
    """Address-derived pattern: neighbouring cells, rows and banks differ."""
    x = 0xFF if invert else 0x00
    return bytes(((a ^ ((a >> 8) * 0x3B) ^ ((a >> 16) * 0xA7)) & 0xFF) ^ x
                 for a in range(size))


def hexwords(words):
    return [' '.join(f'{w:04x}' for w in words[i:i + 8]) for i in range(0, len(words), 8)]


def load_ref(path):
    """Reference dump: 64 hexadecimal words separated by whitespace; '#' starts a comment."""
    words = []
    with open(path) as f:
        for line in f:
            words += [int(t, 16) for t in line.split('#', 1)[0].split()]
    if len(words) != bp50772.EE_WORDS:
        raise ValueError(f'{path}: {len(words)} words, expected {bp50772.EE_WORDS}')
    return words


class Result:
    def __init__(self):
        self.fail = []

    def check(self, ok, name, detail=''):
        print(f'  [{"PASS" if ok else "FAIL"}] {name}' + (f': {detail}' if detail else ''))
        if not ok:
            self.fail.append(name)
        return ok


def test_connect(e, args, res):
    print('Connect')
    if args.scan:
        lo, hi = args.scan_range
        first = None
        for us in args.delay:
            found = []
            seen = {}
            for c in range(lo, hi + 1):
                d = bp50772.BP50772(e, c, us)
                if d.connect():
                    found.append(c)
                d.disconnect()
                seen.setdefault(d.last_connect, []).append(c)
            res.check(bool(found), f'scan {lo}-{hi}, step delay {us} us',
                      f'answering codes {found}' if found else 'no unit answers')
            # The most frequent status pair is taken as the idle level; any other
            # pair is a response, even if it fails the echo check.
            idle = max(seen, key=lambda k: len(seen[k]))
            print(f'  idle status {idle[0]:02x}/{idle[1]:02x} at {len(seen[idle])} codes')
            for k, codes in sorted(seen.items()):
                if k != idle:
                    print(f'  [INFO] status {k[0]:02x}/{k[1]:02x} at codes {codes}')
            if found and first is None:
                first = (found[0], us)
        if first:
            args.delay = [first[1]]
        return first[0] if first else None
    for c in args.negative:
        d = bp50772.BP50772(e, c, args.delay[0])
        ok = d.connect()
        d.disconnect()
        res.check(not ok, f'code {c} silent (negative control)',
                  f'status {d.last_connect[0]:02x}/{d.last_connect[1]:02x}')
    d = bp50772.BP50772(e, args.code, args.delay[0])
    ok = d.connect()
    d.disconnect()
    res.check(ok, f'code {args.code} answers',
              f'status {d.last_connect[0]:02x}/{d.last_connect[1]:02x}')
    return args.code if ok else None


def test_regs(d):
    print('Registers (read only)')
    for reg, name in ((bp50772.REG_EEPROM_DO, 'EEPROM DO / reg 0x00'),
                      (bp50772.REG_IRQ, 'IRQ status 0x0B'),
                      (bp50772.REG_FDC_MSR, 'FDC MSR 0x44 (floats without FDC)'),
                      (bp50772.REG_FDC_DIR, 'FDC DIR 0x47 (floats without FDC)')):
        v, (s1, s2) = d.read_reg(reg)
        print(f'  {name}: 0x{v:02x} (raw {s1:02x} {s2:02x})')


def test_eeprom(d, args, res):
    print('EEPROM (READ only)')
    a = d.eeprom_read()
    b = d.eeprom_read()
    for line_no, line in enumerate(hexwords(a)):
        print(f'  {line_no * 8:02d}: {line}')
    diff = [i for i in range(len(a)) if a[i] != b[i]]
    res.check(not diff, 'two reads identical', f'words differ: {diff}' if diff else '')
    w0 = a[0]
    res.check((w0 >> 8) == (~w0 & 0xFF),
              'word 0 = select code and complement', f'0x{w0:04x} (code {w0 >> 8})')
    if args.ref:
        ref = load_ref(args.ref)
        diff = [i for i in range(len(a)) if a[i] != ref[i]]
        res.check(not diff, f'matches {args.ref}',
                  ', '.join(f'w{i} {a[i]:04x}!={ref[i]:04x}' for i in diff[:8]))


def write_at(d, off, data):
    d.buffer_seek(off)
    d.write_buffer(data, settle=SETTLE)


def read_at(d, off, n):
    d.buffer_seek(off)
    return d.read_buffer(n, settle=SETTLE)


def test_databus(d, res):
    """Walking ones and zeros through one cell, so address faults cannot alias the patterns."""
    bad = 0
    for p in [1 << i for i in range(8)] + [0xFF ^ (1 << i) for i in range(8)]:
        write_at(d, 0, bytes([p]))
        bad |= p ^ read_at(d, 0, 1)[0]
    return res.check(not bad, 'data bus walking 1/0',
                     f'failing data bits mask 0x{bad:02x}' if bad else '')


def test_addrlines(d, res):
    # Marker at 2^ADDR_BITS first, then offset 0, then lower powers of two: a later write to
    # an aliased cell overwrites an earlier marker and is detected on read-back.
    offs = [1 << ADDR_BITS, 0] + [1 << k for k in range(ADDR_BITS)]
    marks = {off: (0xC0 + i) & 0xFF for i, off in enumerate(offs)}
    for off in offs:
        write_at(d, off, bytes([marks[off]]))
    got = {off: read_at(d, off, 1)[0] for off in offs}
    owner = {v: off for off, v in marks.items()}
    bad = []
    for off in offs[1:]:
        if got[off] != marks[off]:
            src = owner.get(got[off])
            bad.append(f'0x{off:05x} reads 0x{got[off]:02x}'
                       + (f' (marker of 0x{src:05x})' if src is not None else ''))
    res.check(not bad, f'address lines A0-A{ADDR_BITS - 1} (byte offsets)', '; '.join(bad))
    top = 1 << ADDR_BITS
    if got[top] == marks[top]:
        print(f'  [INFO] offset 0x{top:05x} is distinct from 0: buffer larger than {BUF_SIZE // 1024} KiB')
    elif got[top] == got[0]:
        print(f'  [INFO] offset 0x{top:05x} aliases offset 0: buffer is {BUF_SIZE // 1024} KiB')
    else:
        print(f'  [INFO] offset 0x{top:05x} reads 0x{got[top]:02x}: inconclusive')


def compare(exp, got, name, res):
    errs = [a for a in range(len(exp)) if exp[a] != got[a]]
    if not errs:
        return res.check(True, name, f'{len(exp)} bytes')
    bits = 0
    for a in errs:
        bits |= exp[a] ^ got[a]
    and_off, and_noff = ~0, ~0
    for a in errs:
        and_off &= a
        and_noff &= ~a
    common1 = [k for k in range(ADDR_BITS) if and_off >> k & 1]
    common0 = [k for k in range(ADDR_BITS) if and_noff >> k & 1]
    first = ', '.join(f'0x{a:05x}: {exp[a]:02x}->{got[a]:02x}' for a in errs[:6])
    return res.check(False, name,
                     f'{len(errs)} bad bytes; data bits 0x{bits:02x}; offset bits always 1 '
                     f'{common1}, always 0 {common0}; first {first}')


def test_pattern(d, args, res):
    for inv in (False, True):
        p = pattern(BUF_SIZE, inv)
        t0 = time.monotonic()
        write_at(d, 0, p)
        if inv and args.hold:
            time.sleep(args.hold)
        got = read_at(d, 0, BUF_SIZE)
        dt = time.monotonic() - t0
        compare(p, got, f'full pattern{" (complement, after hold)" if inv else ""}', res)
        print(f'         {dt:.1f} s')


def connect_loop(e, code, delay_us):
    """
    Repeats the connect handshake (and disconnect) until interrupted, giving a
    periodic signal for oscilloscope probing of the port lines at the board.
    STROBE is never asserted, as in every connect.
    """
    d = bp50772.BP50772(e, code, delay_us)
    n = hits = 0
    t0 = time.monotonic()
    try:
        while True:
            if d.connect():
                hits += 1
            d.disconnect()
            n += 1
            if n % 200 == 0:
                print(f'\r{n} attempts, {hits} answered, '
                      f'{n / (time.monotonic() - t0):.0f}/s, last status '
                      f'{d.last_connect[0]:02x}/{d.last_connect[1]:02x}', end='', flush=True)
    except KeyboardInterrupt:
        print(f'\n{n} attempts, {hits} answered')
    return 0 if hits else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    ap.add_argument('--code', type=int, default=43, help='select code (decimal)')
    ap.add_argument('--port', metavar='DEV',
                    help='native parallel port through ppdev, e.g. /dev/parport0 (default: USB cable)')
    ap.add_argument('--negative', type=int, nargs='*', default=[42, 44],
                    help='select codes expected not to answer')
    ap.add_argument('--scan', action='store_true', help='scan --scan-range instead of --code')
    ap.add_argument('--scan-range', type=int, nargs=2, default=[0, 99], metavar=('LO', 'HI'),
                    help='inclusive select-code range for --scan (default 0 99; 0 255 for all)')
    ap.add_argument('--delay', type=int, nargs='+', default=[bp50772.TINY_DELAY_US], metavar='US',
                    help='delay between port steps in us (default 50; max 20000); with --scan, '
                         'several values scan once per value')
    ap.add_argument('--buf-size', type=int, default=BUF_KIB, metavar='KIB',
                    help='buffer DRAM size in KiB, a power of two (default 128; 32 for KM41C464)')
    ap.add_argument('--ref', help='reference EEPROM dump (64 hex words)')
    ap.add_argument('--hold', type=float, default=2.0,
                    help='seconds between write and read-back of the complement pattern')
    ap.add_argument('--no-dram', action='store_true', help='skip the DRAM tests')
    ap.add_argument('--loop', action='store_true',
                    help='repeat the connect handshake at --code until Ctrl-C (scope probing)')
    args = ap.parse_args()
    lo, hi = args.scan_range
    if not 0 <= lo <= hi <= 255:
        ap.error('--scan-range: 0 <= LO <= HI <= 255')
    if not all(0 <= us <= 20000 for us in args.delay):
        ap.error('--delay: 0-20000 us')
    kib = args.buf_size
    if kib < 1 or kib & (kib - 1):
        ap.error('--buf-size: power of two in KiB')
    global BUF_SIZE, ADDR_BITS
    BUF_SIZE = kib * 1024
    ADDR_BITS = BUF_SIZE.bit_length() - 1

    if args.port:
        import ppnative
        e = ppnative.Engine(args.port)
        print(f'native port {args.port} (ppdev)')
    else:
        e = ppusb.Engine()
        print('engine firmware %d.%d' % e.ident())
    if args.loop:
        return connect_loop(e, args.code, args.delay[0])
    res = Result()
    code = test_connect(e, args, res)
    if code is None:
        print('No unit answers; remaining tests skipped.')
        return 1

    d = bp50772.BP50772(e, code, args.delay[0])
    if not d.connect():
        print('Connect failed on the second attempt.')
        return 1
    try:
        test_regs(d)
        test_eeprom(d, args, res)
        if not args.no_dram:
            print('DRAM (buffer port, DMA disabled)')
            d.dma_disable()
            if not test_databus(d, res):
                print('  [INFO] data bus fault: the address-line result below is not reliable')
            test_addrlines(d, res)
            test_pattern(d, args, res)
    finally:
        d.disconnect()

    print('Result:', 'all checks passed' if not res.fail else f'{len(res.fail)} failed: {res.fail}')
    return 0 if not res.fail else 2


if __name__ == '__main__':
    sys.exit(main())
