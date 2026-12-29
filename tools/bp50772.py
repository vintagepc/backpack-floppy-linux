#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Micro Solutions 50772 (Backpack floppy) protocol over the USB cable engine.

Protocol facts are documented in the project notes (protocol-50772.md);
sequences follow the register-level behaviour described there: select-code
connect handshake, port address strobed by an AUTOFD toggle, data strobed by
INIT toggles, nibble reads on STATUS[5:3,7].

Access is restricted to explicit allow-lists:
  - reads: registers without read side effects, plus 0x0F (interrupt
    acknowledge) and 0x45 (FDC data) through their dedicated helpers;
  - writes: 0x05 (values 0x40/0x00, EEPROM access gate), 0x42 (FDC DOR),
    0x47 (FDC DCR, data-rate values 0-3), DMA set-up registers 0x04, 0x28,
    0x2C, 0x30, and the buffer RAM port 0x80 (through write_buffer),
    0x45 (FDC data, through the command helper), 0x06 (EEPROM interface,
    through the READ-only microwire helper).
The 93C46 is write-protected after power-up until an EWEN instruction is
received; the microwire helper can only emit the READ instruction, so no
sequence produced by this module can enable writes.
"""

import argparse
import sys

import ppusb
from ppusb import STROBE, AUTOFD, INIT, SELIN

CTRL_IDLE = 0x0C
TINY_DELAY_US = 50          # nominal inter-step delay of the reference driver

# Registers safe to read without side effects (see protocol-50772.md).
REG_EEPROM_DO = 0x00        # bit 7 = EEPROM DO
REG_IRQ = 0x0B              # bit 7 = FDC interrupt pending
REG_FDC_MSR = 0x44
REG_FDC_DIR = 0x47
REG_IRQ_ACK = 0x0F          # read acknowledges the FDC interrupt
REG_EEGATE = 0x05
REG_EEPROM = 0x06           # b0 SK, b1 DI, b2 CS, b3 EN
REG_FDC_DOR = 0x42
REG_FDC_DATA = 0x45
SAFE_READ_REGS = {REG_EEPROM_DO, REG_IRQ, REG_FDC_MSR, REG_FDC_DIR}
HELPER_READ_REGS = {REG_IRQ_ACK, REG_FDC_DATA}
REG_FDC_DCR = 0x47          # write: data rate select
REG_DMA_CTL = 0x04          # 0 off; mode (0 write, 1 read); 0x22 | mode enables
REG_DMA_COUNTER = 0x28      # 24-bit host-side buffer pointer (advances on 0x80 access)
REG_DMA_INDEX = 0x2C        # 24-bit, cleared before a transfer (FDC side; not the host pointer)
REG_DMA_COUNT = 0x30        # 24-bit transfer length - 1
REG_BUFFER = 0x80           # on-board buffer RAM port
DMA_READ = 0x01
DMA_ENABLE = 0x22
WRITE_ALLOWED = {
    REG_EEGATE: {0x40, 0x00},
    REG_FDC_DOR: None,
    REG_FDC_DCR: {0, 1, 2, 3},
    REG_DMA_CTL: {0x00, DMA_READ, DMA_ENABLE, DMA_ENABLE | DMA_READ},
    REG_DMA_COUNTER: None,
    REG_DMA_INDEX: None,
    REG_DMA_COUNT: None,
}
HELPER_WRITE_REGS = {REG_EEPROM, REG_FDC_DATA}

EE_SK, EE_DI, EE_CS, EE_EN = 0x01, 0x02, 0x04, 0x08
EE_WORDS = 64

MSR_RQM, MSR_DIO, MSR_NDMA, MSR_CB = 0x80, 0x40, 0x20, 0x10


class Ops(list):
    def _a(self, *b):
        self.append(bytes(b))
        return self

    def set_data(self, v): return self._a(ppusb.OP_SET_DATA, v & 0xFF)
    def set_ctrl(self, v): return self._a(ppusb.OP_SET_CTRL, v & 0xFF)
    def frob(self, m, v): return self._a(ppusb.OP_FROB_CTRL, m, v)
    def status(self): return self._a(ppusb.OP_GET_STATUS)
    def frob_status(self, m, v): return self._a(ppusb.OP_FROB_STATUS, m, v)
    def delay(self, us=TINY_DELAY_US):
        """Delays above 255 us (one engine op) are split into consecutive ops."""
        while us > 0:
            self._a(ppusb.OP_DELAY_US, min(us, 255))
            us -= 255
        return self


def nibble_byte(s1, s2):
    """50772 packing: each nibble = STATUS[5:3] in bits 0-2, STATUS[7] in bit 3."""
    lo = ((s1 >> 3) & 0x07) | ((s1 >> 4) & 0x08)
    hi = ((s2 >> 3) & 0x07) | ((s2 >> 4) & 0x08)
    return lo | (hi << 4)


class BP50772:
    def __init__(self, engine, select_code, delay_us=TINY_DELAY_US):
        self.e = engine
        self.code = select_code
        self.delay_us = delay_us
        self.connected = False
        self.org_ctrl = None
        self.org_data = None
        self.last_connect = None

    def _d(self, ops):
        if self.delay_us:
            ops.delay(self.delay_us)
        return ops

    def connect(self):
        st = self.e.run(ppusb.Batch().ctrl().data())
        self.org_ctrl, self.org_data = st[0], st[1]
        s = self.code & 0xFF
        ops = Ops()
        ops.set_ctrl(self.org_ctrl & 0x5F)
        ops.set_ctrl(0x04)
        self._d(ops)
        ops.set_data(s)
        ops.set_ctrl(0x0C)
        self._d(ops)
        ops.set_ctrl(0x04)
        self._d(ops)
        ops.set_ctrl(0x0C)
        self._d(ops)
        ops.set_ctrl(0x0E)
        self._d(ops)
        ops.status()
        self._d(ops)
        ops.set_ctrl(0x0C)
        self._d(ops)
        ops.status()
        k1, k2 = self.e.run_ops(ops)
        e1 = (k1 >> 3) & 0x07
        e2 = ((k2 >> 3) & 0x07) ^ 0x07
        self.last_connect = (k1, k2)
        if e1 == (s & 7) and e2 == (s & 7):
            self.e.run_ops(Ops().set_ctrl(0x04))
            self.connected = True
            return True
        self.e.run_ops(Ops().set_ctrl(self.org_ctrl).set_data(self.org_data))
        return False

    def disconnect(self):
        if not self.connected:
            return
        ops = Ops()
        ops.set_data(0x00).frob(0, AUTOFD)      # SetPort(0)
        self._d(ops)
        ops.frob(SELIN, SELIN)
        self._d(ops)
        ops.frob(SELIN, 0)
        ops.set_ctrl(self.org_ctrl).set_data(self.org_data)
        self.e.run_ops(ops)
        self.connected = False

    def _read_ops(self, ops, reg):
        ops.set_data(reg).frob(0, AUTOFD)        # SetPort(reg)
        self._d(ops)
        ops.frob(STROBE, 0)                      # read direction
        self._d(ops)
        ops.frob(0, INIT)
        self._d(ops)
        ops.status()
        ops.frob(0, INIT)
        self._d(ops)
        ops.status()
        return ops

    def _write_ops(self, ops, reg, val):
        ops.set_data(reg).frob(0, AUTOFD)        # SetPort(reg)
        self._d(ops)
        ops.set_data(val)                        # WritePort
        self._d(ops)
        ops.frob(STROBE, STROBE)                 # write direction
        ops.frob(0, INIT)
        self._d(ops)
        return ops

    def write_reg(self, reg, val, _helper=False):
        allowed = WRITE_ALLOWED.get(reg, ())
        if not _helper or reg not in HELPER_WRITE_REGS:
            if reg not in WRITE_ALLOWED or (allowed is not None and val not in allowed):
                raise PermissionError(f'write 0x{val:02x} to register 0x{reg:02x} not allowed')
        if not self.connected:
            raise IOError('not connected')
        self.e.run_ops(self._write_ops(Ops(), reg, val))

    def _regs_ops(self, ops, reg, values):
        """Appends SetPort + WritePort sequence(s) after the allow-list check."""
        allowed = WRITE_ALLOWED.get(reg, ())
        if reg not in WRITE_ALLOWED or (allowed is not None and any(v not in allowed for v in values)):
            raise PermissionError(f'write to register 0x{reg:02x} not allowed')
        self._write_ops(ops, reg, values[0])
        for v in values[1:]:
            ops.set_data(v)
            self._d(ops)
            ops.frob(STROBE, STROBE)
            ops.frob(0, INIT)
            self._d(ops)
        return ops

    def write_regs(self, reg, values):
        """SetPort once, then one WritePort per value (multi-byte registers)."""
        allowed = WRITE_ALLOWED.get(reg, ())
        if reg not in WRITE_ALLOWED or (allowed is not None and any(v not in allowed for v in values)):
            raise PermissionError(f'write to register 0x{reg:02x} not allowed')
        ops = Ops()
        self._write_ops(ops, reg, values[0])
        for v in values[1:]:
            ops.set_data(v)
            self._d(ops)
            ops.frob(STROBE, STROBE)
            ops.frob(0, INIT)
            self._d(ops)
        self.e.run_ops(ops)

    # --- on-board buffer DMA (read direction) ---

    def dma_setup_read(self, count):
        """Prepares the board for an FDC-to-buffer transfer of `count` bytes."""
        if not 0 < count <= 0x40000:
            raise ValueError('count out of range')
        n = count - 1
        ops = Ops()
        self._regs_ops(ops, REG_DMA_CTL, [DMA_READ])
        self._regs_ops(ops, REG_DMA_COUNTER, [0, 0, 0])
        self._regs_ops(ops, REG_DMA_INDEX, [0, 0, 0])
        self._regs_ops(ops, REG_DMA_COUNT, [n & 0xFF, (n >> 8) & 0xFF, (n >> 16) & 0xFF])
        self._regs_ops(ops, REG_DMA_CTL, [DMA_ENABLE | DMA_READ])
        self.e.run_ops(ops)

    def write_buffer(self, data, settle=4):
        """
        Streams `data` into the buffer RAM port starting at the host-side
        buffer pointer: SetPort(0x80), first byte on the bus, write direction
        (STROBE set), then one INIT toggle per byte (firmware WRITE_STREAM).
        """
        ops = Ops()
        ops.set_data(REG_BUFFER).frob(0, AUTOFD)
        self._d(ops)
        ops.set_data(data[0])
        self._d(ops)
        ops.frob(STROBE, STROBE)
        if getattr(self.e, 'native', False):
            # native port: one INIT toggle per byte from the host, in batches
            self.e.run_ops(ops)
            first = True
            for off in range(0, len(data), 512):
                ops = Ops()
                for b in data[off:off + 512]:
                    if not first:
                        ops.set_data(b)
                    first = False
                    ops.frob(0, INIT)
                    if settle:
                        ops.delay(settle)
                self.e.run_ops(ops)
            return
        for off in range(0, len(data), 0xFFFF):
            ops.append(ppusb.Stream(data[off:off + 0xFFFF], 0, INIT, settle))
        self.e.run_ops(ops)

    def dma_setup_write(self, data):
        """Loads `data` into the buffer and prepares a buffer-to-FDC transfer."""
        n = len(data) - 1
        if not 0 <= n < 0x40000:
            raise ValueError('length out of range')
        self.write_reg(REG_DMA_CTL, 0x00)
        self.write_regs(REG_DMA_COUNTER, [0, 0, 0])
        self.write_regs(REG_DMA_INDEX, [0, 0, 0])
        self.write_buffer(data)
        self.write_regs(REG_DMA_COUNT, [n & 0xFF, (n >> 8) & 0xFF, (n >> 16) & 0xFF])
        self.write_reg(REG_DMA_CTL, DMA_ENABLE)

    def dma_disable(self):
        self.write_reg(REG_DMA_CTL, 0x00)

    def buffer_seek(self, offset):
        """Sets the host-side buffer pointer (register 0x28)."""
        self.write_regs(REG_DMA_COUNTER, [offset & 0xFF, (offset >> 8) & 0xFF, (offset >> 16) & 0xFF])

    def read_buffer(self, count, fast=True, settle=4):
        """
        Streams `count` bytes from the buffer RAM port. fast=True uses the
        firmware NIB_READ block op (50772 packing); settle is the
        strobe-to-sample delay in ~0.5 us units (0 gives sporadic errors on
        the 50772; 1-20 measured clean, 4 used for margin). Reading starts at
        the host-side buffer pointer, which advances with each byte.
        """
        ops = Ops()
        ops.set_data(REG_BUFFER).frob(0, AUTOFD)
        self._d(ops)
        ops.frob(STROBE, 0)
        self._d(ops)
        if getattr(self.e, 'native', False):
            # native port: per byte INIT toggle, STATUS, INIT toggle, STATUS
            self.e.run_ops(ops)
            us = max(settle, 1)
            out = bytearray()
            left = count
            while left:
                n = min(left, 512)
                ops = Ops()
                for _ in range(n):
                    ops.frob(0, INIT).delay(us).status().frob(0, INIT).delay(us).status()
                r = self.e.run_ops(ops)
                out += bytes(nibble_byte(r[2 * i], r[2 * i + 1]) for i in range(n))
                left -= n
            return bytes(out)
        if fast:
            out = bytearray()
            left = count
            while left:
                n = min(left, 0xFFFF)
                ops.append(ppusb.nib_read_op(n, 0, INIT, 0, INIT, ppusb.PACK_50772, settle))
                out += self.e.run_ops(ops, n)
                ops = Ops()
                left -= n
            return bytes(out)
        body = Ops()
        body.frob(0, INIT)
        if self.delay_us:
            body.delay(self.delay_us)
        body.status().frob(0, INIT)
        if self.delay_us:
            body.delay(self.delay_us)
        body.status()
        raw = b''.join(body)
        out = bytearray()
        left = count
        while left:
            n = min(left, 0xFFFF)
            ops.append(bytes([ppusb.OP_LOOP, n & 0xFF, n >> 8, len(raw)]) + raw)
            r = self.e.run_ops(ops, 2 * n)
            out += bytes(nibble_byte(r[2 * i], r[2 * i + 1]) for i in range(n))
            ops = Ops()
            left -= n
        return bytes(out)

    def _read_helper(self, reg):
        if reg not in HELPER_READ_REGS:
            raise PermissionError(f'register 0x{reg:02x} is not a helper register')
        s1, s2 = self.e.run_ops(self._read_ops(Ops(), reg))
        return nibble_byte(s1, s2)

    # --- 93C46 microwire, READ instruction only ---

    def eeprom_read(self, first=0, count=EE_WORDS):
        """
        Reads `count` 16-bit words starting at `first`. Per word: EN, CS, start
        bit 1, opcode 10 (READ), 6 address bits MSB first, then 16 data bits
        sampled from register 0 bit 7 after each SK pulse; CS and EN cleared.
        """
        if not (0 <= first and first + count <= EE_WORDS):
            raise ValueError('address out of range')
        words = []
        self.write_reg(REG_EEGATE, 0x40)
        try:
            for addr in range(first, first + count):
                words.append(self._ee_read_word(addr))
        finally:
            self.write_reg(REG_EEGATE, 0x00)
        return words

    def _ee_read_word(self, addr):
        bits = [1, 1, 0] + [(addr >> (5 - i)) & 1 for i in range(6)]
        # Instruction guard: start bit + READ opcode, 6-bit address, nothing else.
        if bits[:3] != [1, 1, 0] or len(bits) != 9:
            raise PermissionError('only the READ instruction may be sent')
        p6 = 0
        ops = Ops()

        def w(v):
            self._write_ops(ops, REG_EEPROM, v)

        p6 |= EE_EN
        w(p6)
        p6 |= EE_CS
        w(p6)

        def clock(bit):
            nonlocal p6
            p6 = (p6 & ~(EE_SK | EE_DI)) | (EE_DI if bit else 0)
            w(p6)
            w(p6 | EE_SK)
            w(p6)

        for b in bits:
            clock(b)
        self.e.run_ops(ops)

        value = 0
        for _ in range(16):
            ops = Ops()
            clock(1)
            self._read_ops(ops, REG_EEPROM_DO)
            s1, s2 = self.e.run_ops(ops)
            value = (value << 1) | (nibble_byte(s1, s2) >> 7)
        ops = Ops()
        p6 &= ~EE_CS
        w(p6)
        p6 &= ~EE_EN
        w(p6)
        self.e.run_ops(ops)
        return value

    # --- FDC access ---

    def msr(self):
        return self.read_reg(REG_FDC_MSR)[0]

    def irq_pending(self):
        return bool(self.read_reg(REG_IRQ)[0] & 0x80)

    def irq_ack(self):
        return self._read_helper(REG_IRQ_ACK)

    def wait_irq(self, timeout=3.0):
        """Polls register 0x0B bit 7 until the FDC interrupt is pending."""
        import time
        t0 = time.monotonic()
        while not self.irq_pending():
            if time.monotonic() - t0 > timeout:
                raise TimeoutError('FDC interrupt timeout')
        return time.monotonic() - t0

    def fdc_wait(self, want_dio, tries=200):
        for _ in range(tries):
            m = self.msr()
            if m & MSR_RQM:
                if bool(m & MSR_DIO) != want_dio:
                    raise IOError(f'FDC direction mismatch, MSR {m:02x}')
                return m
        raise TimeoutError(f'FDC not ready, MSR {m:02x}')

    def fdc_fast(self, cmd, wait_irq=False, timeout_ms=3000, settle=4):
        """
        Runs an FDC command entirely in firmware (OP_FDC50772): command phase,
        optional interrupt wait (register 0x0B bit 7), result phase.
        Returns the result bytes.
        """
        r = self.e.run_ops([ppusb.fdc50772_op(cmd, ppusb.FDC_WAIT_IRQ if wait_irq else 0,
                                              timeout_ms, settle)])
        return list(r[1:1 + r[0]])

    def fdc_fast_seq(self, steps, settle=4):
        """Runs several (cmd, wait_irq) FDC commands in one batch; returns result lists."""
        ops = [ppusb.fdc50772_op(c, ppusb.FDC_WAIT_IRQ if w else 0, 3000, settle) for c, w in steps]
        r = self.e.run_ops(ops)
        out, i = [], 0
        for _ in steps:
            n = r[i]
            out.append(list(r[i + 1:i + 1 + n]))
            i += 1 + n
        return out

    def fdc_command(self, cmd, max_results=16):
        """Sends command bytes, then collects result bytes until the FDC idles."""
        for b in cmd:
            self.fdc_wait(want_dio=False)
            self.write_reg(REG_FDC_DATA, b, _helper=True)
        results = []
        for _ in range(2000):
            m = self.msr()
            if not m & MSR_RQM:
                continue
            if m & MSR_DIO:
                results.append(self._read_helper(REG_FDC_DATA))
                if len(results) > max_results:
                    raise IOError('unexpected result length')
            elif not m & MSR_CB:
                return results
        raise TimeoutError(f'FDC result phase stuck, MSR {m:02x}')

    def read_reg(self, reg):
        if reg not in SAFE_READ_REGS:
            raise PermissionError(f'register 0x{reg:02x} is not on the side-effect-free read list')
        if not self.connected:
            raise IOError('not connected')
        s1, s2 = self.e.run_ops(self._read_ops(Ops(), reg))
        return nibble_byte(s1, s2), (s1, s2)


def main():
    ap = argparse.ArgumentParser(description='50772 connect / read-only register probe')
    ap.add_argument('--code', type=int, default=43, help='select code (decimal)')
    ap.add_argument('--negative', type=int, nargs='*', default=[42, 44],
                    help='select codes expected not to answer')
    args = ap.parse_args()

    e = ppusb.Engine()
    print('engine firmware %d.%d' % e.ident())
    for c in args.negative:
        d = BP50772(e, c)
        ok = d.connect()
        print(f'code {c}: connect={ok} status {d.last_connect[0]:02x}/{d.last_connect[1]:02x}')
        d.disconnect()

    d = BP50772(e, args.code)
    ok = d.connect()
    print(f'code {args.code}: connect={ok} status {d.last_connect[0]:02x}/{d.last_connect[1]:02x}')
    if not ok:
        return 1
    try:
        for reg in (REG_EEPROM_DO, REG_IRQ, REG_FDC_MSR, REG_FDC_DIR):
            v, (s1, s2) = d.read_reg(reg)
            print(f'  reg 0x{reg:02x} = 0x{v:02x}   (raw status {s1:02x} {s2:02x})')
    finally:
        d.disconnect()
    print('ctrl after disconnect', hex(e.ctrl()), 'status', ppusb.fmt_status(e.status()))
    return 0


if __name__ == '__main__':
    sys.exit(main())
