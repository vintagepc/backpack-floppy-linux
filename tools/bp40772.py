#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Micro Solutions 40772 (Backpack floppy) protocol over a native parallel port
or the USB cable engine.

Protocol facts are documented in the project notes (protocol-40772.md):
  - select: DATA = code, CTRL 0C 04 0C 0E 0C, then two more 0E 0C AUTOFD
    pulses, then CTRL 04 (a 40772A selects on the first pulse's 0E->0C edge,
    a 40772 on the third pulse's 0C->0E edge); release: SetPort(0), CTRL 04,
    DATA 0, STROBE pulse;
  - command byte = opcode[7:4] + address[3:0], latched at an AUTOFD toggle;
    an INIT toggle is the data strobe;
  - reads: STATUS[6:3] carries the nibble, INIT high = high nibble, INIT
    low = low nibble; one bus cycle per command;
  - opcode 4: FDC register read (address n); opcode 8: FDC register write,
    one /IOW per INIT toggle with the byte on DATA;
  - opcode 1: buffer pointer reset; opcode 6: buffer read, one byte per
    command; opcode A: buffer write, one byte per INIT toggle;
  - opcodes C/D: DMA count low/high byte, transfers = count + 1;
  - opcode F: DRAM addressing (00 = 64K x 4); opcode E: control register,
    bit 0 = direction (1 = FDC -> buffer), bit 1 = DMA enable, bit 5 =
    EEPROM pass-through (kept clear by this module). The transfer is paced
    by the FDC's DRQ.

Access is restricted to explicit allow-lists: FDC DOR, DCR (data-rate
values 0-3) and data register (through the command helper); FDC MSR and DIR
reads. The EEPROM pass-through is switched off right after the select and
never switched on, so no DATA pattern can reach the 93C46.
"""

import time

import ppusb
from ppusb import STROBE, AUTOFD, INIT
from bp50772 import Ops, TINY_DELAY_US, MSR_RQM, MSR_DIO, MSR_CB

REG_FDC_DOR = 0x42
REG_FDC_MSR = 0x44
REG_FDC_DATA = 0x45
REG_FDC_DIR = 0x47
REG_FDC_DCR = 0x47
SAFE_READ_REGS = {REG_FDC_MSR, REG_FDC_DIR}
HELPER_READ_REGS = {REG_FDC_DATA}
WRITE_ALLOWED = {REG_FDC_DOR: None, REG_FDC_DCR: {0, 1, 2, 3}}
HELPER_WRITE_REGS = {REG_FDC_DATA}

OP_READ, OP_CLEAR, OP_BUF_READ, OP_WRITE = 0x4, 0x1, 0x6, 0x8
OP_BUF_WRITE = 0xA
OP_COUNT_LO, OP_COUNT_HI, OP_CTRL, OP_DRAM = 0xC, 0xD, 0xE, 0xF
CTRL_DIR_IN, CTRL_DMA = 0x01, 0x02          # opcode-E bits
CTRL_EE_EN = 0x20                           # never set by this module
DRAM_64K = 0x00                             # opcode-F value for a 64K x 4 DRAM
DACK_EXTRA = {0: 1, 1: 4, 2: 4}             # opcode-F bits 0-2 per DCR rate: /DACK and /IOR
                                            # last 3 + n ASIC clocks of 83.3 ns (R179); MCS3201
                                            # minimum /DACK 260 / 430 / 510 ns at 500 / 300 / 250
BYTE_US = {0: 16, 1: 26.7, 2: 32}           # FDC byte time per DCR rate
REV_S = 0.2                                 # one revolution at 300 rpm
GAP_S = 0.006                               # inter-sector gap, upper bound
CTRL_EXTRA_ALLOWED = 0xDC                   # opcode-E bits 2-4, 6, 7 (function unknown)
PRE_WRITE_OPS = (0xB,)                      # register writes of unknown function
BUFFER_BYTES = 0x8000                       # 64K x 4 = 32 KiB
MAX_BUFFER_BYTES = 0x20000                  # 256K x 4 addressing (opcode F bit 4)
DRAM_256K = 0x10                            # opcode-F bit 4: 18-bit LFSR, 256K x 4
ST_FDC_IRQ = 0x08                           # STATUS bit 3 follows the FDC IRQ during a DMA
                                            # wait (R182, INIT high; INIT low untested)
SELECT_PULSES = 3                           # AUTOFD pulses with the code on DATA: the
                                            # 40772A selects on the 1st, the 40772 on the
                                            # 3rd (R190); extra pulses latch the code as a
                                            # command without an INIT edge
FDC_DRIVE_BUSY = 0x0F                       # MSR bits D0-D3 (seek in progress)


class BP40772:
    def __init__(self, engine, select_code, delay_us=TINY_DELAY_US, select_pulses=SELECT_PULSES):
        self.e = engine
        self.code = select_code
        self.select_pulses = select_pulses
        self.delay_us = delay_us
        self.connected = False
        self.org_ctrl = None
        self.org_data = None
        self.init_hi = True
        self._sense = None
        self.holdoff = 0.005        # wait before the first completion poll (s)
        self.ctrl_extra = 0         # extra opcode-E bits with the DMA start
        self.dram_mode = None       # opcode-F value; None = by data rate
        self.rate = 0               # last DCR value written (power-up 500 kbit/s)
        self._quiet = 0             # no FDC access for this long after a DMA command
        self.pre_writes = ()        # (opcode, value) register writes before the start
        self.buf_delay_us = 0       # read_buffer step delay; None = delay_us (R181)
        self.watch_status = False   # wait_irq: sample STATUS during the DMA wait
        self.status_log = []        # (ms after the command, STATUS) at each change
        self.watch_init_hi = None   # INIT level during the watch
        self.status_irq = True      # end the DMA wait at STATUS bit 3
        self.irq_stats = [0, 0, 0]  # DMA waits: ended by bit 3, timed out, bit 3 set at start
        self.t_buf = 0.0            # total time spent in read_buffer (s)

    def _d(self, ops):
        if self.delay_us:
            ops.delay(self.delay_us)
        return ops

    # --- port primitives ---

    def _cmd_ops(self, ops, cmd):
        """Command byte on DATA, latched by an AUTOFD toggle."""
        return self._d(ops.set_data(cmd).frob(0, AUTOFD))

    def _strobe_ops(self, ops, val):
        """Data byte on DATA, one INIT toggle."""
        self._d(ops.set_data(val))
        self._d(ops.frob(0, INIT))
        self.init_hi = not self.init_hi
        return ops

    def _sample_ops(self, ops):
        """Two STATUS samples, one at each INIT level; returns the order
        ('h' or 'l' first) so the caller can assemble the byte."""
        first = 'h' if self.init_hi else 'l'
        ops.status()
        self._d(ops.frob(0, INIT))
        self.init_hi = not self.init_hi
        ops.status()
        return first

    @staticmethod
    def _byte(s1, s2, first):
        n1, n2 = (s1 >> 3) & 0x0F, (s2 >> 3) & 0x0F
        return (n1 << 4) | n2 if first == 'h' else (n2 << 4) | n1

    def _ctrl_write_ops(self, ops, val):
        if val & CTRL_EE_EN:
            raise PermissionError('EEPROM pass-through is not enabled by this module')
        self._cmd_ops(ops, (OP_CTRL << 4) | 0x2)
        return self._strobe_ops(ops, val)

    # --- session ---

    def connect(self):
        st = self.e.run(ppusb.Batch().ctrl().data())
        self.org_ctrl, self.org_data = st[0], st[1]
        ops = Ops()
        self._d(ops.set_ctrl(0x04))
        ops.status()
        self._d(ops.set_data(self.code & 0xFF))
        for c in (0x0C, 0x04, 0x0C, 0x0E):
            self._d(ops.set_ctrl(c))
        self._d(ops.set_ctrl(0x0C))
        for _ in range(self.select_pulses - 1):
            self._d(ops.set_ctrl(0x0E))
            self._d(ops.set_ctrl(0x0C))
        ops.status()
        idle, conn = self.e.run_ops(ops)
        if conn == idle:
            self.e.run_ops(Ops().set_ctrl(self.org_ctrl).set_data(self.org_data))
            return False
        self.init_hi = True
        ops = Ops()
        self._d(ops.set_ctrl(0x04))
        # EEPROM pass-through off before any other DATA pattern.
        self._cmd_ops(ops, OP_CTRL << 4)
        self._strobe_ops(ops, 0x00)
        self._d(ops.set_data(0x00))
        self.e.run_ops(ops)
        self.connected = True
        return True

    def disconnect(self):
        if not self.connected:
            return
        ops = Ops()
        if not self.init_hi:
            self._d(ops.frob(0, INIT))
            self.init_hi = True
        self._cmd_ops(ops, 0x00)                         # SetPort(0)
        self._d(ops.set_ctrl(0x04))
        self._d(ops.set_data(0x00))
        ops.frob(STROBE, STROBE).delay(100)
        self._d(ops.frob(STROBE, 0))
        ops.set_ctrl(self.org_ctrl).set_data(self.org_data)
        self.e.run_ops(ops)
        self.connected = False

    # --- FDC registers ---

    def write_reg(self, reg, val, _helper=False):
        allowed = WRITE_ALLOWED.get(reg, ())
        if not _helper or reg not in HELPER_WRITE_REGS:
            if reg not in WRITE_ALLOWED or (allowed is not None and val not in allowed):
                raise PermissionError(f'write 0x{val:02x} to register 0x{reg:02x} not allowed')
        if not self.connected:
            raise IOError('not connected')
        ops = Ops()
        self._cmd_ops(ops, (OP_WRITE << 4) | (reg & 0x0F))
        self._strobe_ops(ops, val)
        self.e.run_ops(ops)
        if reg == REG_FDC_DCR:
            self.rate = val

    def _read(self, reg):
        ops = Ops()
        self._cmd_ops(ops, (OP_READ << 4) | (reg & 0x0F))
        first = self._sample_ops(ops)
        s1, s2 = self.e.run_ops(ops)
        return self._byte(s1, s2, first), (s1, s2)

    def read_reg(self, reg):
        if reg not in SAFE_READ_REGS:
            raise PermissionError(f'register 0x{reg:02x} is not on the side-effect-free read list')
        if not self.connected:
            raise IOError('not connected')
        return self._read(reg)

    def _read_helper(self, reg):
        if reg not in HELPER_READ_REGS:
            raise PermissionError(f'register 0x{reg:02x} is not a helper register')
        return self._read(reg)[0]

    def msr(self):
        return self.read_reg(REG_FDC_MSR)[0]

    def wait_irq(self, timeout=3.0):
        """
        After a DMA command, STATUS bit 3 (FDC IRQ, R182) ends the wait;
        otherwise completion is polled.
        Execution phase: waits for the result phase (RQM with DIO, or idle).
        Seek/recalibrate: the drive-busy bits (MSR D0-D3) stay set until the
        SENSE INTERRUPT for that drive, so SENSE INTERRUPT is polled (ST0 80
        = nothing pending); the first real status is held and returned by
        the next fdc_command([0x08]). Returns the elapsed time.
        After a DMA setup the first poll waits until the transfer must have
        ended: a host FDC access during the DMA costs bytes (ST1 OR, R175).
        """
        t0 = time.monotonic()
        wait = max(self.holdoff, self._quiet)
        if self.watch_status and self._quiet:
            self.watch_init_hi = self.init_hi
            self.status_log = self._watch(t0, wait)
        elif self.status_irq and self._quiet:
            self._wait_status_irq(t0, wait)
        else:
            time.sleep(wait)
        self._quiet = 0
        while True:
            m = self.msr()
            if m & MSR_RQM:
                if m & MSR_DIO:
                    return time.monotonic() - t0
                if not m & MSR_CB:
                    if not m & FDC_DRIVE_BUSY:
                        return time.monotonic() - t0
                    res = self._fdc_command([0x08])
                    if res and res[0] != 0x80:
                        self._sense = res
                        return time.monotonic() - t0
            if time.monotonic() - t0 > timeout:
                raise TimeoutError(f'FDC completion timeout, MSR {m:02x}')
            time.sleep(0.002)

    def _wait_status_irq(self, t0, wait):
        """Reads only STATUS until bit 3 rises or t0 + wait. If bit 3 is
        already set at the start it is not trusted: the full wait runs."""
        if self.e.status() & ST_FDC_IRQ:
            self.irq_stats[2] += 1
            time.sleep(max(0.0, wait - (time.monotonic() - t0)))
            return
        while time.monotonic() - t0 < wait:
            if self.e.status() & ST_FDC_IRQ:
                self.irq_stats[0] += 1
                return
            time.sleep(0.0002)
        self.irq_stats[1] += 1

    def _watch(self, t0, wait):
        """STATUS reads only (no output to the unit) until t0 + wait;
        returns the changes as (ms, value), the first sample included."""
        log, last = [], None
        while True:
            t = time.monotonic() - t0
            if t >= wait:
                return log
            v = self.e.status()
            if v != last:
                log.append((t * 1000, v))
                last = v

    def fdc_wait(self, want_dio, tries=200):
        for _ in range(tries):
            m = self.msr()
            if m & MSR_RQM:
                if bool(m & MSR_DIO) != want_dio:
                    raise IOError(f'FDC direction mismatch, MSR {m:02x}')
                return m
        raise TimeoutError(f'FDC not ready, MSR {m:02x}')

    def fdc_command(self, cmd, max_results=16):
        """Sends command bytes, then collects result bytes until the FDC idles."""
        if list(cmd) == [0x08] and self._sense is not None:
            res, self._sense = self._sense, None
            return res
        return self._fdc_command(cmd, max_results)

    def _fdc_command(self, cmd, max_results=16):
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

    # --- on-board buffer DMA (read direction) ---

    def dma_setup_read(self, count):
        """
        Prepares an FDC-to-buffer transfer of `count` bytes: pointer reset,
        opcode F (64K x 4 addressing, /DACK length by data rate), count - 1 in
        C/D, then direction + enable. The transfer runs when the FDC raises
        DRQ. The next wait_irq does not poll before the transfer can have
        ended (one revolution of search, the bytes, the inter-sector gaps).
        """
        self._dma_setup(count, CTRL_DIR_IN)

    def dma_setup_write(self, data):
        """
        Loads `data` into the buffer (opcode A, one byte per INIT toggle from
        the start of the buffer) and prepares a buffer-to-FDC transfer of
        len(data) bytes, as dma_setup_read otherwise.
        """
        if not 0 < len(data) <= BUFFER_BYTES:
            raise ValueError('length out of range')
        self.write_buffer(data)
        self._dma_setup(len(data), 0)

    def write_buffer(self, data):
        """DMA off, pointer reset, then opcode A0 with one byte per INIT
        toggle from the start of the buffer (up to MAX_BUFFER_BYTES)."""
        if not 0 < len(data) <= MAX_BUFFER_BYTES:
            raise ValueError('length out of range')
        us = self.delay_us if self.buf_delay_us is None else self.buf_delay_us
        ops = Ops()
        self._ctrl_write_ops(ops, 0x00)
        self._cmd_ops(ops, (OP_CLEAR << 4) | 0x2)
        self._cmd_ops(ops, OP_BUF_WRITE << 4)
        self.e.run_ops(ops)
        t0 = time.monotonic()
        for off in range(0, len(data), 512):
            ops = Ops()
            for b in data[off:off + 512]:
                ops.set_data(b).frob(0, INIT)
                self.init_hi = not self.init_hi
                if us:
                    ops.delay(us)
            self.e.run_ops(ops)
        self.t_buf += time.monotonic() - t0

    def set_dram_mode(self, mode):
        """Opcode F (DRAM addressing and /DACK length) with DMA off."""
        ops = Ops()
        self._ctrl_write_ops(ops, 0x00)
        self._cmd_ops(ops, (OP_DRAM << 4) | 0x2)
        self._strobe_ops(ops, mode & 0xFF)
        self._d(ops.set_data(0x00))
        self.e.run_ops(ops)

    def _dma_setup(self, count, direction):
        if not 0 < count <= BUFFER_BYTES:
            raise ValueError('count out of range')
        n = count - 1
        mode = self.dram_mode
        if mode is None:
            mode = DRAM_64K | DACK_EXTRA.get(self.rate, 4)
        sectors = -(-count // 512)
        self._quiet = REV_S + count * BYTE_US.get(self.rate, 32) / 1e6 + sectors * GAP_S + 0.02
        ops = Ops()
        self._ctrl_write_ops(ops, 0x00)
        self._cmd_ops(ops, (OP_CLEAR << 4) | 0x2)
        self._cmd_ops(ops, (OP_DRAM << 4) | 0x2)
        self._strobe_ops(ops, mode)
        self._cmd_ops(ops, (OP_COUNT_LO << 4) | 0x2)
        self._strobe_ops(ops, n & 0xFF)
        self._cmd_ops(ops, (OP_COUNT_HI << 4) | 0x2)
        self._strobe_ops(ops, (n >> 8) & 0xFF)
        for op, val in self.pre_writes:
            if op not in PRE_WRITE_OPS:
                raise PermissionError(f'opcode {op:x} is not a register write allowed here')
            self._cmd_ops(ops, (op << 4) | 0x2)
            self._strobe_ops(ops, val)
        if self.ctrl_extra & ~CTRL_EXTRA_ALLOWED:
            raise PermissionError(f'opcode-E bits {self.ctrl_extra:02x} not allowed')
        self._ctrl_write_ops(ops, direction | CTRL_DMA | self.ctrl_extra)
        self._d(ops.set_data(0x00))
        self.e.run_ops(ops)

    def fdc_hw_reset(self):
        """
        Opcode-E bit 6 pulse: E <- 40, 1 ms, E <- 00. R173: the FDC is idle
        afterwards with no result phase, as after a hardware reset (MCS3201
        RESET clears the DOR as well). Not yet confirmed on the RESET pin.
        """
        self.e.run_ops(self._ctrl_write_ops(Ops(), 0x40).delay(1000))
        self.dma_disable()

    def dma_disable(self):
        ops = Ops()
        self._ctrl_write_ops(ops, 0x00)
        self._d(ops.set_data(0x00))
        self.e.run_ops(ops)

    def buffer_seek(self, offset):
        """Only the start of the buffer is reachable: opcode 1 resets the pointer."""
        if offset:
            raise ValueError('the 40772 buffer pointer can only be reset to 0')
        self.e.run_ops(self._cmd_ops(Ops(), (OP_CLEAR << 4) | 0x2))

    def read_buffer(self, count, fast=False, settle=0):
        """
        Reads `count` bytes from the buffer pointer: per byte one opcode-6
        command (AUTOFD toggle; DATA holds the command) and a STATUS sample
        at each INIT level, with buf_delay_us after each toggle. `fast` and
        `settle` are accepted for interface compatibility and ignored.
        """
        t0 = time.monotonic()
        us = self.delay_us if self.buf_delay_us is None else self.buf_delay_us
        out = bytearray()
        left = count
        self.e.run_ops(self._d(Ops().set_data(OP_BUF_READ << 4)))
        while left:
            n = min(left, 512)
            ops = Ops()
            order = []
            for _ in range(n):
                ops.frob(0, AUTOFD)
                if us:
                    ops.delay(us)
                order.append('h' if self.init_hi else 'l')
                ops.status()
                ops.frob(0, INIT)
                self.init_hi = not self.init_hi
                if us:
                    ops.delay(us)
                ops.status()
            r = self.e.run_ops(ops)
            out += bytes(self._byte(r[2 * i], r[2 * i + 1], order[i]) for i in range(n))
            left -= n
        self.t_buf += time.monotonic() - t0
        return bytes(out)
