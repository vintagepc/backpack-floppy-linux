#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Native parallel-port backend through Linux ppdev (/dev/parportN), with the
same interface as ppusb.Engine for the basic port ops: run(batch) and
run_ops(ops) execute SET_DATA, SET_CTRL, FROB_CTRL, GET_STATUS, GET_DATA,
GET_CTRL and DELAY_US with PC SPP register semantics (CTRL register bits
0-3 raw, hardware inverts STROBE/AUTOFD/SELIN; STATUS as read from base+1).
Other ops (block streams, loops, FDC ops) are cable firmware features and
are rejected.

STATUS bits 0-2 (reserved, EPP timeout) are masked to 0, as on the cable,
so idle values compare directly (0x78 = all status pins high).
Delays busy-wait; each ioctl adds a few microseconds.
"""

import fcntl
import os
import signal
import struct
import time

import ppusb

_IOC_WRITE, _IOC_READ = 1, 2


def _ioc(d, nr, size):
    return (d << 30) | (size << 16) | (ord('p') << 8) | nr


PPRSTATUS = _ioc(_IOC_READ, 0x81, 1)
PPRCONTROL = _ioc(_IOC_READ, 0x83, 1)
PPWCONTROL = _ioc(_IOC_WRITE, 0x84, 1)
PPRDATA = _ioc(_IOC_READ, 0x85, 1)
PPWDATA = _ioc(_IOC_WRITE, 0x86, 1)
PPCLAIM = _ioc(0, 0x8b, 0)
PPRELEASE = _ioc(0, 0x8c, 0)
PPDATADIR = _ioc(_IOC_WRITE, 0x90, 4)

# op code -> argument byte count, for the ops this backend executes
_ARGS = {
    ppusb.OP_SET_DATA: 1,
    ppusb.OP_SET_CTRL: 1,
    ppusb.OP_FROB_CTRL: 2,
    ppusb.OP_GET_STATUS: 0,
    ppusb.OP_GET_DATA: 0,
    ppusb.OP_GET_CTRL: 0,
    ppusb.OP_DELAY_US: 1,
}


class PortBusy(Exception):
    pass


class Engine:
    native = True       # no cable firmware: block ops and loops are not available

    def __init__(self, path='/dev/parport0', claim_timeout_s=5):
        self.path = path
        self.fd = os.open(path, os.O_RDWR)
        old = signal.signal(signal.SIGALRM, lambda *a: None)
        signal.alarm(claim_timeout_s)
        try:
            fcntl.ioctl(self.fd, PPCLAIM)
        except InterruptedError:
            os.close(self.fd)
            raise PortBusy(f'{path}: port claimed by another driver '
                           f'(not released within {claim_timeout_s} s)')
        finally:
            signal.alarm(0)
            signal.signal(signal.SIGALRM, old)
        fcntl.ioctl(self.fd, PPDATADIR, struct.pack('i', 0))   # data lines forward
        self.ctrl_reg = self._rd(PPRCONTROL) & 0x0F

    def close(self):
        if self.fd is not None:
            fcntl.ioctl(self.fd, PPRELEASE)
            os.close(self.fd)
            self.fd = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def ident(self):
        return None

    def _rd(self, req):
        return fcntl.ioctl(self.fd, req, b'\0')[0]

    def _wr(self, req, v):
        fcntl.ioctl(self.fd, req, struct.pack('B', v & 0xFF))

    def _set_ctrl(self, v):
        self.ctrl_reg = v & 0x0F
        self._wr(PPWCONTROL, self.ctrl_reg)

    @staticmethod
    def _delay(us):
        end = time.perf_counter_ns() + us * 1000
        while time.perf_counter_ns() < end:
            pass

    def _exec(self, stream):
        out = bytearray()
        i = 0
        while i < len(stream):
            op = stream[i]
            n = _ARGS.get(op)
            if n is None:
                raise ValueError(f'op 0x{op:02x} is not supported on a native port')
            a = stream[i + 1:i + 1 + n]
            i += 1 + n
            if op == ppusb.OP_SET_DATA:
                self._wr(PPWDATA, a[0])
            elif op == ppusb.OP_SET_CTRL:
                self._set_ctrl(a[0])
            elif op == ppusb.OP_FROB_CTRL:
                self._set_ctrl((self.ctrl_reg & ~a[0]) ^ a[1])
            elif op == ppusb.OP_GET_STATUS:
                out.append(self._rd(PPRSTATUS) & 0xF8)
            elif op == ppusb.OP_GET_DATA:
                out.append(self._rd(PPRDATA))
            elif op == ppusb.OP_GET_CTRL:
                out.append(self.ctrl_reg)
            elif op == ppusb.OP_DELAY_US:
                self._delay(a[0])
        return bytes(out)

    def run(self, batch, expect_hint=0):
        return self._exec(bytes(batch.ops))

    def run_ops(self, ops, expect_hint=0):
        return self._exec(b''.join(bytes(o) for o in ops))

    def status(self): return self.run(ppusb.Batch().status())[0]
    def ctrl(self): return self.run(ppusb.Batch().ctrl())[0]
    def set_ctrl(self, v): self.run(ppusb.Batch().set_ctrl(v))
    def set_data(self, v): self.run(ppusb.Batch().set_data(v))
