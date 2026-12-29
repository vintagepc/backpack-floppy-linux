#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Client for the Backpack cable parallel-port engine firmware (firmware/ppfw.c).

A Batch collects ops into one 64-byte bulk OUT packet. Executing it returns
the op output bytes; the firmware trailer is checked and stripped. Register
values follow PC SPP semantics (see firmware/ppfw.c).
"""

try:
    import usb.core
    import usb.util
except ImportError:         # native-port tools (ppnative) run without pyusb
    usb = None

VID = 0x0AC9
PID = 0x0000
EP_OUT = 0x02
EP_IN = 0x82
PKT = 64

OP_NOP = 0x00
OP_SET_DATA = 0x01
OP_SET_CTRL = 0x02
OP_FROB_CTRL = 0x03
OP_GET_STATUS = 0x04
OP_GET_DATA = 0x05
OP_GET_CTRL = 0x06
OP_DELAY_US = 0x07
OP_SET_LED = 0x08
OP_PEEK = 0x09
OP_POKE = 0x0A
OP_LOOP = 0x0B
OP_FROB_STATUS = 0x0C
OP_FROB_DATA = 0x0D
OP_BUSMODE = 0x0E
OP_NIB_READ = 0x10
OP_BYTE_READ = 0x11
OP_WRITE_STREAM = 0x12
OP_FDC50772 = 0x13
OP_P50_READ = 0x14
OP_ID = 0x7F

TRAILER_MAGIC = 0x5A
STATUS_TEXT = {0: 'ok', 1: 'bad opcode', 2: 'truncated', 3: 'refused',
               4: 'nested loop', 5: 'bad argument', 6: 'timeout',
               7: 'FDC phase error'}

PACK_60772 = 0
PACK_50772 = 1
SRC_PINS = 0
SRC_GPIF = 1


class Stream:
    """A WRITE_STREAM op: header plus data that may span packets."""

    def __init__(self, data, mask, val, settle=0):
        n = len(data)
        if not 0 < n <= 0xFFFF:
            raise ValueError('stream length out of range')
        self.header = bytes([OP_WRITE_STREAM, n & 0xFF, n >> 8, mask, val, settle])
        self.data = bytes(data)


FDC_WAIT_IRQ = 0x01
FDC_CMD_ONLY = 0x02


def fdc50772_op(cmd, flags=0, timeout_ms=3000, settle=4):
    cmd = bytes(cmd)
    return bytes([OP_FDC50772, settle, flags, timeout_ms & 0xFF, timeout_ms >> 8, len(cmd)]) + cmd


def nib_read_op(n, m1, v1, m2, v2, pack, settle=0):
    return bytes([OP_NIB_READ, n & 0xFF, n >> 8, m1, v1, m2, v2, pack, settle])


def byte_read_op(n, m1, v1, m2, v2, src=SRC_PINS, settle=0):
    return bytes([OP_BYTE_READ, n & 0xFF, n >> 8, m1, v1, m2, v2, src, settle])

# PC control register bits
STROBE = 0x01
AUTOFD = 0x02
INIT = 0x04
SELIN = 0x08
DIR = 0x20


class EngineError(IOError):
    pass


class Batch:
    """Ops for one bulk OUT packet. Byte 0 (sequence number) is added on send."""

    def __init__(self):
        self.ops = bytearray()

    def _add(self, *b):
        if len(self.ops) + len(b) > PKT - 1:
            raise OverflowError('batch exceeds one packet')
        self.ops += bytes(b)
        return self

    def set_data(self, v): return self._add(OP_SET_DATA, v & 0xFF)
    def set_ctrl(self, v): return self._add(OP_SET_CTRL, v & 0xFF)
    def frob(self, mask, val): return self._add(OP_FROB_CTRL, mask, val)
    def status(self): return self._add(OP_GET_STATUS)
    def data(self): return self._add(OP_GET_DATA)
    def ctrl(self): return self._add(OP_GET_CTRL)
    def delay(self, us): return self._add(OP_DELAY_US, min(us, 255))
    def led(self, on): return self._add(OP_SET_LED, 1 if on else 0)
    def peek(self, addr): return self._add(OP_PEEK, addr >> 8, addr & 0xFF)
    def poke(self, addr, v): return self._add(OP_POKE, addr >> 8, addr & 0xFF, v)
    def frob_status(self, mask, val): return self._add(OP_FROB_STATUS, mask, val)
    def frob_data(self, mask, val): return self._add(OP_FROB_DATA, mask, val)
    def ident(self): return self._add(OP_ID)

    def loop(self, count, body):
        """Repeats body (a Batch without loops) count times on the device."""
        if not 0 < count <= 0xFFFF:
            raise ValueError('loop count out of range')
        return self._add(OP_LOOP, count & 0xFF, count >> 8, len(body.ops), *body.ops)

    def __len__(self):
        return len(self.ops)


class Engine:
    def __init__(self, dev=None, timeout_ms=2000):
        if usb is None:
            raise EngineError('pyusb is not installed')
        self.dev = dev or usb.core.find(idVendor=VID, idProduct=PID)
        if self.dev is None:
            raise EngineError('cable not found')
        self.timeout = timeout_ms
        self.seq = 0
        self.packets_out = 0
        self.packets_in = 0
        if self.dev.is_kernel_driver_active(0):
            self.dev.detach_kernel_driver(0)
        try:
            self.dev.set_configuration(1)
        except usb.core.USBError:
            pass
        usb.util.claim_interface(self.dev, 0)
        self.dev.set_interface_altsetting(interface=0, alternate_setting=1)
        # SET_INTERFACE does not resynchronise the EZ-USB core's data toggles;
        # CLEAR_FEATURE(ENDPOINT_HALT) resets them on both sides.
        self.dev.clear_halt(EP_OUT)
        self.dev.clear_halt(EP_IN)
        self.drain()

    def drain(self):
        """Discards any stale IN data."""
        while True:
            try:
                self.dev.read(EP_IN, PKT, timeout=50)
            except usb.core.USBTimeoutError:
                return

    def _read_response(self, expect_hint=0):
        resp = bytearray()
        size = max(4096, ((expect_hint + 3 + PKT) // PKT) * PKT)
        timeout = self.timeout + expect_hint // 16
        while True:
            chunk = bytes(self.dev.read(EP_IN, size, timeout=timeout))
            self.packets_in += (len(chunk) + PKT - 1) // PKT or 1
            resp += chunk
            # A transfer shorter than requested ended on a short packet or ZLP.
            if len(chunk) < size:
                break
        if len(resp) < 3 or resp[-3] != TRAILER_MAGIC:
            raise EngineError(f'bad trailer: {resp[-8:].hex()}')
        if resp[-2] != self.seq:
            raise EngineError(f'sequence mismatch: sent {self.seq}, got {resp[-2]}')
        if resp[-1] != 0:
            raise EngineError(f'firmware status {resp[-1]} '
                              f'({STATUS_TEXT.get(resp[-1], "?")})')
        return bytes(resp[:-3])

    def run_frames(self, body, expect_hint=0):
        """
        Sends one batch. body is laid out so that byte 63 - 1 ends the first
        packet (sequence byte prepended) and every following 64 bytes form a
        continuation packet.
        """
        self.seq = (self.seq + 1) & 0xFF
        first = bytes([self.seq]) + bytes(body[:PKT - 1])
        self.dev.write(EP_OUT, first, timeout=self.timeout)
        rest = bytes(body[PKT - 1:])
        if rest:
            self.dev.write(EP_OUT, rest, timeout=self.timeout + len(rest) // 8)
        self.packets_out += 1 + (len(rest) + PKT - 1) // PKT
        return self._read_response(expect_hint)

    def run(self, batch, expect_hint=0):
        return self.run_frames(bytes(batch.ops), expect_hint)

    def run_ops(self, ops, expect_hint=0):
        """
        Executes encoded ops (bytes) and Stream items. Ordinary ops never
        cross a packet boundary. A Stream starts a new
        batch; its data may span packets, and ordinary ops may follow it in
        the remainder of its last packet.
        """
        out = bytearray()
        body = bytearray()

        def frame_room():
            used = len(body) + 1             # + sequence byte
            return PKT - (used % PKT) if used % PKT else 0

        def flush():
            nonlocal body
            if body:
                out.extend(self.run_frames(body, expect_hint))
            body = bytearray()

        for op in ops:
            if isinstance(op, Stream):
                flush()
                body += op.header + op.data
                continue
            if len(op) > frame_room():
                flush()
            body += op
        flush()
        return bytes(out)

    # Single-op conveniences for interactive use.
    def ident(self):
        r = self.run(Batch().ident())
        if r[:4] != b'BPPE':
            raise EngineError(f'unexpected ID {r.hex()}')
        return r[4], r[5]

    def status(self): return self.run(Batch().status())[0]
    def ctrl(self): return self.run(Batch().ctrl())[0]
    def set_ctrl(self, v): self.run(Batch().set_ctrl(v))
    def set_data(self, v): self.run(Batch().set_data(v))
    def peek(self, addr): return self.run(Batch().peek(addr))[0]
    def led(self, on): self.run(Batch().led(on))


def fmt_status(s):
    names = [(0x80, 'BUSY#'), (0x40, 'ACK'), (0x20, 'PE'), (0x10, 'SEL'), (0x08, 'ERR')]
    return f'{s:02x} [' + ' '.join(n for b, n in names if s & b) + ']'


if __name__ == '__main__':
    e = Engine()
    print('firmware %d.%d' % e.ident())
    print('ctrl', hex(e.ctrl()), 'status', fmt_status(e.status()))
    for name, a in (('IFCONFIG', 0x784A), ('PORTACFG', 0x7F93), ('PORTCCFG', 0x7F95),
                    ('PORTCCF2', 0x784C), ('READY', 0x7838), ('OEB', 0x7F9D),
                    ('OEC', 0x7F9E), ('PINSC', 0x7F9B), ('PINSA', 0x7F99)):
        print(f'{name:9s} {e.peek(a):02x}')
