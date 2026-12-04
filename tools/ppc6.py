#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Micro Solutions 60772 (Backpack Series 6) protocol over the USB cable engine,
plus an ATAPI smoke test: IDENTIFY PACKET DEVICE, TEST UNIT READY, READ(10).

Protocol semantics follow Linux drivers/block/paride/ppc6lnx.c (GPL-2.0,
Micro Solutions 2001), SPP nibble mode (UNI) and PS/2 byte mode (BI).
"""

import argparse
import struct
import sys
import time

import ppusb
from ppusb import STROBE, AUTOFD, INIT, SELIN, DIR

# 60772 command byte fields
ACCESS_REG = 0x00
ACCESS_PORT = 0x40
ACCESS_READ = 0x00
ACCESS_WRITE = 0x20
CMD_PREFIX_SET = 0xE0
CMD_PREFIX_RESET = 0xC0
PREFIX_IO16 = 0x01
PREFIX_BLK = 0x08

REG_STATUS = 0x00
REG_VERSION = 0x01
REG_RAMSIZE = 0x03
REG_BLKSIZE = 0x08
RAMSIZE_128K = 0x02

MODE_UNI = 1   # PPCMODE_UNI_FW
MODE_BI = 3    # PPCMODE_BI_FW

# ATA register indices (command block; control block = reg | 8)
ATA_DATA, ATA_ERR, ATA_NSECT, ATA_LBAL, ATA_LBAM, ATA_LBAH, ATA_DEV, ATA_STATUS = range(8)
ATA_CMD = ATA_STATUS
ATA_ALTSTATUS = 6 | 8
ATA_DEVCTL = 6 | 8

ATA_BSY, ATA_DRDY, ATA_DRQ, ATA_ERR_BIT = 0x80, 0x40, 0x08, 0x01


class Ops(list):
    """Encoded engine ops; each list element is one op (never split)."""

    def _a(self, *b):
        self.append(bytes(b))
        return self

    def set_data(self, v): return self._a(ppusb.OP_SET_DATA, v & 0xFF)
    def set_ctrl(self, v): return self._a(ppusb.OP_SET_CTRL, v & 0xFF)
    def frob(self, m, v): return self._a(ppusb.OP_FROB_CTRL, m, v)
    def status(self): return self._a(ppusb.OP_GET_STATUS)
    def frob_status(self, m, v): return self._a(ppusb.OP_FROB_STATUS, m, v)
    def frob_data(self, m, v): return self._a(ppusb.OP_FROB_DATA, m, v)

    def loop(self, count, body):
        raw = b''.join(body)
        while count:
            n = min(count, 0xFFFF)
            self.append(bytes([ppusb.OP_LOOP, n & 0xFF, n >> 8, len(raw)]) + raw)
            count -= n
        return self


def decode_nibbles(raw):
    """Assembles 60772 nibble-mode bytes from (S1, S2) status pairs."""
    out = bytearray(len(raw) // 2)
    for i in range(len(out)):
        s1, s2 = raw[2 * i], raw[2 * i + 1]
        out[i] = ((s1 & 0x80) >> 1) | ((s1 & 0x38) >> 3) | (s2 & 0xB8)
    return bytes(out)


class PPC6:
    def __init__(self, engine, unit=0, mode=MODE_UNI, fast=True, src=ppusb.SRC_PINS,
                 settle=2):
        self.fast = fast          # use firmware block ops (Layer B)
        self.settle = settle      # block-op strobe-to-sample delay, ~0.5 us units
        self.src = src            # BI-mode data sampling: pins or GPIF read
        self.e = engine
        self.unit = unit
        self.mode = mode
        self.org_ctrl = None
        self.org_data = None

    # --- op builders (append to an Ops list) ---

    def _cmd(self, ops, cmd):
        return ops.set_data(cmd).frob(0, AUTOFD)

    def _wr(self, ops, v):
        return ops.set_data(v).frob(0, INIT)

    def _rd(self, ops):
        """Appends one data-byte read; output is 2 status bytes (UNI) or 1 data byte (BI)."""
        if self.mode == MODE_UNI:
            return ops.frob_status(STROBE, INIT).frob_status(STROBE, STROBE)
        ops.frob(DIR, DIR)
        ops.frob_data(STROBE, STROBE | INIT)  # STROBE set, INIT toggled, read data
        ops.frob(STROBE, 0)
        return ops.frob(DIR, 0)

    def _decode(self, raw):
        return decode_nibbles(raw) if self.mode == MODE_UNI else raw

    # --- transactions ---

    def select(self):
        st = self.e.run(ppusb.Batch().status().ctrl().data())
        org_ctrl = st[1] & 0x5F
        org_data = st[2]
        self.org_ctrl, self.org_data = org_ctrl, org_data
        i = self.mode & 0x0C or ((self.mode & 2) | 1)
        j = ((i & 0x08) << 4) | ((i & 0x07) << 3)

        ops = Ops()
        ctrl = org_ctrl | SELIN
        ops.set_ctrl(ctrl)
        if org_data == ord('b'):
            ops.set_data(ord('x'))
        for v in (ord('b'), ord('p'), self.unit, ~self.unit & 0xFF):
            ops.set_data(v)
        ctrl &= ~SELIN
        ops.set_ctrl(ctrl)
        ctrl = (ctrl & 0x10) | INIT
        ops.set_ctrl(ctrl)
        ops.set_data(i)
        ctrl |= SELIN
        ops.set_ctrl(ctrl)
        ctrl |= AUTOFD
        ops.set_ctrl(ctrl).status()
        ctrl &= ~AUTOFD
        ops.set_ctrl(ctrl).status()
        k1, k2 = self.e.run_ops(ops)
        k1 &= 0xB8
        k2 = (k2 & 0xB8) ^ 0xB8
        self.last_select = (j, k1, k2)
        if k1 == j and k2 == j:
            ctrl &= ~(SELIN | INIT) if (i & 4) else ~SELIN
            self.e.run_ops(Ops().set_ctrl(ctrl & 0xFF))
            return True
        self.e.run_ops(Ops().set_ctrl(org_ctrl).set_data(org_data))
        return False

    def deselect(self):
        ops = Ops()
        if self.mode & 4:
            ops.frob(INIT, INIT)
        else:
            ops.frob(SELIN, SELIN)
        ops.set_data(self.org_data)
        ops.set_ctrl(self.org_ctrl | SELIN)
        ops.set_ctrl(self.org_ctrl)
        self.e.run_ops(ops)

    def write_reg(self, reg, val, space=ACCESS_REG):
        ops = Ops()
        self._cmd(ops, space | ACCESS_WRITE | reg)
        self._wr(ops, val)
        self.e.run_ops(ops)

    def read_reg(self, reg, space=ACCESS_REG):
        ops = Ops()
        self._cmd(ops, space | ACCESS_READ | reg)
        self._rd(ops)
        return self._decode(self.e.run_ops(ops))[0]

    def read_port(self, reg):
        return self.read_reg(reg, ACCESS_PORT)

    def write_port(self, reg, val):
        self.write_reg(reg, val, ACCESS_PORT)

    def wr_extout(self, v):
        self.write_reg(REG_VERSION, (v & 3) << 6)

    def open(self):
        if not self.select():
            return False
        self.write_reg(REG_RAMSIZE, RAMSIZE_128K)
        self.version = self.read_reg(REG_VERSION)
        return True

    def connect(self):
        ok = self.open()
        if ok:
            self.wr_extout(3)
        return ok

    def disconnect(self):
        self.wr_extout(0)
        self.deselect()

    def read_block(self, n):
        ops = Ops()
        self._cmd(ops, REG_BLKSIZE | ACCESS_REG | ACCESS_WRITE)
        for b in (n & 0xFF, (n >> 8) & 0xFF, 0):
            self._wr(ops, b)
        self._cmd(ops, CMD_PREFIX_SET | PREFIX_IO16 | PREFIX_BLK)
        self._cmd(ops, ATA_DATA | ACCESS_PORT | ACCESS_READ)
        if not self.fast:
            body = Ops()
            self._rd(body)
            ops.loop(n, body)
            self._cmd(ops, CMD_PREFIX_RESET | PREFIX_IO16 | PREFIX_BLK)
            return self._decode(self.e.run_ops(ops, 2 * n))
        if self.mode == MODE_UNI:
            ops.append(ppusb.nib_read_op(n, STROBE, INIT, STROBE, STROBE, ppusb.PACK_60772,
                                         self.settle))
        else:
            ops.frob(DIR, DIR)
            ops.append(ppusb.byte_read_op(n, STROBE, STROBE | INIT, STROBE, 0, self.src,
                                          self.settle))
            ops.frob(DIR, 0)
        self._cmd(ops, CMD_PREFIX_RESET | PREFIX_IO16 | PREFIX_BLK)
        return self.e.run_ops(ops, n)

    def write_block(self, data):
        n = len(data)
        ops = Ops()
        self._cmd(ops, REG_BLKSIZE | ACCESS_REG | ACCESS_WRITE)
        for b in (n & 0xFF, (n >> 8) & 0xFF, 0):
            self._wr(ops, b)
        self._cmd(ops, CMD_PREFIX_SET | PREFIX_IO16 | PREFIX_BLK)
        self._cmd(ops, ATA_DATA | ACCESS_PORT | ACCESS_WRITE)
        if self.fast:
            ops.append(ppusb.Stream(data, 0, INIT))
        else:
            for b in data:
                self._wr(ops, b)
        self._cmd(ops, CMD_PREFIX_RESET | PREFIX_IO16 | PREFIX_BLK)
        self.e.run_ops(ops)


class ATAPI:
    def __init__(self, pp, dev_sel=0xA0):
        self.pp = pp
        self.dev_sel = dev_sel

    def status(self):
        return self.pp.read_port(ATA_STATUS)

    def wait(self, mask, value, timeout=10.0):
        t0 = time.monotonic()
        while True:
            s = self.pp.read_port(ATA_ALTSTATUS)
            if (s & mask) == value:
                return s
            if time.monotonic() - t0 > timeout:
                raise TimeoutError(f'ATA status {s:02x} (mask {mask:02x} want {value:02x})')
            time.sleep(0.005)

    def select_device(self):
        self.pp.write_port(ATA_DEV, self.dev_sel)
        time.sleep(0.001)

    def identify_packet(self):
        self.select_device()
        self.wait(ATA_BSY, 0)
        self.pp.write_port(ATA_CMD, 0xA1)
        s = self.wait(ATA_BSY, 0)
        if s & ATA_ERR_BIT:
            raise IOError(f'IDENTIFY PACKET error, status {s:02x} err {self.pp.read_port(ATA_ERR):02x}')
        if not s & ATA_DRQ:
            raise IOError(f'IDENTIFY PACKET: no DRQ, status {s:02x}')
        data = self.pp.read_block(512)
        self.status()
        return data

    def packet(self, cdb, xfer_len=0, timeout=20.0):
        """PIO PACKET command; returns (data, status, error)."""
        cdb = bytes(cdb).ljust(12, b'\0')
        self.select_device()
        self.wait(ATA_BSY | ATA_DRQ, 0)
        self.pp.write_port(ATA_ERR, 0)                 # features: PIO
        self.pp.write_port(ATA_LBAM, xfer_len & 0xFF)  # byte count limit
        self.pp.write_port(ATA_LBAH, (xfer_len >> 8) & 0xFF)
        self.pp.write_port(ATA_CMD, 0xA0)
        self.wait(ATA_BSY | ATA_DRQ, ATA_DRQ)
        self.pp.write_block(cdb)
        data = bytearray()
        t0 = time.monotonic()
        while True:
            s = self.wait(ATA_BSY, 0, timeout)
            if s & ATA_DRQ:
                n = self.pp.read_port(ATA_LBAM) | (self.pp.read_port(ATA_LBAH) << 8)
                data += self.pp.read_block(n)
                continue
            break
        s = self.status()
        err = self.pp.read_port(ATA_ERR) if s & ATA_ERR_BIT else 0
        return bytes(data), s, err

    def request_sense(self):
        data, s, err = self.packet([0x03, 0, 0, 0, 18, 0], 18)
        return data

    def test_unit_ready(self):
        return self.packet([0x00])

    def read10(self, lba, count=1, block=2048):
        cdb = struct.pack('>BBIBHB', 0x28, 0, lba, 0, count, 0)
        return self.packet(cdb, block * count)


def ata_string(words, a, b):
    raw = b''.join(struct.pack('>H', w) for w in words[a:b])
    return raw.decode('ascii', 'replace').strip()


def main():
    ap = argparse.ArgumentParser(description='60772 / ATAPI smoke test over the USB cable')
    ap.add_argument('--unit', type=int, default=0)
    ap.add_argument('--mode', choices=('uni', 'bi'), default='uni')
    ap.add_argument('--dev', type=lambda s: int(s, 0), default=0xA0, help='ATA device select byte')
    ap.add_argument('--iso', help='reference ISO image for comparison')
    ap.add_argument('--lba', type=int, default=16)
    ap.add_argument('--select-only', action='store_true')
    args = ap.parse_args()

    e = ppusb.Engine()
    print('engine firmware %d.%d' % e.ident())
    pp = PPC6(e, unit=args.unit, mode=MODE_UNI if args.mode == 'uni' else MODE_BI)

    if not pp.connect():
        j, k1, k2 = pp.last_select
        print(f'select failed: expected {j:02x}, got {k1:02x} / {k2:02x} (inverted phase)')
        return 1
    print(f'connected, REG_VERSION = {pp.version:02x}')
    try:
        if args.select_only:
            return 0
        print('ATA status', hex(pp.read_port(ATA_STATUS)))
        at = ATAPI(pp, args.dev)
        t0 = time.monotonic()
        ident = at.identify_packet()
        dt = time.monotonic() - t0
        w = struct.unpack('<256H', ident)
        print(f'IDENTIFY PACKET ({dt:.2f} s): model "{ata_string(w, 27, 47)}" '
              f'fw "{ata_string(w, 23, 27)}" serial "{ata_string(w, 10, 20)}"')
        for attempt in range(5):
            _, s, err = at.test_unit_ready()
            print(f'TEST UNIT READY: status {s:02x} error {err:02x}')
            if not s & ATA_ERR_BIT:
                break
            sense = at.request_sense()
            print('  sense', sense.hex())
            time.sleep(1)
        t0 = time.monotonic()
        data, s, err = at.read10(args.lba)
        dt = time.monotonic() - t0
        print(f'READ(10) lba {args.lba}: {len(data)} bytes, status {s:02x}, '
              f'{dt:.2f} s ({len(data) / dt / 1024:.1f} KiB/s)')
        print('  ', data[:48])
        if args.iso:
            with open(args.iso, 'rb') as f:
                f.seek(args.lba * 2048)
                ref = f.read(2048)
            print('MATCH' if data == ref else 'MISMATCH')
            if data != ref:
                diff = [i for i in range(min(len(ref), len(data))) if ref[i] != data[i]]
                print(f'  {len(diff)} differing bytes, first at {diff[:8]}')
                return 2
    finally:
        pp.disconnect()
    return 0


if __name__ == '__main__':
    sys.exit(main())
