#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Backpack connect-handshake probe: runs the select handshakes documented in
GPL and reference sources at a target select code and at negative-control
codes, and reports every STATUS value sampled.

Handshakes (raw PC CTRL register values). STROBE is asserted only by the
rel-strobe*, wr-* and sel-* sequences, for use with no printer on the
passthrough:
  necpack  50772 connect (protocol-50772.md): CTRL 04, DATA=code,
           CTRL 0C 04 0C 0E [S] 0C [S].
  bpck     Backpack IDE adapter probe (Linux paride bpck.c): baseline
           CTRL 04 0E 0C [S]; DATA=~code, CTRL 04, DATA=code,
           CTRL 0C 04 0C 0E [S] 0C [S]. A unit is present when a sample
           differs from the baseline, not by a fixed echo pattern.
  ppc6     60772 select (Linux paride ppc6lnx.c, nibble mode): CTRL 0C,
           DATA 'b' 'p' code ~code, CTRL 04, DATA=01, CTRL 0C 0E [S] 0C [S].
           No register access follows (ppc6.py would write REG_RAMSIZE).
  blind    necpack sequence without relying on the echo, then CTRL 04 and
           50772 nibble reads (SetPort + two INIT toggles) of registers
           0x00, 0x0B, 0x44, 0x47, then the 50772 disconnect. Tests a unit
           that connects without echoing on the status lines.
  trace    necpack sequence, then CTRL 04, with STATUS sampled after every
           step at each --trace-at time (us after the step; default 0 50 500
           5000). No other per-step delay. Locates the response in time.
  rel-*    Release candidates: necpack select, CTRL 04 [conn], then
           rel-none     no release step (control: the unit stays active)
           rel-disc     50772 disconnect: SetPort(0), CTRL 0C, CTRL 04
           rel-wrong    necpack sequence with the complement code (~code)
           rel-init     INIT low for 100 us (CTRL 00), then CTRL 04
           rel-selin    DATA 00, SELIN pulse (CTRL 0C, 04)
           rel-initlong INIT low for 10 ms (CTRL 00), then CTRL 04
           rel-code0    necpack sequence with code 0, then CTRL 04
           rel-code255  necpack sequence with code 255, then CTRL 04
           rel-all      CTRL 0A (SELIN, AUTOFD, INIT asserted) 100 us, CTRL 04
           rel-strobe   SetPort(0), CTRL 04, DATA 00, STROBE 100 us (CTRL 05),
                        CTRL 04
           rel-strobe-sel  SetPort(0), CTRL 0C, DATA 00, STROBE 100 us
                        (CTRL 0D), CTRL 0C, 04
           sampled after every release step and 5 ms later [wait].
           The STROBE candidates first select register 0 (SetPort(0), the
           50772 park address), so a strobe that writes hits that register.
  sel-search  40772 select variants, each run as 'ss-PRE-CORE': PRE =
           none, init1/init50 (INIT low 1/50 ms, 100 ms wait), sel0c (CTRL 0C
           10 ms), strel (STROBE release first); CORE = nec (50772/40772A
           select), bpck (complement preset), twice, cpl (complement select
           first), rep3 (three SELIN pulses), afd2/p3/p4 (2/3/4 AUTOFD pulses
           with the code),
           selin (SELIN pulses only), init (INIT pulses with the code),
           ppc6. Then reads of --ss-regs (default 0x44 0x47) [rNNq/1/2] and the
           STROBE release [x]. No FDC or register writes.
  readmap  necpack select, CTRL 04, then for each --regs register:
           SetPort(reg) [p] and four INIT toggles [1]-[4].
  echomap  necpack select, CTRL 04, then for each --echo value v:
           DATA v, CTRL 0C [s], CTRL 04 [r].
  wr-*     Write test, 40772: necpack select, read 0x44 [rb], write DOR
           (0x42) = 0x0C, read 0x44 again [ra], then release [x]. A read is
           SetPort(0x44) [q] and two INIT toggles [1] [2]; with the FDC out
           of reset MSR 0x80 reads c0 with INIT high and 80 with INIT low
           (nibble on STATUS[6:3]).
           wr-patent  DATA 0C, STROBE pulse, DATA 42, AUTOFD toggle
                      (patent US 5,335,338 write routine)
           wr-50772   SetPort(0x42), DATA 0C, STROBE set, INIT toggle,
                      STROBE clear (50772 WritePort), INIT toggled back
           wr-strobe  SetPort(0x42), DATA 0C, STROBE pulse
           wr-selin   DATA 0C, SELIN pulse, DATA 42, AUTOFD toggle
                      (patent order, SELIN as the data strobe)
           wr-selin-a SetPort(0x42), DATA 0C, SELIN pulse
           wr-ops     Opcode search, one session: for each --ops nibble n,
                      DATA 0C, SELIN pulse, DATA n2 (opcode n, peripheral
                      address 2 = DOR), AUTOFD toggle [w], read 0x44 [r].
                      Opcode 4 is the read command (0x4n reads the FDC), so
                      the patent's separate output command needs another
                      opcode. Default: all except 4.
           wr-ops-stb As wr-ops with STROBE as the data strobe, held over the
                      command: DATA 0C, STROBE set, DATA n2, AUTOFD toggle,
                      STROBE clear (deselects), then a new select and the
                      0x44 read. Shows a write only if select does not reset
                      the FDC.
           wr-ops-sel As wr-ops with SELIN held over the command:
                      DATA 0C, SELIN set, DATA n2, AUTOFD toggle, SELIN clear.
           wr-ops-init As wr-ops with INIT as the data strobe after the
                      command: DATA n2, AUTOFD toggle [c], DATA 0C, two INIT
                      toggles [i1] [i2].
           wr-ops-inlo As wr-ops with INIT low held over the command:
                      DATA 0C, INIT low [l], DATA n2, AUTOFD toggle [c],
                      INIT high [h].
           With STROBE or SELIN held, opcode 4 (--ops 4) is a write
           candidate: the 50772 marks a write by STROBE asserted.
           --clear-op N issues opcode N the same way before every tried
                      opcode [k rows].
  fdc-sense FDC access with the opcode-8 write (command 0x8n, data byte, one
           INIT edge = one /IOW to register n). Reads: command 0x4n, then
           STATUS at both INIT levels (h = high nibble, l = low nibble; the
           byte is shown as '= xx'). Sequence: MSR [m], DOR 08 (reset) [dor0],
           DOR 0C [dor1], 5 ms, MSR [m]; then four times: Sense Interrupt
           Status (0x08 to the FIFO) [s], MSR [m], FIFO [a] (ST0), MSR [n],
           FIFO [b] (PCN), MSR [e]; release.
  buf-rt   DRAM buffer round trip (no drive needed). For each --buf-ops
           read opcode R: clear (0x12) [k], buffer write command
           (--buf-wop, default A, low nibble --buf-nib) [w], the bytes
           12 34 56 78 9A BC DE F0 on DATA with one INIT edge each [wd],
           optional clear [c] (--buf-clear), command R [r], then 16 INIT
           edges, sampled after each. The H row lists the nibble and the INIT
           level (h/l) of every read sample: a read-back shows the pattern
           nibbles 1 2 3 4 ... in order. Opcodes 8 and 9 are excluded (FDC
           write, DMA to the FDC).
  buf-r6, buf-r67, buf-r6n
           Buffer read-back stepping (after buf-rt showed opcode 6 returning
           the first written byte, INIT selecting the nibble). Clear, buffer
           write of the pattern as in buf-rt (--buf-wop, --buf-nib,
           --buf-clear), then ten read commands, each sampled at both INIT
           levels and shown as '= xx':
             buf-r6   0x60 ten times (does each command advance?)
             buf-r67  0x60, then 0x70 nine times
             buf-r6n  0x60, 0x61 ... 0x69 (low nibble = byte index?)
           A pattern read-back shows 12 34 56 78 9a bc de f0.
  int-scan Internal-register scan for the EEPROM path (run with the analyzer
           on the 93C46 CS/SK/DI/DO). For each --int-nibs n: command 0x2n,
           sample, one INIT edge, sample; then the same for 0x3n. DATA keeps
           the command byte, so an INIT edge never presents new data. Each
           pair is shown as '= xx' (h = high nibble, l = low nibble). Stop at
           the first step that moves CS or SK. --int-ops selects the
           opcodes (0, 2, 3, C-F; default 2 3); --int-noedge issues the
           command and takes one sample, with no INIT edge at all.
           --int-probe (only with --int-nibs 0) adds DATA 01 for 200 us, then
           00 [p], after the select and after every command: an SK pulse with
           CS low if the EEPROM pass-through is on (SK = D0, DI = D1, CS = D2).
  ee-map   EEPROM pin map (analyzer on the 93C46 CS/SK/DI/DO and DATA D0-D7).
           After the select: DATA 00 [z], then for each bit b: DATA 1<<b
           [db], 200 us, DATA 00 [z], 200 us. No AUTOFD or INIT edge. Only one
           DATA bit is ever high, so no EEPROM instruction can start (an
           instruction needs CS high during an SK rising edge).
           --ee-op N first issues command 0xN0 with one INIT edge [eN]
           (candidate EEPROM-mode enable), then the walk.
  ee-read  READ-only 93C46 access. After the select: command 0xE0, DATA 0x20,
           one INIT edge [en] (register bit 5: SK = D0, DI = D1, CS = D2 follow
           DATA), then for each --ee-words address A
           (default 0): CS high, start bit 1, opcode 10, A5-A0, a sample
           after the address [wAAa] (DO dummy 0), and 16 data clocks with a
           sample after each SK rising edge [0-f], CS low. No AUTOFD or INIT
           edge during a frame. The line under each word shows, for every
           STATUS bit 3-7, its level at [a] and the 16 bits it carried; the
           DO return line (STATUS bit 4) is the bit with 0 at [a]. Ends with
           command 0xE0, DATA 0x00, one INIT edge [dis] (pins released).
  ee-exit  Search for the command that leaves EEPROM mode (analyzer on SK).
           For each --exit-ops opcode X (default 0 1 2 3 5 C D E): command
           0xE0 + INIT edge [eX], DATA 00/01/00 [on] (SK pulse expected),
           command 0xX0 + INIT edge [xX0] (no INIT edge with --int-noedge),
           DATA 00/01/00 [off]. The X whose [off] probe shows no SK pulse
           leaves the mode. --exit-nib 8 uses command X8 instead of X0 (D3
           set, D0-D2 still low); F is allowed in --exit-ops for that case.
           Opcodes 4 and 6-B are excluded (FDC access, DMA/buffer).
  ee-reg   Opcode E (--reg-op, or F) as an internal-register write, by analogy
           with opcode 8: for each --reg-vals v (default E0 00 08 00 10 00 20
           00 40 00 80 00): command 0xE0, DATA v, one INIT edge [wv], then
           an SK probe [p] (DATA 00/01/00). The probes show after which
           values the EEPROM pass-through is on. All values keep D0-D2 low.
  dma-tc   Transfer-count test (analyzer on the DRAM: count nOE falls, two
           per byte). Register E0 <- 00 [eoff], clear 0x12 [k], command
           0x<tc-op><tc-nib> (default D2) with --tc-bytes (default 00)
           written one per INIT edge [tc], command 0xE<tc-enib> (default E2)
           with DATA --tc-start (default E2) and one INIT edge [go] (starts
           the buffer -> FDC train), --tc-wait ms [w], E0 <- 00 [eoff], clear
           [k], release. --tc-bytes with no values skips the count write.
           --tc-wr CMD=V[,V] ... replaces the count write with a list of
           register writes (opcodes 2, 3, A, B, C, D, F), e.g. c2=10 d2=00.
           Count: C = low byte, D = high byte (R153).
           Power-up train: 65,534 bytes; after D2 <- D2: 54,015 (0xD2FF).
  sel-*    STROBE-based select candidates at the target code, each followed
           by a read of 0x44 [q] (shows a select without a status echo) and
           the release [x]:
           sel-stb      CTRL 04, DATA code, STROBE pulse, AUTOFD toggle
           sel-nec-stb  CTRL 04, DATA code, STROBE pulse, then the necpack
                        steps 0C 04 0C 0E 0C 04
           sel-sin-stb  CTRL 04, DATA code, CTRL 0C, STROBE with SELIN (0D),
                        0C 0E 0C 04
           sel-cmp-stb  DATA ~code + STROBE pulse, DATA code + STROBE pulse,
                        then 0C 04 0C 0E 0C 04
           sel-stb-afd  DATA code, STROBE and AUTOFD together (CTRL 07), 04
           A STROBE pulse sets CTRL bit 0 for 100 us, other lines unchanged;
           in the write tests no other control edge occurs between the
           write steps and the reads. The release is
           SetPort(0), CTRL 04, DATA 00, STROBE pulse (as rel-strobe).

--range LO HI runs the handshakes at every code in the range (no negative
controls); --quiet prints only attempts with a status change.

Every attempt ends with an [end] sample after the port is restored; a unit
still active then reads differently from an unpowered one (78).

Backends: the USB cable engine (default) or a native port through ppdev
(--port /dev/parportN, ppnative.py). --static CTRL DATA holds the given
register values until Enter is pressed, for level measurements (e.g.
--static 0x04 0xff: STROBE, AUTOFD, INIT, SELIN and D0-D7 all high).

Register writes: wr-* write DOR only (0x0C to 0x42). The release STROBE
pulse is issued with register 0 latched. The EEPROM register (0x06) is never
addressed. Apart from these, no register write is issued:
DATA carries select codes, their complements, echo-map values, the ppc6
signature and mode byte, and register addresses latched by an AUTOFD toggle
(port select, no data strobe). The port is restored to its saved CTRL/DATA
after every attempt.
"""

import argparse
import sys

import ppusb
from bp50772 import Ops, TINY_DELAY_US
from ppusb import STROBE, AUTOFD, INIT, SELIN

BLIND_REGS = (0x00, 0x0B, 0x44, 0x47)
TRACE_AT_US = (0, 50, 500, 5000)
RELEASES = ('rel-none', 'rel-disc', 'rel-wrong', 'rel-init', 'rel-selin',
            'rel-initlong', 'rel-code0', 'rel-code255', 'rel-all',
            'rel-strobe', 'rel-strobe-sel')
WRITES = ('wr-patent', 'wr-50772', 'wr-strobe', 'wr-selin', 'wr-selin-a', 'wr-ops', 'wr-ops-stb', 'wr-ops-sel',
          'wr-ops-init', 'wr-ops-inlo')
WRITE_OPS = tuple(op for op in range(16) if op != 4)
SELECTS = ('sel-stb', 'sel-nec-stb', 'sel-sin-stb', 'sel-cmp-stb', 'sel-stb-afd')
BUF_READS = {
    'buf-r6': [(0x6, 0)] * 10,                      # repeat command 0x60
    'buf-r67': [(0x6, 0)] + [(0x7, 0)] * 9,         # 0x60, then 0x70 repeated
    'buf-r6n': [(0x6, n) for n in range(10)],       # 0x60, 0x61, ... 0x69
}
FDC_TESTS = ('fdc-sense', 'buf-rt', 'int-scan') + tuple(BUF_READS)
EE_TESTS = ('ee-map', 'ee-read', 'ee-exit', 'ee-reg')
MEM_TESTS = ('dma-tc',)
TC_OPS = (0xB, 0xC, 0xD, 0xF)
TC_WR_OPS = (0x2, 0x3, 0xA, 0xB, 0xC, 0xD, 0xF)
EE_REG_VALS = (0xE0, 0x00, 0x08, 0x00, 0x10, 0x00, 0x20, 0x00, 0x40, 0x00, 0x80, 0x00)
EE_EXIT_OPS = (0x0, 0x1, 0x2, 0x3, 0x5, 0xC, 0xD, 0xE)
EE_EXIT_ALLOWED = EE_EXIT_OPS + (0xF,)
EE_EXIT_NIBS = (0x0, 0x8)                              # low nibbles that keep D0-D2 low
EE_SK, EE_DI, EE_CS = 0x01, 0x02, 0x04                 # 93C46 pins on DATA in EEPROM mode
OP_EE_MODE = 0xE0                                      # internal register write (opcode E)
EE_EN = 0x20                                           # register bit: EEPROM pins follow D0-D2
EE_READ_BITS = (1, 1, 0)                               # start bit, READ opcode 10
INT_OPS = (0x2, 0x3)
INT_OPS_ALLOWED = (0x0, 0x2, 0x3, 0xC, 0xD, 0xE, 0xF)
# sel-search (40772 variants): pre-conditioning x select core, then a read of 0x44/0x47
# and the STROBE release. Each variant runs as its own handshake 'ss-PRE-CORE'.
SS_PRE = ('none', 'init1', 'init50', 'sel0c', 'strel')
SS_CORE = ('nec', 'bpck', 'twice', 'cpl', 'rep3', 'afd2', 'selin', 'init', 'ppc6',
           'p3', 'p4')
SS_NAMES = tuple(f'ss-{p}-{c}' for p in SS_PRE for c in SS_CORE)
HANDSHAKES = ('necpack', 'bpck', 'ppc6', 'blind', 'trace', 'readmap', 'echomap') + \
    RELEASES + WRITES + SELECTS + FDC_TESTS + EE_TESTS + MEM_TESTS + ('sel-search',) + SS_NAMES
REG_DOR, REG_MSR, DOR_RUN = 0x42, 0x44, 0x0C
REG_FIFO, OP_WRITE, FDC_SENSE_INT = 0x45, 0x80, 0x08
OP_CLEAR = 0x1
BUF_PATTERN = (0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0)
BUF_READ_OPS = (0x2, 0x3, 0x5, 0x6, 0x7, 0xB, 0xC, 0xD, 0xE, 0xF)
BUF_STEPS = 16
READMAP_REGS = tuple(range(0x00, 0x10)) + tuple(range(0x40, 0x48))


class Probe:
    def __init__(self, e, delay_us, trace_at=TRACE_AT_US, regs=READMAP_REGS, echo=None,
                 write_ops=WRITE_OPS, clear_op=None):
        self.e = e
        self.delay_us = delay_us
        self.trace_at = trace_at
        self.regs = regs
        self.echo = echo
        self.write_ops = write_ops
        self.clear_op = clear_op
        self.buf_wop = 0xA
        self.buf_ops = BUF_READ_OPS
        self.buf_nib = 0
        self.buf_clear = False
        self.int_nibs = tuple(range(16))
        self.int_ops = INT_OPS
        self.int_noedge = False
        self.ee_op = None
        self.int_probe = False
        self.ee_words = (0,)
        self.exit_ops = EE_EXIT_OPS
        self.exit_nib = 0
        self.reg_op = 0xE
        self.reg_vals = EE_REG_VALS
        self.tc_op = 0xD
        self.tc_nib = 0x2
        self.tc_bytes = (0x00,)
        self.tc_writes = None
        self.tc_enib = 0x2
        self.tc_start = 0xE2
        self.tc_wait_ms = 200
        self.ss_regs = (REG_MSR, 0x47)
        self.sel_pulses = 1

    def _d(self, ops):
        if self.delay_us:
            ops.delay(self.delay_us)
        return ops

    def _ctrl(self, ops, v):
        return self._d(ops.set_ctrl(v))

    def _data(self, ops, v):
        return self._d(ops.set_data(v & 0xFF))

    def run(self, name, code):
        """Returns (labels, samples, breaks): STATUS samples of one attempt;
        breaks holds the sample indices that start a new output line."""
        st = self.e.run(ppusb.Batch().ctrl().data())
        org_ctrl, org_data = st[0] & 0x5E, st[1]
        ops = Ops()
        labels = []
        breaks = set()

        def sample(label, newline=False):
            if newline:
                breaks.add(len(labels))
            ops.status()
            labels.append(label)

        self._ctrl(ops, org_ctrl)
        sample('idle')
        if name.startswith('ss-'):
            _, pre, core = name.split('-')
            self._sel_search(ops, code, sample, pre, core)
        else:
            getattr(self, 'seq_' + name.replace('-', '_'))(ops, code, sample)
        self._d(ops.set_ctrl(org_ctrl).set_data(org_data))
        sample('end', newline=bool(breaks))
        return labels, self.e.run_ops(ops), breaks

    def seq_necpack(self, ops, code, sample):
        self._ctrl(ops, 0x04)
        self._data(ops, code)
        for c in (0x0C, 0x04, 0x0C, 0x0E):
            self._ctrl(ops, c)
        sample('0E')
        self._ctrl(ops, 0x0C)
        sample('0C')
        for _ in range(self.sel_pulses - 1):           # unit 68 (40772): 3 pulses (R190)
            for c in (0x0E, 0x0C):
                self._ctrl(ops, c)
        if self.sel_pulses > 1:
            sample('0Cn')

    def seq_bpck(self, ops, code, sample):
        for c in (0x04, 0x0E, 0x0C):
            self._ctrl(ops, c)
        sample('base')
        self._data(ops, ~code)
        self._ctrl(ops, 0x04)
        self._data(ops, code)
        for c in (0x0C, 0x04, 0x0C, 0x0E):
            self._ctrl(ops, c)
        sample('0E')
        self._ctrl(ops, 0x0C)
        sample('0C')

    def seq_ppc6(self, ops, code, sample):
        self._ctrl(ops, 0x0C)
        for v in (ord('b'), ord('p'), code, ~code):
            self._data(ops, v)
        self._ctrl(ops, 0x04)
        self._data(ops, 0x01)
        self._ctrl(ops, 0x0C)
        self._ctrl(ops, 0x0E)
        sample('0E')
        self._ctrl(ops, 0x0C)
        sample('0C')

    def seq_blind(self, ops, code, sample):
        self.seq_necpack(ops, code, sample)
        self._ctrl(ops, 0x04)
        for reg in BLIND_REGS:
            self._d(ops.set_data(reg).frob(0, AUTOFD))      # SetPort(reg)
            self._d(ops.frob(STROBE, 0))
            self._d(ops.frob(0, INIT))
            sample(f'r{reg:02x}a')
            self._d(ops.frob(0, INIT))
            sample(f'r{reg:02x}b')
        self._d(ops.set_data(0).frob(0, AUTOFD))            # SetPort(0)
        self._d(ops.frob(SELIN, SELIN))
        ops.frob(SELIN, 0)


    def seq_trace(self, ops, code, sample):
        first = [True]

        def step(label, op):
            op()
            t = 0
            for i, at in enumerate(self.trace_at):
                ops.delay(at - t)
                t = at
                sample(f'{label}@{at}', newline=(i == 0 and not first[0]))
            first[0] = False

        step('04', lambda: ops.set_ctrl(0x04))
        step('D', lambda: ops.set_data(code))
        for c in (0x0C, 0x04, 0x0C, 0x0E, 0x0C, 0x04):
            step(f'{c:02X}', lambda c=c: ops.set_ctrl(c))

    def _select(self, ops, code, sample):
        self.seq_necpack(ops, code, sample)
        self._ctrl(ops, 0x04)
        sample('conn')

    def _wait(self, ops, sample):
        ops.delay(5000)
        sample('wait')

    def seq_rel_none(self, ops, code, sample):
        self._select(ops, code, sample)
        self._wait(ops, sample)

    def seq_rel_disc(self, ops, code, sample):
        self._select(ops, code, sample)
        self._d(ops.set_data(0).frob(0, AUTOFD))            # SetPort(0)
        sample('setp')
        self._ctrl(ops, 0x0C)
        sample('0C')
        self._ctrl(ops, 0x04)
        sample('04')
        self._wait(ops, sample)

    def seq_rel_wrong(self, ops, code, sample):
        self._select(ops, code, sample)
        wrong = ~code & 0xFF
        self._data(ops, wrong)
        for c in (0x0C, 0x04, 0x0C, 0x0E, 0x0C, 0x04):
            self._ctrl(ops, c)
            sample(f'w{c:02X}')
        self._wait(ops, sample)

    def seq_rel_init(self, ops, code, sample):
        self._select(ops, code, sample)
        ops.set_ctrl(0x00).delay(100)
        sample('00')
        self._ctrl(ops, 0x04)
        sample('04')
        self._wait(ops, sample)

    def seq_rel_selin(self, ops, code, sample):
        self._select(ops, code, sample)
        self._data(ops, 0)
        self._ctrl(ops, 0x0C)
        sample('0C')
        self._ctrl(ops, 0x04)
        sample('04')
        self._wait(ops, sample)

    def seq_rel_initlong(self, ops, code, sample):
        self._select(ops, code, sample)
        ops.set_ctrl(0x00).delay(10000)
        sample('00')
        self._ctrl(ops, 0x04)
        sample('04')
        self._wait(ops, sample)

    def _rel_code(self, ops, code, other, sample):
        self._select(ops, code, sample)
        self._data(ops, other)
        for c in (0x0C, 0x04, 0x0C, 0x0E, 0x0C, 0x04):
            self._ctrl(ops, c)
            sample(f'c{c:02X}')
        self._wait(ops, sample)

    def seq_rel_code0(self, ops, code, sample):
        self._rel_code(ops, code, 0x00, sample)

    def seq_rel_code255(self, ops, code, sample):
        self._rel_code(ops, code, 0xFF, sample)

    def seq_rel_all(self, ops, code, sample):
        self._select(ops, code, sample)
        ops.set_ctrl(0x0A).delay(100)
        sample('0A')
        self._ctrl(ops, 0x04)
        sample('04')
        self._wait(ops, sample)

    def _park(self, ops, sample):
        """SetPort(0): register 0 latched before any strobe."""
        self._d(ops.set_data(0).frob(0, AUTOFD))
        sample('setp')

    def seq_rel_strobe(self, ops, code, sample):
        self._select(ops, code, sample)
        self._park(ops, sample)
        self._ctrl(ops, 0x04)
        self._data(ops, 0)
        ops.set_ctrl(0x05).delay(100)
        sample('05')
        self._ctrl(ops, 0x04)
        sample('04')
        self._wait(ops, sample)

    def seq_rel_strobe_sel(self, ops, code, sample):
        self._select(ops, code, sample)
        self._park(ops, sample)
        self._ctrl(ops, 0x0C)
        self._data(ops, 0)
        ops.set_ctrl(0x0D).delay(100)
        sample('0D')
        self._ctrl(ops, 0x0C)
        sample('0C')
        self._ctrl(ops, 0x04)
        sample('04')
        self._wait(ops, sample)

    def seq_readmap(self, ops, code, sample):
        self._select(ops, code, sample)
        for reg in self.regs:
            self._d(ops.set_data(reg).frob(0, AUTOFD))      # SetPort(reg)
            self._d(ops.frob(STROBE, 0))
            sample(f'r{reg:02x}p', newline=True)
            for i in range(1, 5):
                self._d(ops.frob(0, INIT))
                sample(f'{i}')

    def seq_echomap(self, ops, code, sample):
        self._select(ops, code, sample)
        values = self.echo if self.echo is not None else echo_values(code)
        for v in values:
            self._data(ops, v)
            self._ctrl(ops, 0x0C)
            sample(f'd{v:02x}s', newline=True)
            self._ctrl(ops, 0x04)
            sample('r')


    # --- write test and STROBE-based select (40772) ---

    def _strobe(self, ops, sample, label):
        """STROBE pulse of 100 us; the other control lines keep their state."""
        ops.frob(STROBE, STROBE).delay(100)
        sample(label)
        self._d(ops.frob(STROBE, 0))

    def _setport(self, ops, reg):
        self._d(ops.set_data(reg).frob(0, AUTOFD))

    def _read(self, ops, reg, sample, tag):
        self._setport(ops, reg)
        sample(f'{tag}q', newline=True)
        for i in (1, 2):
            self._d(ops.frob(0, INIT))
            sample(f'{i}')

    def _release(self, ops, sample):
        self._setport(ops, 0)
        sample('xp', newline=True)
        self._ctrl(ops, 0x04)
        self._data(ops, 0)
        self._strobe(ops, sample, 'x05')
        sample('x04')

    def _write_test(self, ops, code, sample, write):
        self._select(ops, code, sample)
        self._read(ops, REG_MSR, sample, 'rb')
        write(ops, sample)
        self._read(ops, REG_MSR, sample, 'ra')
        self._release(ops, sample)

    def seq_wr_patent(self, ops, code, sample):
        def write(ops, sample):
            self._data(ops, DOR_RUN)
            sample('wd', newline=True)
            self._strobe(ops, sample, 'w05')
            sample('w04')
            self._setport(ops, REG_DOR)
            sample('wc')
        self._write_test(ops, code, sample, write)

    def seq_wr_50772(self, ops, code, sample):
        def write(ops, sample):
            self._setport(ops, REG_DOR)
            sample('wp', newline=True)
            self._data(ops, DOR_RUN)
            self._d(ops.frob(STROBE, STROBE))
            sample('ws')
            self._d(ops.frob(0, INIT))
            sample('wi')
            self._d(ops.frob(STROBE, 0))
            sample('wc')
            self._d(ops.frob(0, INIT))                  # INIT back high for the read
            sample('wr')
        self._write_test(ops, code, sample, write)

    def seq_wr_strobe(self, ops, code, sample):
        def write(ops, sample):
            self._setport(ops, REG_DOR)
            sample('wp', newline=True)
            self._data(ops, DOR_RUN)
            self._strobe(ops, sample, 'w05')
            sample('w04')
        self._write_test(ops, code, sample, write)

    def _selin_pulse(self, ops, sample, label):
        self._d(ops.frob(SELIN, SELIN))
        sample(label)
        self._d(ops.frob(SELIN, 0))

    def seq_wr_selin(self, ops, code, sample):
        def write(ops, sample):
            self._data(ops, DOR_RUN)
            sample('wd', newline=True)
            self._selin_pulse(ops, sample, 'wsl')
            sample('wsh')
            self._setport(ops, REG_DOR)
            sample('wc')
        self._write_test(ops, code, sample, write)

    def seq_wr_selin_a(self, ops, code, sample):
        def write(ops, sample):
            self._setport(ops, REG_DOR)
            sample('wp', newline=True)
            self._data(ops, DOR_RUN)
            sample('wd')
            self._selin_pulse(ops, sample, 'wsl')
            sample('wsh')
        self._write_test(ops, code, sample, write)

    def _op_selin(self, ops, code, sample, op, tag):
        self._data(ops, DOR_RUN)
        self._d(ops.frob(SELIN, SELIN))
        sample(f'{tag}{op:x}s', newline=True)
        self._d(ops.frob(SELIN, 0))
        self._setport(ops, (op << 4) | (REG_DOR & 0x0F))
        sample(f'{tag}{op:x}c')

    def _op_stb(self, ops, code, sample, op, tag):
        self._data(ops, DOR_RUN)
        self._d(ops.frob(STROBE, STROBE))
        sample(f'{tag}{op:x}s', newline=True)
        self._setport(ops, (op << 4) | (REG_DOR & 0x0F))
        sample(f'{tag}{op:x}c')
        self._d(ops.frob(STROBE, 0))
        sample(f'{tag}{op:x}x')
        self._select(ops, code, sample)

    def _op_selhold(self, ops, code, sample, op, tag):
        self._data(ops, DOR_RUN)
        self._d(ops.frob(SELIN, SELIN))
        sample(f'{tag}{op:x}s', newline=True)
        self._setport(ops, (op << 4) | (REG_DOR & 0x0F))
        sample(f'{tag}{op:x}c')
        self._d(ops.frob(SELIN, 0))
        sample(f'{tag}{op:x}x')

    def seq_wr_ops_sel(self, ops, code, sample):
        self._wr_ops(ops, code, sample, self._op_selhold)

    def _op_init(self, ops, code, sample, op, tag):
        """Command first, then the data byte and two INIT toggles."""
        self._setport(ops, (op << 4) | (REG_DOR & 0x0F))
        sample(f'{tag}{op:x}c', newline=True)
        self._data(ops, DOR_RUN)
        for i in (1, 2):
            self._d(ops.frob(0, INIT))
            sample(f'{tag}{op:x}i{i}')

    def _op_initlow(self, ops, code, sample, op, tag):
        """Data byte, INIT low held over the command, INIT back high."""
        self._data(ops, DOR_RUN)
        self._d(ops.frob(INIT, 0))
        sample(f'{tag}{op:x}l', newline=True)
        self._setport(ops, (op << 4) | (REG_DOR & 0x0F))
        sample(f'{tag}{op:x}c')
        self._d(ops.frob(INIT, INIT))
        sample(f'{tag}{op:x}h')

    def seq_wr_ops_init(self, ops, code, sample):
        self._wr_ops(ops, code, sample, self._op_init)

    def seq_wr_ops_inlo(self, ops, code, sample):
        self._wr_ops(ops, code, sample, self._op_initlow)

    def _wr_ops(self, ops, code, sample, do_op):
        self._select(ops, code, sample)
        self._read(ops, REG_MSR, sample, 'rb')
        for op in self.write_ops:
            if self.clear_op is not None:
                do_op(ops, code, sample, self.clear_op, 'k')
            do_op(ops, code, sample, op, 'w')
            self._read(ops, REG_MSR, sample, f'r{op:x}')
        self._release(ops, sample)

    def seq_wr_ops(self, ops, code, sample):
        self._wr_ops(ops, code, sample, self._op_selin)

    def seq_wr_ops_stb(self, ops, code, sample):
        self._wr_ops(ops, code, sample, self._op_stb)

    # --- FDC access with the opcode-8 write (INIT edge = write strobe) ---

    def _fdc_write(self, ops, reg, val, sample, label):
        """Command 0x8n, data byte, one INIT edge: one /IOW of val to register n."""
        self._setport(ops, OP_WRITE | (reg & 0x0F))
        self._data(ops, val)
        self._d(ops.frob(0, INIT))
        self.init_hi = not self.init_hi
        sample(label, newline=True)

    def _fdc_read(self, ops, reg, sample, tag):
        """Command 0x4n, then samples at both INIT levels. Labels end in h (INIT
        high: high nibble) or l (INIT low: low nibble)."""
        self._setport(ops, reg)
        sample(f'{tag}{"h" if self.init_hi else "l"}', newline=True)
        self._d(ops.frob(0, INIT))
        self.init_hi = not self.init_hi
        sample(f'{"h" if self.init_hi else "l"}')

    def seq_fdc_sense(self, ops, code, sample):
        self._select(ops, code, sample)
        self.init_hi = True
        self._fdc_read(ops, REG_MSR, sample, 'm')
        self._fdc_write(ops, REG_DOR, DOR_RUN & ~0x04, sample, 'dor0')
        ops.delay(100)
        self._fdc_write(ops, REG_DOR, DOR_RUN, sample, 'dor1')
        self._wait(ops, sample)
        self._fdc_read(ops, REG_MSR, sample, 'm')
        for i in range(4):
            self._fdc_write(ops, REG_FIFO, FDC_SENSE_INT, sample, f's{i}')
            self._fdc_read(ops, REG_MSR, sample, f'm{i}')
            self._fdc_read(ops, REG_FIFO, sample, f'a{i}')
            self._fdc_read(ops, REG_MSR, sample, f'n{i}')
            self._fdc_read(ops, REG_FIFO, sample, f'b{i}')
            self._fdc_read(ops, REG_MSR, sample, f'e{i}')
        if not self.init_hi:
            self._d(ops.frob(0, INIT))
        self._release(ops, sample)

    def _cmd(self, ops, op, nib, sample, label):
        self._setport(ops, (op << 4) | (nib & 0x0F))
        sample(label, newline=True)

    def _init_edge(self, ops):
        self._d(ops.frob(0, INIT))
        self.init_hi = not self.init_hi

    def seq_buf_rt(self, ops, code, sample):
        """Per read opcode: clear, buffer write of BUF_PATTERN (one byte per INIT
        edge), optional clear, read opcode, BUF_STEPS INIT edges."""
        self._select(ops, code, sample)
        self.init_hi = True
        for rop in self.buf_ops:
            self._cmd(ops, OP_CLEAR, 2, sample, f'k{rop:x}')
            self._cmd(ops, self.buf_wop, self.buf_nib, sample, f'w{rop:x}')
            for b in BUF_PATTERN:
                self._data(ops, b)
                self._init_edge(ops)
            sample('wd')
            if self.buf_clear:
                self._cmd(ops, OP_CLEAR, 2, sample, f'c{rop:x}')
            lv = lambda: 'h' if self.init_hi else 'l'
            self._cmd(ops, rop, self.buf_nib, sample, f'r{rop:x}{lv()}')
            for i in range(BUF_STEPS):
                self._init_edge(ops)
                sample(f'{i:x}{lv()}')
        self._cmd(ops, OP_CLEAR, 2, sample, 'k')
        if not self.init_hi:
            self._init_edge(ops)
        self._release(ops, sample)

    def _buf_reads(self, ops, code, sample, reads):
        """Clear, buffer write of BUF_PATTERN, optional clear, then each read
        command of reads with a sample at both INIT levels."""
        self._select(ops, code, sample)
        self.init_hi = True
        self._cmd(ops, OP_CLEAR, 2, sample, 'k')
        self._cmd(ops, self.buf_wop, self.buf_nib, sample, 'w')
        for b in BUF_PATTERN:
            self._data(ops, b)
            self._init_edge(ops)
        sample('wd')
        if self.buf_clear:
            self._cmd(ops, OP_CLEAR, 2, sample, 'c')
        for i, (op, nib) in enumerate(reads):
            self._fdc_read(ops, (op << 4) | nib, sample, f'r{i}:{op:x}{nib:x}')
        self._cmd(ops, OP_CLEAR, 2, sample, 'k')
        if not self.init_hi:
            self._init_edge(ops)
        self._release(ops, sample)

    def seq_buf_r6(self, ops, code, sample):
        self._buf_reads(ops, code, sample, BUF_READS['buf-r6'])

    def seq_buf_r67(self, ops, code, sample):
        self._buf_reads(ops, code, sample, BUF_READS['buf-r67'])

    def seq_buf_r6n(self, ops, code, sample):
        self._buf_reads(ops, code, sample, BUF_READS['buf-r6n'])

    def _sk_probe(self, ops, sample):
        """With --int-probe: DATA 01 for 200 us, then 00, with no AUTOFD or INIT
        edge. In the EEPROM pass-through mode this is one SK pulse with CS (D2)
        low; outside it, nothing."""
        if self.int_probe:
            self._sk_pulse(ops, sample, 'p')

    def _sk_pulse(self, ops, sample, label):
        """DATA 00, 01 for 200 us, 00; no AUTOFD or INIT edge."""
        self._data(ops, 0x00)                           # CS and DI low before SK rises
        self._data(ops, 0x01)
        ops.delay(200)
        sample(label)
        self._data(ops, 0x00)
        ops.delay(200)

    def _ee_read_word(self, ops, addr, sample, tag):
        """One 93C46 READ frame (x16): CS high, start bit, opcode 10, A5-A0,
        then 16 data clocks with a STATUS sample after each SK rising edge.
        The instruction bits are fixed to READ; no other instruction can be
        formed here."""
        if not 0 <= addr < 64:
            raise ValueError('93C46 x16 address 0-63')
        bits = EE_READ_BITS + tuple((addr >> i) & 1 for i in range(5, -1, -1))
        self._data(ops, 0x00)
        self._data(ops, EE_CS)
        for b in bits:
            di = EE_DI if b else 0
            self._data(ops, EE_CS | di)
            self._data(ops, EE_CS | di | EE_SK)
            self._data(ops, EE_CS | di)
        self._data(ops, EE_CS)
        sample(f'{tag}a', newline=True)                 # DO = dummy 0
        for i in range(16):
            self._data(ops, EE_CS | EE_SK)
            sample(f'{i:x}')
            self._data(ops, EE_CS)
        self._data(ops, 0x00)

    def _ee_mode(self, ops, on, sample, label):
        """Command 0xE0, DATA = EE_EN or 0x00, one INIT toggle, DATA 00."""
        self._data(ops, 0x00)
        self._setport(ops, OP_EE_MODE)
        self._data(ops, EE_EN if on else 0x00)
        self._init_edge(ops)
        sample(label, newline=True)
        self._data(ops, 0x00)

    def seq_ee_read(self, ops, code, sample):
        """EEPROM enable, READ frames for --ee-words, EEPROM disable. No AUTOFD
        or INIT edge during the frames."""
        self._select(ops, code, sample)
        self.init_hi = True
        self._ee_mode(ops, True, sample, 'en')
        for a in self.ee_words:
            self._ee_read_word(ops, a, sample, f'w{a:02d}')
        self._ee_mode(ops, False, sample, 'dis')
        if not self.init_hi:
            self._init_edge(ops)
        self._release(ops, sample)

    def seq_ee_exit(self, ops, code, sample):
        """For each candidate opcode X: command 0xE0 + INIT edge, SK probe [on],
        command 0xX0 (+ INIT edge unless --int-noedge), SK probe [off]. A
        missing SK pulse at [off] after a present one at [on] marks X as the
        command that leaves EEPROM mode."""
        self._select(ops, code, sample)
        self.init_hi = True
        for op in self.exit_ops:
            self._data(ops, 0x00)
            self._fdc_read(ops, OP_EE_MODE, sample, f'e{op:x}')
            self._sk_pulse(ops, sample, 'on')
            c = (op << 4) | self.exit_nib
            if self.int_noedge:
                self._setport(ops, c)
                sample(f'x{c:02x}', newline=True)
            else:
                self._fdc_read(ops, c, sample, f'x{c:02x}')
            self._sk_pulse(ops, sample, 'off')
        if not self.init_hi:
            self._init_edge(ops)
        self._release(ops, sample)

    def seq_ee_reg(self, ops, code, sample):
        """Treats opcode --reg-op as an internal-register write (as opcode 8
        writes the FDC): for each value v, command 0xR0, then DATA v, then one
        INIT edge, then an SK probe. The probe after each v shows whether the
        EEPROM pass-through is on after writing v. Every v has D0-D2 low."""
        self._select(ops, code, sample)
        self.init_hi = True
        for v in self.reg_vals:
            self._data(ops, 0x00)
            self._setport(ops, self.reg_op << 4)
            self._data(ops, v)
            self._init_edge(ops)
            sample(f'w{v:02x}', newline=True)
            self._sk_pulse(ops, sample, 'p')
        if not self.init_hi:
            self._init_edge(ops)
        self._release(ops, sample)

    def seq_dma_tc(self, ops, code, sample):
        """Count-register test: register E <- 00 [eoff], clear (0x12) [k],
        command 0x<tc-op><tc-nib> with --tc-bytes written one per INIT edge
        (or each --tc-wr command with its bytes) [wNN], command 0xE<tc-enib> with DATA --tc-start and one INIT edge
        [go], --tc-wait ms [w], register E <- 00 [eoff], clear [k], release.
        The train length (nOE falls / 2) shows what the bytes set."""
        self._select(ops, code, sample)
        self.init_hi = True
        self._ee_mode(ops, False, sample, 'eoff')
        self._cmd(ops, OP_CLEAR, 2, sample, 'k')
        writes = self.tc_writes
        if writes is None:
            writes = (((self.tc_op << 4) | self.tc_nib, self.tc_bytes),) if self.tc_bytes else ()
        for cmd, vals in writes:
            self._setport(ops, cmd)
            for b in vals:
                self._data(ops, b)
                self._init_edge(ops)
            sample(f'w{cmd:02x}', newline=True)
        self._setport(ops, (OP_EE_MODE & 0xF0) | self.tc_enib)
        self._data(ops, self.tc_start)
        self._init_edge(ops)
        sample('go', newline=True)
        self._data(ops, 0x00)
        for _ in range(self.tc_wait_ms // 10):
            ops.delay(10000)
        sample('w')
        self._ee_mode(ops, False, sample, 'eoff')
        self._cmd(ops, OP_CLEAR, 2, sample, 'k')
        if not self.init_hi:
            self._init_edge(ops)
        self._release(ops, sample)

    def seq_int_scan(self, ops, code, sample):
        """Internal-register scan: commands 0x2n and 0x3n, each sampled at the
        INIT level it starts with, then after one INIT edge. DATA keeps the
        command byte throughout (no data change at any INIT edge)."""
        self._select(ops, code, sample)
        self.init_hi = True
        self._sk_probe(ops, sample)
        for n in self.int_nibs:
            for op in self.int_ops:
                c = (op << 4) | n
                if self.int_noedge:
                    self._setport(ops, c)
                    sample(f'{c:02x}', newline=True)
                else:
                    self._fdc_read(ops, c, sample, f'{c:02x}')
                self._sk_probe(ops, sample)
        if not self.init_hi:
            self._init_edge(ops)
        self._release(ops, sample)

    def seq_ee_map(self, ops, code, sample):
        """Walks a single 1 bit through DATA on the selected unit, with DATA 00
        between steps; no AUTOFD or INIT edge. At most one DATA bit is high at
        any time, so CS and an SK rising edge cannot coincide."""
        self._select(ops, code, sample)
        self.init_hi = True
        if self.ee_op is not None:
            self._fdc_read(ops, self.ee_op << 4, sample, f'e{self.ee_op:x}')
        self._data(ops, 0)
        sample('z', newline=True)
        for b in range(8):
            self._data(ops, 1 << b)
            ops.delay(200)
            sample(f'd{b}', newline=True)
            self._data(ops, 0)
            ops.delay(200)
            sample('z')
        if not self.init_hi:
            self._init_edge(ops)
        self._release(ops, sample)

    def _sel_tail(self, ops, sample):
        self._ctrl(ops, 0x04)
        self._read(ops, REG_MSR, sample, 'r')
        self._release(ops, sample)

    def _nec_steps(self, ops, sample):
        for c in (0x0C, 0x04, 0x0C, 0x0E, 0x0C, 0x04):
            self._ctrl(ops, c)
            sample(f'{c:02X}')

    def seq_sel_stb(self, ops, code, sample):
        self._ctrl(ops, 0x04)
        self._data(ops, code)
        self._strobe(ops, sample, '05')
        sample('04')
        self._d(ops.frob(0, AUTOFD))
        sample('af')
        self._sel_tail(ops, sample)

    def seq_sel_nec_stb(self, ops, code, sample):
        self._ctrl(ops, 0x04)
        self._data(ops, code)
        self._strobe(ops, sample, '05')
        self._nec_steps(ops, sample)
        self._sel_tail(ops, sample)

    def seq_sel_sin_stb(self, ops, code, sample):
        self._ctrl(ops, 0x04)
        self._data(ops, code)
        self._ctrl(ops, 0x0C)
        sample('0C')
        self._strobe(ops, sample, '0D')
        sample('0C')
        for c in (0x0E, 0x0C, 0x04):
            self._ctrl(ops, c)
            sample(f'{c:02X}')
        self._sel_tail(ops, sample)

    def seq_sel_cmp_stb(self, ops, code, sample):
        self._ctrl(ops, 0x04)
        self._data(ops, ~code)
        self._strobe(ops, sample, 'n05')
        self._data(ops, code)
        self._strobe(ops, sample, 'c05')
        self._nec_steps(ops, sample)
        self._sel_tail(ops, sample)

    def seq_sel_stb_afd(self, ops, code, sample):
        self._ctrl(ops, 0x04)
        self._data(ops, code)
        ops.set_ctrl(0x07).delay(100)
        sample('07')
        self._ctrl(ops, 0x04)
        sample('04')
        self._sel_tail(ops, sample)


    # --- sel-search (40772 select variants) ---

    def _ss_pre(self, ops, code, pre):
        if pre == 'init1':                        # printer reset: INIT low 1 ms
            ops.set_ctrl(0x00).delay(1000)
            self._ctrl(ops, 0x04)
            ops.delay(100000)
        elif pre == 'init50':                     # INIT low 50 ms
            ops.set_ctrl(0x00).delay(50000)
            self._ctrl(ops, 0x04)
            ops.delay(100000)
        elif pre == 'sel0c':                      # printer idle: SELIN asserted 10 ms
            ops.set_ctrl(0x0C).delay(10000)
        elif pre == 'strel':                      # STROBE release first (40772A release)
            self._ctrl(ops, 0x04)
            self._setport(ops, 0)
            self._data(ops, 0)
            ops.frob(STROBE, STROBE).delay(100)
            self._d(ops.frob(STROBE, 0))
            ops.delay(1000)

    def _ss_core(self, ops, code, core):
        def nec(v):
            self._ctrl(ops, 0x04)
            self._data(ops, v)
            for c in (0x0C, 0x04, 0x0C, 0x0E, 0x0C):
                self._ctrl(ops, c)

        if core == 'nec':                         # 50772 / 40772A select
            nec(code)
        elif core == 'bpck':                      # complement preset, then nec (bpck.c)
            self._data(ops, ~code)
            nec(code)
        elif core == 'twice':
            nec(code)
            nec(code)
        elif core == 'cpl':                       # complement select, then code select
            nec(~code)
            nec(code)
        elif core == 'rep3':                      # SELIN pulse three times, then AUTOFD
            self._ctrl(ops, 0x04)
            self._data(ops, code)
            for c in (0x0C, 0x04) * 3 + (0x0C, 0x0E, 0x0C):
                self._ctrl(ops, c)
        elif core in ('afd2', 'p3', 'p4'):        # 2, 3 or 4 AUTOFD pulses with the code
            nec(code)
            for _ in range({'afd2': 1, 'p3': 2, 'p4': 3}[core]):
                for c in (0x0E, 0x0C):
                    self._ctrl(ops, c)
        elif core == 'selin':                     # SELIN pulses only
            self._ctrl(ops, 0x04)
            self._data(ops, code)
            for c in (0x0C, 0x04, 0x0C, 0x04, 0x0C):
                self._ctrl(ops, c)
        elif core == 'init':                      # INIT pulses with the code on DATA
            self._ctrl(ops, 0x04)
            self._data(ops, code)
            for c in (0x00, 0x04, 0x00, 0x04):
                self._ctrl(ops, c)
        elif core == 'ppc6':
            self._ctrl(ops, 0x0C)
            for v in (ord('b'), ord('p'), code, ~code):
                self._data(ops, v)
            self._ctrl(ops, 0x04)
            self._data(ops, 0x01)
            for c in (0x0C, 0x0E, 0x0C):
                self._ctrl(ops, c)
        self._ctrl(ops, 0x04)

    def _sel_search(self, ops, code, sample, pre, core):
        self._ss_pre(ops, code, pre)
        self._ctrl(ops, 0x04)
        sample('pre')
        self._ss_core(ops, code, core)
        sample('sel')
        for reg in self.ss_regs:
            self._read(ops, reg, sample, f'r{reg:02x}')
        self._release(ops, sample)


def echo_values(code):
    """code, ~code, single-bit neighbours of code, nibble-swapped code, 00, FF."""
    vals = [code, ~code & 0xFF] + [code ^ (1 << b) for b in range(8)] + \
        [((code << 4) | (code >> 4)) & 0xFF, 0x00, 0xFF]
    out = []
    for v in vals:
        if v not in out:
            out.append(v)
    return out


def hold_static(e, ctrl, data):
    st = e.run(ppusb.Batch().ctrl().data())
    org_ctrl, org_data = st[0] & 0x5F, st[1]
    e.run_ops(Ops().set_data(data).set_ctrl(ctrl))
    print(f'holding CTRL 0x{ctrl:02x} DATA 0x{data:02x}, status 0x{e.status():02x}; '
          'press Enter to restore')
    try:
        input()
    finally:
        e.run_ops(Ops().set_ctrl(org_ctrl).set_data(org_data))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    ap.add_argument('--code', type=int, help='target select code (decimal)')
    ap.add_argument('--port', metavar='DEV',
                    help='native parallel port through ppdev, e.g. /dev/parport0 (default: USB cable)')
    ap.add_argument('--static', nargs=2, type=lambda v: int(v, 0), metavar=('CTRL', 'DATA'),
                    help='hold CTRL (bits 0-3, STROBE bit 0 must be 0) and DATA until Enter, then restore')
    ap.add_argument('--negative', type=int, nargs='*',
                    help='negative-control codes (default: code-1 and code+1)')
    ap.add_argument('--hs', nargs='+', default=['necpack', 'bpck', 'ppc6', 'blind'],
                    choices=HANDSHAKES, help='handshakes to run (default: necpack bpck ppc6 blind)')
    ap.add_argument('--trace-at', type=int, nargs='+', default=list(TRACE_AT_US), metavar='US',
                    help='trace: sample times after each step, ascending, us (default 0 50 500 5000)')
    ap.add_argument('--regs', type=lambda v: int(v, 0), nargs='+', metavar='REG',
                    help='readmap: registers (default 0x00-0x0F and 0x40-0x47)')
    ap.add_argument('--ops', type=lambda v: int(v, 0), nargs='+', metavar='N',
                    help='wr-ops*: opcode nibbles to try (default all except 4; 4 = the '
                         'read command, a write candidate only with a held strobe)')
    ap.add_argument('--clear-op', type=lambda v: int(v, 0), metavar='N',
                    help='wr-ops: issue opcode N the same way before every tried opcode '
                         '(to leave a busy state first; R117: 1 cleared it)')
    ap.add_argument('--buf-ops', type=lambda v: int(v, 0), nargs='+', metavar='N',
                    help='buf-rt: read opcodes to try (default 2 3 5 6 7 B C D E F)')
    ap.add_argument('--buf-wop', type=lambda v: int(v, 0), default=0xA, metavar='N',
                    help='buf-rt: buffer write opcode (0xA or 0xB; default 0xA)')
    ap.add_argument('--buf-nib', type=lambda v: int(v, 0), default=0, metavar='N',
                    help='buf-rt: low nibble of the buffer commands (default 0)')
    ap.add_argument('--buf-clear', action='store_true',
                    help='buf-rt: issue opcode 1 between the buffer write and the read')
    ap.add_argument('--int-nibs', type=lambda v: int(v, 0), nargs='+', metavar='N',
                    help='int-scan: low nibbles to scan (default 0-15), in the order given')
    ap.add_argument('--int-ops', type=lambda v: int(v, 0), nargs='+', metavar='N',
                    help='int-scan: opcodes (default 2 3; allowed 0 2 3 C D E F)')
    ap.add_argument('--int-probe', action='store_true',
                    help='int-scan: after the select and after every command, DATA 01 '
                         'for 200 us then 00 (SK pulse in EEPROM pass-through mode); '
                         'requires --int-nibs 0')
    ap.add_argument('--int-noedge', action='store_true',
                    help='int-scan: command and one sample only, no INIT edge')
    ap.add_argument('--ee-op', type=lambda v: int(v, 0), metavar='N',
                    help='ee-map: issue command 0xN0 with one INIT edge before the walk '
                         '(0, 0xC-0xF)')
    ap.add_argument('--ee-words', type=int, nargs='+', metavar='A',
                    help='ee-read: 93C46 word addresses to READ (0-63, default 0)')
    ap.add_argument('--exit-ops', type=lambda v: int(v, 0), nargs='+', metavar='N',
                    help='ee-exit: candidate opcodes (default 0 1 2 3 5 C D E)')
    ap.add_argument('--exit-nib', type=lambda v: int(v, 0), default=0, metavar='N',
                    help='ee-exit: low nibble of the candidate commands (0 or 8)')
    ap.add_argument('--reg-op', type=lambda v: int(v, 0), default=0xE, metavar='N',
                    help='ee-reg: opcode treated as a register write (0xE or 0xF)')
    ap.add_argument('--reg-vals', type=lambda v: int(v, 0), nargs='+', metavar='V',
                    help='ee-reg: data values written at the INIT edge (D0-D2 must be 0; '
                         'default E0 00 08 00 10 00 20 00 40 00 80 00)')
    ap.add_argument('--tc-op', type=lambda v: int(v, 0), default=0xD, metavar='N',
                    help='dma-tc: opcode that receives the count bytes (0xB, 0xC, 0xD, 0xF; '
                         'default 0xD)')
    ap.add_argument('--tc-nib', type=lambda v: int(v, 0), default=0x2, metavar='N',
                    help='dma-tc: address nibble of the count command (default 2)')
    ap.add_argument('--tc-bytes', type=lambda v: int(v, 0), nargs='*', metavar='V',
                    help='dma-tc: bytes written with the count command, one per INIT edge '
                         '(default 0x00; none = no count write)')
    ap.add_argument('--tc-wr', nargs='+', metavar='CMD=V[,V]',
                    help='dma-tc: register writes before the start, in order, replacing '
                         '--tc-op/--tc-nib/--tc-bytes; e.g. c2=10 d2=00 b2=34,12 '
                         '(opcodes 2, 3, A, B, C, D, F)')
    ap.add_argument('--tc-enib', type=lambda v: int(v, 0), default=0x2, metavar='N',
                    help='dma-tc: address nibble of the opcode-E start command (default 2)')
    ap.add_argument('--tc-start', type=lambda v: int(v, 0), default=0xE2, metavar='V',
                    help='dma-tc: DATA of the opcode-E start write (default 0xE2; with bit 5 '
                         'set, D0 and D2 must be 0)')
    ap.add_argument('--tc-wait', type=int, default=200, metavar='MS',
                    help='dma-tc: wait after the start before the clear (default 200)')
    ap.add_argument('--echo', type=lambda v: int(v, 0), nargs='+', metavar='V',
                    help='echomap: DATA values (default: code, ~code, its single-bit '
                         'neighbours, nibble-swapped code, 0x00, 0xFF)')
    ap.add_argument('--delay', type=int, default=TINY_DELAY_US, metavar='US',
                    help='delay after every port step in us (default 50; max 20000)')
    ap.add_argument('--ss-regs', type=lambda v: int(v, 0), nargs='+', metavar='REG',
                    help='sel-search: registers read after the select, in order '
                         '(0x40-0x47, or 0x20/0x30: 40772 constants CC/33 without a bus '
                         'cycle; default 0x44 0x47)')
    ap.add_argument('--sel-pulses', type=int, default=1, choices=(1, 2, 3, 4),
                    help='AUTOFD pulses with the code in the necpack select used by readmap, '
                         'wr-*, fdc-*, buf-*, ee-* and dma-tc (40772: 3 selects unit 68 '
                         'and unit 44; default 1)')
    ap.add_argument('--repeat', type=int, default=3, help='attempts per handshake and code')
    ap.add_argument('--range', type=int, nargs=2, metavar=('LO', 'HI'),
                    help='run at every code LO..HI instead of --code (no negative controls)')
    ap.add_argument('--quiet', action='store_true',
                    help='print only attempts with a status change')
    args = ap.parse_args()
    if args.static:
        c, dv = args.static
        if c & ~0x0E or not 0 <= dv <= 255:
            ap.error('--static: CTRL in 0x00-0x0E with bit 0 (STROBE) clear, DATA 0x00-0xFF')
    elif args.range:
        lo, hi = args.range
        if not 0 <= lo <= hi <= 255:
            ap.error('--range: 0 <= LO <= HI <= 255')
    elif args.code is None or not 0 <= args.code <= 255:
        ap.error('--code: 0-255 (required unless --static or --range)')
    if args.range:
        targets, neg = list(range(args.range[0], args.range[1] + 1)), []
    elif not args.static:
        targets = [args.code]
        neg = args.negative if args.negative is not None else \
            [c for c in (args.code - 1, args.code + 1) if 0 <= c <= 255]
    else:
        neg = []
    if not all(0 <= c <= 255 for c in neg):
        ap.error('--negative: 0-255')
    if not 0 <= args.delay <= 20000:
        ap.error('--delay: 0-20000 us')
    if args.trace_at != sorted(args.trace_at) or not all(0 <= t <= 20000 for t in args.trace_at):
        ap.error('--trace-at: ascending, 0-20000 us')
    if not all(0 <= v <= 255 for v in (args.regs or []) + (args.echo or [])):
        ap.error('--regs/--echo: 0x00-0xFF')
    if args.ops and not all(0 <= v <= 15 for v in args.ops):
        ap.error('--ops: 0-15')
    if args.buf_ops and not all(0 <= v <= 15 and v not in (4, 8, 9) for v in args.buf_ops):
        ap.error('--buf-ops: 0-15, not 4, 8 or 9 (FDC read, FDC write, DMA to FDC)')
    if args.buf_wop not in (0xA, 0xB) or not 0 <= args.buf_nib <= 15:
        ap.error('--buf-wop: 0xA or 0xB; --buf-nib: 0-15')
    if args.int_nibs and not all(0 <= v <= 15 for v in args.int_nibs):
        ap.error('--int-nibs: 0-15')
    if args.int_ops and not all(v in INT_OPS_ALLOWED for v in args.int_ops):
        ap.error('--int-ops: 0, 2, 3, 0xC-0xF')
    if args.int_probe and args.int_nibs != [0]:
        ap.error('--int-probe: only with --int-nibs 0 (command bytes must keep D0-D2 low)')
    if args.ee_op is not None and args.ee_op not in (0x0, 0xC, 0xD, 0xE, 0xF):
        ap.error('--ee-op: 0, 0xC-0xF')
    if args.ee_words and not all(0 <= v < 64 for v in args.ee_words):
        ap.error('--ee-words: 0-63')
    if args.exit_ops and not all(v in EE_EXIT_ALLOWED for v in args.exit_ops):
        ap.error('--exit-ops: 0, 1, 2, 3, 5, 0xC-0xF')
    if args.exit_nib not in EE_EXIT_NIBS:
        ap.error('--exit-nib: 0 or 8 (D0-D2 stay low)')
    if args.reg_op not in (0xE, 0xF):
        ap.error('--reg-op: 0xE or 0xF')
    if args.reg_vals and not all(0 <= v <= 255 and not v & 0x07 for v in args.reg_vals):
        ap.error('--reg-vals: 0x00-0xF8 with D0-D2 = 0')
    if args.tc_op not in TC_OPS:
        ap.error('--tc-op: 0xB, 0xC, 0xD or 0xF')
    if args.tc_bytes is not None and not all(0 <= v <= 255 for v in args.tc_bytes):
        ap.error('--tc-bytes: 0x00-0xFF')
    tc_wr = []
    for item in args.tc_wr or ():
        try:
            c, _, vs = item.partition('=')
            cmd = int(c, 16)
            vals = tuple(int(v, 16) for v in vs.split(','))
        except ValueError:
            ap.error(f'--tc-wr {item}: hex CMD=V[,V]')
        if not 0 <= cmd <= 0xFF or cmd >> 4 not in TC_WR_OPS or not vals \
                or not all(0 <= v <= 0xFF for v in vals):
            ap.error(f'--tc-wr {item}: opcode 2, 3, A, B, C, D or F; bytes 00-FF')
        tc_wr.append((cmd, vals))
    if not (0 <= args.tc_nib <= 15 and 0 <= args.tc_enib <= 15):
        ap.error('--tc-nib/--tc-enib: 0-15')
    if not 0 <= args.tc_start <= 255 or (args.tc_start & EE_EN and args.tc_start & (EE_SK | EE_CS)):
        ap.error('--tc-start: 0x00-0xFF; with bit 5 set, D0 and D2 must be 0')
    if not 10 <= args.tc_wait <= 2000:
        ap.error('--tc-wait: 10-2000 ms')
    if args.clear_op is not None and not (0 <= args.clear_op <= 15 and args.clear_op != 4):
        ap.error('--clear-op: 0-15, not 4')

    if args.port:
        import ppnative
        e = ppnative.Engine(args.port)
        print(f'native port {args.port} (ppdev)')
    else:
        e = ppusb.Engine()
        print('engine firmware %d.%d' % e.ident())
    if args.static:
        return hold_static(e, *args.static)
    p = Probe(e, args.delay, args.trace_at,
              tuple(args.regs) if args.regs else READMAP_REGS, args.echo,
              tuple(args.ops) if args.ops else WRITE_OPS, args.clear_op)
    p.buf_wop, p.buf_nib, p.buf_clear = args.buf_wop, args.buf_nib, args.buf_clear
    if args.buf_ops:
        p.buf_ops = tuple(args.buf_ops)
    if args.int_nibs:
        p.int_nibs = tuple(args.int_nibs)
    if args.int_ops:
        p.int_ops = tuple(args.int_ops)
    p.int_noedge = args.int_noedge
    p.ee_op = args.ee_op
    p.int_probe = args.int_probe
    if args.ee_words:
        p.ee_words = tuple(args.ee_words)
    if args.exit_ops:
        p.exit_ops = tuple(args.exit_ops)
    p.exit_nib = args.exit_nib
    p.reg_op = args.reg_op
    p.tc_op = args.tc_op
    p.tc_nib = args.tc_nib
    p.tc_enib = args.tc_enib
    p.tc_start = args.tc_start
    if args.tc_bytes is not None:
        p.tc_bytes = tuple(args.tc_bytes)
    if args.tc_wr:
        p.tc_writes = tuple(tc_wr)
    p.tc_wait_ms = args.tc_wait
    p.sel_pulses = args.sel_pulses
    if args.ss_regs:
        if not all(0x40 <= r <= 0x47 or r in (0x20, 0x30) for r in args.ss_regs):
            ap.error('--ss-regs: 0x40-0x47, 0x20, 0x30')
        p.ss_regs = tuple(args.ss_regs)
    if args.reg_vals:
        p.reg_vals = tuple(args.reg_vals)
    responses = 0
    hs_list = []
    for hs in args.hs:
        hs_list += list(SS_NAMES) if hs == 'sel-search' else [hs]
    hits = {}
    for hs in hs_list:
        hits[hs] = responses
        print(f'{hs}:')
        for code in targets + neg:
            for n in range(args.repeat):
                labels, s, breaks = p.run(hs, code)
                idle = s[0]
                odd = [i for i in range(1, len(s)) if s[i] != idle]
                tag = 'target' if code in targets else 'negative'
                if args.quiet and not odd:
                    continue
                cuts = [0] + sorted(breaks) + [len(s)]
                rows = []
                for a, b in zip(cuts, cuts[1:]):
                    row = ' '.join(f'{labels[i]}={s[i]:02x}' for i in range(a, b))
                    if hs == 'ee-read' and labels[a][0] == 'w' and b - a == 17:
                        # 16-bit value per STATUS bit; the DO line shows dummy 0 at [a]
                        row += '\n' + ' ' * 26 + '  '.join(
                            f'S{bit}:{(s[a] >> bit) & 1}/'
                            + f'{sum(((s[a + 1 + i] >> bit) & 1) << (15 - i) for i in range(16)):04x}'
                            for bit in range(3, 8))
                    elif hs == 'buf-rt' and labels[a][0] == 'r':
                        row += '\n' + ' ' * 26 + 'H: ' + ' '.join(
                            f'{(s[i] >> 3) & 0xF:x}{labels[i][-1]}' for i in range(a, b))
                    elif hs in FDC_TESTS and labels[a][-1] in 'hl' and b - a == 2:
                        nib = {labels[i][-1]: (s[i] >> 3) & 0xF for i in range(a, b)}
                        row += f'   = {nib["h"]:x}{nib["l"]:x}'
                    elif (hs in ('readmap', 'echomap') or hs.startswith(('wr-', 'sel-', 'ss-'))) \
                            and labels[a][0] in 'rd':
                        # nibble under hypothesis H: STATUS[6:3]
                        row += '   H: ' + ' '.join(f'{(s[i] >> 3) & 0xF:x}' for i in range(a, b))
                    rows.append(row)
                print(f'  {tag:8} {code:3d} #{n}: {rows[0]}'
                      + (f'  <-- {len(odd)} sample(s) differ from idle' if odd else ''))
                for r in rows[1:]:
                    print(f'{"":20}{r}')
                if odd and code in targets:
                    responses += 1
    if 'sel-search' in args.hs:
        print('sel-search summary (target attempts with a status change):')
        names = list(hits) + [None]
        for hs, nxt in zip(names, names[1:]):
            if hs.startswith('ss-'):
                end = hits[nxt] if nxt else responses
                print(f'  {hs:20} {end - hits[hs]}')
    print('Result:', f'{responses} target attempt(s) with a status change' if responses
          else 'no status change at the target code')
    return 0 if responses else 1


if __name__ == '__main__':
    sys.exit(main())
