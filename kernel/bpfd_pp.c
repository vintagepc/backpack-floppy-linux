// SPDX-License-Identifier: GPL-2.0
/*
 * Backpack floppy on a native parallel port: implements the bpfd transport
 * with the parport API and discovers 50772 and 40772 units on each port.
 *
 * Both boards are driven in SPP mode with PC register semantics (parport_pc
 * control and status values are the raw register bits).
 *
 * 50772:
 *   register select: data = register, AUTOFD toggle;
 *   read:  STROBE cleared, INIT toggle, STATUS sample, INIT toggle, STATUS
 *          sample; nibble = STATUS[5:3] in bits 0-2, STATUS[7] in bit 3;
 *   write: data on the bus, STROBE set, INIT toggle.
 *   FDC command execution, interrupt wait and buffer streaming follow the
 *   cable firmware's Layer B routines (firmware/ppfw.c), executed by the host.
 *
 * 40772 (40772 and 40772A ASICs, MCS3201 FDC; notes protocol-40772.md):
 *   command: data = opcode[7:4] + address[3:0], AUTOFD toggle;
 *   read:  STATUS sample, INIT toggle, STATUS sample; nibble = STATUS[6:3],
 *          the sample taken with INIT high is the high nibble;
 *   write: data on the bus, INIT toggle.
 *   Opcodes: 4/8 FDC register read/write, 1 buffer pointer reset, 6 buffer
 *   read (one byte per command), A buffer write (one byte per INIT toggle),
 *   C/D DMA count - 1, E control (bit 0 direction to buffer, bit 1 DMA
 *   start), F DRAM mode (bits 0-2 /DACK length). The core's 50772 register
 *   accesses are translated (bpfd.h); the EEPROM is read through the control
 *   register's pass-through bit by p40_ee_read() only. STATUS bit 3 follows
 *   the FDC interrupt while a DMA command runs; the FDC is not accessed
 *   before it rises or the transfer time has passed. Seek and recalibrate
 *   completion is polled with SENSE INTERRUPT.
 *
 * Select: data = code, CTRL 04 0C 04 0C 0E 0C; a 50772 echoes the code on
 * STATUS[5:3] at 0E and its complement at 0C. Without the echo two more
 * AUTOFD pulses follow with the code held (a 40772A selects on the first
 * pulse, a 40772 on the fifth AUTOFD edge); a 40772 is accepted if STATUS
 * changed and opcodes 2 and 3 return the low nibble of the select code and
 * of its complement (in both nibbles of the byte).
 * Release: 50772 SetPort(0) and a SELIN pulse; 40772 SetPort(0), DATA 0 and
 * a STROBE pulse (the 40772 deselects on the STROBE release and does not
 * pass that strobe to its printer port).
 *
 * Port sharing: the port is claimed for the duration of one session
 * (connect ... disconnect) and released afterwards, so that other parport
 * drivers (lp, ppdev, pata_parport) keep working. Sessions of all units on
 * one port are serialised. The device is registered without a preemption
 * callback: another driver claiming the port waits for the session to end.
 *
 * Unit discovery: the select codes in `codes`; if none are given, codes
 * 0-99 are tried on every port selected by `ports`. The select sequence never
 * asserts STROBE or INIT. INIT toggles only after a STATUS change (the 40772
 * ID reads); STROBE is asserted only to release a unit that passed the 40772
 * checks.
 */

#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/parport.h>
#include <linux/sched.h>
#include <linux/slab.h>

#include "bpfd.h"

#define DRV_NAME		"bpfd_pp"
#define BPFD_PP_MAX_UNITS	8
#define BPFD_PP_MAX_PORTS	8
#define BPFD_PP_SCAN_MAX	99
#define STEP_DELAY_US		50	/* between select and release steps */
#define FDC_MSR_DELAY_US	50	/* after an FDC data access, before MSR is valid */
#define FDC_MAX_RESULTS		16
#define POLL_SPINS		20	/* busy polls (10 us apart) before sleeping */

#define CTRL_STROBE		0x01
#define CTRL_AUTOFD		0x02
#define CTRL_INIT		0x04
#define CTRL_SELIN		0x08

#define MSR_RQM			0x80
#define MSR_DIO			0x40
#define MSR_CB			0x10

#define FD_SENSE_INT		0x08
#define ST0_NONE		0x80	/* SENSE INTERRUPT: no interrupt pending */

/* 40772 */
#define P40_OP_CLEAR		0x12	/* buffer pointer reset */
#define P40_OP_ID2		0x20	/* select code low nibble, no bus cycle */
#define P40_OP_ID3		0x30	/* its complement, no bus cycle */
#define P40_OP_FDC_RD		0x40	/* + FDC address */
#define P40_OP_BUF_RD		0x60
#define P40_OP_FDC_WR		0x80	/* + FDC address */
#define P40_OP_BUF_WR		0xA0
#define P40_OP_COUNT_LO		0xC2
#define P40_OP_COUNT_HI		0xD2
#define P40_OP_CTRL		0xE2
#define P40_OP_EE_CTRL		0xE0	/* control register, as used for the EEPROM */
#define P40_OP_DRAM		0xF2
#define P40_OP_NONE		0x00	/* SetPort(0) */
#define P40_CTRL_TO_BUF		0x01
#define P40_CTRL_DMA		0x02
#define P40_CTRL_EE		0x20	/* EEPROM pins follow DATA (p40_ee_read only) */
#define P40_ST_IRQ		0x08	/* STATUS bit 3: FDC interrupt during a DMA */
#define P40_ST_EEDO		0x10	/* STATUS bit 4: EEPROM DO in pass-through */
#define P40_EE_SK		0x01
#define P40_EE_DI		0x02
#define P40_EE_CS		0x04
#define P40_EE_STEP_US		5
#define P40_BUF_BYTES		32767	/* 64K x 4 DRAM; the 40772 address sequence
					   repeats after 65535 nibbles */
#define P40_ST_EMPTY		0x80	/* STATUS bit 7: buffer read pointer = write pointer */
#define P40_PREFILL		512	/* streamed write: bytes written before the DMA start */
#define P40_RESCHED_BYTES	4096	/* streamed write: no reschedule before this lead */
#define P40_REV_MS		200	/* one revolution at 300 rpm */
#define P40_GAP_MS		6	/* inter-sector gap, upper bound */

enum bpfd_pp_board { BOARD_50772, BOARD_40772 };

static int codes[BPFD_PP_MAX_UNITS];
static int ncodes;
module_param_array(codes, int, &ncodes, 0444);
MODULE_PARM_DESC(codes, "Select codes of the floppy units (default: scan 0-99)");

static int ports[BPFD_PP_MAX_PORTS];
static int nports;
module_param_array(ports, int, &nports, 0444);
MODULE_PARM_DESC(ports, "parport numbers to use (default: all ports)");

static unsigned int settle_ns = 1000;
module_param(settle_ns, uint, 0644);
MODULE_PARM_DESC(settle_ns, "Delay from a strobe edge to the status sample or the next "
		 "strobe, in ns (default 1000; the 50772 needs about 500)");

static unsigned int cmd_delay_us = 50;
module_param(cmd_delay_us, uint, 0644);
MODULE_PARM_DESC(cmd_delay_us, "40772: delay after each command and register strobe, in us "
		 "(default 50); buffer streaming uses settle_ns");

static int dack = -1;
module_param(dack, int, 0644);
MODULE_PARM_DESC(dack, "40772: /DACK length code 0-7 for every data rate, (3 + n) x 83.3 ns; "
		 "-1 = by data rate (default: 1 at 500 kbps, 4 at 250/300 kbps)");

struct bpfd_pp {
	struct list_head node;
	struct parport *port;
	struct pardevice *pardev;
	struct mutex session_lock;	/* one session per port at a time */
	u8 ctrl;			/* control register shadow, bits 0-3 */
	u8 org_ctrl;
	u8 org_data;
	struct mutex units_lock;	/* protects units, unit_codes, nunits */
	struct bpfd_unit *units[BPFD_PP_MAX_UNITS];
	int unit_codes[BPFD_PP_MAX_UNITS];
	unsigned int nunits;

	/* current session */
	enum bpfd_pp_board board;
	u8 code;
	/* 40772 state */
	u8 rate[256];			/* last DCR value per select code; 0xFF = unknown */
	u32 dma_count;			/* DMA_COUNT value (length - 1) */
	unsigned int dma_len;		/* armed transfer length; 0 = none */
	bool dma_to_buf;		/* armed transfer direction: FDC to buffer (read) */
	bool sense_held;		/* SENSE INTERRUPT result polled during a seek */
	u8 sense[2];
};

static LIST_HEAD(bpfd_pp_list);
static DEFINE_MUTEX(bpfd_pp_list_lock);

/* --- port primitives --- */

static void settle(void)
{
	if (settle_ns)
		ndelay(settle_ns);
}

static void set_ctrl(struct bpfd_pp *t, u8 v)
{
	t->ctrl = v & 0x0F;
	parport_write_control(t->port, t->ctrl);
}

static void set_data(struct bpfd_pp *t, u8 v)
{
	parport_write_data(t->port, v);
}

static u8 status(struct bpfd_pp *t)
{
	return parport_read_status(t->port);
}

static u8 nibbles(u8 s1, u8 s2)
{
	return ((s1 >> 3) & 0x07) | ((s1 >> 4) & 0x08) | ((s2 << 1) & 0x70) | (s2 & 0x80);
}

/* --- 50772 register access --- */

static void p50_select(struct bpfd_pp *t, u8 reg)
{
	set_data(t, reg);
	set_ctrl(t, t->ctrl ^ CTRL_AUTOFD);
	settle();
}

/* One byte from the selected register; STROBE must already be cleared. */
static u8 p50_read_byte(struct bpfd_pp *t)
{
	u8 s1, s2;

	set_ctrl(t, t->ctrl ^ CTRL_INIT);
	settle();
	s1 = status(t);
	set_ctrl(t, t->ctrl ^ CTRL_INIT);
	settle();
	s2 = status(t);
	return nibbles(s1, s2);
}

static u8 p50_read(struct bpfd_pp *t, u8 reg)
{
	p50_select(t, reg);
	set_ctrl(t, t->ctrl & ~CTRL_STROBE);
	settle();
	return p50_read_byte(t);
}

/* One byte to the selected register; STROBE must already be set. */
static void p50_write_byte(struct bpfd_pp *t, u8 v)
{
	set_data(t, v);
	settle();
	set_ctrl(t, t->ctrl ^ CTRL_INIT);
	settle();
}

static void p50_write_regs(struct bpfd_pp *t, u8 reg, const u8 *vals, unsigned int n)
{
	unsigned int i;

	p50_select(t, reg);
	if (!n)
		return;
	set_data(t, vals[0]);
	settle();
	set_ctrl(t, t->ctrl | CTRL_STROBE);
	for (i = 0; i < n; i++)
		p50_write_byte(t, vals[i]);
}

/* --- 40772 access --- */

static void cmd_delay(void)
{
	if (cmd_delay_us)
		udelay(cmd_delay_us);
}

/* Command byte on DATA, latched by an AUTOFD toggle. */
static void p40_cmd(struct bpfd_pp *t, u8 cmd)
{
	set_data(t, cmd);
	set_ctrl(t, t->ctrl ^ CTRL_AUTOFD);
	cmd_delay();
}

/* Data byte on DATA, one INIT toggle. */
static void p40_strobe(struct bpfd_pp *t, u8 v)
{
	set_data(t, v);
	cmd_delay();
	set_ctrl(t, t->ctrl ^ CTRL_INIT);
	cmd_delay();
}

static u8 p40_nibble(u8 s)
{
	return (s >> 3) & 0x0F;
}

/* The byte of the latched command: a STATUS sample at each INIT level. */
static u8 p40_sample(struct bpfd_pp *t, bool fast)
{
	bool hi = t->ctrl & CTRL_INIT;
	u8 s1, s2;

	s1 = status(t);
	set_ctrl(t, t->ctrl ^ CTRL_INIT);
	if (fast)
		settle();
	else
		cmd_delay();
	s2 = status(t);
	return hi ? (p40_nibble(s1) << 4) | p40_nibble(s2) : (p40_nibble(s2) << 4) | p40_nibble(s1);
}

static u8 p40_read(struct bpfd_pp *t, u8 cmd)
{
	p40_cmd(t, cmd);
	return p40_sample(t, false);
}

static void p40_write(struct bpfd_pp *t, u8 cmd, u8 v)
{
	p40_cmd(t, cmd);
	p40_strobe(t, v);
}

/* Control register write; the EEPROM pass-through bit is never set here. */
static void p40_ctl(struct bpfd_pp *t, u8 v)
{
	p40_write(t, P40_OP_CTRL, v & ~P40_CTRL_EE);
	set_data(t, 0x00);
}

/* FDC registers reachable through the window: address within the FDC. */
static int p40_fdc_addr(u8 reg, bool write)
{
	switch (reg) {
	case BP_REG_DOR:
		return write ? 2 : -EINVAL;
	case BP_REG_MSR:
		return write ? -EINVAL : 4;
	case BP_REG_DATA:
		return 5;
	case BP_REG_DIR:			/* read: DIR; write: DCR */
		return 7;
	default:
		return -EINVAL;
	}
}

/* Opcode F value: 64K x 4 addressing, /DACK length (3 + n) x 83.3 ns per rate. */
static u8 p40_dram_mode(u8 rate)
{
	if (dack >= 0 && dack <= 7)
		return dack;
	switch (rate) {
	case 0:				/* 500 kbps: F = 01, 333 ns */
	case 3:
		return 0x01;
	default:			/* 300/250 kbps (and unknown): F = 04, 583 ns */
		return 0x04;
	}
}

static int p40_reg_read(struct bpfd_pp *t, u8 reg, u8 *val)
{
	int a = p40_fdc_addr(reg, false);

	if (a < 0)
		return a;
	*val = p40_read(t, P40_OP_FDC_RD | a);
	return 0;
}

/*
 * DMA start: pointer reset (unless `keep`: the transfer continues at the
 * current FIFO pointers), DRAM mode, count, direction + enable.
 */
static int p40_dma_start(struct bpfd_pp *t, u8 to_buffer, bool keep)
{
	u32 n = t->dma_count;

	if (n > 0xFFFF || n + 1 > P40_BUF_BYTES)
		return -EINVAL;
	p40_ctl(t, 0x00);
	if (!keep)
		p40_cmd(t, P40_OP_CLEAR);
	p40_write(t, P40_OP_DRAM, p40_dram_mode(t->rate[t->code]));
	p40_write(t, P40_OP_COUNT_LO, n & 0xFF);
	p40_write(t, P40_OP_COUNT_HI, (n >> 8) & 0xFF);
	p40_ctl(t, (to_buffer ? P40_CTRL_TO_BUF : 0) | P40_CTRL_DMA);
	t->dma_len = n + 1;
	t->dma_to_buf = to_buffer;
	return 0;
}

static u32 val24(const u8 *v, unsigned int n)
{
	return n == 3 ? v[0] | (v[1] << 8) | (v[2] << 16) : 0xFFFFFFFF;
}

static int p40_reg_write(struct bpfd_pp *t, u8 reg, const u8 *vals, unsigned int n)
{
	unsigned int i;
	int a;

	switch (reg) {
	case BP_REG_DMA_CTL:
		if (n != 1)
			return -EINVAL;
		if (vals[0] & 0x02)
			return p40_dma_start(t, vals[0] & 0x01, false);
		p40_ctl(t, 0x00);
		t->dma_len = 0;
		return 0;
	case BP_REG_BUFPTR:
		if (val24(vals, n))
			return -EINVAL;
		p40_cmd(t, P40_OP_CLEAR);
		return 0;
	case BP_REG_DMA_INDEX:
		return val24(vals, n) ? -EINVAL : 0;
	case BP_REG_DMA_COUNT:
		if (n != 3)
			return -EINVAL;
		t->dma_count = val24(vals, n);
		return 0;
	}
	a = p40_fdc_addr(reg, true);
	if (a < 0)
		return a;
	for (i = 0; i < n; i++) {
		p40_write(t, P40_OP_FDC_WR | a, vals[i]);
		if (reg == BP_REG_DCR)
			t->rate[t->code] = vals[i] & 0x03;
	}
	return 0;
}

/*
 * One 93C46 READ (x16 organisation): control register pass-through on, CS
 * high, start bit, opcode 10, A5-A0, 16 data clocks with DO sampled on
 * STATUS bit 4 after each SK rising edge, CS low, pass-through off. While the
 * pass-through is on, DATA carries only CS/DI/SK patterns of this READ
 * frame, and SK is low whenever another value is on DATA.
 */
static int p40_ee_read(struct bpfd_pp *t, u8 addr, u16 *word)
{
	static const u8 insn[3] = { 1, 1, 0 };
	u16 w = 0;
	int i;

	if (addr >= 64)
		return -EINVAL;

#define EE(v) do { set_data(t, (v)); udelay(P40_EE_STEP_US); } while (0)
	EE(0x00);
	p40_cmd(t, P40_OP_EE_CTRL);
	EE(P40_CTRL_EE);
	set_ctrl(t, t->ctrl ^ CTRL_INIT);
	cmd_delay();
	EE(0x00);

	EE(P40_EE_CS);
	for (i = 0; i < 9; i++) {
		int bit = i < 3 ? insn[i] : (addr >> (8 - i)) & 1;
		u8 di = bit ? P40_EE_DI : 0;

		EE(P40_EE_CS | di);
		EE(P40_EE_CS | di | P40_EE_SK);
		EE(P40_EE_CS | di);
	}
	EE(P40_EE_CS);
	for (i = 0; i < 16; i++) {
		EE(P40_EE_CS | P40_EE_SK);
		w = (w << 1) | !!(status(t) & P40_ST_EEDO);
		EE(P40_EE_CS);
	}
	EE(0x00);

	p40_cmd(t, P40_OP_EE_CTRL);
	EE(0x00);
	set_ctrl(t, t->ctrl ^ CTRL_INIT);
	cmd_delay();
	EE(0x00);
#undef EE
	*word = w;
	return 0;
}

/*
 * Waits for the end of an armed DMA transfer without accessing the FDC:
 * until STATUS bit 3 (FDC interrupt) rises, or until the transfer must have
 * ended (two revolutions, the bytes, the inter-sector gaps). If bit 3 is
 * already set at the start it is not trusted and the full time is waited.
 */
static void p40_dma_wait(struct bpfd_pp *t, unsigned int timeout_ms)
{
	static const unsigned int byte_ns[4] = { 16000, 26700, 32000, 8000 };
	u8 rate = t->rate[t->code] & 0x03;
	unsigned int ms, len = t->dma_len;
	unsigned long start, deadline;
	bool trust;

	ms = 2 * P40_REV_MS + DIV_ROUND_UP(len * (byte_ns[rate] / 100), 10000) +
	     DIV_ROUND_UP(len, 512) * P40_GAP_MS + 20;
	ms = min(ms, timeout_ms);
	start = jiffies;
	deadline = start + msecs_to_jiffies(ms) + 1;
	trust = !(status(t) & P40_ST_IRQ);
	while (time_before(jiffies, deadline)) {
		if (trust && (status(t) & P40_ST_IRQ)) {
			dev_dbg(&t->pardev->dev, "code %u: DMA %s %u bytes, F %02x: STATUS bit 3 "
				"after %u ms (limit %u)\n", t->code, t->dma_to_buf ? "read" : "write",
				len, p40_dram_mode(t->rate[t->code]),
				jiffies_to_msecs(jiffies - start), ms);
			return;
		}
		usleep_range(100, 200);
	}
	dev_dbg(&t->pardev->dev, "code %u: DMA %s %u bytes, F %02x: no STATUS bit 3 in %u ms%s\n",
		t->code, t->dma_to_buf ? "read" : "write", len, p40_dram_mode(t->rate[t->code]),
		ms, trust ? "" : " (set at start)");
}

/* --- register access by board --- */

static int reg_rd(struct bpfd_pp *t, u8 reg, u8 *val)
{
	if (t->board == BOARD_40772)
		return p40_reg_read(t, reg, val);
	*val = p50_read(t, reg);
	return 0;
}

static int reg_wr(struct bpfd_pp *t, u8 reg, const u8 *vals, unsigned int n)
{
	if (t->board == BOARD_40772)
		return p40_reg_write(t, reg, vals, n);
	p50_write_regs(t, reg, vals, n);
	return 0;
}

/*
 * Polls `reg` until (value & mask) == want, for at most timeout_ms. The
 * first polls are busy waits, so that short FDC handshakes do not incur
 * scheduler latency; longer waits (seek, transfer) sleep between polls.
 */
static int reg_wait(struct bpfd_pp *t, u8 reg, u8 mask, u8 want, unsigned int timeout_ms,
		    u8 *val)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms) + 1;
	unsigned int spins = 0;
	u8 v;
	int ret;

	for (;;) {
		ret = reg_rd(t, reg, &v);
		if (ret)
			return ret;
		if ((v & mask) == want)
			break;
		if (time_after(jiffies, deadline)) {
			dev_dbg(&t->pardev->dev, "code %u: register %02x wait for %02x/%02x timed out, "
				"last %02x\n", t->code, reg, want, mask, v);
			return -ETIMEDOUT;
		}
		if (spins < POLL_SPINS) {
			spins++;
			udelay(10);
		} else {
			usleep_range(50, 100);
		}
	}
	if (val)
		*val = v;
	return 0;
}

/* --- FDC command execution --- */

/*
 * After an FDC data register access, before MSR is read. On the 40772 the
 * next register access already starts cmd_delay_us after the bus cycle.
 */
static void fdc_msr_delay(struct bpfd_pp *t)
{
	unsigned int us = FDC_MSR_DELAY_US;

	if (t->board == BOARD_40772)
		us -= min(us, cmd_delay_us);
	if (us)
		udelay(us);
}

static int fdc_command_phase(struct bpfd_pp *t, const u8 *cmd, unsigned int n,
			     unsigned int timeout_ms)
{
	unsigned int i;
	u8 msr;
	int ret;

	for (i = 0; i < n; i++) {
		ret = reg_wait(t, BP_REG_MSR, MSR_RQM, MSR_RQM, timeout_ms, &msr);
		if (ret)
			return ret;
		if (msr & MSR_DIO)
			return -EIO;		/* FDC expects a read: phase error */
		ret = reg_wr(t, BP_REG_DATA, &cmd[i], 1);
		if (ret)
			return ret;
		fdc_msr_delay(t);
	}
	return 0;
}

static int fdc_result_phase(struct bpfd_pp *t, unsigned int timeout_ms, u8 *res,
			    unsigned int *nres)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms) + 1;
	unsigned int n = 0;
	u8 msr;
	int ret;

	for (;;) {
		ret = reg_wait(t, BP_REG_MSR, MSR_RQM, MSR_RQM, timeout_ms, &msr);
		if (ret)
			return ret;
		if (!(msr & MSR_DIO)) {
			if (!(msr & MSR_CB))
				break;		/* idle: result phase complete */
			if (time_after(jiffies, deadline)) {
				dev_dbg(&t->pardev->dev, "code %u: result phase timed out, MSR %02x\n",
					t->code, msr);
				return -ETIMEDOUT;
			}
			udelay(10);
			continue;
		}
		if (n == FDC_MAX_RESULTS)
			return -EIO;
		ret = reg_rd(t, BP_REG_DATA, &res[n++]);
		if (ret)
			return ret;
		fdc_msr_delay(t);
	}
	*nres = n;
	return 0;
}

/*
 * 40772 seek/recalibrate completion: there is no interrupt flag outside DMA
 * waits, and the drive-busy MSR bits stay set until SENSE INTERRUPT, so
 * SENSE INTERRUPT is polled; its first real result is held and returned by
 * the core's next SENSE INTERRUPT.
 */
static int p40_poll_sense(struct bpfd_pp *t, unsigned int timeout_ms)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms) + 1;
	static const u8 cmd = FD_SENSE_INT;
	u8 res[FDC_MAX_RESULTS];
	unsigned int n;
	int ret;

	for (;;) {
		usleep_range(2000, 3000);
		ret = fdc_command_phase(t, &cmd, 1, timeout_ms);
		ret = ret ?: fdc_result_phase(t, timeout_ms, res, &n);
		if (ret)
			return ret;
		if (n == 2 && res[0] != ST0_NONE) {
			t->sense[0] = res[0];
			t->sense[1] = res[1];
			t->sense_held = true;
			return 0;
		}
		if (time_after(jiffies, deadline))
			return -ETIMEDOUT;
	}
}

/* --- select and release --- */

static void p50_release(struct bpfd_pp *t)
{
	p50_select(t, 0x00);
	udelay(STEP_DELAY_US);
	set_ctrl(t, t->ctrl | CTRL_SELIN);
	udelay(STEP_DELAY_US);
	set_ctrl(t, t->ctrl & ~CTRL_SELIN);
}

static void p40_release(struct bpfd_pp *t)
{
	if (t->dma_len)
		p40_ctl(t, 0x00);
	t->dma_len = 0;
	if (!(t->ctrl & CTRL_INIT)) {
		set_ctrl(t, t->ctrl ^ CTRL_INIT);
		cmd_delay();
	}
	p40_cmd(t, P40_OP_NONE);
	set_ctrl(t, 0x04);
	udelay(STEP_DELAY_US);
	set_data(t, 0x00);
	udelay(STEP_DELAY_US);
	set_ctrl(t, t->ctrl | CTRL_STROBE);
	udelay(100);
	set_ctrl(t, t->ctrl & ~CTRL_STROBE);
	udelay(STEP_DELAY_US);
}

static void port_restore(struct bpfd_pp *t)
{
	set_ctrl(t, t->org_ctrl);
	set_data(t, t->org_data);
	parport_release(t->pardev);
	mutex_unlock(&t->session_lock);
}

/* After the 50772 handshake failed: two more AUTOFD pulses, then the checks. */
static bool p40_connect(struct bpfd_pp *t, u8 idle)
{
	unsigned int i;
	u8 a, b;

	for (i = 0; i < 2; i++) {
		set_ctrl(t, 0x0E);
		udelay(STEP_DELAY_US);
		set_ctrl(t, 0x0C);
		udelay(STEP_DELAY_US);
	}
	if (status(t) == idle)
		return false;			/* nothing selected: no STROBE */
	set_ctrl(t, 0x04);
	udelay(STEP_DELAY_US);
	/* pass-through off before any other DATA pattern */
	p40_write(t, P40_OP_EE_CTRL, 0x00);
	set_data(t, 0x00);
	a = p40_read(t, P40_OP_ID2);
	b = p40_read(t, P40_OP_ID3);
	if (a == (t->code & 0x0F) * 0x11 && b == (~t->code & 0x0F) * 0x11)
		return true;
	dev_dbg(&t->pardev->dev, "code %u: STATUS changed but ID reads %02x %02x\n", t->code, a, b);
	p50_release(t);			/* no STROBE without a confirmed 40772 */
	return false;
}

/* --- transport ops --- */

static int t_session_begin(void *ctx, u8 code)
{
	struct bpfd_pp *t = ctx;
	u8 idle, s1, s2;
	int ret;

	mutex_lock(&t->session_lock);
	ret = parport_claim_or_block(t->pardev);
	if (ret < 0) {
		mutex_unlock(&t->session_lock);
		return ret;
	}
	parport_data_forward(t->port);
	t->org_ctrl = parport_read_control(t->port) & 0x0F;
	t->org_data = parport_read_data(t->port);
	t->ctrl = t->org_ctrl;
	t->code = code;
	t->dma_len = 0;
	t->sense_held = false;

	set_ctrl(t, 0x04);
	udelay(STEP_DELAY_US);
	idle = status(t);
	set_data(t, code);
	set_ctrl(t, 0x0C);
	udelay(STEP_DELAY_US);
	set_ctrl(t, 0x04);
	udelay(STEP_DELAY_US);
	set_ctrl(t, 0x0C);
	udelay(STEP_DELAY_US);
	set_ctrl(t, 0x0E);
	udelay(STEP_DELAY_US);
	s1 = status(t);
	udelay(STEP_DELAY_US);
	set_ctrl(t, 0x0C);
	udelay(STEP_DELAY_US);
	s2 = status(t);

	/* 50772: echo of the select code on STATUS[5:3], then its complement. */
	if (((s1 >> 3) & 7) == (code & 7) && ((~s2 >> 3) & 7) == (code & 7)) {
		t->board = BOARD_50772;
		set_ctrl(t, 0x04);
		return 0;
	}
	if (p40_connect(t, idle)) {
		t->board = BOARD_40772;
		return 0;
	}
	port_restore(t);
	return -ENODEV;
}

static void t_session_end(void *ctx)
{
	struct bpfd_pp *t = ctx;

	if (t->board == BOARD_40772)
		p40_release(t);
	else
		p50_release(t);
	port_restore(t);
}

static void t_unit_info(void *ctx, struct bpfd_unit_info *info)
{
	struct bpfd_pp *t = ctx;

	if (t->board != BOARD_40772)
		return;
	info->board = "40772";
	info->buf_bytes = P40_BUF_BYTES;
	info->seq_buffer = true;
	info->fdc_version = false;
	info->dskchg_high = true;
}

static int t_ee_read(void *ctx, u8 addr, u16 *word)
{
	struct bpfd_pp *t = ctx;

	if (t->board != BOARD_40772)
		return -EOPNOTSUPP;
	return p40_ee_read(t, addr, word);
}

static int t_reg_read(void *ctx, u8 reg, u8 *val)
{
	return reg_rd(ctx, reg, val);
}

static int t_reg_write(void *ctx, u8 reg, const u8 *vals, unsigned int n)
{
	return reg_wr(ctx, reg, vals, n);
}

static int t_fdc_cmd(void *ctx, const u8 *cmd, unsigned int n, unsigned int flags,
		     unsigned int timeout_ms, u8 *res, unsigned int *nres)
{
	struct bpfd_pp *t = ctx;
	u8 r[FDC_MAX_RESULTS];
	unsigned int k = 0;
	int ret;

	if (n > 16)
		return -EINVAL;
	if (t->board == BOARD_40772) {
		if (flags & BPFD_CMD_ONLY)
			return -EOPNOTSUPP;
		if (n == 1 && cmd[0] == FD_SENSE_INT && t->sense_held) {
			t->sense_held = false;
			if (res)
				memcpy(res, t->sense, 2);
			if (nres)
				*nres = 2;
			return 0;
		}
		t->sense_held = false;
	}
	ret = fdc_command_phase(t, cmd, n, timeout_ms);
	if (ret)
		return ret;
	if (!(flags & BPFD_CMD_ONLY)) {
		if (t->board == BOARD_40772) {
			if (t->dma_len)
				p40_dma_wait(t, timeout_ms);
			else if ((flags & BPFD_CMD_WAIT_IRQ) && n)
				ret = p40_poll_sense(t, timeout_ms);
		} else if (flags & BPFD_CMD_WAIT_IRQ) {
			ret = reg_wait(t, BP_REG_IRQ, 0x80, 0x80, timeout_ms, NULL);
		}
		ret = ret ?: fdc_result_phase(t, timeout_ms, r, &k);
		if (ret)
			return ret;
	}
	if (nres)
		*nres = k;
	if (res)
		memcpy(res, r, k);
	return 0;
}

/*
 * Result phase of the running command, optional 24-bit register write,
 * command phase of the next command. Host latency on a native port is a few
 * microseconds per access, so the sequence completes within the gap before
 * the next sector. 50772 only (the 40772 reports seq_buffer).
 */
static int t_fdc_chain(void *ctx, struct bpfd_chain *ch)
{
	struct bpfd_pp *t = ctx;
	int ret;

	if (t->board != BOARD_50772 || ch->ncmd > 16)
		return -EINVAL;
	ret = fdc_result_phase(t, ch->timeout_ms, ch->res, &ch->nres);
	if (ret)
		return ret;
	if (ch->rewrite) {
		u8 v[3] = { ch->rewrite_val & 0xFF, (ch->rewrite_val >> 8) & 0xFF,
			    (ch->rewrite_val >> 16) & 0xFF };

		p50_write_regs(t, ch->rewrite_reg, v, 3);
	}
	return fdc_command_phase(t, ch->cmd, ch->ncmd, ch->timeout_ms);
}

/*
 * 40772 buffer write at the FIFO write pointer: opcode A, one byte per INIT
 * toggle. Reschedules every P40_RESCHED_BYTES bytes from byte `resched_from`.
 */
static void p40_buf_write(struct bpfd_pp *t, const u8 *buf, unsigned int n,
			  unsigned int resched_from)
{
	unsigned int i;

	p40_cmd(t, P40_OP_BUF_WR);
	for (i = 0; i < n; i++) {
		set_data(t, buf[i]);
		settle();
		set_ctrl(t, t->ctrl ^ CTRL_INIT);
		settle();
		if (i >= resched_from && (i & (P40_RESCHED_BYTES - 1)) == P40_RESCHED_BYTES - 1)
			cond_resched();
	}
	set_data(t, 0x00);
}

/*
 * Reads `len` bytes behind a running FDC-to-buffer DMA. A byte is fetched
 * (opcode-6 command edge) only while STATUS bit 7 reports data in the FIFO.
 * While it is empty the control command is latched, without a data strobe, so
 * that STATUS bit 3 shows the FDC interrupt: an interrupt with the FIFO still
 * empty means the command ended early (trusted only if bit 3 was low at the
 * start, as in p40_dma_wait). Returns the number of bytes read.
 */
static unsigned int p40_stream_read(struct bpfd_pp *t, u8 *buf, unsigned int len,
				    unsigned long deadline)
{
	bool fetching = false, trust;
	unsigned int i = 0;
	u8 s;

	p40_cmd(t, P40_OP_CTRL);			/* latch only: no INIT edge */
	set_data(t, 0x00);
	trust = !(status(t) & P40_ST_IRQ);
	while (i < len) {
		s = status(t);
		if (!(s & P40_ST_EMPTY)) {
			if (!fetching) {
				set_data(t, P40_OP_BUF_RD);
				settle();
				fetching = true;
			}
			set_ctrl(t, t->ctrl ^ CTRL_AUTOFD);	/* fetch the next byte */
			settle();
			buf[i++] = p40_sample(t, true);
			continue;
		}
		if (fetching) {
			p40_cmd(t, P40_OP_CTRL);		/* latch only: no INIT edge */
			set_data(t, 0x00);
			fetching = false;
			continue;
		}
		if (trust && (s & P40_ST_IRQ))
			break;
		if (time_after(jiffies, deadline))
			break;
		usleep_range(50, 100);		/* the FIFO holds the whole transfer */
	}
	if (fetching) {
		p40_cmd(t, P40_OP_CTRL);
		set_data(t, 0x00);
	}
	return i;
}

/* With the control command latched: waits for STATUS bit 3 (FDC interrupt). */
static bool p40_wait_irq(struct bpfd_pp *t, unsigned long deadline)
{
	while (!(status(t) & P40_ST_IRQ)) {
		if (time_after(jiffies, deadline))
			return false;
		usleep_range(20, 50);
	}
	return true;
}

/* Normal end, or end of cylinder without terminal count (ST1 EN only). */
static bool first_ended_ok(const u8 *r, unsigned int k)
{
	return k == 7 && (!(r[0] & 0xC0) || ((r[0] & 0xC0) == 0x40 && r[1] == 0x80 && !r[2]));
}

/*
 * READ DATA or WRITE DATA with the buffer streamed during the DMA (40772
 * FIFO, notes protocol-40772.md). Read: pointers reset, DMA start, command,
 * then p40_stream_read. Write: pointers reset, P40_PREFILL bytes, DMA start
 * at the current pointers, command, then the rest written ahead of the DMA;
 * the host loop is several times faster than the FDC byte rate.
 *
 * With a second command the DMA covers both. The end of the first command
 * is seen from its byte count (read: no DMA request is then pending, so MSR
 * is polled) or from STATUS bit 3 (write); its results are read and the
 * second command is issued in the gap that follows. Otherwise the FDC
 * registers are accessed again only after the last byte has been
 * transferred (read) or STATUS bit 3 rose (write).
 */
static int t_fdc_stream(void *ctx, struct bpfd_stream *s)
{
	struct bpfd_pp *t = ctx;
	unsigned int len = s->len, first = s->cmd2 ? s->len1 : len;
	unsigned int pre = 0, got = 0;
	unsigned long deadline;
	ktime_t t_end1, t_cmd2 = 0;
	bool trust;
	int ret;

	if (t->board != BOARD_40772)
		return -EOPNOTSUPP;
	if (!len || len > P40_BUF_BYTES || s->ncmd > 16 ||
	    (s->cmd2 && (!first || first >= len || s->ncmd2 > 16)))
		return -EINVAL;
	s->nres = 0;
	s->nres1 = 0;
	t->sense_held = false;
	p40_ctl(t, 0x00);
	p40_cmd(t, P40_OP_CLEAR);
	if (s->write) {
		pre = min_t(unsigned int, len, P40_PREFILL);
		p40_buf_write(t, s->buf, pre, len);
	}
	t->dma_count = len - 1;
	ret = p40_dma_start(t, !s->write, true);
	if (ret)
		goto out;
	trust = !(status(t) & P40_ST_IRQ);		/* control command latched */
	ret = fdc_command_phase(t, s->cmd, s->ncmd, s->timeout_ms);
	if (ret)
		goto out;
	deadline = jiffies + msecs_to_jiffies(s->timeout_ms) + 1;

	if (s->write) {
		p40_buf_write(t, s->buf + pre, len - pre, P40_RESCHED_BYTES);
		p40_cmd(t, P40_OP_CTRL);		/* latch only: no INIT edge */
		set_data(t, 0x00);
		if (!s->cmd2) {
			p40_dma_wait(t, s->timeout_ms);
		} else if (!trust || !p40_wait_irq(t, deadline)) {
			dev_dbg(&t->pardev->dev, "code %u: split write: no end of the first command "
				"(STATUS bit 3 %s)\n", t->code, trust ? "timed out" : "set at start");
			ret = -ETIMEDOUT;		/* the FDC may still be busy: reset */
			goto out;
		}
		got = first;
	} else {
		got = p40_stream_read(t, s->buf, first, deadline);
	}

	if (s->cmd2) {
		t_end1 = ktime_get();
		ret = fdc_result_phase(t, s->timeout_ms, s->res1, &s->nres1);
		if (ret)
			goto out;
		if (!first_ended_ok(s->res1, s->nres1))
			goto out;			/* second command not issued */
		if (got < first) {
			ret = -EIO;			/* normal end, data missing */
			goto out;
		}
		ret = fdc_command_phase(t, s->cmd2, s->ncmd2, s->timeout_ms);
		if (ret)
			goto out;
		t_cmd2 = ktime_get();
		if (s->write) {
			p40_cmd(t, P40_OP_CTRL);	/* latch only: no INIT edge */
			set_data(t, 0x00);
			p40_dma_wait(t, s->timeout_ms);
			got = len;
		} else {
			got += p40_stream_read(t, s->buf + first, len - first, deadline);
		}
	}
	if (got < len)
		dev_dbg(&t->pardev->dev, "code %u: streamed read ended after %u of %u bytes\n",
			t->code, got, len);

	ret = fdc_result_phase(t, s->timeout_ms, s->res, &s->nres);
	if (!ret && got < len && s->nres == 7 && !(s->res[0] & 0xC0))
		ret = -EIO;				/* normal end, data missing */
	if (s->cmd2 && t_cmd2)
		dev_dbg(&t->pardev->dev, "code %u: split %s, %u + %u bytes: second command issued "
			"%lld us after the first ended, done %lld ms later\n", t->code,
			s->write ? "write" : "read", first, len - first,
			ktime_us_delta(t_cmd2, t_end1), ktime_ms_delta(ktime_get(), t_cmd2));
out:
	p40_ctl(t, 0x00);
	t->dma_len = 0;
	return ret;
}

static int t_buf_read(void *ctx, u8 *buf, unsigned int n)
{
	struct bpfd_pp *t = ctx;
	unsigned int i;

	if (t->board == BOARD_40772) {
		set_data(t, P40_OP_BUF_RD);
		cmd_delay();
		for (i = 0; i < n; i++) {
			set_ctrl(t, t->ctrl ^ CTRL_AUTOFD);	/* next byte */
			settle();
			buf[i] = p40_sample(t, true);
			if ((i & 1023) == 1023)
				cond_resched();
		}
		return 0;
	}
	p50_select(t, BP_REG_BUFFER);
	set_ctrl(t, t->ctrl & ~CTRL_STROBE);		/* read direction */
	settle();
	for (i = 0; i < n; i++) {
		buf[i] = p50_read_byte(t);
		if ((i & 1023) == 1023)
			cond_resched();
	}
	return 0;
}

static int t_buf_write(void *ctx, const u8 *buf, unsigned int n)
{
	struct bpfd_pp *t = ctx;
	unsigned int i;

	if (!n)
		return 0;
	if (t->board == BOARD_40772) {
		if (n > P40_BUF_BYTES)
			return -EINVAL;
		p40_buf_write(t, buf, n, 0);
		return 0;
	}
	p50_select(t, BP_REG_BUFFER);
	set_data(t, buf[0]);
	settle();
	set_ctrl(t, t->ctrl | CTRL_STROBE);		/* write direction */
	for (i = 0; i < n; i++) {
		p50_write_byte(t, buf[i]);
		if ((i & 1023) == 1023)
			cond_resched();
	}
	return 0;
}

static const struct bpfd_transport_ops bpfd_pp_ops = {
	.session_begin = t_session_begin,
	.session_end = t_session_end,
	.reg_read = t_reg_read,
	.reg_write = t_reg_write,
	.fdc_cmd = t_fdc_cmd,
	.buf_read = t_buf_read,
	.buf_write = t_buf_write,
	.fdc_chain = t_fdc_chain,
	.unit_info = t_unit_info,
	.ee_read = t_ee_read,
	.fdc_stream = t_fdc_stream,
};

/* --- unit discovery --- */

static bool unit_attached(struct bpfd_pp *t, int code)
{
	unsigned int i;

	for (i = 0; i < t->nunits; i++)
		if (t->unit_codes[i] == code)
			return true;
	return false;
}

/* Called with units_lock held. */
static void try_unit(struct bpfd_pp *t, int code, bool quiet)
{
	struct bpfd_unit *u;

	if (t->nunits == BPFD_PP_MAX_UNITS || unit_attached(t, code))
		return;
	u = bpfd_unit_create(&bpfd_pp_ops, t, code, &t->pardev->dev);
	if (IS_ERR(u)) {
		if (!quiet || PTR_ERR(u) != -ENODEV)
			dev_info(&t->pardev->dev, "unit %d: not attached (%ld)\n", code,
				 PTR_ERR(u));
		return;
	}
	t->unit_codes[t->nunits] = code;
	t->units[t->nunits++] = u;
}

static unsigned int discover(struct bpfd_pp *t)
{
	unsigned int before;
	int i;

	mutex_lock(&t->units_lock);
	before = t->nunits;
	if (ncodes) {
		for (i = 0; i < ncodes; i++)
			if (codes[i] >= 0 && codes[i] <= 255)
				try_unit(t, codes[i], false);
	} else {
		for (i = 0; i <= BPFD_PP_SCAN_MAX; i++)
			try_unit(t, i, true);
	}
	i = t->nunits - before;
	mutex_unlock(&t->units_lock);
	return i;
}

static ssize_t rescan_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct bpfd_pp *t = to_pardevice(dev)->private;

	dev_info(dev, "rescan: %u new unit(s)\n", discover(t));
	return count;
}
static DEVICE_ATTR_WO(rescan);

static struct attribute *bpfd_pp_attrs[] = {
	&dev_attr_rescan.attr,
	NULL
};
ATTRIBUTE_GROUPS(bpfd_pp);

/* --- parport driver --- */

static bool port_selected(int number)
{
	int i;

	if (!nports)
		return true;
	for (i = 0; i < nports; i++)
		if (ports[i] == number)
			return true;
	return false;
}

static void bpfd_pp_attach(struct parport *port)
{
	struct pardev_cb cb = { };
	struct bpfd_pp *t;

	if (!port_selected(port->number))
		return;
	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (!t)
		return;
	t->port = port;
	memset(t->rate, 0xFF, sizeof(t->rate));
	mutex_init(&t->session_lock);
	mutex_init(&t->units_lock);
	cb.private = t;
	t->pardev = parport_register_dev_model(port, DRV_NAME, &cb, port->number);
	if (!t->pardev) {
		kfree(t);
		return;
	}
	mutex_lock(&bpfd_pp_list_lock);
	list_add(&t->node, &bpfd_pp_list);
	mutex_unlock(&bpfd_pp_list_lock);

	if (!discover(t))
		dev_info(&t->pardev->dev, "%s: no floppy units found; write to rescan to retry\n",
			 port->name);
}

static void bpfd_pp_free(struct bpfd_pp *t)
{
	unsigned int i;

	for (i = 0; i < t->nunits; i++)
		bpfd_unit_destroy(t->units[i]);
	parport_unregister_device(t->pardev);
	kfree(t);
}

static void bpfd_pp_detach(struct parport *port)
{
	struct bpfd_pp *t, *n;

	mutex_lock(&bpfd_pp_list_lock);
	list_for_each_entry_safe(t, n, &bpfd_pp_list, node) {
		if (t->port != port)
			continue;
		list_del(&t->node);
		bpfd_pp_free(t);
	}
	mutex_unlock(&bpfd_pp_list_lock);
}

static struct parport_driver bpfd_pp_driver = {
	.name = DRV_NAME,
	.match_port = bpfd_pp_attach,
	.detach = bpfd_pp_detach,
	.devmodel = true,
	.driver = {
		.dev_groups = bpfd_pp_groups,
	},
};

static int __init bpfd_pp_init(void)
{
	return parport_register_driver(&bpfd_pp_driver);
}

static void __exit bpfd_pp_exit(void)
{
	parport_unregister_driver(&bpfd_pp_driver);
}

module_init(bpfd_pp_init);
module_exit(bpfd_pp_exit);

MODULE_DESCRIPTION("Backpack floppy on a native parallel port (50772 and 40772 boards)");
MODULE_LICENSE("GPL");
