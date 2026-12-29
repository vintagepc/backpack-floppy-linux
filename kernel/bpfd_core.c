// SPDX-License-Identifier: GPL-2.0
/*
 * Backpack parallel-port floppy (Micro Solutions 50772 board with PC8477 FDC,
 * 40772 board with MCS3201 FDC): transport-independent block driver core.
 *
 * The FDC is reached through the 50772 register window (bpfd.h); transports
 * for other boards translate it. Data moves between the FDC and the board's
 * buffer RAM by on-board DMA; the host streams the buffer through register
 * 0x80. Interrupt waits are implemented by the transport.
 *
 * Block devices: bp<code>fd<N>, one per drive configured in the unit's
 * EEPROM (words 3 and 4) or in the `types` parameter. Media geometry is
 * detected on open after a media change. Reads are served from a
 * one-cylinder cache per drive filled by a multi-track READ DATA; writes are
 * issued per contiguous run within a track and update the cache.
 *
 * At attach the buffer RAM is tested (`dramtest`); a unit with a failing
 * buffer is not attached.
 *
 * The unit's configuration EEPROM (93C46) is only ever read: the microwire
 * helpers emit the READ instruction exclusively, and the device stays
 * write-disabled without an EWEN instruction.
 */

#include <linux/blk-mq.h>
#include <linux/blkdev.h>
#include <linux/capability.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/fd.h>
#include <linux/hdreg.h>
#include <linux/idr.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include "bpfd.h"

#define BPFD_MAX_DRIVES		2
#define BPFD_SECTOR		512
#define BPFD_MAX_SPT		36
#define BPFD_SPINUP_MS		500
#define BPFD_XFER_TIMEOUT_MS	3000
#define BPFD_SEEK_TIMEOUT_MS	3000
#define BPFD_ID_TIMEOUT_MS	1000
#define BPFD_MAX_RQ_SECTORS	256	/* request size limit, 128 KiB */
#define BPFD_BUF_HALF		0x10000	/* second cylinder slot in the board buffer */

/* DOR bits */
#define DOR_DMA_GATE		0x08
#define DOR_NRESET		0x04
#define DOR_MOTOR(n)		(0x10 << (n))
#define DOR_MOTORS		(DOR_MOTOR(0) | DOR_MOTOR(1))
#define DOR_IDLE		(DOR_DMA_GATE | DOR_NRESET)
/*
 * MTR2 (DOR bit 6) is wired to drive-cable pin 2 on this board instead of the
 * controller's DENSEL output; asserted selects the low-density mode of
 * drives that use pin 2 (bench-verified on a 3.5" drive: HD media unreadable
 * when asserted).
 */
#define DOR_DENSEL_LOW		0x40

/* FDC commands */
#define FD_SPECIFY		0x03
#define FD_SENSE_DRIVE		0x04
#define FD_WRITE		0x45	/* MFM */
#define FD_READ			0x46	/* MFM */
#define FD_RECAL		0x07
#define FD_SENSE_INT		0x08
#define FD_READ_ID		0x4A	/* MFM */
#define FD_SEEK			0x0F
#define FD_VERSION		0x10
#define FD_MT			0x80

#define ST0_IC			0xC0
#define ST0_SE			0x20
#define ST1_NW			0x02
#define ST1_EN			0x80
#define ST3_WP			0x40

/* DCR data-rate codes */
#define RATE_500K		0
#define RATE_300K		1
#define RATE_250K		2
#define RATE_1M			3

static unsigned int poll;
module_param(poll, uint, 0444);
MODULE_PARM_DESC(poll, "Media change polling interval in seconds; 0 = off (default). "
		 "Detecting insertion steps the head of an empty drive once per interval.");

static unsigned int spindown = 5;
module_param(spindown, uint, 0644);
MODULE_PARM_DESC(spindown, "Seconds a drive motor keeps running after the drive's last use "
		 "(default 5)");

static bool densel = true;
module_param(densel, bool, 0644);
MODULE_PARM_DESC(densel, "Drive the density select line (cable pin 2) from the data rate: "
		 "low density at 250/300 kbps (default on; most drives ignore it)");

static unsigned int retries = 6;
module_param(retries, uint, 0644);
MODULE_PARM_DESC(retries, "Attempts per transfer on the plain path, with recalibration "
		 "between attempts (default 6)");

static bool dramtest = true;
module_param(dramtest, bool, 0644);
MODULE_PARM_DESC(dramtest, "Test the unit's buffer RAM at attach and refuse a unit that fails "
		 "(default on)");

static bool stream = true;
module_param(stream, bool, 0644);
MODULE_PARM_DESC(stream, "Transfer the buffer while the DMA runs, on boards that support it "
		 "(default on); retries use the sequential path");

static bool rotate = true;
module_param(rotate, bool, 0644);
MODULE_PARM_DESC(rotate, "Streamed whole-cylinder transfers start at the next sector under the "
		 "head instead of sector 1 (default on)");

#define BPFD_MAX_TYPE_ARGS	8
static char *type_args[BPFD_MAX_TYPE_ARGS];
static int ntype_args;
module_param_array_named(types, type_args, charp, &ntype_args, 0444);
MODULE_PARM_DESC(types, "Drive types overriding the unit's EEPROM, per unit: CODE:T0[:T1], "
		 "T = EEPROM type code 0-8 or - for no drive (e.g. 68:7:2)");

static int bpfd_major;
static DEFINE_IDA(bpfd_minors);

/* EEPROM drive type codes (reference driver translation table). */
static const char *const drive_type_names[] = {
	[0] = "5.25\" 360K",
	[1] = "720K (no change line)",
	[2] = "5.25\" 1.2M",
	[3] = "5.25\" 1.2M",
	[4] = "8\"",
	[5] = "3.5\" 720K",
	[6] = "3.5\" 720K (2X)",
	[7] = "3.5\" 1.44M",
	[8] = "3.5\" 2.88M",
};

static const char *drive_type_name(u8 type)
{
	return type < ARRAY_SIZE(drive_type_names) ? drive_type_names[type] : "unknown";
}

/* Common format name for a detected geometry, or NULL. */
static const char *media_name(unsigned int cyls, unsigned int heads, unsigned int spt)
{
	unsigned int kib = cyls * heads * spt / 2;

	switch (kib) {
	case 160: case 180: case 320: case 360: case 720:
	case 1200: case 1440: case 2880:
		break;
	default:
		return NULL;
	}
	return kib == 160 ? "160K" : kib == 180 ? "180K" : kib == 320 ? "320K" :
	       kib == 360 ? "360K" : kib == 720 ? "720K" : kib == 1200 ? "1.2M" :
	       kib == 1440 ? "1.44M" : "2.88M";
}

struct bpfd_unit;

/* Media format parameters (512-byte sectors, MFM). */
struct bpfd_geom {
	u8 cyls;
	u8 heads;
	u8 spt;
	u8 rate;			/* DCR code */
	u8 gpl;				/* read/write gap length */
	u8 fmt_gap;			/* FORMAT TRACK gap 3 */
	u8 step;			/* 1, or 2 for 40-track media in an 80-track drive */
};

struct bpfd_drive {
	struct bpfd_unit *unit;
	unsigned int nr;		/* FDC drive select (EEPROM slot) */
	unsigned int idx;		/* position among the unit's defined drives; names the disk */
	u8 type;			/* EEPROM drive type code */
	struct gendisk *disk;
	struct blk_mq_tag_set tag_set;
	int minor;

	unsigned long last_use;		/* jiffies of the last access (motor timer) */
	bool media_ok;
	bool changed;			/* change seen by the request path, not yet reported */
	bool present;			/* media presence as last reported */
	bool recal_needed;
	bool wp;
	u8 rate;
	u8 spt;
	u8 heads;
	u8 cyls;
	u8 step;
	u8 gpl;
	u8 fmt_gap;
	bool user_geom;			/* geometry set by FDSETPRM for the current media */
	bool def_valid;			/* default set by FDDEFPRM */
	struct bpfd_geom def;

	u8 *cache;			/* last cylinder read, natural sector order */
	int cache_cyl;			/* -1 = empty */
	unsigned int attempt;		/* attempt number within with_retries() */
	u8 *raw;			/* staging for a streamed cylinder */
	u8 *rqbuf;			/* request bounce buffer */

	struct {			/* transfer failure diagnostics (sysfs bpfd_diag) */
		unsigned int fast_fail;	/* fast-path failures (fallback used) */
		unsigned int retry;	/* failed attempts on the plain path */
		unsigned int hard_fail;	/* failures reported to the block layer */
		const char *what;
		u8 cyl;
		u8 start;
		int ret;
		u8 res[7];
		bool res_valid;
	} diag;
};

#define BPFD_EE_SERIAL_WORD	55	/* 4 words, ASCII, low byte first (one unit observed) */
#define BPFD_EE_SERIAL_LEN	8

struct bpfd_unit {
	const struct bpfd_transport_ops *ops;
	void *ctx;
	u8 code;
	struct bpfd_unit_info info;
	bool chain;			/* pipelined transfers (fdc_chain, two buffer slots) */
	bool stream;			/* fdc_stream present and not refused by the board */
	char serial[BPFD_EE_SERIAL_LEN + 1];	/* empty if not found */
	struct device *parent;
	struct mutex lock;
	u8 dor;
	int cur_rate;			/* -1 = unknown */
	struct bpfd_drive drv[BPFD_MAX_DRIVES];
	unsigned int ndrives;
	struct delayed_work motor_off;
};

/* --- register helpers (called inside a session) --- */

static int reg_wr(struct bpfd_unit *u, u8 reg, u8 val)
{
	return u->ops->reg_write(u->ctx, reg, &val, 1);
}

static int reg_wr24(struct bpfd_unit *u, u8 reg, u32 val)
{
	u8 v[3] = { val & 0xFF, (val >> 8) & 0xFF, (val >> 16) & 0xFF };

	return u->ops->reg_write(u->ctx, reg, v, 3);
}

static int fdc(struct bpfd_unit *u, const u8 *cmd, unsigned int n, unsigned int flags,
	       unsigned int timeout_ms, u8 *res, unsigned int *nres)
{
	unsigned int dummy;

	return u->ops->fdc_cmd(u->ctx, cmd, n, flags, timeout_ms, res, nres ? nres : &dummy);
}

static int set_dor(struct bpfd_unit *u, u8 dor)
{
	int ret = reg_wr(u, BP_REG_DOR, dor);

	if (!ret)
		u->dor = dor;
	return ret;
}

/* --- EEPROM (93C46), READ instruction only --- */

static int ee_clock(struct bpfd_unit *u, u8 *p6, int bit)
{
	u8 v[3];

	*p6 = (*p6 & ~0x03) | (bit ? 0x02 : 0);
	v[0] = *p6;
	v[1] = *p6 | 0x01;
	v[2] = *p6;
	return u->ops->reg_write(u->ctx, BP_REG_EEPROM, v, 3);
}

/* 50772 register sequence: port 6 = EN/CS/DI/SK, DO on port 0 bit 7. */
static int ee_read_word_regs(struct bpfd_unit *u, u8 addr, u16 *word)
{
	/* start bit 1, READ opcode 10, 6 address bits MSB first */
	static const u8 insn[3] = { 1, 1, 0 };
	u8 p6 = 0, v;
	int i, ret;

	p6 |= 0x08;				/* EN */
	ret = reg_wr(u, BP_REG_EEPROM, p6);
	p6 |= 0x04;				/* CS */
	ret = ret ?: reg_wr(u, BP_REG_EEPROM, p6);
	for (i = 0; i < 3 && !ret; i++)
		ret = ee_clock(u, &p6, insn[i]);
	for (i = 5; i >= 0 && !ret; i--)
		ret = ee_clock(u, &p6, (addr >> i) & 1);
	*word = 0;
	for (i = 0; i < 16 && !ret; i++) {
		ret = ee_clock(u, &p6, 1);
		ret = ret ?: u->ops->reg_read(u->ctx, BP_REG_EEDO, &v);
		*word = (*word << 1) | (v >> 7);
	}
	p6 &= ~0x04;
	ret = ret ?: reg_wr(u, BP_REG_EEPROM, p6);
	p6 &= ~0x08;
	ret = ret ?: reg_wr(u, BP_REG_EEPROM, p6);
	return ret;
}

/* Reads EEPROM words first..first+n-1 (READ instruction only). */
static int ee_read_words(struct bpfd_unit *u, u8 first, unsigned int n, u16 *words)
{
	unsigned int i;
	int ret = -EOPNOTSUPP;

	if (u->ops->ee_read) {
		ret = 0;
		for (i = 0; i < n && !ret; i++)
			ret = u->ops->ee_read(u->ctx, first + i, &words[i]);
		if (ret != -EOPNOTSUPP)
			return ret;
	}
	ret = reg_wr(u, BP_REG_EEGATE, 0x40);
	for (i = 0; i < n && !ret; i++)
		ret = ee_read_word_regs(u, first + i, &words[i]);
	reg_wr(u, BP_REG_EEGATE, 0x00);
	return ret;
}

/* --- FDC primitives --- */

/*
 * Resets the FDC through DOR bit 2 and services the post-reset interrupt.
 * Motor-enable and drive-select bits are restored so that a running drive
 * stays selected and spinning.
 */
static int fdc_reset(struct bpfd_unit *u)
{
	u8 keep = u->dor & 0xF3, res[16];
	int i, ret;

	ret = reg_wr(u, BP_REG_DOR, DOR_DMA_GATE | keep);
	if (ret)
		return ret;
	udelay(10);
	ret = set_dor(u, DOR_IDLE | keep);
	ret = ret ?: fdc(u, NULL, 0, BPFD_CMD_WAIT_IRQ, 500, NULL, NULL);
	for (i = 0; i < 4 && !ret; i++) {
		u8 cmd = FD_SENSE_INT;

		ret = fdc(u, &cmd, 1, 0, 500, res, NULL);
	}
	u->cur_rate = -1;
	for (i = 0; i < BPFD_MAX_DRIVES; i++)
		u->drv[i].recal_needed = true;
	return ret;
}

static int sense_int(struct bpfd_unit *u, u8 *st0, u8 *pcn)
{
	u8 cmd = FD_SENSE_INT, res[16];
	unsigned int n;
	int ret = fdc(u, &cmd, 1, 0, 500, res, &n);

	if (ret)
		return ret;
	if (n != 2)
		return -EIO;
	*st0 = res[0];
	*pcn = res[1];
	return 0;
}

static int select_drive(struct bpfd_drive *d)
{
	struct bpfd_unit *u = d->unit;
	u8 dor = (u->dor & 0xF0) | DOR_IDLE | DOR_MOTOR(d->nr) | d->nr;
	bool spin = !(u->dor & DOR_MOTOR(d->nr));
	int ret;

	d->last_use = jiffies;
	if (dor != u->dor) {
		ret = set_dor(u, dor);
		if (ret)
			return ret;
	}
	if (spin)
		msleep(BPFD_SPINUP_MS);
	return 0;
}

static int set_rate(struct bpfd_unit *u, u8 rate)
{
	static const u8 spec[3] = { FD_SPECIFY, 0xDF, 0x02 };	/* SRT 3/6 ms, HUT max, HLT 1, DMA */
	int ret;

	u8 dens = (densel && (rate == RATE_250K || rate == RATE_300K)) ? DOR_DENSEL_LOW : 0;

	if ((u->dor & DOR_DENSEL_LOW) != dens) {
		ret = set_dor(u, (u->dor & ~DOR_DENSEL_LOW) | dens);
		if (ret)
			return ret;
	}
	if (u->cur_rate == rate)
		return 0;
	ret = reg_wr(u, BP_REG_DCR, rate);
	ret = ret ?: fdc(u, spec, 3, 0, 500, NULL, NULL);
	if (!ret)
		u->cur_rate = rate;
	return ret;
}

static int recal(struct bpfd_drive *d)
{
	u8 cmd[2] = { FD_RECAL, d->nr }, st0, pcn;
	int i, ret;

	/* RECALIBRATE stops after 77 step pulses; repeat for 80-track drives. */
	for (i = 0; i < 2; i++) {
		ret = fdc(d->unit, cmd, 2, BPFD_CMD_WAIT_IRQ, BPFD_SEEK_TIMEOUT_MS, NULL, NULL);
		ret = ret ?: sense_int(d->unit, &st0, &pcn);
		if (ret)
			return ret;
		if ((st0 & (ST0_IC | ST0_SE)) == ST0_SE && pcn == 0) {
			d->recal_needed = false;
			return 0;
		}
	}
	return -EIO;
}

static int seek(struct bpfd_drive *d, u8 phys)
{
	u8 cmd[3] = { FD_SEEK, d->nr, phys }, st0, pcn;
	int ret;

	if (d->recal_needed) {
		ret = recal(d);
		if (ret)
			return ret;
	}
	ret = fdc(d->unit, cmd, 3, BPFD_CMD_WAIT_IRQ, BPFD_SEEK_TIMEOUT_MS, NULL, NULL);
	ret = ret ?: sense_int(d->unit, &st0, &pcn);
	if (ret)
		return ret;
	if ((st0 & ST0_IC) || pcn != phys) {
		d->recal_needed = true;
		return -EIO;
	}
	return 0;
}

/* READ ID on the current cylinder; returns the 7 result bytes. */
static int read_id(struct bpfd_drive *d, u8 head, u8 *res)
{
	u8 cmd[2] = { FD_READ_ID, (head << 2) | d->nr };
	unsigned int n;
	int ret = fdc(d->unit, cmd, 2, 0, BPFD_ID_TIMEOUT_MS, res, &n);

	if (ret)
		return ret;
	if (n != 7)
		return -EIO;
	return (res[0] & ST0_IC) ? -EIO : 0;
}

/*
 * --- media change: DIR bit 7, 0 = changed/absent on the 50772 (PC8477), 1 on
 * the 40772 (MCS3201); see protocol notes ---
 */

static bool dir_changed(struct bpfd_unit *u, u8 dir)
{
	return u->info.dskchg_high ? (dir & 0x80) : !(dir & 0x80);
}

static int media_changed(struct bpfd_drive *d, bool *changed)
{
	u8 dir;
	int ret = select_drive(d);

	ret = ret ?: d->unit->ops->reg_read(d->unit->ctx, BP_REG_DIR, &dir);
	if (!ret)
		*changed = dir_changed(d->unit, dir);
	return ret;
}

/* Clears the change latch with a step pulse; false if no media is present. */
static int media_present(struct bpfd_drive *d, bool *present)
{
	bool changed;
	int ret;

	ret = media_changed(d, &changed);
	if (ret || !changed) {
		*present = !ret;
		return ret;
	}
	d->recal_needed = true;
	ret = seek(d, 1);
	ret = ret ?: seek(d, 0);
	ret = ret ?: media_changed(d, &changed);
	*present = !ret && !changed;
	return ret;
}

/* --- geometry detection --- */

static void rate_candidates(u8 type, const u8 **list, unsigned int *n)
{
	static const u8 hd35[] = { RATE_500K, RATE_250K };
	static const u8 ed35[] = { RATE_1M, RATE_500K, RATE_250K };
	static const u8 hd525[] = { RATE_500K, RATE_300K };
	static const u8 dd[] = { RATE_250K };

	switch (type) {
	case 7:
		*list = hd35;
		*n = ARRAY_SIZE(hd35);
		break;
	case 8:
		*list = ed35;
		*n = ARRAY_SIZE(ed35);
		break;
	case 2:
	case 3:
		*list = hd525;
		*n = ARRAY_SIZE(hd525);
		break;
	default:
		*list = dd;
		*n = ARRAY_SIZE(dd);
		break;
	}
}

static bool drive_80_track(u8 type)
{
	return type != 0;		/* type 0: 360K 40-track drive */
}

/* FORMAT TRACK gap 3 (PC8477 datasheet, typical values for PC media). */
static u8 fmt_gap_for(u8 rate, u8 spt)
{
	switch (spt) {
	case 9:
		return 0x50;
	case 15:
		return 0x54;
	case 18:
		return 0x6C;
	case 36:
		return 0x53;
	default:
		return (rate == RATE_500K || rate == RATE_1M) ? 0x0C : 0x50;
	}
}

static void geom_get(const struct bpfd_drive *d, struct bpfd_geom *g)
{
	g->cyls = d->cyls;
	g->heads = d->heads;
	g->spt = d->spt;
	g->rate = d->rate;
	g->gpl = d->gpl;
	g->fmt_gap = d->fmt_gap;
	g->step = d->step;
}

static void geom_set(struct bpfd_drive *d, const struct bpfd_geom *g)
{
	d->cyls = g->cyls;
	d->heads = g->heads;
	d->spt = g->spt;
	d->rate = g->rate;
	d->gpl = g->gpl;
	d->fmt_gap = g->fmt_gap;
	d->step = g->step;
}

/* Native format of a drive type (used for unreadable/blank media). */
static void geom_native(u8 type, struct bpfd_geom *g)
{
	static const struct bpfd_geom native[] = {
		[0] = { 40, 2,  9, RATE_250K, 0x2A, 0x50, 1 },	/* 5.25" 360K */
		[1] = { 80, 2,  9, RATE_250K, 0x2A, 0x50, 1 },	/* 720K */
		[2] = { 80, 2, 15, RATE_500K, 0x1B, 0x54, 1 },	/* 5.25" 1.2M */
		[3] = { 80, 2, 15, RATE_500K, 0x1B, 0x54, 1 },	/* 5.25" 1.2M */
		[4] = { 77, 2, 15, RATE_500K, 0x1B, 0x54, 1 },	/* 8" */
		[5] = { 80, 2,  9, RATE_250K, 0x2A, 0x50, 1 },	/* 3.5" 720K */
		[6] = { 80, 2,  9, RATE_250K, 0x2A, 0x50, 1 },	/* 3.5" 720K */
		[7] = { 80, 2, 18, RATE_500K, 0x1B, 0x6C, 1 },	/* 3.5" 1.44M */
		[8] = { 80, 2, 18, RATE_500K, 0x1B, 0x6C, 1 },	/* 3.5" 2.88M drive: 1.44M */
	};

	*g = native[type < ARRAY_SIZE(native) ? type : 7];
}

/* Geometry for operations without readable media: FDDEFPRM value or native. */
static void geom_fallback(const struct bpfd_drive *d, struct bpfd_geom *g)
{
	if (d->def_valid)
		*g = d->def;
	else
		geom_native(d->type, g);
}

/* Determines the media format from sector IDs; -EMEDIUMTYPE if unreadable. */
static int probe_geometry(struct bpfd_drive *d)
{
	struct bpfd_unit *u = d->unit;
	const u8 *rates;
	unsigned int nrates, i;
	u8 res[16] = {};
	int ret, k;

	rate_candidates(d->type, &rates, &nrates);
	for (i = 0; i < nrates; i++) {
		ret = set_rate(u, rates[i]);
		ret = ret ?: seek(d, 0);
		if (ret)
			return ret;
		ret = read_id(d, 0, res);
		dev_dbg(u->parent, "%s: READ ID at rate %u: %d, %7ph\n", d->disk->disk_name,
			rates[i], ret, res);
		if (ret == -ETIMEDOUT)
			fdc_reset(u);
		if (!ret)
			break;
	}
	if (i == nrates)
		return -EMEDIUMTYPE;
	d->rate = rates[i];

	/* Sectors per track: highest sector number over more than one revolution. */
	d->spt = res[5];
	for (k = 0; k < BPFD_MAX_SPT + 2; k++) {
		ret = read_id(d, 0, res);
		if (ret)
			return ret == -ETIMEDOUT ? ret : -EMEDIUMTYPE;
		d->spt = max(d->spt, res[5]);
	}
	if (!d->spt || d->spt > BPFD_MAX_SPT || res[6] != 2)
		return -EMEDIUMTYPE;

	d->heads = read_id(d, 1, res) ? 1 : 2;

	/*
	 * Track pitch: double-density media in the 80-track 5.25" HD drive is
	 * 40-track media; it is double-stepped if cylinder 1 is found at
	 * physical track 2 (media written at 80-track pitch is single-stepped).
	 */
	d->step = 1;
	d->cyls = drive_80_track(d->type) ? 80 : 40;
	if ((d->type == 2 || d->type == 3) && d->rate != RATE_500K) {
		ret = seek(d, 2);
		ret = ret ?: read_id(d, 0, res);
		if (ret)
			return ret;
		if (res[3] == 1)
			d->step = 2;
		d->cyls = 40;
	}

	d->gpl = d->rate == RATE_500K || d->rate == RATE_1M ? 0x1B : 0x2A;
	d->fmt_gap = fmt_gap_for(d->rate, d->spt);
	return 0;
}

static int sense_wp(struct bpfd_drive *d)
{
	u8 cmd[2] = { FD_SENSE_DRIVE, d->nr }, res[16];
	unsigned int n;
	int ret = fdc(d->unit, cmd, 2, 0, 500, res, &n);

	if (!ret)
		d->wp = n >= 1 && (res[0] & ST3_WP);
	return ret;
}

/*
 * Establishes the media geometry: geometry set by FDSETPRM for the current
 * media takes precedence; otherwise it is probed; media that is present but
 * unreadable (e.g. unformatted) gets the FDDEFPRM or native geometry, so that
 * it can be opened and formatted.
 */
static int detect_media(struct bpfd_drive *d)
{
	struct bpfd_unit *u = d->unit;
	const char *source = "detected";
	struct bpfd_geom g;
	bool present;
	int ret;

	d->media_ok = false;
	d->cache_cyl = -1;
	ret = media_present(d, &present);
	if (ret)
		return ret;
	if (!present)
		return -ENOMEDIUM;

	if (d->user_geom) {
		source = "set by FDSETPRM";
	} else {
		ret = probe_geometry(d);
		if (ret == -EMEDIUMTYPE) {
			geom_fallback(d, &g);
			geom_set(d, &g);
			source = d->def_valid ? "unreadable media, FDDEFPRM geometry" :
						"unreadable media, native geometry";
		} else if (ret) {
			return ret;
		}
	}

	if (d->heads * d->spt * BPFD_SECTOR > u->info.buf_bytes) {
		dev_warn(u->parent, "%s: %u-sector cylinders exceed the %u-byte buffer of the %s board\n",
			 d->disk->disk_name, d->heads * d->spt, u->info.buf_bytes, u->info.board);
		return -EMEDIUMTYPE;
	}
	ret = sense_wp(d);
	if (ret)
		return ret;
	d->media_ok = true;
	dev_info(u->parent, "%s: %s media (%s), %u cyl, %u head(s), %u spt, %s kbps%s%s\n",
		 d->disk->disk_name,
		 media_name(d->cyls, d->heads, d->spt) ?: "nonstandard", source,
		 d->cyls, d->heads, d->spt,
		 d->rate == RATE_500K ? "500" : d->rate == RATE_300K ? "300" :
		 d->rate == RATE_250K ? "250" : "1000",
		 d->step == 2 ? ", double-stepped" : "", d->wp ? ", write-protected" : "");
	return 0;
}

/*
 * Announces the media size, with I/O hints: one track as the minimum and one
 * cylinder (one transfer) as the optimal I/O size.
 */
static void media_announce(struct bpfd_drive *d, u8 cyls, u8 heads, u8 spt)
{
	struct request_queue *q = d->disk->queue;

	blk_queue_io_min(q, spt * BPFD_SECTOR);
	blk_queue_io_opt(q, heads * spt * BPFD_SECTOR);
	set_capacity_and_notify(d->disk, (sector_t)cyls * heads * spt);
}

/* Media gone or exchanged: FDSETPRM geometry applies to the old media only. */
static void media_invalidate(struct bpfd_drive *d)
{
	d->media_ok = false;
	d->user_geom = false;
	d->cache_cyl = -1;
}

/* Records the details of a failed transfer attempt (see bpfd_diag). */
static void diag_note(struct bpfd_drive *d, const char *what, u8 cyl, u8 start, int ret,
		      const u8 *res, unsigned int n)
{
	d->diag.what = what;
	d->diag.cyl = cyl;
	d->diag.start = start;
	d->diag.ret = ret;
	d->diag.res_valid = res && n == 7;
	if (d->diag.res_valid)
		memcpy(d->diag.res, res, 7);
}

/* --- data transfer --- */

static int dma_setup(struct bpfd_unit *u, bool to_buffer)
{
	int ret;

	ret = reg_wr(u, BP_REG_DMA_CTL, to_buffer ? 0x01 : 0x00);
	ret = ret ?: reg_wr24(u, BP_REG_BUFPTR, 0);
	ret = ret ?: reg_wr24(u, BP_REG_DMA_INDEX, 0);
	return ret;
}

static int dma_start(struct bpfd_unit *u, bool to_buffer, unsigned int len)
{
	int ret = reg_wr24(u, BP_REG_DMA_COUNT, len - 1);

	return ret ?: reg_wr(u, BP_REG_DMA_CTL, 0x22 | (to_buffer ? 0x01 : 0x00));
}

static int xfer_result(const u8 *res, unsigned int n)
{
	if (n != 7)
		return -EIO;
	if ((res[0] & ST0_IC) == 0)
		return 0;
	if (res[1] & ST1_NW)
		return -EROFS;
	return -EIO;
}

/* Next sector to arrive under head 0, from READ ID (1 after the last). */
static int first_arriving(struct bpfd_drive *d, u8 *start)
{
	u8 res[16];
	int ret = read_id(d, 0, res);

	if (ret)
		return ret;
	*start = res[5] + 1;
	if (*start < 1 || *start > d->spt)
		*start = 1;
	return 0;
}

static void xfer_cmd(struct bpfd_drive *d, u8 *cmd, bool write, bool mt, u8 cyl,
		     u8 first, u8 last)
{
	cmd[0] = (write ? FD_WRITE : FD_READ) | (mt ? FD_MT : 0);
	cmd[1] = d->nr;
	cmd[2] = cyl;
	cmd[3] = 0;
	cmd[4] = first;
	cmd[5] = 2;
	cmd[6] = last;
	cmd[7] = d->gpl;
	cmd[8] = 0xFF;
}

/* First command of a split transfer: normal, or end of cylinder without TC. */
static int first_result_ok(const u8 *res, unsigned int n)
{
	if (n != 7)
		return -EIO;
	if ((res[0] & ST0_IC) == 0)
		return 0;
	if ((res[0] & ST0_IC) == 0x40 && res[1] == ST1_EN && res[2] == 0)
		return 0;
	return xfer_result(res, n);
}

/* Restores natural sector order from the rotated read layout. */
static void unrotate(struct bpfd_drive *d, const u8 *raw, u8 *dst, u8 start)
{
	unsigned int head_part = (start - 1) * BPFD_SECTOR;
	unsigned int len = d->heads * d->spt * BPFD_SECTOR;

	memcpy(dst + head_part, raw, len - head_part);
	memcpy(dst, raw + len - head_part, head_part);
}

/*
 * Whole cylinder through fdc_stream; reads land in d->cache. With `rotate`
 * the transfer starts at the next sector to arrive: a multi-track command
 * covers head 0 from that sector to the end of the cylinder, a second one
 * head 0 sectors 1..start-1, in one DMA. The buffer then holds the rotated
 * order, staged in d->raw. -EOPNOTSUPP if the board does not stream.
 */
static int stream_cylinder(struct bpfd_drive *d, u8 cyl, bool write, const u8 *data)
{
	struct bpfd_unit *u = d->unit;
	unsigned int len = d->heads * d->spt * BPFD_SECTOR, head_part;
	struct bpfd_stream s = {};
	u8 cmd[9], cmd2[9], start = 1;
	int ret;

	if (rotate && first_arriving(d, &start))
		start = 1;
	head_part = (start - 1) * BPFD_SECTOR;
	xfer_cmd(d, cmd, write, d->heads == 2, cyl, start, d->spt);
	s.cmd = cmd;
	s.ncmd = 9;
	s.write = write;
	s.len = len;
	s.timeout_ms = BPFD_XFER_TIMEOUT_MS;
	if (start > 1) {
		xfer_cmd(d, cmd2, write, false, cyl, 1, start - 1);
		s.cmd2 = cmd2;
		s.ncmd2 = 9;
		s.len1 = len - head_part;
		s.buf = d->raw;
		if (write) {
			memcpy(d->raw, data + head_part, len - head_part);
			memcpy(d->raw + len - head_part, data, head_part);
		}
	} else {
		s.buf = write ? (u8 *)data : d->cache;
	}

	ret = u->ops->fdc_stream(u->ctx, &s);
	if (ret == -EOPNOTSUPP) {
		u->stream = false;
		return ret;
	}
	if (!ret && s.cmd2) {
		ret = first_result_ok(s.res1, s.nres1);
		if (ret) {
			diag_note(d, write ? "write (first)" : "read (first)", cyl, start, ret,
				  s.res1, s.nres1);
			return ret;
		}
	}
	ret = ret ?: xfer_result(s.res, s.nres);
	if (ret) {
		diag_note(d, write ? "write" : "read", cyl, start, ret, s.res, s.nres);
		return ret;
	}
	if (!write && start > 1)
		unrotate(d, d->raw, d->cache, start);
	return 0;
}

static bool use_stream(struct bpfd_drive *d)
{
	return stream && d->unit->stream && !d->attempt;
}

static int read_cylinder_once(struct bpfd_drive *d, u8 cyl)
{
	struct bpfd_unit *u = d->unit;
	unsigned int len = d->heads * d->spt * BPFD_SECTOR, n;
	u8 cmd[9], res[16];
	int ret;

	if (len > u->info.buf_bytes)
		return -EINVAL;
	ret = set_rate(u, d->rate);
	ret = ret ?: seek(d, cyl * d->step);
	if (ret)
		return ret;
	if (use_stream(d)) {
		ret = stream_cylinder(d, cyl, false, NULL);
		if (ret != -EOPNOTSUPP)
			return ret;
	}
	xfer_cmd(d, cmd, false, d->heads == 2, cyl, 1, d->spt);
	n = 0;
	ret = dma_setup(u, true);
	ret = ret ?: dma_start(u, true, len);
	if (ret)
		return ret;
	ret = fdc(u, cmd, 9, 0, BPFD_XFER_TIMEOUT_MS, res, &n);
	reg_wr(u, BP_REG_DMA_CTL, 0);
	ret = ret ?: xfer_result(res, n);
	ret = ret ?: reg_wr24(u, BP_REG_BUFPTR, 0);
	ret = ret ?: u->ops->buf_read(u->ctx, d->cache, len);
	if (ret)
		diag_note(d, "read", cyl, 1, ret, res, n);
	return ret;
}

/*
 * Writes `count` sectors from (cyl, head, sect) within one track, or a whole
 * two-sided cylinder with one multi-track command (head 0, sector 1, count =
 * 2 x spt).
 */
static int write_track_once(struct bpfd_drive *d, u8 cyl, u8 head, u8 sect,
			    unsigned int count, const u8 *data)
{
	struct bpfd_unit *u = d->unit;
	unsigned int len = count * BPFD_SECTOR, n;
	bool mt = d->heads == 2 && !head && sect == 1 && count == 2 * d->spt;
	u8 cmd[9], res[16];
	int ret;

	if (len > u->info.buf_bytes)
		return -EINVAL;
	ret = set_rate(u, d->rate);
	ret = ret ?: seek(d, cyl * d->step);
	if (ret)
		return ret;
	if (use_stream(d) && !head && sect == 1 && count == d->heads * d->spt) {
		ret = stream_cylinder(d, cyl, true, data);
		if (ret != -EOPNOTSUPP)
			return ret;
	}
	cmd[0] = FD_WRITE | (mt ? FD_MT : 0);
	cmd[1] = (head << 2) | d->nr;
	cmd[2] = cyl;
	cmd[3] = head;
	cmd[4] = sect;
	cmd[5] = 2;
	cmd[6] = mt ? d->spt : sect + count - 1;
	cmd[7] = d->gpl;
	cmd[8] = 0xFF;
	n = 0;
	ret = -EOPNOTSUPP;
	if (use_stream(d)) {
		struct bpfd_stream s = {
			.cmd = cmd, .ncmd = 9, .write = true, .buf = (u8 *)data,
			.len = len, .timeout_ms = BPFD_XFER_TIMEOUT_MS,
		};

		ret = u->ops->fdc_stream(u->ctx, &s);
		if (ret == -EOPNOTSUPP)
			u->stream = false;
		n = s.nres;
		memcpy(res, s.res, sizeof(s.res));
	}
	if (ret == -EOPNOTSUPP) {
		ret = dma_setup(u, false);
		ret = ret ?: u->ops->buf_write(u->ctx, data, len);
		ret = ret ?: dma_start(u, false, len);
		if (ret)
			return ret;
		ret = fdc(u, cmd, 9, 0, BPFD_XFER_TIMEOUT_MS, res, &n);
		reg_wr(u, BP_REG_DMA_CTL, 0);
	}
	ret = ret ?: xfer_result(res, n);
	if (ret)
		diag_note(d, "write", cyl, sect, ret, res, n);
	return ret;
}

static int with_retries(struct bpfd_drive *d, int (*fn)(struct bpfd_drive *, void *), void *arg)
{
	int i, ret = -EIO;

	for (i = 0; i < max(retries, 1u); i++) {
		d->attempt = i;
		ret = fn(d, arg);
		if (!ret || ret == -EROFS || ret == -ENODEV)
			return ret;
		d->diag.retry++;
		if (ret == -ETIMEDOUT)
			fdc_reset(d->unit);
		d->recal_needed = true;
		if (select_drive(d))
			break;
	}
	d->diag.hard_fail++;
	dev_warn_ratelimited(d->unit->parent,
			     "%s: %s failed at cylinder %u (%d), FDC result %7ph\n",
			     d->disk->disk_name, d->diag.what ?: "transfer", d->diag.cyl, ret,
			     d->diag.res_valid ? d->diag.res : (const u8 *)"\0\0\0\0\0\0\0");
	return ret;
}

static int read_cyl_fn(struct bpfd_drive *d, void *arg)
{
	return read_cylinder_once(d, *(u8 *)arg);
}

struct write_arg {
	u8 cyl, head, sect;
	unsigned int count;
	const u8 *data;
};

static int write_fn(struct bpfd_drive *d, void *arg)
{
	struct write_arg *w = arg;

	return write_track_once(d, w->cyl, w->head, w->sect, w->count, w->data);
}

/*
 * Latency-free cylinder transfers (transport with fdc_chain).
 *
 * A transfer starting at sector 1 loses most of a revolution after every
 * seek. Instead, READ ID identifies the next sector R; a multi-track command
 * covers head 0 sectors R+1..EOT and all of head 1, and a second command,
 * chained in the inter-sector gap, covers head 0 sectors 1..R. The first
 * command ends without terminal count (ST1 EN), which is expected.
 *
 * Board buffer layout per cylinder slot: natural sector order for writes
 * (the DMA address is pointed at sector R+1 for the first command and
 * rewound to the slot base for the second); rotated order for reads
 * ([R+1..end of cylinder][1..R]), restored by unrotate(). Two slots allow
 * streaming one cylinder while the FDC transfers the next.
 */

static u32 slot_base(u8 cyl)
{
	return (cyl & 1) ? BPFD_BUF_HALF : 0;
}

static unsigned int cyl_bytes(struct bpfd_drive *d)
{
	return d->heads * d->spt * BPFD_SECTOR;
}

static int fast_start(struct bpfd_drive *d, u8 cyl, bool write, u8 start)
{
	struct bpfd_unit *u = d->unit;
	u32 base = slot_base(cyl);
	u8 cmd[9];
	int ret;

	ret = reg_wr(u, BP_REG_DMA_CTL, write ? 0x00 : 0x01);
	ret = ret ?: reg_wr24(u, BP_REG_DMA_INDEX,
			      write ? base + (start - 1) * BPFD_SECTOR : base);
	ret = ret ?: reg_wr24(u, BP_REG_DMA_COUNT, cyl_bytes(d) - 1);
	ret = ret ?: reg_wr(u, BP_REG_DMA_CTL, 0x22 | (write ? 0x00 : 0x01));
	if (ret)
		return ret;
	xfer_cmd(d, cmd, write, d->heads == 2, cyl, start, d->spt);
	return fdc(u, cmd, 9, BPFD_CMD_ONLY, BPFD_XFER_TIMEOUT_MS, NULL, NULL);
}

static int fast_finish(struct bpfd_drive *d, u8 cyl, bool write, u8 start)
{
	struct bpfd_unit *u = d->unit;
	struct bpfd_chain ch = {};
	u8 cmd[9], res[16];
	unsigned int n;
	int ret;

	if (start > 1) {
		xfer_cmd(d, cmd, write, false, cyl, 1, start - 1);
		ch.cmd = cmd;
		ch.ncmd = 9;
		ch.timeout_ms = BPFD_XFER_TIMEOUT_MS;
		ch.rewrite = write;
		ch.rewrite_reg = BP_REG_DMA_INDEX;
		ch.rewrite_val = slot_base(cyl);
		ret = u->ops->fdc_chain(u->ctx, &ch);
		if (ret) {
			diag_note(d, write ? "fast write (chain)" : "fast read (chain)",
				  cyl, start, ret, NULL, 0);
			goto out;
		}
		ret = first_result_ok(ch.res, ch.nres);
		if (ret) {
			diag_note(d, write ? "fast write (first)" : "fast read (first)",
				  cyl, start, ret, ch.res, ch.nres);
			/* the wrap command was started: collect its results */
			fdc(u, NULL, 0, 0, BPFD_XFER_TIMEOUT_MS, res, &n);
			goto out;
		}
	}
	n = 0;
	ret = fdc(u, NULL, 0, 0, BPFD_XFER_TIMEOUT_MS, res, &n);
	ret = ret ?: xfer_result(res, n);
	if (ret)
		diag_note(d, write ? "fast write (last)" : "fast read (last)", cyl, start, ret,
			  res, n);
out:
	reg_wr(u, BP_REG_DMA_CTL, 0);
	return ret;
}

/* Copies the part of cylinder `cyl` (in d->cache) that the request covers. */
static void deliver(struct bpfd_drive *d, u8 cyl, sector_t lba, u8 *buf, unsigned int count)
{
	unsigned int per_cyl = d->heads * d->spt;
	sector_t c0 = (sector_t)cyl * per_cyl, a = max(c0, lba);
	sector_t b = min(c0 + per_cyl, lba + count);

	if (a < b)
		memcpy(buf + (a - lba) * BPFD_SECTOR, d->cache + (a - c0) * BPFD_SECTOR,
		       (b - a) * BPFD_SECTOR);
}

/*
 * Reads cylinders c0..c1 with streaming of each cylinder overlapped with the
 * transfer of the next. *done receives the number of cylinders delivered.
 */
static int read_pipeline(struct bpfd_drive *d, u8 c0, u8 c1, sector_t lba, u8 *buf,
			 unsigned int count, unsigned int *done)
{
	struct bpfd_unit *u = d->unit;
	unsigned int len = cyl_bytes(d);
	int prev = -1, ret = 0;
	u8 prev_start = 1, start;
	unsigned int c;

	*done = 0;
	for (c = c0; c <= c1; c++) {
		start = 0;
		ret = set_rate(u, d->rate);
		ret = ret ?: seek(d, c * d->step);
		ret = ret ?: first_arriving(d, &start);
		ret = ret ?: fast_start(d, c, false, start);
		if (ret) {
			diag_note(d, "fast read (setup)", c, start, ret, NULL, 0);
			break;
		}
		if (prev >= 0) {
			ret = reg_wr24(u, BP_REG_BUFPTR, slot_base(prev));
			ret = ret ?: u->ops->buf_read(u->ctx, d->raw, len);
			if (ret)
				diag_note(d, "fast read (stream)", prev, prev_start, ret, NULL, 0);
		}
		ret = fast_finish(d, c, false, start) ?: ret;
		if (ret)
			break;
		if (prev >= 0) {
			unrotate(d, d->raw, d->cache, prev_start);
			d->cache_cyl = prev;
			deliver(d, prev, lba, buf, count);
			(*done)++;
		}
		prev = c;
		prev_start = start;
	}
	if (ret) {
		d->cache_cyl = -1;
		return ret;
	}
	ret = reg_wr24(u, BP_REG_BUFPTR, slot_base(prev));
	ret = ret ?: u->ops->buf_read(u->ctx, d->raw, len);
	if (ret) {
		d->cache_cyl = -1;
		return ret;
	}
	unrotate(d, d->raw, d->cache, prev_start);
	d->cache_cyl = prev;
	deliver(d, prev, lba, buf, count);
	(*done)++;
	return 0;
}

static int load_slot(struct bpfd_drive *d, u8 cyl, const u8 *data)
{
	struct bpfd_unit *u = d->unit;
	int ret = reg_wr24(u, BP_REG_BUFPTR, slot_base(cyl));

	return ret ?: u->ops->buf_write(u->ctx, data, cyl_bytes(d));
}

/*
 * Writes whole cylinders c0..c1 from `buf`; each next cylinder is loaded into
 * the other buffer slot while the current one is written. *done receives the
 * number of cylinders written.
 */
static int write_pipeline(struct bpfd_drive *d, u8 c0, u8 c1, const u8 *buf,
			  unsigned int *done)
{
	struct bpfd_unit *u = d->unit;
	unsigned int len = cyl_bytes(d);
	unsigned int c;
	u8 start;
	int ret;

	*done = 0;
	ret = reg_wr(u, BP_REG_DMA_CTL, 0x00);
	ret = ret ?: load_slot(d, c0, buf);
	for (c = c0; c <= c1 && !ret; c++) {
		const u8 *data = buf + (c - c0) * len;

		start = 0;
		ret = set_rate(u, d->rate);
		ret = ret ?: seek(d, c * d->step);
		ret = ret ?: first_arriving(d, &start);
		ret = ret ?: fast_start(d, c, true, start);
		if (ret) {
			diag_note(d, "fast write (setup)", c, start, ret, NULL, 0);
			break;
		}
		if (c < c1)
			ret = load_slot(d, c + 1, data + len);
		ret = fast_finish(d, c, true, start) ?: ret;
		if (ret)
			break;
		if (d->cache_cyl == c)
			memcpy(d->cache, data, len);
		(*done)++;
	}
	return ret;
}

/*
 * After a failed fast transfer the FDC may still be executing a command:
 * reset it (motor and select bits are preserved) before the plain path
 * takes over.
 */
static void fast_recover(struct bpfd_drive *d)
{
	reg_wr(d->unit, BP_REG_DMA_CTL, 0);
	fdc_reset(d->unit);
	d->recal_needed = true;
}

static int do_read(struct bpfd_drive *d, sector_t lba, u8 *buf, unsigned int count)
{
	unsigned int per_cyl = d->heads * d->spt;

	while (count) {
		u8 cyl = lba / per_cyl;
		unsigned int off = lba % per_cyl;
		unsigned int n = min(count, per_cyl - off);

		if (d->cache_cyl != cyl && d->unit->chain) {
			u8 last = (lba + count - 1) / per_cyl;
			unsigned int done;

			if (!read_pipeline(d, cyl, last, lba, buf, count, &done))
				return 0;
			d->diag.fast_fail++;
			fast_recover(d);
			/* continue with the plain path after the delivered part */
			if (done) {
				sector_t next = (sector_t)(cyl + done) * per_cyl;
				unsigned int skip = next - lba;

				buf += skip * BPFD_SECTOR;
				lba = next;
				count -= skip;
				continue;
			}
		}
		if (d->cache_cyl != cyl) {
			int ret;

			d->cache_cyl = -1;
			ret = with_retries(d, read_cyl_fn, &cyl);
			if (ret)
				return ret;
			d->cache_cyl = cyl;
		}
		memcpy(buf, d->cache + off * BPFD_SECTOR, n * BPFD_SECTOR);
		buf += n * BPFD_SECTOR;
		lba += n;
		count -= n;
	}
	return 0;
}

static int do_write(struct bpfd_drive *d, sector_t lba, const u8 *buf, unsigned int count)
{
	unsigned int per_cyl = d->heads * d->spt;

	while (count) {
		struct write_arg w;
		unsigned int off = lba % per_cyl;
		int ret;

		if (!off && count >= per_cyl && d->unit->chain) {
			u8 c0 = lba / per_cyl;
			u8 c1 = c0 + count / per_cyl - 1;
			unsigned int done;

			ret = write_pipeline(d, c0, c1, buf, &done);
			buf += done * per_cyl * BPFD_SECTOR;
			lba += done * per_cyl;
			count -= done * per_cyl;
			if (!ret)
				continue;
			d->diag.fast_fail++;
			fast_recover(d);
			/* the failed cylinder is retried by the plain path below */
		}

		off = lba % per_cyl;
		w.cyl = lba / per_cyl;
		w.head = off / d->spt;
		w.sect = off % d->spt + 1;
		w.count = min_t(unsigned int, count, d->spt - (w.sect - 1));
		/* whole cylinder in one multi-track command when it fits the buffer */
		if (!off && count >= per_cyl && d->heads == 2 &&
		    per_cyl * BPFD_SECTOR <= d->unit->info.buf_bytes)
			w.count = per_cyl;
		w.data = buf;
		ret = with_retries(d, write_fn, &w);
		if (ret)
			return ret;
		if (d->cache_cyl == w.cyl)
			memcpy(d->cache + off * BPFD_SECTOR, buf, w.count * BPFD_SECTOR);
		buf += w.count * BPFD_SECTOR;
		lba += w.count;
		count -= w.count;
	}
	return 0;
}

/* --- sessions and motor timer --- */

static int session_begin(struct bpfd_unit *u)
{
	return u->ops->session_begin(u->ctx, u->code);
}

static void session_end(struct bpfd_unit *u)
{
	u->ops->session_end(u->ctx);
}

static unsigned long spindown_jiffies(void)
{
	return msecs_to_jiffies(max(spindown, 1u) * 1000);
}

/*
 * Marks the selected drive as used now and (re)arms the motor timer. Each
 * motor is switched off `spindown` seconds after its own drive's last use,
 * so interleaved use of both drives does not stop either motor.
 */
static void schedule_motor_off(struct bpfd_unit *u)
{
	unsigned int sel = u->dor & 0x03;

	if (sel < BPFD_MAX_DRIVES && (u->dor & DOR_MOTOR(sel)))
		u->drv[sel].last_use = jiffies;
	if (u->dor & DOR_MOTORS)
		mod_delayed_work(system_wq, &u->motor_off, spindown_jiffies());
}

/*
 * Ensures a running motor is eventually switched off without counting the
 * caller as a use: neither the last-use time nor a pending timer is changed.
 * Used by media polling, which runs more often than the spin-down time.
 */
static void ensure_motor_off(struct bpfd_unit *u)
{
	if (u->dor & DOR_MOTORS)
		schedule_delayed_work(&u->motor_off, spindown_jiffies());
}

static void motor_off_work(struct work_struct *work)
{
	struct bpfd_unit *u = container_of(to_delayed_work(work), struct bpfd_unit, motor_off);
	unsigned long now = jiffies, next = 0;
	u8 dor;
	int i;

	mutex_lock(&u->lock);
	dor = u->dor;
	for (i = 0; i < BPFD_MAX_DRIVES; i++) {
		unsigned long due = u->drv[i].last_use + spindown_jiffies();

		if (!(dor & DOR_MOTOR(i)))
			continue;
		if (time_after_eq(now, due))
			dor &= ~DOR_MOTOR(i);
		else if (!next || time_before(due, next))
			next = due;
	}
	if (dor != u->dor && !session_begin(u)) {
		set_dor(u, dor);
		session_end(u);
	}
	if (next)
		schedule_delayed_work(&u->motor_off, next - now);
	mutex_unlock(&u->lock);
}

/* --- block layer --- */

static blk_status_t errno_to_sts(int err)
{
	switch (err) {
	case 0:
		return BLK_STS_OK;
	case -ETIMEDOUT:
		return BLK_STS_TIMEOUT;
	default:
		return BLK_STS_IOERR;
	}
}

static blk_status_t bpfd_queue_rq(struct blk_mq_hw_ctx *hctx, const struct blk_mq_queue_data *bd)
{
	struct request *rq = bd->rq;
	struct bpfd_drive *d = hctx->queue->queuedata;
	struct bpfd_unit *u = d->unit;
	struct req_iterator iter;
	struct bio_vec bv;
	sector_t lba = blk_rq_pos(rq);
	bool changed;
	int ret;

	blk_mq_start_request(rq);
	if (req_op(rq) != REQ_OP_READ && req_op(rq) != REQ_OP_WRITE) {
		blk_mq_end_request(rq, BLK_STS_NOTSUPP);
		return BLK_STS_OK;
	}

	mutex_lock(&u->lock);
	ret = session_begin(u);
	if (ret)
		goto unlock;
	ret = d->media_ok ? select_drive(d) : -ENOMEDIUM;
	if (!ret) {
		ret = media_changed(d, &changed);
		if (!ret && changed) {
			media_invalidate(d);
			d->changed = true;
			d->present = false;
			ret = -ENOMEDIUM;
		}
	}
	if (!ret && req_op(rq) == REQ_OP_WRITE && d->wp)
		ret = -EROFS;
	if (!ret) {
		unsigned int count = blk_rq_sectors(rq);
		unsigned int off = 0;

		if (count > BPFD_MAX_RQ_SECTORS || lba + count > get_capacity(d->disk))
			ret = -EIO;
		if (!ret && rq_data_dir(rq) == WRITE) {
			rq_for_each_segment(bv, rq, iter) {
				memcpy_from_bvec(d->rqbuf + off, &bv);
				off += bv.bv_len;
			}
			ret = do_write(d, lba, d->rqbuf, count);
		} else if (!ret) {
			ret = do_read(d, lba, d->rqbuf, count);
			if (!ret) {
				rq_for_each_segment(bv, rq, iter) {
					memcpy_to_bvec(&bv, d->rqbuf + off);
					off += bv.bv_len;
				}
			}
		}
	}
	schedule_motor_off(u);
	session_end(u);
unlock:
	mutex_unlock(&u->lock);
	blk_mq_end_request(rq, errno_to_sts(ret));
	return BLK_STS_OK;
}

static const struct blk_mq_ops bpfd_mq_ops = {
	.queue_rq = bpfd_queue_rq,
};

/*
 * Reads the disk-change latch (DIR bit 7, 0 = changed/absent). The drive is
 * selected with its motor-enable bit, which gates drive select, but without
 * waiting for spin-up; a motor that was off is switched off again.
 */
static int probe_latch(struct bpfd_drive *d, bool *latched, bool step)
{
	struct bpfd_unit *u = d->unit;
	u8 prev = u->dor, dir;
	u8 dor = (u->dor & 0xF0) | DOR_IDLE | DOR_MOTOR(d->nr) | d->nr;
	int ret = 0;

	if (dor != u->dor)
		ret = set_dor(u, dor);
	ret = ret ?: u->ops->reg_read(u->ctx, BP_REG_DIR, &dir);
	if (!ret && dir_changed(u, dir) && step) {
		/* a step pulse clears the latch only if media is present */
		d->recal_needed = true;
		ret = seek(d, 1);
		ret = ret ?: seek(d, 0);
		ret = ret ?: u->ops->reg_read(u->ctx, BP_REG_DIR, &dir);
	}
	if (!ret)
		*latched = dir_changed(u, dir);
	if (!(prev & DOR_MOTOR(d->nr)))
		set_dor(u, (u->dor & ~DOR_MOTOR(d->nr)));
	return ret;
}

/*
 * Called on open and, with the `poll` parameter set, periodically by the
 * block layer. Events are reported on transitions only (removal, insertion,
 * exchange), so an empty drive does not generate an event per poll.
 */
static unsigned int bpfd_check_events(struct gendisk *disk, unsigned int clearing)
{
	struct bpfd_drive *d = disk->private_data;
	struct bpfd_unit *u = d->unit;
	unsigned int ev = 0;
	bool latched, removed = false, inserted = false;

	mutex_lock(&u->lock);
	if (d->changed) {
		d->changed = false;
		ev = DISK_EVENT_MEDIA_CHANGE;
		goto unlock;
	}
	if (session_begin(u))
		goto unlock;
	if (probe_latch(d, &latched, poll != 0))
		goto end;
	if (!poll) {
		/* open path: any latched change is reported; open revalidates */
		if (latched) {
			media_invalidate(d);
			ev = DISK_EVENT_MEDIA_CHANGE;
		}
	} else if (!latched) {
		/*
		 * Latch cleared by the step: media present; new or exchanged if it was
		 * set. The geometry is detected before the event is reported, so that
		 * consumers of the event already see the new capacity.
		 */
		if (!d->present || !d->media_ok) {
			media_invalidate(d);
			inserted = !detect_media(d);
			ev = DISK_EVENT_MEDIA_CHANGE;
		}
		d->present = true;
	} else {
		/* latch still set after stepping: drive empty */
		if (d->present) {
			media_invalidate(d);
			ev = DISK_EVENT_MEDIA_CHANGE;
			removed = true;
		}
		d->present = false;
	}
end:
	if (inserted)
		schedule_motor_off(u);		/* media detection spun the drive */
	else
		ensure_motor_off(u);
	session_end(u);
unlock:
	mutex_unlock(&u->lock);
	if (removed)
		set_capacity_and_notify(disk, 0);
	if (inserted) {
		set_disk_ro(disk, d->wp);
		media_announce(d, d->cyls, d->heads, d->spt);
	}
	return ev;
}

static int bpfd_revalidate(struct bpfd_drive *d)
{
	struct bpfd_unit *u = d->unit;
	int ret;

	mutex_lock(&u->lock);
	ret = session_begin(u);
	if (!ret) {
		ret = detect_media(d);
		schedule_motor_off(u);
		session_end(u);
	}
	d->changed = false;
	d->present = !ret;
	mutex_unlock(&u->lock);

	if (ret) {
		set_capacity(d->disk, 0);
		return ret;
	}
	set_disk_ro(d->disk, d->wp);
	media_announce(d, d->cyls, d->heads, d->spt);
	return 0;
}

/*
 * Media is (re)detected on every open that finds it unknown or changed,
 * including O_NDELAY opens: udev's blkid probe opens with O_NONBLOCK and needs
 * a validated disk. O_NDELAY opens never fail for lack of media, so that
 * ioctls work on an empty drive.
 */
static int bpfd_open(struct gendisk *disk, blk_mode_t mode)
{
	struct bpfd_drive *d = disk->private_data;
	int ret = 0;

	if (disk_check_media_change(disk) || !d->media_ok)
		ret = bpfd_revalidate(d);
	if (mode & BLK_OPEN_NDELAY)
		return 0;
	if (ret)
		return ret == -ENOMEDIUM ? -ENXIO : ret;
	if ((mode & BLK_OPEN_WRITE) && d->wp)
		return -EROFS;
	return 0;
}

/* --- formatting --- */

#define FD_FORMAT		0x4D	/* MFM */
#define FD_FILL_BYTE		0xF6

/* Formats one track with sectors 1..spt (1:1 interleave) in the current geometry. */
static int format_track_once(struct bpfd_drive *d, u8 cyl, u8 head)
{
	struct bpfd_unit *u = d->unit;
	u8 ids[4 * BPFD_MAX_SPT], cmd[6], res[16];
	unsigned int len = 4 * d->spt, n, i;
	int ret;

	for (i = 0; i < d->spt; i++) {
		ids[4 * i] = cyl;
		ids[4 * i + 1] = head;
		ids[4 * i + 2] = i + 1;
		ids[4 * i + 3] = 2;
	}
	ret = set_rate(u, d->rate);
	ret = ret ?: seek(d, cyl * d->step);
	ret = ret ?: dma_setup(u, false);
	ret = ret ?: u->ops->buf_write(u->ctx, ids, len);
	ret = ret ?: dma_start(u, false, len);
	if (ret)
		return ret;
	cmd[0] = FD_FORMAT;
	cmd[1] = (head << 2) | d->nr;
	cmd[2] = 2;
	cmd[3] = d->spt;
	cmd[4] = d->fmt_gap;
	cmd[5] = FD_FILL_BYTE;
	ret = fdc(u, cmd, 6, 0, BPFD_XFER_TIMEOUT_MS, res, &n);
	reg_wr(u, BP_REG_DMA_CTL, 0);
	return ret ?: xfer_result(res, n);
}

struct format_arg {
	u8 cyl, head;
};

static int format_fn(struct bpfd_drive *d, void *arg)
{
	struct format_arg *f = arg;

	return format_track_once(d, f->cyl, f->head);
}

/* --- ioctls --- */

/*
 * Drive names as reported by FDGETDRVTYP, following the floppy driver's
 * convention (lower case = 5.25", upper case = 3.5").
 */
static const char *drive_fdname(u8 type)
{
	switch (type) {
	case 0:
		return "d360";
	case 1:
	case 5:
	case 6:
		return "D720";
	case 2:
	case 3:
		return "h1200";
	case 7:
		return "H1440";
	case 8:
		return "E2880";
	default:
		return "unknown";
	}
}

static void geom_to_floppy(const struct bpfd_geom *g, struct floppy_struct *f)
{
	memset(f, 0, sizeof(*f));
	f->sect = g->spt;
	f->head = g->heads;
	f->track = g->cyls;
	f->size = g->cyls * g->heads * g->spt;
	f->stretch = g->step == 2 ? FD_STRETCH : 0;
	f->gap = g->gpl;
	f->rate = g->rate;
	f->spec1 = 0xDF;
	f->fmt_gap = g->fmt_gap;
}

/*
 * Accepts 512-byte-sector MFM formats with sectors numbered from 1, without
 * side swapping or perpendicular recording.
 */
static int floppy_to_geom(const struct floppy_struct *f, struct bpfd_geom *g)
{
	unsigned int step = (f->stretch & FD_STRETCH) ? 2 : 1;

	if (!f->sect || f->sect > BPFD_MAX_SPT || !f->head || f->head > 2 ||
	    !f->track || f->track * step > 84)
		return -EINVAL;
	if (f->size && f->size != f->sect * f->head * f->track)
		return -EINVAL;
	if (f->stretch & ~FD_STRETCH)			/* side swap, sector base */
		return -EINVAL;
	if (f->rate & ~0x03)				/* perpendicular, 2M, size code */
		return -EINVAL;
	g->cyls = f->track;
	g->heads = f->head;
	g->spt = f->sect;
	g->rate = f->rate & 0x03;
	g->step = step;
	g->gpl = f->gap ?: (g->rate == RATE_500K || g->rate == RATE_1M ? 0x1B : 0x2A);
	g->fmt_gap = f->fmt_gap ?: fmt_gap_for(g->rate, g->spt);
	return 0;
}

static void get_prm(struct bpfd_drive *d, struct floppy_struct *f)
{
	struct bpfd_geom g;

	mutex_lock(&d->unit->lock);
	if (d->media_ok)
		geom_get(d, &g);
	else
		geom_fallback(d, &g);
	mutex_unlock(&d->unit->lock);
	geom_to_floppy(&g, f);
}

/* FDSETPRM: geometry for the current media; FDDEFPRM: per-drive default. */
static int set_prm(struct bpfd_drive *d, blk_mode_t mode, bool def,
		   const struct floppy_struct *f)
{
	struct bpfd_unit *u = d->unit;
	struct bpfd_geom g;
	int ret;

	if (!(mode & (BLK_OPEN_WRITE | BLK_OPEN_WRITE_IOCTL)))
		return -EPERM;
	if (def && !capable(CAP_SYS_ADMIN))
		return -EPERM;
	ret = floppy_to_geom(f, &g);
	if (ret)
		return ret;
	if (g.heads * g.spt * BPFD_SECTOR > u->info.buf_bytes)
		return -EINVAL;

	mutex_lock(&u->lock);
	if (def) {
		d->def = g;
		d->def_valid = true;
		mutex_unlock(&u->lock);
		return 0;
	}
	geom_set(d, &g);
	d->user_geom = true;
	d->cache_cyl = -1;
	ret = session_begin(u);
	if (!ret) {
		ret = select_drive(d) ?: sense_wp(d);
		schedule_motor_off(u);
		session_end(u);
	}
	d->media_ok = !ret;
	mutex_unlock(&u->lock);
	if (ret)
		return ret;
	set_disk_ro(d->disk, d->wp);
	media_announce(d, g.cyls, g.heads, g.spt);
	return 0;
}

/* FDCLRPRM: back to autodetection. */
static int clr_prm(struct bpfd_drive *d)
{
	mutex_lock(&d->unit->lock);
	d->def_valid = false;
	media_invalidate(d);
	mutex_unlock(&d->unit->lock);
	bpfd_revalidate(d);		/* no media is not an error here */
	return 0;
}

static int fmt_track(struct bpfd_drive *d, blk_mode_t mode, const struct format_descr *fd)
{
	struct bpfd_unit *u = d->unit;
	struct format_arg f;
	int ret;

	if (!(mode & BLK_OPEN_WRITE))
		return -EPERM;
	mutex_lock(&u->lock);
	if (!d->media_ok) {
		ret = -ENOMEDIUM;
		goto out;
	}
	if (fd->head >= d->heads || fd->track >= d->cyls) {
		ret = -EINVAL;
		goto out;
	}
	if (d->wp) {
		ret = -EROFS;
		goto out;
	}
	f.cyl = fd->track;
	f.head = fd->head;
	ret = session_begin(u);
	if (!ret) {
		ret = select_drive(d) ?: with_retries(d, format_fn, &f);
		schedule_motor_off(u);
		session_end(u);
	}
	if (d->cache_cyl == f.cyl)
		d->cache_cyl = -1;
out:
	mutex_unlock(&u->lock);
	return ret;
}

static int fdc_reset_ioctl(struct bpfd_drive *d)
{
	struct bpfd_unit *u = d->unit;
	int ret;

	mutex_lock(&u->lock);
	ret = session_begin(u);
	if (!ret) {
		ret = fdc_reset(u);
		session_end(u);
	}
	mutex_unlock(&u->lock);
	return ret;
}

/*
 * Formatting and geometry changes alter the media behind the page cache:
 * drop the driver's cylinder cache and the block device's page cache
 * (including dirty pages, which describe the previous contents), as the
 * floppy driver does through a simulated media change.
 */
static void drop_caches(struct bpfd_drive *d, struct block_device *bdev)
{
	mutex_lock(&d->unit->lock);
	d->cache_cyl = -1;
	mutex_unlock(&d->unit->lock);
	__invalidate_device(bdev, true);
}

static int bpfd_ioctl(struct block_device *bdev, blk_mode_t mode, unsigned int cmd,
		      unsigned long arg)
{
	struct bpfd_drive *d = bdev->bd_disk->private_data;
	void __user *uarg = (void __user *)arg;
	struct floppy_struct f;
	struct format_descr fd;
	floppy_drive_name name;
	int ret;

	switch (cmd) {
	case FDGETPRM:
		get_prm(d, &f);
		return copy_to_user(uarg, &f, sizeof(f)) ? -EFAULT : 0;
	case FDSETPRM:
	case FDDEFPRM:
		if (copy_from_user(&f, uarg, offsetof(struct floppy_struct, name)))
			return -EFAULT;
		ret = set_prm(d, mode, cmd == FDDEFPRM, &f);
		if (!ret && cmd == FDSETPRM)
			drop_caches(d, bdev);
		return ret;
	case FDCLRPRM:
		ret = clr_prm(d);
		drop_caches(d, bdev);
		return ret;
	case FDFMTBEG:
		if (!(mode & BLK_OPEN_WRITE))
			return -EPERM;
		return d->media_ok ? (d->wp ? -EROFS : 0) : -ENOMEDIUM;
	case FDFMTTRK:
		if (copy_from_user(&fd, uarg, sizeof(fd)))
			return -EFAULT;
		return fmt_track(d, mode, &fd);
	case FDFMTEND:
	case FDFLUSH:
		drop_caches(d, bdev);
		return 0;
	case FDGETDRVTYP:
		memset(name, 0, sizeof(name));
		strscpy(name, drive_fdname(d->type), sizeof(name));
		return copy_to_user(uarg, name, sizeof(name)) ? -EFAULT : 0;
	case FDRESET:
		return fdc_reset_ioctl(d);
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
/*
 * 32-bit callers on a 64-bit kernel: struct floppy_struct ends with a
 * pointer, so the FD[GSD]ETPRM numbers differ and need translation. The other
 * supported ioctls have identical layouts.
 */
#define FDSETPRM32 _IOW(2, 0x42, struct compat_floppy_struct)
#define FDDEFPRM32 _IOW(2, 0x43, struct compat_floppy_struct)

static int bpfd_compat_ioctl(struct block_device *bdev, blk_mode_t mode,
			     unsigned int cmd, unsigned long arg)
{
	struct bpfd_drive *d = bdev->bd_disk->private_data;
	struct compat_floppy_struct cf;
	struct floppy_struct f;

	BUILD_BUG_ON(offsetof(struct floppy_struct, name) !=
		     offsetof(struct compat_floppy_struct, name));

	switch (cmd) {
	case FDGETPRM32:
		get_prm(d, &f);
		memset(&cf, 0, sizeof(cf));
		memcpy(&cf, &f, offsetof(struct floppy_struct, name));
		return copy_to_user(compat_ptr(arg), &cf, sizeof(cf)) ? -EFAULT : 0;
	case FDSETPRM32:
	case FDDEFPRM32:
		memset(&f, 0, sizeof(f));
		if (copy_from_user(&f, compat_ptr(arg), offsetof(struct floppy_struct, name)))
			return -EFAULT;
		return set_prm(d, mode, cmd == FDDEFPRM32, &f);
	case FDCLRPRM:
	case FDFMTBEG:
	case FDFMTEND:
	case FDFLUSH:
	case FDRESET:
		return bpfd_ioctl(bdev, mode, cmd, arg);
	case FDFMTTRK:
	case FDGETDRVTYP:
		return bpfd_ioctl(bdev, mode, cmd, (unsigned long)compat_ptr(arg));
	default:
		return -ENOIOCTLCMD;
	}
}
#endif

static int bpfd_getgeo(struct block_device *bdev, struct hd_geometry *geo)
{
	struct bpfd_drive *d = bdev->bd_disk->private_data;
	struct bpfd_geom g;

	mutex_lock(&d->unit->lock);
	if (d->media_ok)
		geom_get(d, &g);
	else
		geom_fallback(d, &g);
	mutex_unlock(&d->unit->lock);
	geo->heads = g.heads;
	geo->sectors = g.spt;
	geo->cylinders = g.cyls;
	return 0;
}

/* Last close: drop the cylinder cache so that a later open reads the media. */
static void bpfd_release(struct gendisk *disk)
{
	struct bpfd_drive *d = disk->private_data;

	mutex_lock(&d->unit->lock);
	d->cache_cyl = -1;
	mutex_unlock(&d->unit->lock);
}

static const struct block_device_operations bpfd_fops = {
	.owner = THIS_MODULE,
	.open = bpfd_open,
	.release = bpfd_release,
	.ioctl = bpfd_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = bpfd_compat_ioctl,
#endif
	.getgeo = bpfd_getgeo,
	.check_events = bpfd_check_events,
};

/* Exposes the polling interval for udev (see udev/61-bpfd.rules). */
static ssize_t bpfd_poll_msecs_show(struct device *dev, struct device_attribute *attr,
				    char *buf)
{
	return sysfs_emit(buf, "%u\n", poll * 1000);
}
static DEVICE_ATTR_RO(bpfd_poll_msecs);

/* Unit serial and drive number, unique per drive (for udev ID_SERIAL). */
static ssize_t bpfd_serial_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct bpfd_drive *d = dev_to_disk(dev)->private_data;

	if (!d->unit->serial[0])
		return sysfs_emit(buf, "\n");
	return sysfs_emit(buf, "%s-%u\n", d->unit->serial, d->idx);
}
static DEVICE_ATTR_RO(bpfd_serial);

/* Transfer failure counters and the last failure, readable without privileges. */
static ssize_t bpfd_diag_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct bpfd_drive *d = dev_to_disk(dev)->private_data;
	static const u8 none[7];

	return sysfs_emit(buf, "fast_fail %u retry %u hard_fail %u last \"%s\" cyl %u start %u "
			  "ret %d res %7ph\n", d->diag.fast_fail, d->diag.retry,
			  d->diag.hard_fail, d->diag.what ?: "-", d->diag.cyl, d->diag.start,
			  d->diag.ret, d->diag.res_valid ? d->diag.res : none);
}
static DEVICE_ATTR_RO(bpfd_diag);

static struct attribute *bpfd_disk_attrs[] = {
	&dev_attr_bpfd_poll_msecs.attr,
	&dev_attr_bpfd_serial.attr,
	&dev_attr_bpfd_diag.attr,
	NULL
};
ATTRIBUTE_GROUPS(bpfd_disk);

static int drive_add_disk(struct bpfd_drive *d)
{
	struct gendisk *disk;
	int ret;

	d->cache = kvmalloc(2 * BPFD_MAX_SPT * BPFD_SECTOR, GFP_KERNEL);
	d->raw = kvmalloc(2 * BPFD_MAX_SPT * BPFD_SECTOR, GFP_KERNEL);
	d->rqbuf = kvmalloc(BPFD_MAX_RQ_SECTORS * BPFD_SECTOR, GFP_KERNEL);
	ret = -ENOMEM;
	if (!d->cache || !d->raw || !d->rqbuf)
		goto err_cache;
	d->cache_cyl = -1;

	d->tag_set.ops = &bpfd_mq_ops;
	d->tag_set.nr_hw_queues = 1;
	d->tag_set.queue_depth = 2;
	d->tag_set.numa_node = NUMA_NO_NODE;
	d->tag_set.flags = BLK_MQ_F_SHOULD_MERGE | BLK_MQ_F_BLOCKING;
	ret = blk_mq_alloc_tag_set(&d->tag_set);
	if (ret)
		goto err_cache;

	disk = blk_mq_alloc_disk(&d->tag_set, d);
	if (IS_ERR(disk)) {
		ret = PTR_ERR(disk);
		goto err_tags;
	}
	d->minor = ida_alloc(&bpfd_minors, GFP_KERNEL);
	if (d->minor < 0) {
		ret = d->minor;
		goto err_disk;
	}
	disk->major = bpfd_major;
	disk->first_minor = d->minor;
	disk->minors = 1;
	disk->fops = &bpfd_fops;
	disk->private_data = d;
	disk->flags |= GENHD_FL_NO_PART | GENHD_FL_REMOVABLE;
	disk->events = DISK_EVENT_MEDIA_CHANGE;
	if (poll)
		disk->event_flags = DISK_EVENT_FLAG_POLL | DISK_EVENT_FLAG_UEVENT;
	snprintf(disk->disk_name, sizeof(disk->disk_name), "bp%02ufd%u",
		 d->unit->code, d->idx);
	blk_queue_logical_block_size(disk->queue, BPFD_SECTOR);
	blk_queue_max_hw_sectors(disk->queue, BPFD_MAX_RQ_SECTORS);
	set_capacity(disk, 0);
	d->disk = disk;

	ret = device_add_disk(d->unit->parent, disk, bpfd_disk_groups);
	if (ret)
		goto err_minor;
	return 0;

err_minor:
	ida_free(&bpfd_minors, d->minor);
err_disk:
	put_disk(disk);
	d->disk = NULL;
err_tags:
	blk_mq_free_tag_set(&d->tag_set);
err_cache:
	kvfree(d->rqbuf);
	kvfree(d->raw);
	kvfree(d->cache);
	return ret;
}

static void drive_remove_disk(struct bpfd_drive *d)
{
	if (!d->disk)
		return;
	del_gendisk(d->disk);
	put_disk(d->disk);
	ida_free(&bpfd_minors, d->minor);
	blk_mq_free_tag_set(&d->tag_set);
	kvfree(d->rqbuf);
	kvfree(d->raw);
	kvfree(d->cache);
	d->disk = NULL;
}

/* --- unit probe --- */

/*
 * Serial number: EEPROM words 55-58 hold eight ASCII characters, low byte
 * first. Accepted only if all are digits; layout verified on one unit.
 */
static void decode_serial(struct bpfd_unit *u, const u16 *w)
{
	int i;

	for (i = 0; i < BPFD_EE_SERIAL_LEN; i++) {
		char c = (i & 1) ? w[i / 2] >> 8 : w[i / 2] & 0xFF;

		if (c < '0' || c > '9') {
			u->serial[0] = 0;
			return;
		}
		u->serial[i] = c;
	}
	u->serial[BPFD_EE_SERIAL_LEN] = 0;
}

/* Address-derived test byte: neighbouring cells, rows and banks differ. */
static u8 dram_pattern(u32 a, u8 invert)
{
	return (a ^ ((a >> 8) * 0x3B) ^ ((a >> 16) * 0xA7)) ^ invert;
}

/*
 * Writes the whole buffer RAM sequentially from pointer 0 with the pattern,
 * reads it back, then repeats with the complement. -EIO on a mismatch.
 */
static int dram_test(struct bpfd_unit *u)
{
	unsigned int len = u->info.buf_bytes, i, pass, bad = 0, first = 0;
	u8 *buf, got = 0, want = 0;
	int ret = 0;

	buf = kvmalloc(len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	for (pass = 0; pass < 2 && !ret && !bad; pass++) {
		u8 inv = pass ? 0xFF : 0x00;

		for (i = 0; i < len; i++)
			buf[i] = dram_pattern(i, inv);
		ret = reg_wr(u, BP_REG_DMA_CTL, 0x00);
		ret = ret ?: reg_wr24(u, BP_REG_BUFPTR, 0);
		ret = ret ?: u->ops->buf_write(u->ctx, buf, len);
		ret = ret ?: reg_wr24(u, BP_REG_BUFPTR, 0);
		ret = ret ?: u->ops->buf_read(u->ctx, buf, len);
		for (i = 0; i < len && !ret; i++) {
			if (buf[i] == dram_pattern(i, inv))
				continue;
			if (!bad++) {
				first = i;
				got = buf[i];
				want = dram_pattern(i, inv);
			}
		}
	}
	kvfree(buf);
	if (ret)
		return ret;
	if (bad) {
		dev_err(u->parent, "unit %u: buffer RAM test failed (%s board, %u bytes): %u bad "
			"bytes, first at 0x%05x (wrote %02x, read %02x); unit not attached\n",
			u->code, u->info.board, len, bad, first, want, got);
		return -EIO;
	}
	return 0;
}

static int unit_probe(struct bpfd_unit *u, u16 types[BPFD_MAX_DRIVES])
{
	u8 ver[16], cmd = FD_VERSION;
	u16 id, sw[BPFD_EE_SERIAL_LEN / 2];
	unsigned int n;
	int ret;

	ret = ee_read_words(u, 0, 1, &id);
	ret = ret ?: ee_read_words(u, 3, BPFD_MAX_DRIVES, types);
	ret = ret ?: ee_read_words(u, BPFD_EE_SERIAL_WORD, BPFD_EE_SERIAL_LEN / 2, sw);
	if (ret)
		return ret;
	if ((id >> 8) != u->code || (u8)~(id >> 8) != (id & 0xFF))
		dev_warn(u->parent, "unit %u: EEPROM ID word %04x does not match the select code\n",
			 u->code, id);
	decode_serial(u, sw);

	if (dramtest) {
		ret = dram_test(u);
		if (ret)
			return ret;
	}

	ret = fdc_reset(u);
	if (ret || !u->info.fdc_version)
		return ret;
	ret = fdc(u, &cmd, 1, 0, 500, ver, &n);
	if (ret)
		return ret;
	if (n != 1 || ver[0] != 0x90)
		dev_warn(u->parent, "unit %u: unexpected FDC VERSION %02x\n", u->code, ver[0]);
	return 0;
}

/*
 * Applies a `types` entry for this unit: CODE:T0[:T1]. Returns true if one
 * was found; malformed entries are reported and ignored.
 */
static bool types_override(struct bpfd_unit *u, u16 words[BPFD_MAX_DRIVES])
{
	int i;

	for (i = 0; i < ntype_args; i++) {
		char tmp[24], *p = tmp, *tok;
		u16 w[BPFD_MAX_DRIVES] = { 0xFF, 0xFF };
		unsigned int slot = 0;
		u8 v;

		strscpy(tmp, type_args[i], sizeof(tmp));
		tok = strsep(&p, ":");
		if (!tok || kstrtou8(tok, 10, &v) || v != u->code)
			continue;
		while ((tok = strsep(&p, ":")) && slot < BPFD_MAX_DRIVES) {
			if (!strcmp(tok, "-")) {
				w[slot++] = 0xFF;
				continue;
			}
			if (kstrtou8(tok, 10, &v) || v >= ARRAY_SIZE(drive_type_names)) {
				slot = 0;
				break;
			}
			w[slot++] = v;
		}
		if (!slot || tok) {
			dev_warn(u->parent, "unit %u: ignoring malformed types entry \"%s\"\n",
				 u->code, type_args[i]);
			return false;
		}
		memcpy(words, w, sizeof(w));
		return true;
	}
	return false;
}

struct bpfd_unit *bpfd_unit_create(const struct bpfd_transport_ops *ops, void *ctx,
				   u8 code, struct device *parent)
{
	struct bpfd_unit *u;
	u16 types[BPFD_MAX_DRIVES];
	unsigned int i;
	int ret;

	u = kzalloc(sizeof(*u), GFP_KERNEL);
	if (!u)
		return ERR_PTR(-ENOMEM);
	u->ops = ops;
	u->ctx = ctx;
	u->code = code;
	u->parent = parent;
	u->cur_rate = -1;
	mutex_init(&u->lock);
	INIT_DELAYED_WORK(&u->motor_off, motor_off_work);

	ret = session_begin(u);
	if (ret)
		goto err_free;
	u->info.board = "50772";
	u->info.buf_bytes = 2 * BPFD_BUF_HALF;
	u->info.seq_buffer = false;
	u->info.fdc_version = true;
	u->info.dskchg_high = false;
	if (ops->unit_info)
		ops->unit_info(ctx, &u->info);
	u->chain = ops->fdc_chain && !u->info.seq_buffer;
	u->stream = !!ops->fdc_stream;
	ret = unit_probe(u, types);
	session_end(u);
	if (ret)
		goto err_free;

	dev_info(parent, "unit %u: %s board, serial %s\n", code, u->info.board,
		 u->serial[0] ? u->serial : "(not found)");
	if (types_override(u, types))
		dev_info(parent, "unit %u: drive types from the types parameter\n", code);
	for (i = 0; i < BPFD_MAX_DRIVES; i++) {
		struct bpfd_drive *d = &u->drv[i];

		if ((types[i] & 0xFF) == 0xFF)
			continue;
		d->unit = u;
		d->nr = i;
		d->idx = u->ndrives;
		d->type = types[i] & 0x0F;
		d->recal_needed = true;
		ret = drive_add_disk(d);
		if (ret)
			goto err_disks;
		u->ndrives++;
		dev_info(parent, "unit %u drive %u: %s (type %u) -> %s\n", code, i,
			 drive_type_name(d->type), d->type, d->disk->disk_name);
	}
	if (!u->ndrives) {
		ret = -ENODEV;
		goto err_free;
	}
	return u;

err_disks:
	for (i = 0; i < BPFD_MAX_DRIVES; i++)
		drive_remove_disk(&u->drv[i]);
err_free:
	kfree(u);
	return ERR_PTR(ret);
}
EXPORT_SYMBOL_GPL(bpfd_unit_create);

void bpfd_unit_destroy(struct bpfd_unit *u)
{
	unsigned int i;

	for (i = 0; i < BPFD_MAX_DRIVES; i++)
		drive_remove_disk(&u->drv[i]);
	cancel_delayed_work_sync(&u->motor_off);
	mutex_lock(&u->lock);
	if ((u->dor & DOR_MOTORS) && !session_begin(u)) {
		set_dor(u, DOR_IDLE);
		session_end(u);
	}
	mutex_unlock(&u->lock);
	kfree(u);
}
EXPORT_SYMBOL_GPL(bpfd_unit_destroy);

static int __init bpfd_init(void)
{
	bpfd_major = register_blkdev(0, "bpfd");
	return bpfd_major < 0 ? bpfd_major : 0;
}

static void __exit bpfd_exit(void)
{
	unregister_blkdev(bpfd_major, "bpfd");
	ida_destroy(&bpfd_minors);
}

module_init(bpfd_init);
module_exit(bpfd_exit);

MODULE_DESCRIPTION("Backpack parallel-port floppy core (50772 and 40772 boards)");
MODULE_LICENSE("GPL");
