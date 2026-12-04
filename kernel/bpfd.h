/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Backpack parallel-port floppy (Micro Solutions 50772 + PC8477 FDC):
 * transport-independent core interface.
 *
 * A transport provides register-level access to one 50772 unit identified
 * by its select code. All calls between session_begin() and session_end()
 * belong to one connected session; the transport serialises sessions with
 * any other devices sharing the port and returns the port to its idle
 * (passthrough) state at session_end().
 */
#ifndef BPFD_H
#define BPFD_H

#include <linux/device.h>
#include <linux/types.h>

/* 50772 registers */
#define BP_REG_EEDO		0x00	/* b7: EEPROM DO */
#define BP_REG_DMA_CTL		0x04	/* 0 off; b0 direction (1 = to buffer); 0x22 enable */
#define BP_REG_EEGATE		0x05
#define BP_REG_EEPROM		0x06	/* b0 SK, b1 DI, b2 CS, b3 EN */
#define BP_REG_IRQ		0x0B	/* b7: FDC interrupt pending */
#define BP_REG_BUFPTR		0x28	/* 24-bit host-side buffer pointer */
#define BP_REG_DMA_INDEX	0x2C	/* 24-bit, cleared before a transfer */
#define BP_REG_DMA_COUNT	0x30	/* 24-bit, length - 1 */
#define BP_REG_DOR		0x42
#define BP_REG_MSR		0x44
#define BP_REG_DATA		0x45
#define BP_REG_DIR		0x47	/* read: DIR; write: DCR */
#define BP_REG_DCR		0x47
#define BP_REG_BUFFER		0x80

#define BPFD_CMD_WAIT_IRQ	0x01	/* fdc_cmd flag: wait for the FDC interrupt */
#define BPFD_CMD_ONLY		0x02	/* fdc_cmd flag: return after the command phase;
					   results are collected by a call with n = 0 */

/*
 * Chained FDC operation: collect the results of the running command, then
 * optionally write a 24-bit register, then start `cmd` (command phase only),
 * with no host round trip in between. Used where the next command must be
 * issued within an inter-sector gap.
 */
struct bpfd_chain {
	u8 res[16];			/* out: results of the running command */
	unsigned int nres;		/* out */
	bool rewrite;			/* write rewrite_val to rewrite_reg in between */
	u8 rewrite_reg;
	u32 rewrite_val;
	const u8 *cmd;
	unsigned int ncmd;
	unsigned int timeout_ms;
};

struct bpfd_transport_ops {
	/* Connects to the unit (select handshake); -ENODEV if it does not answer. */
	int (*session_begin)(void *ctx, u8 code);
	void (*session_end)(void *ctx);
	int (*reg_read)(void *ctx, u8 reg, u8 *val);
	/* Selects `reg` once, then writes `n` values (multi-byte registers). */
	int (*reg_write)(void *ctx, u8 reg, const u8 *vals, unsigned int n);
	/*
	 * Runs one FDC command: command phase, optional interrupt wait,
	 * result phase. *nres receives the number of result bytes (<= 16).
	 */
	int (*fdc_cmd)(void *ctx, const u8 *cmd, unsigned int n, unsigned int flags,
		       unsigned int timeout_ms, u8 *res, unsigned int *nres);
	/* Streams n bytes from/to the buffer RAM port at the current pointer. */
	int (*buf_read)(void *ctx, u8 *buf, unsigned int n);
	int (*buf_write)(void *ctx, const u8 *buf, unsigned int n);
	/*
	 * Optional. When present, BPFD_CMD_ONLY is also supported and the core
	 * uses rotational-latency-free, pipelined transfers.
	 */
	int (*fdc_chain)(void *ctx, struct bpfd_chain *ch);
};

struct bpfd_unit;

/*
 * Probes the unit with select code `code` and creates block devices
 * bp<code>fd<N> for the drives configured in its EEPROM.
 */
struct bpfd_unit *bpfd_unit_create(const struct bpfd_transport_ops *ops, void *ctx,
				   u8 code, struct device *parent);
/* Removes the block devices; the transport must stay usable until return. */
void bpfd_unit_destroy(struct bpfd_unit *unit);

#endif
