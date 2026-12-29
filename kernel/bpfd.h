/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Backpack parallel-port floppy: transport-independent core interface.
 *
 * A transport provides register-level access to one unit identified by its
 * select code. All calls between session_begin() and session_end() belong to
 * one connected session; the transport serialises sessions with any other
 * devices sharing the port and returns the port to its idle (passthrough)
 * state at session_end().
 *
 * The core addresses every board through the 50772 register window below.
 * A transport for another board translates the subset the core uses: FDC
 * DOR, MSR, data, DIR/DCR; DMA control, count, index and buffer pointer; the
 * buffer port. Boards whose buffer pointer can only be reset report
 * seq_buffer in their unit info and accept 0 as the only pointer and index
 * value.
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

/*
 * Streamed READ DATA or WRITE DATA (see fdc_stream): `len` bytes into `buf`
 * as they arrive (read), or from `buf` ahead of the DMA (write; not
 * modified), in one DMA. With `cmd2` set, `cmd` transfers the first `len1`
 * bytes; when it has ended normally, or at the end of the cylinder without
 * terminal count (ST0 IC 01, ST1 EN only, ST2 0), `cmd2` is issued at once
 * and transfers the rest. Its results go to res1/nres1; nres stays 0 if
 * `cmd2` was not issued.
 */
struct bpfd_stream {
	const u8 *cmd;
	unsigned int ncmd;
	const u8 *cmd2;			/* optional second command, or NULL */
	unsigned int ncmd2;
	unsigned int len1;		/* bytes of `cmd` when cmd2 is set */
	bool write;
	u8 *buf;
	unsigned int len;
	unsigned int timeout_ms;
	u8 res1[16];			/* out: results of `cmd` when cmd2 is set */
	unsigned int nres1;
	u8 res[16];			/* out: results of the last command issued */
	unsigned int nres;
};

/* Board properties of the connected unit (see unit_info). */
struct bpfd_unit_info {
	const char *board;		/* board/ASIC name for messages */
	unsigned int buf_bytes;		/* buffer RAM usable from pointer 0 */
	bool seq_buffer;		/* pointer can only be reset to 0: one transfer
					   at a time, no fdc_chain */
	bool fdc_version;		/* FDC answers VERSION with 0x90 */
	bool dskchg_high;		/* DIR bit 7 = 1 means disk changed (else 0) */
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
	/*
	 * Optional, called inside a session. Without it the unit is a 50772
	 * with 128 KiB of buffer RAM.
	 */
	void (*unit_info)(void *ctx, struct bpfd_unit_info *info);
	/*
	 * Optional: reads one 16-bit word of the configuration EEPROM (93C46)
	 * with the READ instruction only. -EOPNOTSUPP selects the 50772
	 * register sequence in the core.
	 */
	int (*ee_read)(void *ctx, u8 addr, u16 *word);
	/*
	 * Optional: runs a streamed transfer (struct bpfd_stream), with the
	 * buffer transferred while the DMA runs. The transport sets up and
	 * ends the DMA itself. -EOPNOTSUPP selects fdc_cmd with
	 * buf_read/buf_write.
	 */
	int (*fdc_stream)(void *ctx, struct bpfd_stream *s);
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
