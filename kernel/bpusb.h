/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Backpack USB cable (EZ-USB CY7C64613) running the project parallel-port
 * engine firmware: interface shared by the cable driver (bpusb) and its
 * client drivers.
 *
 * The cable is published as an auxiliary device named "bpusb.port". A client
 * binds to it, obtains the port with bpusb_port_from_adev(), brackets each
 * device session with bpusb_port_lock()/bpusb_port_unlock() so that devices
 * chained on the same parallel port are never interleaved, and issues engine
 * ops through a struct bpusb_cmd.
 *
 * Firmware protocol (firmware/ppfw.c): one batch = [seq, ops...] in one bulk
 * OUT packet; a WRITE_STREAM op may continue in following packets. The
 * response is the concatenated op output followed by [0x5A, seq, status].
 */
#ifndef BPUSB_H
#define BPUSB_H

#include <linux/auxiliary_bus.h>
#include <linux/types.h>

/* Engine opcodes */
#define BPE_NOP			0x00
#define BPE_SET_DATA		0x01
#define BPE_SET_CTRL		0x02
#define BPE_FROB_CTRL		0x03
#define BPE_GET_STATUS		0x04
#define BPE_GET_DATA		0x05
#define BPE_GET_CTRL		0x06
#define BPE_DELAY_US		0x07
#define BPE_SET_LED		0x08
#define BPE_LOOP		0x0B
#define BPE_FROB_STATUS		0x0C
#define BPE_FROB_DATA		0x0D
#define BPE_NIB_READ		0x10
#define BPE_BYTE_READ		0x11
#define BPE_WRITE_STREAM	0x12
#define BPE_FDC50772		0x13
#define BPE_P50_READ		0x14
#define BPE_ID			0x7F

#define BPE_PACK_60772		0
#define BPE_PACK_50772		1
#define BPE_FDC_WAIT_IRQ	0x01
#define BPE_FDC_CMD_ONLY	0x02

/* Firmware feature bits (signature byte 6) */
#define BPE_FEAT_FDC		0x01
#define BPE_FEAT_FDC_CMD_ONLY	0x02

/* PC parallel-port control register bits */
#define BPE_STROBE		0x01
#define BPE_AUTOFD		0x02
#define BPE_INIT		0x04
#define BPE_SELIN		0x08
#define BPE_DIR			0x20
#define BPE_CTRL_IDLE		0x0C

/* Firmware status codes (response trailer) */
#define BPE_ST_OK		0x00
#define BPE_ST_TIMEOUT		0x06

#define BPUSB_PKT		64
#define BPUSB_ADEV_NAME		"port"

struct bpusb_port;

/*
 * Op accumulator. Ordinary ops are packed into single-packet batches and
 * executed when the packet is full or on bpusb_cmd_finish(); a stream op is
 * executed as its own batch. Output bytes of all executed batches are
 * appended to the caller's result buffer. The first error stops further
 * execution and is reported by bpusb_cmd_finish().
 */
struct bpusb_cmd {
	struct bpusb_port *port;
	u8 body[BPUSB_PKT - 1];
	unsigned int blen;
	u8 *res;
	size_t res_len;
	size_t res_cap;
	int err;
};

struct bpusb_port *bpusb_port_from_adev(struct auxiliary_device *adev);
u8 bpusb_port_features(struct bpusb_port *port);
void bpusb_port_lock(struct bpusb_port *port);
void bpusb_port_unlock(struct bpusb_port *port);

void bpusb_cmd_init(struct bpusb_cmd *cmd, struct bpusb_port *port,
		    u8 *res, size_t res_cap);
void bpusb_cmd_op(struct bpusb_cmd *cmd, const u8 *op, unsigned int len);
void bpusb_cmd_stream(struct bpusb_cmd *cmd, u8 mask, u8 val, u8 settle,
		      const u8 *data, unsigned int len);
int bpusb_cmd_finish(struct bpusb_cmd *cmd);

/* Single-op helpers for the most common ops. */
static inline void bpusb_op1(struct bpusb_cmd *c, u8 op)
{
	bpusb_cmd_op(c, &op, 1);
}

static inline void bpusb_op2(struct bpusb_cmd *c, u8 op, u8 a)
{
	u8 b[2] = { op, a };

	bpusb_cmd_op(c, b, 2);
}

static inline void bpusb_op3(struct bpusb_cmd *c, u8 op, u8 a, u8 x)
{
	u8 b[3] = { op, a, x };

	bpusb_cmd_op(c, b, 3);
}

#endif
