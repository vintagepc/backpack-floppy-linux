// SPDX-License-Identifier: GPL-2.0
/*
 * Backpack floppy over the Backpack USB cable: implements the bpfd transport
 * with the cable engine firmware and discovers 50772 units on the port.
 *
 * Register access follows the 50772 conventions: register selection by a
 * data write and an AUTOFD toggle; writes by data, STROBE set (write
 * direction) and an INIT toggle; reads, FDC commands and buffer streaming
 * by the firmware ops P50_READ, FDC50772 and NIB_READ/WRITE_STREAM.
 *
 * Unit discovery: the select codes in `codes`; if none are given, codes
 * 0-99 are tried. The connect handshake never asserts STROBE, so devices
 * chained behind the unit (other drives, printers) see no data strobe.
 * Writing to the port device's `rescan` attribute repeats discovery for
 * units not yet attached (e.g. a unit powered on after the cable).
 */

#include <linux/auxiliary_bus.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>

#include "bpusb.h"
#include "bpfd.h"

#define BPFD_USB_MAX_UNITS	8
#define BPFD_USB_SCAN_MAX	99
#define STEP_DELAY_US		10
#define SETTLE			4	/* firmware settle units, ~0.5 us each in block ops */

static int codes[BPFD_USB_MAX_UNITS];
static int ncodes;
module_param_array(codes, int, &ncodes, 0444);
MODULE_PARM_DESC(codes, "Select codes of the floppy units (default: scan 0-99)");

struct bpfd_usb {
	struct bpusb_port *port;
	struct device *dev;
	const struct bpfd_transport_ops *ops;
	u8 org_ctrl;
	u8 org_data;
	struct mutex units_lock;	/* protects units, unit_codes, nunits */
	struct bpfd_unit *units[BPFD_USB_MAX_UNITS];
	int unit_codes[BPFD_USB_MAX_UNITS];
	unsigned int nunits;
};

static void op_delay(struct bpusb_cmd *c)
{
	bpusb_op2(c, BPE_DELAY_US, STEP_DELAY_US);
}

static void op_select_reg(struct bpusb_cmd *c, u8 reg)
{
	bpusb_op2(c, BPE_SET_DATA, reg);
	bpusb_op3(c, BPE_FROB_CTRL, 0, BPE_AUTOFD);
	op_delay(c);
}

static int t_session_begin(void *ctx, u8 code)
{
	struct bpfd_usb *t = ctx;
	struct bpusb_cmd c;
	u8 st[2];
	int ret;

	bpusb_port_lock(t->port);
	bpusb_cmd_init(&c, t->port, st, sizeof(st));
	bpusb_op1(&c, BPE_GET_CTRL);
	bpusb_op1(&c, BPE_GET_DATA);
	ret = bpusb_cmd_finish(&c);
	if (ret)
		goto fail;
	t->org_ctrl = st[0];
	t->org_data = st[1];

	bpusb_cmd_init(&c, t->port, st, sizeof(st));
	bpusb_op2(&c, BPE_SET_CTRL, t->org_ctrl & 0x5F);
	bpusb_op2(&c, BPE_SET_CTRL, 0x04);
	op_delay(&c);
	bpusb_op2(&c, BPE_SET_DATA, code);
	bpusb_op2(&c, BPE_SET_CTRL, 0x0C);
	op_delay(&c);
	bpusb_op2(&c, BPE_SET_CTRL, 0x04);
	op_delay(&c);
	bpusb_op2(&c, BPE_SET_CTRL, 0x0C);
	op_delay(&c);
	bpusb_op2(&c, BPE_SET_CTRL, 0x0E);
	op_delay(&c);
	bpusb_op1(&c, BPE_GET_STATUS);
	op_delay(&c);
	bpusb_op2(&c, BPE_SET_CTRL, 0x0C);
	op_delay(&c);
	bpusb_op1(&c, BPE_GET_STATUS);
	ret = bpusb_cmd_finish(&c);
	if (ret)
		goto fail;

	/* Echo of the select code on STATUS[5:3], then its complement. */
	if (((st[0] >> 3) & 7) != (code & 7) || ((~st[1] >> 3) & 7) != (code & 7)) {
		ret = -ENODEV;
		goto restore;
	}
	bpusb_cmd_init(&c, t->port, NULL, 0);
	bpusb_op2(&c, BPE_SET_CTRL, 0x04);
	ret = bpusb_cmd_finish(&c);
	if (ret)
		goto fail;
	return 0;

restore:
	bpusb_cmd_init(&c, t->port, NULL, 0);
	bpusb_op2(&c, BPE_SET_CTRL, t->org_ctrl);
	bpusb_op2(&c, BPE_SET_DATA, t->org_data);
	bpusb_cmd_finish(&c);
fail:
	bpusb_port_unlock(t->port);
	return ret;
}

static void t_session_end(void *ctx)
{
	struct bpfd_usb *t = ctx;
	struct bpusb_cmd c;

	bpusb_cmd_init(&c, t->port, NULL, 0);
	op_select_reg(&c, 0x00);
	bpusb_op3(&c, BPE_FROB_CTRL, BPE_SELIN, BPE_SELIN);
	op_delay(&c);
	bpusb_op3(&c, BPE_FROB_CTRL, BPE_SELIN, 0);
	bpusb_op2(&c, BPE_SET_CTRL, t->org_ctrl);
	bpusb_op2(&c, BPE_SET_DATA, t->org_data);
	bpusb_cmd_finish(&c);
	bpusb_port_unlock(t->port);
}

static int t_reg_read(void *ctx, u8 reg, u8 *val)
{
	struct bpfd_usb *t = ctx;
	struct bpusb_cmd c;
	int ret;

	bpusb_cmd_init(&c, t->port, val, 1);
	bpusb_op3(&c, BPE_P50_READ, reg, SETTLE);
	ret = bpusb_cmd_finish(&c);
	return ret ?: (c.res_len == 1 ? 0 : -EIO);
}

static void op_write_regs(struct bpusb_cmd *c, u8 reg, const u8 *vals, unsigned int n)
{
	unsigned int i;

	op_select_reg(c, reg);
	for (i = 0; i < n; i++) {
		bpusb_op2(c, BPE_SET_DATA, vals[i]);
		op_delay(c);
		bpusb_op3(c, BPE_FROB_CTRL, BPE_STROBE, BPE_STROBE);
		bpusb_op3(c, BPE_FROB_CTRL, 0, BPE_INIT);
		op_delay(c);
	}
}

static int t_reg_write(void *ctx, u8 reg, const u8 *vals, unsigned int n)
{
	struct bpfd_usb *t = ctx;
	struct bpusb_cmd c;

	bpusb_cmd_init(&c, t->port, NULL, 0);
	op_write_regs(&c, reg, vals, n);
	return bpusb_cmd_finish(&c);
}

static int t_fdc_cmd(void *ctx, const u8 *cmd, unsigned int n, unsigned int flags,
		     unsigned int timeout_ms, u8 *res, unsigned int *nres)
{
	struct bpfd_usb *t = ctx;
	struct bpusb_cmd c;
	u8 op[6 + 16], out[1 + 16];
	int ret;

	if (n > 16)
		return -EINVAL;
	op[0] = BPE_FDC50772;
	op[1] = SETTLE;
	op[2] = ((flags & BPFD_CMD_WAIT_IRQ) ? BPE_FDC_WAIT_IRQ : 0) |
		((flags & BPFD_CMD_ONLY) ? BPE_FDC_CMD_ONLY : 0);
	op[3] = timeout_ms & 0xFF;
	op[4] = timeout_ms >> 8;
	op[5] = n;
	memcpy(op + 6, cmd, n);
	bpusb_cmd_init(&c, t->port, out, sizeof(out));
	bpusb_cmd_op(&c, op, 6 + n);
	ret = bpusb_cmd_finish(&c);
	if (ret)
		return ret;
	if (c.res_len < 1 || c.res_len != 1u + out[0])
		return -EPROTO;
	*nres = out[0];
	if (res)
		memcpy(res, out + 1, out[0]);
	return 0;
}

/*
 * One batch: result phase of the running command, optional 24-bit register
 * write, command phase of the next command. The firmware executes the parts
 * back to back, so the next command starts within the inter-sector gap.
 */
static int t_fdc_chain(void *ctx, struct bpfd_chain *ch)
{
	struct bpfd_usb *t = ctx;
	struct bpusb_cmd c;
	u8 op[6 + 16], out[1 + 16 + 1];
	int ret;

	if (ch->ncmd > 16)
		return -EINVAL;
	bpusb_cmd_init(&c, t->port, out, sizeof(out));
	op[0] = BPE_FDC50772;
	op[1] = SETTLE;
	op[2] = 0;
	op[3] = ch->timeout_ms & 0xFF;
	op[4] = ch->timeout_ms >> 8;
	op[5] = 0;
	bpusb_cmd_op(&c, op, 6);
	if (ch->rewrite) {
		u8 v[3] = { ch->rewrite_val & 0xFF, (ch->rewrite_val >> 8) & 0xFF,
			    (ch->rewrite_val >> 16) & 0xFF };

		op_write_regs(&c, ch->rewrite_reg, v, 3);
	}
	op[2] = BPE_FDC_CMD_ONLY;
	op[5] = ch->ncmd;
	memcpy(op + 6, ch->cmd, ch->ncmd);
	bpusb_cmd_op(&c, op, 6 + ch->ncmd);
	ret = bpusb_cmd_finish(&c);
	if (ret)
		return ret;
	/* out = [nres, res..., 0 (command-only op)] */
	if (c.res_len < 2 || c.res_len != 2u + out[0] || out[0] > 16)
		return -EPROTO;
	ch->nres = out[0];
	memcpy(ch->res, out + 1, out[0]);
	return 0;
}

static int t_buf_read(void *ctx, u8 *buf, unsigned int n)
{
	struct bpfd_usb *t = ctx;
	struct bpusb_cmd c;
	int ret;

	bpusb_cmd_init(&c, t->port, buf, n);
	op_select_reg(&c, BP_REG_BUFFER);
	bpusb_op3(&c, BPE_FROB_CTRL, BPE_STROBE, 0);		/* read direction */
	op_delay(&c);
	while (n) {
		unsigned int k = min_t(unsigned int, n, 0xFFFF);
		u8 op[9] = { BPE_NIB_READ, k & 0xFF, k >> 8, 0, BPE_INIT, 0, BPE_INIT,
			     BPE_PACK_50772, SETTLE };

		bpusb_cmd_op(&c, op, sizeof(op));
		n -= k;
	}
	ret = bpusb_cmd_finish(&c);
	return ret ?: (c.res_len == c.res_cap ? 0 : -EIO);
}

static int t_buf_write(void *ctx, const u8 *buf, unsigned int n)
{
	struct bpfd_usb *t = ctx;
	struct bpusb_cmd c;

	if (!n)
		return 0;
	bpusb_cmd_init(&c, t->port, NULL, 0);
	op_select_reg(&c, BP_REG_BUFFER);
	bpusb_op2(&c, BPE_SET_DATA, buf[0]);
	op_delay(&c);
	bpusb_op3(&c, BPE_FROB_CTRL, BPE_STROBE, BPE_STROBE);	/* write direction */
	bpusb_cmd_stream(&c, 0, BPE_INIT, SETTLE, buf, n);
	return bpusb_cmd_finish(&c);
}

/* Firmware without the command-only FDC flag: plain transfers only. */
static const struct bpfd_transport_ops bpfd_usb_ops_basic = {
	.session_begin = t_session_begin,
	.session_end = t_session_end,
	.reg_read = t_reg_read,
	.reg_write = t_reg_write,
	.fdc_cmd = t_fdc_cmd,
	.buf_read = t_buf_read,
	.buf_write = t_buf_write,
};

static const struct bpfd_transport_ops bpfd_usb_ops_chain = {
	.session_begin = t_session_begin,
	.session_end = t_session_end,
	.reg_read = t_reg_read,
	.reg_write = t_reg_write,
	.fdc_cmd = t_fdc_cmd,
	.buf_read = t_buf_read,
	.buf_write = t_buf_write,
	.fdc_chain = t_fdc_chain,
};

static bool unit_attached(struct bpfd_usb *t, int code)
{
	unsigned int i;

	for (i = 0; i < t->nunits; i++)
		if (t->unit_codes[i] == code)
			return true;
	return false;
}

/* Called with units_lock held. */
static void try_unit(struct bpfd_usb *t, int code, bool quiet)
{
	struct bpfd_unit *u;

	if (t->nunits == BPFD_USB_MAX_UNITS || unit_attached(t, code))
		return;
	u = bpfd_unit_create(t->ops, t, code, t->dev);
	if (IS_ERR(u)) {
		if (!quiet || PTR_ERR(u) != -ENODEV)
			dev_info(t->dev, "unit %d: not attached (%ld)\n", code, PTR_ERR(u));
		return;
	}
	t->unit_codes[t->nunits] = code;
	t->units[t->nunits++] = u;
}

static unsigned int discover(struct bpfd_usb *t)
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
		for (i = 0; i <= BPFD_USB_SCAN_MAX; i++)
			try_unit(t, i, true);
	}
	i = t->nunits - before;
	mutex_unlock(&t->units_lock);
	return i;
}

static ssize_t rescan_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct bpfd_usb *t = dev_get_drvdata(dev);
	unsigned int found = discover(t);

	dev_info(dev, "rescan: %u new unit(s)\n", found);
	return count;
}
static DEVICE_ATTR_WO(rescan);

static struct attribute *bpfd_usb_attrs[] = {
	&dev_attr_rescan.attr,
	NULL
};
ATTRIBUTE_GROUPS(bpfd_usb);

static int bpfd_usb_probe(struct auxiliary_device *adev, const struct auxiliary_device_id *id)
{
	struct bpfd_usb *t;

	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->port = bpusb_port_from_adev(adev);
	t->dev = &adev->dev;
	t->ops = (bpusb_port_features(t->port) & BPE_FEAT_FDC_CMD_ONLY) ?
		 &bpfd_usb_ops_chain : &bpfd_usb_ops_basic;
	mutex_init(&t->units_lock);
	auxiliary_set_drvdata(adev, t);

	if (!discover(t))
		dev_info(t->dev, "no floppy units found; write to rescan to retry\n");
	return 0;
}

static void bpfd_usb_remove(struct auxiliary_device *adev)
{
	struct bpfd_usb *t = auxiliary_get_drvdata(adev);
	unsigned int i;

	for (i = 0; i < t->nunits; i++)
		bpfd_unit_destroy(t->units[i]);
	kfree(t);
}

static const struct auxiliary_device_id bpfd_usb_ids[] = {
	{ .name = "bpusb." BPUSB_ADEV_NAME },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, bpfd_usb_ids);

static struct auxiliary_driver bpfd_usb_driver = {
	.name = "bpfd_usb",
	.probe = bpfd_usb_probe,
	.remove = bpfd_usb_remove,
	.id_table = bpfd_usb_ids,
	.driver = {
		.dev_groups = bpfd_usb_groups,
	},
};
module_auxiliary_driver(bpfd_usb_driver);

MODULE_DESCRIPTION("Backpack floppy over the Backpack USB cable");
MODULE_LICENSE("GPL");
