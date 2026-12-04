// SPDX-License-Identifier: GPL-2.0
/*
 * Backpack floppy on a native parallel port: implements the bpfd transport
 * with the parport API and discovers 50772 units on each port.
 *
 * The 50772 is driven in SPP mode with PC register semantics (parport_pc
 * control and status values are the raw register bits):
 *   register select: data = register, AUTOFD toggle;
 *   read:  STROBE cleared, INIT toggle, STATUS sample, INIT toggle, STATUS
 *          sample; nibble = STATUS[5:3] in bits 0-2, STATUS[7] in bit 3;
 *   write: data on the bus, STROBE set, INIT toggle.
 * FDC command execution, interrupt wait and buffer streaming follow the cable
 * firmware's Layer B routines (firmware/ppfw.c), executed by the host.
 *
 * Port sharing: the port is claimed for the duration of one session
 * (connect ... disconnect) and released afterwards, so that other parport
 * drivers (lp, ppdev, pata_parport) keep working. Sessions of all units on
 * one port are serialised. The device is registered without a preemption
 * callback: another driver claiming the port waits for the session to end.
 *
 * Unit discovery: the select codes in `codes`; if none are given, codes
 * 0-99 are tried on every port selected by `ports`. The connect handshake
 * never asserts STROBE or INIT, so a printer chained behind the unit sees
 * neither a data strobe nor a reset. Writing to the `rescan` attribute of the
 * port device (bpfd_pp.<port number>) repeats discovery.
 */

#include <linux/delay.h>
#include <linux/jiffies.h>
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
#define STEP_DELAY_US		10	/* between connect handshake steps */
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

/*
 * Polls `reg` until (value & mask) == want, for at most timeout_ms. The
 * first polls are busy waits, so that short FDC handshakes do not incur
 * scheduler latency; longer waits (seek, transfer) sleep between polls.
 */
static int p50_wait(struct bpfd_pp *t, u8 reg, u8 mask, u8 want, unsigned int timeout_ms,
		    u8 *val)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms) + 1;
	unsigned int spins = 0;
	u8 v;

	for (;;) {
		v = p50_read(t, reg);
		if ((v & mask) == want)
			break;
		if (time_after(jiffies, deadline))
			return -ETIMEDOUT;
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

static int fdc_command_phase(struct bpfd_pp *t, const u8 *cmd, unsigned int n,
			     unsigned int timeout_ms)
{
	unsigned int i;
	u8 msr;
	int ret;

	for (i = 0; i < n; i++) {
		ret = p50_wait(t, BP_REG_MSR, MSR_RQM, MSR_RQM, timeout_ms, &msr);
		if (ret)
			return ret;
		if (msr & MSR_DIO)
			return -EIO;		/* FDC expects a read: phase error */
		p50_write_regs(t, BP_REG_DATA, &cmd[i], 1);
		udelay(FDC_MSR_DELAY_US);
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
		ret = p50_wait(t, BP_REG_MSR, MSR_RQM, MSR_RQM, timeout_ms, &msr);
		if (ret)
			return ret;
		if (!(msr & MSR_DIO)) {
			if (!(msr & MSR_CB))
				break;		/* idle: result phase complete */
			if (time_after(jiffies, deadline))
				return -ETIMEDOUT;
			udelay(10);
			continue;
		}
		if (n == FDC_MAX_RESULTS)
			return -EIO;
		res[n++] = p50_read(t, BP_REG_DATA);
		udelay(FDC_MSR_DELAY_US);
	}
	*nres = n;
	return 0;
}

/* --- transport ops --- */

static int t_session_begin(void *ctx, u8 code)
{
	struct bpfd_pp *t = ctx;
	u8 s1, s2;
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

	set_ctrl(t, 0x04);
	udelay(STEP_DELAY_US);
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

	/* Echo of the select code on STATUS[5:3], then its complement. */
	if (((s1 >> 3) & 7) != (code & 7) || ((~s2 >> 3) & 7) != (code & 7)) {
		set_ctrl(t, t->org_ctrl);
		set_data(t, t->org_data);
		parport_release(t->pardev);
		mutex_unlock(&t->session_lock);
		return -ENODEV;
	}
	set_ctrl(t, 0x04);
	return 0;
}

static void t_session_end(void *ctx)
{
	struct bpfd_pp *t = ctx;

	p50_select(t, 0x00);
	udelay(STEP_DELAY_US);
	set_ctrl(t, t->ctrl | CTRL_SELIN);
	udelay(STEP_DELAY_US);
	set_ctrl(t, t->ctrl & ~CTRL_SELIN);
	set_ctrl(t, t->org_ctrl);
	set_data(t, t->org_data);
	parport_release(t->pardev);
	mutex_unlock(&t->session_lock);
}

static int t_reg_read(void *ctx, u8 reg, u8 *val)
{
	*val = p50_read(ctx, reg);
	return 0;
}

static int t_reg_write(void *ctx, u8 reg, const u8 *vals, unsigned int n)
{
	p50_write_regs(ctx, reg, vals, n);
	return 0;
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
	ret = fdc_command_phase(t, cmd, n, timeout_ms);
	if (ret)
		return ret;
	if (!(flags & BPFD_CMD_ONLY)) {
		if (flags & BPFD_CMD_WAIT_IRQ) {
			ret = p50_wait(t, BP_REG_IRQ, 0x80, 0x80, timeout_ms, NULL);
			if (ret)
				return ret;
		}
		ret = fdc_result_phase(t, timeout_ms, r, &k);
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
 * the next sector.
 */
static int t_fdc_chain(void *ctx, struct bpfd_chain *ch)
{
	struct bpfd_pp *t = ctx;
	int ret;

	if (ch->ncmd > 16)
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

static int t_buf_read(void *ctx, u8 *buf, unsigned int n)
{
	struct bpfd_pp *t = ctx;
	unsigned int i;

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

MODULE_DESCRIPTION("Backpack floppy on a native parallel port");
MODULE_LICENSE("GPL");
