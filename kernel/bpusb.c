// SPDX-License-Identifier: GPL-2.0
/*
 * Backpack USB-to-DB25 cable (EZ-USB CY7C64613) driver.
 *
 * Binds the cable while it enumerates with its boot-EEPROM identity
 * (0ac9:0000, EZ-USB default descriptors). If the RAM does not hold the
 * project firmware, the firmware image is loaded through vendor request
 * 0xA0 with the 8051 held in reset (CPUCS). The firmware does not
 * renumerate: interface 0 alternate setting 1 provides bulk EP2 OUT/IN.
 * The firmware is identified by a signature block at a fixed internal RAM
 * address, readable through 0xA0 whether or not the 8051 is running.
 *
 * The parallel port behind the cable is published as an auxiliary device
 * ("bpusb.port.N") for client drivers. Only internal RAM is written; the
 * cable's I2C boot EEPROM is never accessed.
 */

#include <linux/auxiliary_bus.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/idr.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/usb.h>

#include "bpusb.h"

#define BPUSB_VID		0x0AC9
#define BPUSB_PID		0x0000

#define EZ_REQ_LOAD		0xA0
#define EZ_CPUCS		0x7F92
#define EZ_RAM_END		0x1B40
#define FW_SIG_ADDR		0x17F0
#define FW_SIG_LEN		8
#define FW_ALTSETTING		1
#define EP_OUT			0x02
#define EP_IN			0x82
#define TRAILER_MAGIC		0x5A

#define IOBUF_SIZE		4096
#define CTRL_TIMEOUT_MS		1000
#define BULK_TIMEOUT_MS		6000

static bool autoload = true;
module_param(autoload, bool, 0644);
MODULE_PARM_DESC(autoload, "Load the engine firmware into a blank cable (default: true)");

static char *firmware = "backpack/bpusb.bin";
module_param(firmware, charp, 0444);
MODULE_PARM_DESC(firmware, "Engine firmware image (flat binary from address 0)");

static DEFINE_IDA(bpusb_ida);

struct bpusb_port {
	struct auxiliary_device adev;
	struct usb_device *udev;
	struct usb_interface *intf;
	struct mutex session;		/* held by a client for a device session */
	struct mutex io;		/* serialises batches */
	bool gone;
	u8 features;			/* signature feature bits */
	u8 seq;
	u8 *iobuf;
};

static void bpusb_adev_release(struct device *dev)
{
	struct bpusb_port *port = container_of(dev, struct bpusb_port, adev.dev);

	ida_free(&bpusb_ida, port->adev.id);
	usb_put_dev(port->udev);
	kfree(port->iobuf);
	kfree(port);
}

struct bpusb_port *bpusb_port_from_adev(struct auxiliary_device *adev)
{
	return container_of(adev, struct bpusb_port, adev);
}
EXPORT_SYMBOL_GPL(bpusb_port_from_adev);

u8 bpusb_port_features(struct bpusb_port *port)
{
	return port->features;
}
EXPORT_SYMBOL_GPL(bpusb_port_features);

void bpusb_port_lock(struct bpusb_port *port)
{
	mutex_lock(&port->session);
}
EXPORT_SYMBOL_GPL(bpusb_port_lock);

void bpusb_port_unlock(struct bpusb_port *port)
{
	mutex_unlock(&port->session);
}
EXPORT_SYMBOL_GPL(bpusb_port_unlock);

/* --- internal RAM access (vendor request 0xA0) --- */

static int ez_ram(struct usb_device *udev, bool write, u16 addr, u8 *buf, u16 len)
{
	int ret;

	if (write)
		ret = usb_control_msg(udev, usb_sndctrlpipe(udev, 0), EZ_REQ_LOAD,
				      USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE,
				      addr, 0, buf, len, CTRL_TIMEOUT_MS);
	else
		ret = usb_control_msg(udev, usb_rcvctrlpipe(udev, 0), EZ_REQ_LOAD,
				      USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE,
				      addr, 0, buf, len, CTRL_TIMEOUT_MS);
	if (ret < 0)
		return ret;
	return ret == len ? 0 : -EIO;
}

static bool sig_valid(const u8 *s)
{
	u8 sum = 0;
	int i;

	if (memcmp(s, "BPPE", 4))
		return false;
	for (i = 0; i < FW_SIG_LEN - 1; i++)
		sum += s[i];
	return (u8)~sum == s[FW_SIG_LEN - 1];
}

static int ez_load(struct usb_device *udev, const struct firmware *fw, u8 *buf)
{
	size_t off;
	int ret;

	buf[0] = 1;				/* hold the 8051 in reset */
	ret = ez_ram(udev, true, EZ_CPUCS, buf, 1);
	if (ret)
		return ret;
	for (off = 0; off < fw->size; off += BPUSB_PKT) {
		size_t n = min_t(size_t, BPUSB_PKT, fw->size - off);

		memcpy(buf, fw->data + off, n);
		ret = ez_ram(udev, true, off, buf, n);
		if (ret)
			return ret;
	}
	buf[0] = 0;				/* release reset */
	ret = ez_ram(udev, true, EZ_CPUCS, buf, 1);
	if (ret)
		return ret;
	msleep(50);
	return 0;
}

/* --- batch execution --- */

/*
 * Sends one batch: the first packet carries the sequence byte and up to
 * BPUSB_PKT - 1 bytes of `first`; `cont` (stream continuation) follows in
 * further packets. Response data (without trailer) is copied to `res`.
 */
static int bpusb_exec(struct bpusb_port *port, const u8 *first, unsigned int flen,
		      const u8 *cont, unsigned int clen,
		      u8 *res, size_t res_cap, size_t *res_len)
{
	struct usb_device *udev = port->udev;
	size_t cap = round_up(res_cap + 3, BPUSB_PKT);
	size_t got = 0;
	u8 *rbuf;
	int act, ret;
	u8 seq;

	if (flen > BPUSB_PKT - 1)
		return -EINVAL;
	rbuf = cap > IOBUF_SIZE ? kmalloc(cap, GFP_KERNEL) : NULL;
	if (cap > IOBUF_SIZE && !rbuf)
		return -ENOMEM;

	mutex_lock(&port->io);
	if (port->gone) {
		ret = -ENODEV;
		goto out;
	}
	seq = ++port->seq;
	port->iobuf[0] = seq;
	memcpy(port->iobuf + 1, first, flen);
	ret = usb_bulk_msg(udev, usb_sndbulkpipe(udev, EP_OUT), port->iobuf,
			   flen + 1, &act, BULK_TIMEOUT_MS);
	if (ret)
		goto out;
	while (clen) {
		unsigned int n = min_t(unsigned int, clen, IOBUF_SIZE);

		memcpy(port->iobuf, cont, n);
		ret = usb_bulk_msg(udev, usb_sndbulkpipe(udev, EP_OUT), port->iobuf,
				   n, &act, BULK_TIMEOUT_MS);
		if (ret)
			goto out;
		cont += n;
		clen -= n;
	}

	if (!rbuf)
		rbuf = port->iobuf;
	for (;;) {
		size_t want = cap - got;

		if (!want) {
			ret = -EOVERFLOW;
			goto out;
		}
		ret = usb_bulk_msg(udev, usb_rcvbulkpipe(udev, EP_IN), rbuf + got,
				   want, &act, BULK_TIMEOUT_MS);
		if (ret)
			goto out;
		got += act;
		if ((size_t)act < want)
			break;			/* short packet or ZLP ended the transfer */
	}
	if (got < 3 || rbuf[got - 3] != TRAILER_MAGIC || rbuf[got - 2] != seq) {
		ret = -EPROTO;
		goto out;
	}
	if (rbuf[got - 1] != BPE_ST_OK) {
		dev_dbg(&port->intf->dev, "firmware status %u\n", rbuf[got - 1]);
		ret = rbuf[got - 1] == BPE_ST_TIMEOUT ? -ETIMEDOUT : -EIO;
		goto out;
	}
	got -= 3;
	if (got > res_cap) {
		ret = -EOVERFLOW;
		goto out;
	}
	memcpy(res, rbuf, got);
	*res_len = got;
	ret = 0;
out:
	mutex_unlock(&port->io);
	if (rbuf && rbuf != port->iobuf)
		kfree(rbuf);
	return ret;
}

void bpusb_cmd_init(struct bpusb_cmd *cmd, struct bpusb_port *port,
		    u8 *res, size_t res_cap)
{
	cmd->port = port;
	cmd->blen = 0;
	cmd->res = res;
	cmd->res_len = 0;
	cmd->res_cap = res ? res_cap : 0;
	cmd->err = 0;
}
EXPORT_SYMBOL_GPL(bpusb_cmd_init);

static void bpusb_cmd_flush(struct bpusb_cmd *cmd)
{
	size_t n = 0;

	if (!cmd->blen || cmd->err)
		goto done;
	cmd->err = bpusb_exec(cmd->port, cmd->body, cmd->blen, NULL, 0,
			      cmd->res + cmd->res_len, cmd->res_cap - cmd->res_len, &n);
	cmd->res_len += n;
done:
	cmd->blen = 0;
}

void bpusb_cmd_op(struct bpusb_cmd *cmd, const u8 *op, unsigned int len)
{
	if (cmd->err)
		return;
	if (len > sizeof(cmd->body)) {
		cmd->err = -EINVAL;
		return;
	}
	if (cmd->blen + len > sizeof(cmd->body))
		bpusb_cmd_flush(cmd);
	memcpy(cmd->body + cmd->blen, op, len);
	cmd->blen += len;
}
EXPORT_SYMBOL_GPL(bpusb_cmd_op);

void bpusb_cmd_stream(struct bpusb_cmd *cmd, u8 mask, u8 val, u8 settle,
		      const u8 *data, unsigned int len)
{
	u8 first[BPUSB_PKT - 1];

	bpusb_cmd_flush(cmd);
	while (len && !cmd->err) {
		unsigned int n = min_t(unsigned int, len, 0xFFFF);
		unsigned int head = min_t(unsigned int, n, sizeof(first) - 6);
		size_t got = 0;

		first[0] = BPE_WRITE_STREAM;
		first[1] = n & 0xFF;
		first[2] = n >> 8;
		first[3] = mask;
		first[4] = val;
		first[5] = settle;
		memcpy(first + 6, data, head);
		cmd->err = bpusb_exec(cmd->port, first, 6 + head, data + head, n - head,
				      cmd->res + cmd->res_len, cmd->res_cap - cmd->res_len, &got);
		cmd->res_len += got;
		data += n;
		len -= n;
	}
}
EXPORT_SYMBOL_GPL(bpusb_cmd_stream);

int bpusb_cmd_finish(struct bpusb_cmd *cmd)
{
	bpusb_cmd_flush(cmd);
	return cmd->err;
}
EXPORT_SYMBOL_GPL(bpusb_cmd_finish);

/* --- probe / disconnect --- */

static int bpusb_identify(struct bpusb_port *port)
{
	struct bpusb_cmd cmd;
	u8 id[6];

	bpusb_cmd_init(&cmd, port, id, sizeof(id));
	bpusb_op1(&cmd, BPE_ID);
	if (bpusb_cmd_finish(&cmd) || cmd.res_len != 6 || memcmp(id, "BPPE", 4))
		return -ENODEV;
	dev_info(&port->intf->dev, "engine firmware %u.%u running\n", id[4], id[5]);
	return 0;
}

/*
 * Loads the firmware image unless `only_if_differs` is set and the RAM
 * already carries the image's signature. On return port->iobuf holds the
 * signature read back from RAM.
 */
static int bpusb_load(struct bpusb_port *port, bool only_if_differs)
{
	struct usb_interface *intf = port->intf;
	const struct firmware *fw;
	u8 *sig = port->iobuf;
	int ret;

	ret = request_firmware(&fw, firmware, &intf->dev);
	if (ret)
		return ret;
	if (fw->size < FW_SIG_ADDR + FW_SIG_LEN || fw->size > EZ_RAM_END ||
	    !sig_valid(fw->data + FW_SIG_ADDR)) {
		dev_err(&intf->dev, "%s: not an engine firmware image\n", firmware);
		ret = -EINVAL;
		goto out;
	}
	if (only_if_differs && sig_valid(sig) &&
	    !memcmp(sig, fw->data + FW_SIG_ADDR, FW_SIG_LEN))
		goto out;
	dev_info(&intf->dev, "loading %s (engine %u.%u)\n", firmware,
		 fw->data[FW_SIG_ADDR + 4], fw->data[FW_SIG_ADDR + 5]);
	ret = ez_load(port->udev, fw, port->iobuf);
	ret = ret ?: ez_ram(port->udev, false, FW_SIG_ADDR, sig, FW_SIG_LEN);
out:
	release_firmware(fw);
	return ret;
}

/* Selects the bulk alternate setting and checks that the engine answers. */
static int bpusb_start(struct bpusb_port *port)
{
	struct usb_device *udev = port->udev;
	int ret;

	ret = usb_set_interface(udev, 0, FW_ALTSETTING);
	if (ret)
		return ret;
	/* SET_INTERFACE does not resynchronise the core's data toggles. */
	usb_clear_halt(udev, usb_sndbulkpipe(udev, EP_OUT));
	usb_clear_halt(udev, usb_rcvbulkpipe(udev, EP_IN));
	return bpusb_identify(port);
}

static int bpusb_probe(struct usb_interface *intf, const struct usb_device_id *id)
{
	struct usb_device *udev = interface_to_usbdev(intf);
	struct bpusb_port *port;
	u8 *sig;
	int ret;

	if (intf->cur_altsetting->desc.bInterfaceNumber != 0)
		return -ENODEV;

	port = kzalloc(sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;
	port->iobuf = kmalloc(IOBUF_SIZE, GFP_KERNEL);
	if (!port->iobuf) {
		kfree(port);
		return -ENOMEM;
	}
	sig = port->iobuf;
	mutex_init(&port->session);
	mutex_init(&port->io);
	port->udev = usb_get_dev(udev);
	port->intf = intf;

	ret = ez_ram(udev, false, FW_SIG_ADDR, sig, FW_SIG_LEN);
	if (ret)
		goto err_free;
	if (autoload) {
		ret = bpusb_load(port, true);
		if (ret)
			goto err_free;
	}
	if (!sig_valid(sig)) {
		dev_info(&intf->dev, "no engine firmware present%s\n",
			 autoload ? "" : " (autoload disabled)");
		ret = -ENODEV;
		goto err_free;
	}

	/*
	 * The cable can stay powered from the parallel-port side across a USB
	 * replug, so a matching signature may belong to an engine left in an
	 * unresponsive state. If it does not answer, reset it and reload once.
	 */
	ret = bpusb_start(port);
	if (ret && autoload) {
		dev_info(&intf->dev, "engine not responding, reloading\n");
		ret = bpusb_load(port, false);
		ret = ret ?: bpusb_start(port);
	}
	if (ret)
		goto err_free;
	ret = ez_ram(udev, false, FW_SIG_ADDR, sig, FW_SIG_LEN);
	if (ret)
		goto err_free;
	port->features = sig[6];

	ret = ida_alloc(&bpusb_ida, GFP_KERNEL);
	if (ret < 0)
		goto err_free;
	port->adev.id = ret;
	port->adev.name = BPUSB_ADEV_NAME;
	port->adev.dev.parent = &intf->dev;
	port->adev.dev.release = bpusb_adev_release;
	ret = auxiliary_device_init(&port->adev);
	if (ret) {
		ida_free(&bpusb_ida, port->adev.id);
		goto err_free;
	}
	usb_set_intfdata(intf, port);
	ret = auxiliary_device_add(&port->adev);
	if (ret) {
		usb_set_intfdata(intf, NULL);
		auxiliary_device_uninit(&port->adev);	/* release frees port */
		return ret;
	}
	return 0;

err_free:
	usb_put_dev(port->udev);
	kfree(port->iobuf);
	kfree(port);
	return ret;
}

static void bpusb_disconnect(struct usb_interface *intf)
{
	struct bpusb_port *port = usb_get_intfdata(intf);

	if (!port)
		return;
	mutex_lock(&port->io);
	port->gone = true;
	mutex_unlock(&port->io);
	usb_set_intfdata(intf, NULL);
	auxiliary_device_delete(&port->adev);
	auxiliary_device_uninit(&port->adev);
}

static const struct usb_device_id bpusb_ids[] = {
	{ USB_DEVICE(BPUSB_VID, BPUSB_PID) },
	{ }
};
MODULE_DEVICE_TABLE(usb, bpusb_ids);

static struct usb_driver bpusb_driver = {
	.name = "bpusb",
	.probe = bpusb_probe,
	.disconnect = bpusb_disconnect,
	.id_table = bpusb_ids,
};
module_usb_driver(bpusb_driver);

MODULE_DESCRIPTION("Backpack USB parallel-port cable (EZ-USB engine firmware)");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE("backpack/bpusb.bin");
