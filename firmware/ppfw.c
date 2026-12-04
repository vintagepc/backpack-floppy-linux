// SPDX-License-Identifier: GPL-2.0
/*
 * Parallel-port engine firmware for the Backpack USB-to-DB25 cable (CY7C64613).
 *
 * Runs from internal RAM after a vendor-request 0xA0 load. The EZ-USB core
 * keeps handling endpoint 0 with its default descriptors (no renumeration);
 * the host selects interface 0 alternate setting 1 and uses bulk EP2 OUT/IN.
 *
 * Host interface: one bulk OUT packet carries one batch:
 *     [seq] [op args...]...
 * OP_WRITE_STREAM consumes its data bytes from the remainder of the current
 * packet and from as many following packets as needed (continuation packets
 * carry no sequence byte); parsing resumes after the last data byte. The
 * response is the concatenation of every op's output bytes followed by a
 * trailer [0x5A, seq, status], sent as 64-byte IN packets terminated by a
 * short packet (a zero-length packet when the total is a multiple of 64).
 *
 * Block ops (Layer B) run the per-byte strobe sequence on chip. Each strobe
 * edge is a control-register frob (ctrl = (ctrl & ~m) ^ v); the masks come
 * from the host, so the firmware carries no dialect knowledge except the
 * nibble packing selector. The data-direction bit must not be part of a
 * block-op mask.
 *
 * Port model: the ops operate on PC SPP register semantics, so host-side
 * protocol code is written exactly as for a PC parallel port.
 *   DATA   - D0..D7 on PB0..PB7 = GPIF data bus GDA[7:0]. The interface runs
 *            in GPIF 8-bit mode because BUSY is wired to RDY2, which is only
 *            readable in GPIF modes. Writes run a single-write waveform and
 *            IDLEDRV holds the value on the bus; with CTRL.5 set the bus is
 *            tristated and GET_DATA runs a single-read waveform.
 *   CTRL   - b0 STROBE, b1 AUTOFD, b3 SELIN (asserted = pin low),
 *            b2 INIT (pin level), b5 direction (1 = data lines tristated).
 *            Pins: STROBE PC4, AUTOFD PC5, INIT PC6, SELIN PC7.
 *   STATUS - b3 /ERROR PC0, b4 SELECT PC1, b5 PE PC2, b6 /ACK PA4 (pin
 *            levels), b7 BUSY RDY2 (inverted). b0..b2 read as 0.
 *
 * The I2C controller registers and CPUCS are excluded from POKE so the boot
 * EEPROM and the 8051 reset state cannot be changed from the host.
 */

#include <stdint.h>
#include "ezusb_fx.h"

#define FW_VERSION_MAJOR 0
#define FW_VERSION_MINOR 10

/* Batch opcodes. Output bytes per op are listed after "->". */
#define OP_NOP          0x00  /* -                                         */
#define OP_SET_DATA     0x01  /* v                                         */
#define OP_SET_CTRL     0x02  /* v                                         */
#define OP_FROB_CTRL    0x03  /* mask val: ctrl = (ctrl & ~mask) ^ val     */
#define OP_GET_STATUS   0x04  /* -> status                                 */
#define OP_GET_DATA     0x05  /* -> data pins                              */
#define OP_GET_CTRL     0x06  /* -> ctrl shadow                            */
#define OP_DELAY_US     0x07  /* n: busy-wait of about n microseconds      */
#define OP_SET_LED      0x08  /* v: 0 off, 1 on, 2 auto (on while CTRL != idle) */
#define OP_PEEK         0x09  /* hi lo -> xdata byte                       */
#define OP_POKE         0x0A  /* hi lo v (I2C registers and CPUCS refused) */
#define OP_LOOP         0x0B  /* cnt_lo cnt_hi len body[len]; top level only */
#define OP_FROB_STATUS  0x0C  /* mask val -> status after the frob         */
#define OP_FROB_DATA    0x0D  /* mask val -> data pins after the frob      */
#define OP_BUSMODE      0x0E  /* v: 0 = GPIF (normal), 1 = ports (diagnostic) */
#define OP_NIB_READ     0x10  /* nlo nhi m1 v1 m2 v2 pack settle -> n bytes */
#define OP_BYTE_READ    0x11  /* nlo nhi m1 v1 m2 v2 src settle -> n bytes  */
#define OP_WRITE_STREAM 0x12  /* nlo nhi m v settle, then n data bytes      */
#define OP_FDC50772     0x13  /* settle flags tlo thi ncmd cmd[ncmd] -> nres res[] */
#define OP_P50_READ     0x14  /* port settle -> value (50772 register read)       */
#define OP_ID           0x7F  /* -> 'B' 'P' 'P' 'E' major minor            */

#define ST_OK           0x00
#define ST_BAD_OP       0x01
#define ST_TRUNCATED    0x02
#define ST_REFUSED      0x03
#define ST_NESTED_LOOP  0x04
#define ST_BAD_ARG      0x05
#define ST_TIMEOUT      0x06
#define ST_FDC_PHASE    0x07  /* FDC requested data in the wrong direction */

#define PACK_60772      0   /* S1[5:3]->b2:0, S1[7]->b6, S2[5:3]->b5:3, S2[7]->b7 */
#define PACK_50772      1   /* S1[5:3]->b2:0, S1[7]->b3, S2[5:3]->b6:4, S2[7]->b7 */
#define SRC_PINS        0   /* BYTE_READ samples the data pins directly        */
#define SRC_GPIF        1   /* BYTE_READ uses a GPIF single-read transaction   */

#define TRAILER_MAGIC   0x5A
#define PKT_SIZE        64

#define CTRL_DIR        0x20
#define LED_BIT         0x20  /* PA5, active high */
#define LED_OFF         0
#define LED_ON          1
#define LED_AUTO        2
#define CTRL_IDLE       0x0C
#define ACK_BIT         0x10  /* PA4 */

/*
 * Identification block at a fixed code address. The host reads it through
 * vendor request 0xA0 (internal RAM upload), which the EZ-USB core serves
 * whether or not the 8051 is running, to decide whether this firmware is
 * already loaded. Layout: "BPPE", major, minor, feature bits, ~sum of the
 * preceding seven bytes.
 */
#define FW_SIG_ADDR     0x17F0
#define FW_FEATURES     0x03   /* b0: OP_FDC50772 / OP_P50_READ present;
				  b1: FDC_CMD_ONLY flag supported */

__code __at(FW_SIG_ADDR) const uint8_t fw_signature[8] = {
	'B', 'P', 'P', 'E', FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_FEATURES,
	(uint8_t)~('B' + 'P' + 'P' + 'E' + FW_VERSION_MAJOR + FW_VERSION_MINOR + FW_FEATURES),
};

static uint8_t led_mode;

static __xdata uint8_t cmd[PKT_SIZE];
static uint8_t cmd_len;
static uint8_t cmd_pos;
static uint8_t ctrl;
static uint8_t rlen;
static uint8_t status_code;

/*
 * Busy-wait of about n microseconds. Hand-coded; preserves every register
 * except A, because the compiler cannot see register use inside inline
 * assembly and keeps live values in R0-R7 across the call.
 */
static void delay_us(uint8_t n) __naked
{
	(void)n;
	/* 6 machine cycles per iteration: 4 clocks/cycle at 24 MHz -> 1 us. */
	__asm
		push	ar7
		mov	a, dpl
		jz	00002$
		mov	r7, a
	00001$:
		nop
		nop
		nop
		djnz	r7, 00001$
	00002$:
		pop	ar7
		ret
	__endasm;
}

/*
 * Waveform programs. Single write (memory 3): I0 drives the data for 4 GPIF
 * clocks, I1 branches to IDLE. Single read (memory 2): I0 settles for 4
 * clocks with the bus tristated, I1 samples, I2 branches to IDLE.
 * CTL outputs are not routed (PORTCCF2 = 0), so OUTPUT fields are don't-care.
 */
#define WF_RD 2
#define WF_WR 3
#define WF_LEN(n)     (n)
#define WF_TO_IDLE    0x3F    /* DP branch: 1BRANCH = 0BRANCH = 7 */
#define WF_OP_DATA    0x02
#define WF_OP_DP      0x01

static void wf_load(uint8_t wf, const uint8_t *lb, const uint8_t *op, uint8_t n)
{
	volatile __xdata uint8_t *m = WFMEM + (wf << 5);
	uint8_t i;

	for (i = 0; i < 8; i++) {
		m[i] = i < n ? lb[i] : 0;
		m[8 + i] = i < n ? op[i] : 0;
		m[16 + i] = 0x3F;
		m[24 + i] = 0;
	}
}

static const uint8_t wr_lb[] = { WF_LEN(4), WF_TO_IDLE };
static const uint8_t wr_op[] = { WF_OP_DATA, WF_OP_DP };
static const uint8_t rd_lb[] = { WF_LEN(4), WF_LEN(1), WF_TO_IDLE };
static const uint8_t rd_op[] = { 0, WF_OP_DATA, WF_OP_DP };

static uint8_t data_shadow;
static uint8_t bus_ports;   /* 1 = diagnostic ports mode: OUTB/OEB data, no BUSY */

static void gpif_wait(void)
{
	while (!(IDLE_CS & IDLE_CS_DONE))
		;
}

static void bus_write(uint8_t v)
{
	gpif_wait();
	SGLDATLTRIG = v;
	gpif_wait();
}

static uint8_t bus_read(void)
{
	uint8_t dummy;

	gpif_wait();
	dummy = SGLDATLTRIG;
	(void)dummy;
	gpif_wait();
	return SGLDATLNTRIG;
}

static void set_data(uint8_t v)
{
	data_shadow = v;
	if (bus_ports)
		OUTB = v;
	else if (!(ctrl & CTRL_DIR))
		bus_write(v);
}

static uint8_t get_data(void)
{
	if (bus_ports)
		return PINSB;
	return (ctrl & CTRL_DIR) ? bus_read() : data_shadow;
}

/* PC CTRL[3:0] -> port C pin levels PC7..PC4 (STROBE, AUTOFD, SELIN inverted). */
static __code const uint8_t ctl_pins[16] = {
	0xB0, 0xA0, 0x90, 0x80, 0xF0, 0xE0, 0xD0, 0xC0,
	0x30, 0x20, 0x10, 0x00, 0x70, 0x60, 0x50, 0x40,
};

static void led_update(void)
{
	if (led_mode == LED_ON || (led_mode == LED_AUTO && ctrl != CTRL_IDLE))
		IOA |= LED_BIT;
	else
		IOA &= ~LED_BIT;
}

static void set_ctrl(uint8_t c)
{
	uint8_t pins = ctl_pins[c & 0x0F];

	if (bus_ports) {
		if (c & CTRL_DIR) {
			OEB = 0x00;
			IOC = pins;
		} else {
			IOC = pins;
			OEB = 0xFF;
		}
	} else if (c & CTRL_DIR) {
		IDLE_CS &= ~IDLE_CS_IDLEDRV;
		IOC = pins;
	} else {
		if (ctrl & CTRL_DIR) {
			ctrl = c;
			bus_write(data_shadow);
		}
		IDLE_CS |= IDLE_CS_IDLEDRV;
		IOC = pins;
	}
	ctrl = c;
	if (led_mode == LED_AUTO)
		led_update();
}

static void set_busmode(uint8_t ports)
{
	uint8_t c = ctrl;

	if (ports) {
		gpif_wait();
		IFCONFIG = IFCONFIG_52ONE;
		OUTB = data_shadow;
		bus_ports = 1;
	} else {
		OEB = 0x00;
		bus_ports = 0;
		IFCONFIG = IFCONFIG_52ONE | IFCONFIG_GPIF8;
		ctrl = CTRL_DIR;   /* forces a bus write of data_shadow if forward */
	}
	set_ctrl(c);
}

static uint8_t get_status(void)
{
	uint8_t s = (IOC & 0x07) << 3;

	if (IOA & ACK_BIT)
		s |= 0x40;
	if (!(READY & 0x04))
		s |= 0x80;
	return s;
}

static void put_byte(uint8_t b)
{
	if (rlen == 0)
		while (IN2CS & CS_BUSY)
			;
	IN2BUF[rlen++] = b;
	if (rlen == PKT_SIZE) {
		IN2BC = PKT_SIZE;
		rlen = 0;
	}
}

/* Completes the response; a full final packet is followed by a ZLP. */
static void finish_response(uint8_t seq)
{
	uint8_t full_last;

	put_byte(TRAILER_MAGIC);
	put_byte(seq);
	put_byte(status_code);
	full_last = (rlen == 0);
	while (IN2CS & CS_BUSY)
		;
	IN2BC = full_last ? 0 : rlen;
	rlen = 0;
}

static void settle(uint8_t n)
{
	while (n--)
		;
}

__sfr __at(0x92) MPAGE;   /* high address byte for movx @Ri */

/*
 * Hand-coded inner loops for the zero-settle case. Parameters are passed in
 * the fl_* variables. The schedule bytes for even/odd bytes are held in
 * r2/r3 and r4/r5 and swapped after every byte; READY is read with
 * movx @r0 (MPAGE = 0x78, r0 = 0x38); output goes straight to IN2BUF via
 * DPTR. fl_cnt_hi is pre-adjusted for the djnz r6/r7 counting idiom.
 * fl_d inserts a busy-wait of fl_d djnz iterations (3 cycles, 0.5 us each)
 * between each strobe edge and the sample that depends on it; the ASIC
 * output is not valid immediately after the edge.
 * On return fl_rlen holds the IN2BUF fill level.
 */
static uint8_t fl_p0, fl_p1, fl_p2, fl_p3;
static uint8_t fl_cnt_lo, fl_cnt_hi, fl_rlen, fl_d;

static void fast_nib_60772(void) __naked
{
	__asm
		mov	_MPAGE, #0x78
		mov	r0, #0x38
		mov	r2, _fl_p0
		mov	r3, _fl_p1
		mov	r4, _fl_p2
		mov	r5, _fl_p3
		mov	r6, _fl_cnt_lo
		mov	r7, _fl_cnt_hi
		mov	dph, #0x7e
		mov	dpl, _fl_rlen
	00001$:
		mov	_IOC, r2
		mov	a, _fl_d
		jz	00021$
		mov	r1, a
	00020$:
		djnz	r1, 00020$
	00021$:
		mov	a, _IOC
		anl	a, #0x07
		mov	b, a
		movx	a, @r0
		jb	acc.2, 00002$
		orl	b, #0x40
	00002$:
		mov	_IOC, r3
		mov	a, _fl_d
		jz	00041$
		mov	r1, a
	00040$:
		djnz	r1, 00040$
	00041$:
		mov	a, _IOC
		anl	a, #0x07
		rl	a
		rl	a
		rl	a
		orl	a, b
		mov	b, a
		movx	a, @r0
		jb	acc.2, 00003$
		orl	b, #0x80
	00003$:
		mov	a, b
		movx	@dptr, a
		inc	dptr
		mov	a, r2
		xch	a, r4
		mov	r2, a
		mov	a, r3
		xch	a, r5
		mov	r3, a
		mov	a, dpl
		cjne	a, #0x40, 00005$
		mov	dptr, #0x7fb9
		mov	a, #0x40
		movx	@dptr, a
		mov	dptr, #0x7fb8
	00004$:
		movx	a, @dptr
		jb	acc.1, 00004$
		mov	dptr, #0x7e00
	00005$:
		djnz	r6, 00001$
		djnz	r7, 00001$
		mov	_fl_rlen, dpl
		ret
	__endasm;
}

static void fast_nib_50772(void) __naked
{
	__asm
		mov	_MPAGE, #0x78
		mov	r0, #0x38
		mov	r2, _fl_p0
		mov	r3, _fl_p1
		mov	r4, _fl_p2
		mov	r5, _fl_p3
		mov	r6, _fl_cnt_lo
		mov	r7, _fl_cnt_hi
		mov	dph, #0x7e
		mov	dpl, _fl_rlen
	00001$:
		mov	_IOC, r2
		mov	a, _fl_d
		jz	00021$
		mov	r1, a
	00020$:
		djnz	r1, 00020$
	00021$:
		mov	a, _IOC
		anl	a, #0x07
		mov	b, a
		movx	a, @r0
		jb	acc.2, 00002$
		orl	b, #0x08
	00002$:
		mov	_IOC, r3
		mov	a, _fl_d
		jz	00041$
		mov	r1, a
	00040$:
		djnz	r1, 00040$
	00041$:
		mov	a, _IOC
		anl	a, #0x07
		swap	a
		orl	a, b
		mov	b, a
		movx	a, @r0
		jb	acc.2, 00003$
		orl	b, #0x80
	00003$:
		mov	a, b
		movx	@dptr, a
		inc	dptr
		mov	a, r2
		xch	a, r4
		mov	r2, a
		mov	a, r3
		xch	a, r5
		mov	r3, a
		mov	a, dpl
		cjne	a, #0x40, 00005$
		mov	dptr, #0x7fb9
		mov	a, #0x40
		movx	@dptr, a
		mov	dptr, #0x7fb8
	00004$:
		movx	a, @dptr
		jb	acc.1, 00004$
		mov	dptr, #0x7e00
	00005$:
		djnz	r6, 00001$
		djnz	r7, 00001$
		mov	_fl_rlen, dpl
		ret
	__endasm;
}

static void fast_byte_pins(void) __naked
{
	__asm
		mov	r2, _fl_p0
		mov	r3, _fl_p1
		mov	r4, _fl_p2
		mov	r5, _fl_p3
		mov	r6, _fl_cnt_lo
		mov	r7, _fl_cnt_hi
		mov	dph, #0x7e
		mov	dpl, _fl_rlen
	00001$:
		mov	_IOC, r2
		mov	a, _fl_d
		jz	00021$
		mov	r1, a
	00020$:
		djnz	r1, 00020$
	00021$:
		mov	a, _IOB
		mov	_IOC, r3
		movx	@dptr, a
		inc	dptr
		mov	a, r2
		xch	a, r4
		mov	r2, a
		mov	a, r3
		xch	a, r5
		mov	r3, a
		mov	a, dpl
		cjne	a, #0x40, 00005$
		mov	dptr, #0x7fb9
		mov	a, #0x40
		movx	@dptr, a
		mov	dptr, #0x7fb8
	00004$:
		movx	a, @dptr
		jb	acc.1, 00004$
		mov	dptr, #0x7e00
	00005$:
		djnz	r6, 00001$
		djnz	r7, 00001$
		mov	_fl_rlen, dpl
		ret
	__endasm;
}

/*
 * Computes the two-byte strobe schedule into fl_p0..fl_p3 and returns the
 * ctrl value after an even number of bytes; *odd receives the value after
 * an odd number.
 */
static uint8_t make_sched(uint8_t m1, uint8_t v1, uint8_t m2, uint8_t v2, uint8_t *odd)
{
	uint8_t c = ctrl;

	m1 = ~m1;
	m2 = ~m2;
	c = (c & m1) ^ v1;
	fl_p0 = ctl_pins[c & 0x0F];
	c = (c & m2) ^ v2;
	fl_p1 = ctl_pins[c & 0x0F];
	*odd = c;
	c = (c & m1) ^ v1;
	fl_p2 = ctl_pins[c & 0x0F];
	c = (c & m2) ^ v2;
	fl_p3 = ctl_pins[c & 0x0F];
	return c;
}

/* Runs a hand-coded loop for n >= 1 bytes and updates ctrl and rlen. */
static void run_fast(void (*fn)(void), uint16_t n, uint8_t m1, uint8_t v1,
		     uint8_t m2, uint8_t v2, uint8_t d)
{
	uint8_t odd;
	uint8_t even = make_sched(m1, v1, m2, v2, &odd);

	if (rlen == 0)
		while (IN2CS & CS_BUSY)
			;
	fl_cnt_lo = (uint8_t)n;
	fl_cnt_hi = (uint8_t)(n >> 8) + (fl_cnt_lo ? 1 : 0);
	fl_rlen = rlen;
	fl_d = d;
	fn();
	rlen = fl_rlen;
	ctrl = (n & 1) ? odd : even;
}

static void nib_read(uint16_t n, uint8_t m1, uint8_t v1, uint8_t m2, uint8_t v2,
		     uint8_t pack, uint8_t d)
{
	if (n)
		run_fast(pack == PACK_60772 ? fast_nib_60772 : fast_nib_50772,
			 n, m1, v1, m2, v2, d);
}

static void byte_read(uint16_t n, uint8_t m1, uint8_t v1, uint8_t m2, uint8_t v2,
		      uint8_t src, uint8_t d)
{
	uint8_t c = ctrl;
	uint8_t v;

	if (n == 0)
		return;
	if (src == SRC_PINS || bus_ports) {
		run_fast(fast_byte_pins, n, m1, v1, m2, v2, d);
		return;
	}
	m1 = ~m1;
	m2 = ~m2;
	while (n--) {
		c = (c & m1) ^ v1;
		IOC = ctl_pins[c & 0x0F];
		if (d)
			settle(d);
		v = (src == SRC_GPIF && !bus_ports) ? bus_read() : IOB;
		c = (c & m2) ^ v2;
		IOC = ctl_pins[c & 0x0F];
		put_byte(v);
	}
	ctrl = c;
}

/* Waits for and copies the next OUT packet into cmd[]; re-arms EP2 OUT. */
static void fetch_packet(void)
{
	uint8_t i;

	while (OUT2CS & CS_BUSY)
		;
	cmd_len = OUT2BC;
	if (cmd_len > PKT_SIZE)
		cmd_len = PKT_SIZE;
	for (i = 0; i < cmd_len; i++)
		cmd[i] = OUT2BUF[i];
	OUT2BC = 0;
	cmd_pos = 0;
}

static uint8_t stream_byte(void)
{
	while (cmd_pos >= cmd_len)
		fetch_packet();
	return cmd[cmd_pos++];
}

/*
 * 50772 register access and FDC command execution (Layer B).
 * Register selection: data = port number, AUTOFD toggle. Read: STROBE
 * cleared, two INIT toggles, nibbles from STATUS[5:3] and BUSY (50772
 * packing). Write: data on the bus, STROBE set, INIT toggle.
 */
#define P50_MSR         0x44
#define P50_DATA        0x45
#define P50_IRQ         0x0B
#define MSR_RQM         0x80
#define MSR_DIO         0x40
#define MSR_CB          0x10
#define FDC_WAIT_IRQ    0x01  /* flag: poll 0x0B bit 7 after the command phase */
#define FDC_CMD_ONLY    0x02  /* flag: return after the command phase; results are
				 collected later by an op with no command bytes */
#define FDC_MAX_RESULTS 16
#define FDC_MSR_DELAY   50    /* us after a data register access before MSR is valid */

static void p50_select(uint8_t port, uint8_t d)
{
	set_data(port);
	set_ctrl(ctrl ^ 0x02);
	settle(d);
}

static uint8_t p50_read(uint8_t port, uint8_t d)
{
	uint8_t a, b, r1, r2, out;

	p50_select(port, d);
	set_ctrl(ctrl & ~0x01);
	settle(d);
	set_ctrl(ctrl ^ 0x04);
	settle(d);
	a = IOC & 0x07;
	r1 = READY;
	set_ctrl(ctrl ^ 0x04);
	settle(d);
	b = IOC & 0x07;
	r2 = READY;
	out = a | (b << 4);
	if (!(r1 & 0x04))
		out |= 0x08;
	if (!(r2 & 0x04))
		out |= 0x80;
	return out;
}

static void p50_write(uint8_t port, uint8_t v, uint8_t d)
{
	p50_select(port, d);
	set_data(v);
	settle(d);
	set_ctrl(ctrl | 0x01);
	set_ctrl(ctrl ^ 0x04);
	settle(d);
}

/*
 * Polls until (MSR & mask) == want. Returns the MSR value, or 0 after
 * about `ms` milliseconds (each unsuccessful poll is followed by ~100 us).
 */
static uint8_t p50_wait(uint8_t port, uint8_t mask, uint8_t want, uint16_t ms, uint8_t d)
{
	uint8_t v, k;

	for (;;) {
		for (k = 0; k < 10; k++) {
			v = p50_read(port, d);
			if ((v & mask) == want)
				return v ? v : 0xFF;
			delay_us(100);
		}
		if (ms-- == 0)
			return 0;
	}
}

static uint8_t fdc50772(uint8_t d, uint8_t flags, uint16_t ms, uint8_t ncmd, uint8_t i)
{
	uint8_t m, n;
	uint8_t res[FDC_MAX_RESULTS];

	for (n = 0; n < ncmd; n++) {
		m = p50_wait(P50_MSR, MSR_RQM, MSR_RQM, ms, d);
		if (!m)
			return ST_TIMEOUT;
		if (m & MSR_DIO)
			return ST_FDC_PHASE;
		p50_write(P50_DATA, cmd[i + n], d);
		delay_us(FDC_MSR_DELAY);
	}
	if (flags & FDC_CMD_ONLY) {
		put_byte(0);
		return ST_OK;
	}
	if ((flags & FDC_WAIT_IRQ) && !p50_wait(P50_IRQ, 0x80, 0x80, ms, d))
		return ST_TIMEOUT;
	n = 0;
	for (;;) {
		m = p50_wait(P50_MSR, MSR_RQM, MSR_RQM, ms, d);
		if (!m)
			return ST_TIMEOUT;
		if (!(m & MSR_DIO)) {
			if (!(m & MSR_CB))
				break;
			continue;
		}
		if (n == FDC_MAX_RESULTS)
			return ST_FDC_PHASE;
		res[n++] = p50_read(P50_DATA, d);
		delay_us(FDC_MSR_DELAY);
	}
	put_byte(n);
	for (m = 0; m < n; m++)
		put_byte(res[m]);
	return ST_OK;
}

static void write_stream(uint16_t n, uint8_t m, uint8_t v, uint8_t d)
{
	uint8_t c = ctrl;
	uint8_t b;

	m = ~m;
	while (n--) {
		b = stream_byte();
		set_data(b);
		if (d)
			settle(d);
		c = (c & m) ^ v;
		IOC = ctl_pins[c & 0x0F];
	}
	ctrl = c;
}

static uint8_t poke_allowed(uint16_t addr)
{
	if (addr == 0x7F92)
		return 0;
	if (addr >= I2CS_ADDR && addr <= I2CMODE_ADDR)
		return 0;
	return 1;
}

/*
 * Executes the op at cmd[i]. Returns the op length in bytes, or 0 on error
 * (status_code set). OP_LOOP is handled by the caller.
 */
static uint8_t run_op(uint8_t i, uint8_t end)
{
	uint8_t op = cmd[i];
	uint8_t a, b;
	uint16_t addr;

	switch (op) {
	case OP_NOP:
		return 1;
	case OP_GET_STATUS:
		put_byte(get_status());
		return 1;
	case OP_GET_DATA:
		put_byte(get_data());
		return 1;
	case OP_GET_CTRL:
		put_byte(ctrl);
		return 1;
	case OP_ID:
		put_byte('B');
		put_byte('P');
		put_byte('P');
		put_byte('E');
		put_byte(FW_VERSION_MAJOR);
		put_byte(FW_VERSION_MINOR);
		return 1;
	default:
		break;
	}

	if ((uint8_t)(i + 1) >= end)
		goto truncated;
	a = cmd[i + 1];

	switch (op) {
	case OP_SET_DATA:
		set_data(a);
		return 2;
	case OP_SET_CTRL:
		set_ctrl(a);
		return 2;
	case OP_DELAY_US:
		delay_us(a);
		return 2;
	case OP_BUSMODE:
		set_busmode(a);
		return 2;
	case OP_SET_LED:
		if (a > LED_AUTO) {
			status_code = ST_BAD_ARG;
			return 0;
		}
		led_mode = a;
		led_update();
		return 2;
	default:
		break;
	}

	if ((uint8_t)(i + 2) >= end)
		goto truncated;
	b = cmd[i + 2];

	switch (op) {
	case OP_FROB_CTRL:
		set_ctrl((ctrl & ~a) ^ b);
		return 3;
	case OP_FROB_STATUS:
		set_ctrl((ctrl & ~a) ^ b);
		put_byte(get_status());
		return 3;
	case OP_FROB_DATA:
		set_ctrl((ctrl & ~a) ^ b);
		put_byte(get_data());
		return 3;
	case OP_PEEK:
		put_byte(XREG(((uint16_t)a << 8) | b));
		return 3;
	case OP_POKE:
		if ((uint8_t)(i + 3) >= end)
			goto truncated;
		addr = ((uint16_t)a << 8) | b;
		if (!poke_allowed(addr)) {
			status_code = ST_REFUSED;
			return 0;
		}
		XREG(addr) = cmd[i + 3];
		return 4;
	case OP_P50_READ:
		put_byte(p50_read(a, b));
		return 3;
	case OP_FDC50772:
		if ((uint8_t)(i + 5) >= end || (uint8_t)(i + 6 + cmd[i + 5]) > end) 
			goto truncated;
		status_code = fdc50772(a, b, cmd[i + 3] | ((uint16_t)cmd[i + 4] << 8),
				       cmd[i + 5], i + 6);
		if (status_code != ST_OK)
			return 0;
		return 6 + cmd[i + 5];
	case OP_NIB_READ:
	case OP_BYTE_READ:
		if ((uint8_t)(i + 8) >= end)
			goto truncated;
		if (((cmd[i + 3] | cmd[i + 5]) & CTRL_DIR) || cmd[i + 7] > 1) {
			status_code = ST_BAD_ARG;
			return 0;
		}
		if (op == OP_NIB_READ)
			nib_read(a | ((uint16_t)b << 8), cmd[i + 3], cmd[i + 4],
				 cmd[i + 5], cmd[i + 6], cmd[i + 7], cmd[i + 8]);
		else
			byte_read(a | ((uint16_t)b << 8), cmd[i + 3], cmd[i + 4],
				  cmd[i + 5], cmd[i + 6], cmd[i + 7], cmd[i + 8]);
		return 9;
	case OP_LOOP:
	case OP_WRITE_STREAM:
		status_code = ST_NESTED_LOOP;
		return 0;
	default:
		status_code = ST_BAD_OP;
		return 0;
	}

truncated:
	status_code = ST_TRUNCATED;
	return 0;
}

static void run_batch(void)
{
	uint8_t n, j, body, body_end;
	uint16_t count;

	status_code = ST_OK;
	cmd_pos = 1;
	while (cmd_pos < cmd_len) {
		if (cmd[cmd_pos] == OP_WRITE_STREAM) {
			if ((uint8_t)(cmd_pos + 6) > cmd_len) {
				status_code = ST_TRUNCATED;
				return;
			}
			j = cmd_pos;
			cmd_pos += 6;
			if (cmd[j + 3] & CTRL_DIR) {
				status_code = ST_BAD_ARG;
				return;
			}
			write_stream(cmd[j + 1] | ((uint16_t)cmd[j + 2] << 8),
				     cmd[j + 3], cmd[j + 4], cmd[j + 5]);
			continue;
		}
		if (cmd[cmd_pos] == OP_LOOP) {
			if ((uint8_t)(cmd_pos + 4) > cmd_len) {
				status_code = ST_TRUNCATED;
				return;
			}
			count = cmd[cmd_pos + 1] | ((uint16_t)cmd[cmd_pos + 2] << 8);
			body = cmd_pos + 4;
			body_end = body + cmd[cmd_pos + 3];
			if (body_end > cmd_len) {
				status_code = ST_TRUNCATED;
				return;
			}
			while (count--) {
				for (j = body; j < body_end; j += n) {
					n = run_op(j, body_end);
					if (!n)
						return;
				}
			}
			cmd_pos = body_end;
			continue;
		}
		n = run_op(cmd_pos, cmd_len);
		if (!n)
			return;
		cmd_pos += n;
	}
}

static void port_init(void)
{
	PORTACFG &= ~(LED_BIT | ACK_BIT);
	PORTACF2 = 0x00;
	PORTCCFG = 0x00;
	PORTCCF2 = 0x00;
	OEA = (OEA | LED_BIT) & ~ACK_BIT;
	OEC = 0xF0;
	OUTA &= ~LED_BIT;
	led_mode = LED_AUTO;

	PORTSETUP = 0x01;                /* SFRPORT: IOA/IOB/IOC access */
	IDLE_CS = IDLE_CS_DONE;          /* data bus tristated until first write */
	IFCONFIG = IFCONFIG_52ONE | IFCONFIG_GPIF8;
	CTLOUTCFG = 0x00;
	IDLE_CTLOUT = 0x3F;
	wf_load(WF_RD, rd_lb, rd_op, sizeof(rd_lb));
	wf_load(WF_WR, wr_lb, wr_op, sizeof(wr_lb));
	WFSELECT = (uint8_t)((WF_WR << 6) | (WF_RD << 4) | (1 << 2));

	ctrl = CTRL_DIR;                 /* forces the forward-mode bus write */
	data_shadow = 0x00;
	set_ctrl(0x0C);                  /* PC idle: INIT high, SELIN asserted */
}

void main(void)
{
	uint8_t seq;

	port_init();
	rlen = 0;
	OUT2BC = 0;   /* arm EP2 OUT */

	for (;;) {
		fetch_packet();
		if (cmd_len == 0)
			continue;
		seq = cmd[0];
		run_batch();
		finish_response(seq);
	}
}
