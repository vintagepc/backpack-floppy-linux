/* SPDX-License-Identifier: GPL-2.0 */
/*
 * EZ-USB FX (CY7C64613) register definitions used by the parallel-port firmware.
 * Addresses from Cypress document 38-08005 Rev *B, register summary.
 */
#ifndef EZUSB_FX_H
#define EZUSB_FX_H

#include <stdint.h>

#define XREG(addr) (*(volatile __xdata uint8_t *)(addr))

/*
 * GPIF / interface configuration (EZ-USB FX TRM v1.2, chapter 8 and 15).
 * READY reflects the RDY pins only in GPIF interface modes; in ports mode the
 * register reads back floating bus contents.
 */
#define WFSELECT   XREG(0x7824)   /* [7:6] single-write WF, [5:4] single-read WF */
#define IDLE_CS    XREG(0x7825)   /* b7 DONE (1 = idle), b0 IDLEDRV */
#define IDLE_CTLOUT XREG(0x7826)
#define CTLOUTCFG  XREG(0x7827)
#define SGLDATLTRIG  XREG(0x7835) /* write: single-write; read: single-read */
#define SGLDATLNTRIG XREG(0x7836) /* read: last single-read data, no trigger */
#define READY      XREG(0x7838)   /* b0..b5 = RDY0..RDY5 pin states */
#define PORTSETUP  XREG(0x7849)   /* b0 SFRPORT: ports A-C also mapped as SFRs */
#define IFCONFIG   XREG(0x784A)   /* b7 52ONE, b2 BUS16, [1:0] IF mode */
#define WFMEM      ((volatile __xdata uint8_t *)0x7900) /* 4 x 32-byte waveform memories */

#define IFCONFIG_52ONE    0x80
#define IFCONFIG_GPIF8    0x02
#define IDLE_CS_DONE      0x80
#define IDLE_CS_IDLEDRV   0x01
#define PORTACF2   XREG(0x784B)
#define PORTCCF2   XREG(0x784C)

/* Endpoint buffers (64 bytes each) */
#define IN2BUF     ((volatile __xdata uint8_t *)0x7E00)
#define OUT2BUF    ((volatile __xdata uint8_t *)0x7DC0)

/* CPU and I/O ports */
#define CPUCS      XREG(0x7F92)
#define PORTACFG   XREG(0x7F93)
#define PORTBCFG   XREG(0x7F94)
#define PORTCCFG   XREG(0x7F95)
#define OUTA       XREG(0x7F96)
#define OUTB       XREG(0x7F97)
#define OUTC       XREG(0x7F98)
#define PINSA      XREG(0x7F99)
#define PINSB      XREG(0x7F9A)
#define PINSC      XREG(0x7F9B)
#define OEA        XREG(0x7F9C)
#define OEB        XREG(0x7F9D)
#define OEC        XREG(0x7F9E)

/* I2C controller: never written by this firmware (boot EEPROM protection). */
#define I2CS_ADDR    0x7FA5
#define I2DAT_ADDR   0x7FA6
#define I2CMODE_ADDR 0x7FA7

/* Endpoint control */
#define IN2CS      XREG(0x7FB8)   /* b1 = busy (SIE owns IN2BUF) */
#define IN2BC      XREG(0x7FB9)
#define OUT2CS     XREG(0x7FC8)   /* b1 = busy (armed, no data for CPU) */
#define OUT2BC     XREG(0x7FC9)
#define USBCS      XREG(0x7FD6)

#define CS_BUSY    0x02

/*
 * SFR-mapped ports (TRM v1.2 table 4-8), enabled by PORTSETUP.SFRPORT.
 * Reads return pin levels; writes go to the OUTx latches.
 */
__sfr __at(0x80) IOA;
__sfr __at(0x90) IOB;
__sfr __at(0xA0) IOC;

#endif
