# SPDX-License-Identifier: GPL-2.0
# Builds the cable firmware as an Intel HEX image for RAM loading.
# Internal RAM: code from 0x0000, xdata at 0x1800-0x1AFF (below 0x1B40).

SDCC    ?= sdcc
CFLAGS  := -mmcs51 --model-small --std-sdcc11 --opt-code-speed
LDFLAGS := --code-loc 0x0000 --code-size 0x1800 --xram-loc 0x1800 --xram-size 0x0300 --iram-size 256

all: ppfw.ihx bpusb.bin

ppfw.ihx: ppfw.c ezusb_fx.h
	$(SDCC) $(CFLAGS) $(LDFLAGS) -o $@ $<

# Flat image from address 0 for the kernel loader (backpack/bpusb.bin);
# 0x1800 bytes cover the code area including the signature at 0x17F0.
bpusb.bin: ppfw.ihx
	makebin -s 6144 $< $@

clean:
	rm -f bpusb.bin *.ihx *.asm *.lst *.rel *.rst *.sym *.map *.mem *.lk *.lnk *.cdb *.omf

.PHONY: all clean
