# SPDX-License-Identifier: GPL-2.0
# Out-of-tree build: make [KDIR=/path/to/kernel/build]

obj-m := bpusb.o bpfd.o bpfd_usb.o bpfd_pp.o
bpfd-y := bpfd_core.o

KDIR ?= /lib/modules/$(shell uname -r)/build

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean

.PHONY: all clean
