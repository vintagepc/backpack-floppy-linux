# SPDX-License-Identifier: GPL-2.0
# Native and 32-bit builds of the ioctl exerciser (32-bit needs multilib glibc).

all: fdioctl64 fdioctl32

fdioctl64: fdioctl.c
	$(CC) -m64 -O2 -Wall -o $@ $<

fdioctl32: fdioctl.c
	$(CC) -m32 -O2 -Wall -o $@ $<

clean:
	rm -f fdioctl64 fdioctl32

.PHONY: all clean
