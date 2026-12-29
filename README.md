# backpack-floppy-linux

Linux support for the Micro Solutions **Backpack** parallel-port floppy drive, on a native
parallel port or through the **Backpack Series 6 USB cable** with replacement cable
firmware. Each drive appears as a removable block device (`/dev/bp43fd0`, …) that works
with `dd`, `mount`, `fdformat`, `mkfs.fat`, mtools and udisks-based desktops. Units with
the 50772 interface ASIC and the earlier 40772/40772A units are supported.

> [!CAUTION]
> The Parallel interface has not been tested. Unfortunately, my board suffered damage due to a 5V supply short and several components, including
> the proprietary ASIC, did not survive. Until I obtain a replacement, I'm unable to verify the `parport` driver path. The USB cable path, however
> was fully exercised before failure. More details are at the end of the general write-up linked below.

**Documentation: [project wiki](https://github.com/vintagepc/backpack-floppy-linux/wiki)**.
The wiki covers installation, usage, module parameters, supported media, troubleshooting,
hardware and protocol notes.

[General Write-up and backstory](https://vintagepc.github.io/backpack-floppy-linux/)

## Contents
| Directory | Content |
|---|---|
| `firmware/` | 8051 engine firmware for the cable's EZ-USB controller (SDCC). RAM-loaded; the cable is never reflashed. |
| `kernel/` | Out-of-tree modules: `bpfd` (floppy driver); `bpusb` and `bpfd_usb` (USB cable transport, 50772 units); `bpfd_pp` (parallel-port transport, 50772 and 40772 units) |
| `udev/` | udev rule for device identity and desktop integration |
| `tools/` | Python bench tools (USB cable through pyusb, native port through ppdev) and a floppy ioctl exerciser |

## Quick start
USB cable:

```sh
make -C firmware && make -C kernel
sudo install -D -m 644 firmware/bpusb.bin /lib/firmware/backpack/bpusb.bin
sudo install -m 644 udev/61-bpfd.rules /etc/udev/rules.d/
sudo insmod kernel/bpusb.ko && sudo insmod kernel/bpfd.ko && sudo insmod kernel/bpfd_usb.ko
```

Native parallel port:

```sh
make -C kernel
sudo install -m 644 udev/61-bpfd.rules /etc/udev/rules.d/
sudo modprobe parport_pc && sudo insmod kernel/bpfd.ko && sudo insmod kernel/bpfd_pp.ko
```

Requires Linux 6.4 or later; SDCC for the cable firmware. See the wiki's
[Installation](https://github.com/vintagepc/backpack-floppy-linux/wiki/Installation)
page.

## Status
- **50772 units:** reading, writing and formatting work over the USB cable (tested with
  720K, 1.44M, 360K and 1.2M media). On a native parallel port only the select has been
  verified.
- **40772 units:** reading, writing and formatting work on a native parallel port (tested
  with 720K and 1.44M media). The cable firmware does not implement the 40772 protocol.

See the wiki's [Status and roadmap](https://github.com/vintagepc/backpack-floppy-linux/wiki/Status-and-Roadmap).

According to some sources, a beta Linux driver for the Backpack floppy once existed but has been lost; 
hence this project to allow a Backpack floppy unit to be
used from a modern Linux machine over a parallel port or the Backpack USB cable.

> [!NOTE]
> USB-to-Printer parallel cables are NOT supported and can NEVER work. They only implement the printer-focused aspects and are not a true parallel cable. The Backpack 
> cable, however, implements a microcontroller and can directly drive the lines the same way as a parallel port.


## Clean-room statement
The official Micro Solutions drivers prohibit reverse engineering. They, the stock cable
firmware and protocol traces of them were not used. Protocol knowledge comes from open
source reference material, public patents, pin mapping measurements, and hardware experiments; every source is listed on the wiki's
[References](https://github.com/vintagepc/backpack-floppy-linux/wiki/References) page.

## Credits
- **Sydex and Chuck(G):** NECPACK, the DOS Backpack driver source, used as protocol
  documentation (no code translated).
- **Micro Solutions:** the GPL `ppc6lnx`/`bpck6` Linux driver for the 60772 ASIC.
- **Linux `paride`, `pata_parport` and floppy driver authors:** reference for the
  protocol and ABI.

## License
GPL-2.0-only. See [`LICENSE`](LICENSE) and the SPDX headers in each source file.

Backpack and Micro Solutions are trademarks of their respective owners. This project is
not affiliated with them.
