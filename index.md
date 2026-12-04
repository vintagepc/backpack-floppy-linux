---
title: Backpack floppy drives on Linux
---

# ... because who doesn't like tinkering with old hardware and seeing what it can do?

The result of this project: [backpack-floppy-linux](https://github.com/vintagepc/backpack-floppy-linux) - Linux kernel drivers for the Micro Solutions Backpack parallel-port floppy drive, over a native parallel port or the Backpack USB cable. Installation and usage are covered in the [project wiki](https://github.com/vintagepc/backpack-floppy-linux/wiki).

## Backstory

Many years ago I acquired a 1990s era Compaq LTE5000 series laptop. Unfortunately, it was somewhat limited because it did not come with the CD drive, so getting anything beyond single-floppy software onto the machine was a chore. To fix this, I ended up getting a Micro Solutions Backpack CD-RW that connects to the parallel port. It also came with a USB to DB-25 and the PC-card adapter.

![Backpack CD-RW and accessories](cdrw.jpg)

While reading up on these devices I learned that they also made parallel port floppy drives in both 3.5" and 5.25" format. Consider my curiosity piqued, since anyone that works with older machines can immediately see the value in having a 5.25" drive you can connect to a computer and use. (Yes, tools like the Greaseweazle exist, but sometimes you just want a direct file copy rather than imaging round trips...).

The 5.25" models are rare and usually quite expensive when they do turn up, but further research led me to the [VCFED Forums](https://forum.vcfed.org/index.php?threads/backpack-floppy-drives.20656/) and a thread discussing that:

- these drives can be reconfigured using a utility to set the drive types.
- they seem to support up to 4 attached drive configurations, Shugart-style
- conceptually, it's a bog-standard PC-class floppy controller behind a custom bridge chip to expose it over the parallel port
- User Chuck(G) shared his ASM sources for a DOS-era driver for said floppy drives.

After finding a combo Teac FD-505 floppy drive at a local swap meet, I gained renewed interest in trying to find a way to connect this hardware to a more modern computer - my desktop still had a physical parallel port, so I set my sights on acquiring a Backpack floppy drive, and ended up with a model 014350. This was perfect, since it's an older model that uses a 12VAC adapter and has an internal regulator to generate both 5 and 12VDC for drives that need both voltages. (More recent versions designed for 3.5" drives only have 5V).

-- PHOTO --

Setting up a DOS VM with the drivers and passing through the parallel port worked as expected for me and I was all set, at least for the moment - I was able to reconfigure the drive, and use it exactly as expected. Of course, the story doesn't really end here.

## Linux drivers...??

My day to day OS is Linux, and having to boot a VM to use the floppy seems like a bit of a nuisance at times. Scouring the web revealed comments suggesting that at some point, Micro Solutions had, in fact, released Linux drivers for the floppy products as beta drivers. However, no archives or disk images appeared to have survived and the only Linux code I found was the parallel port CD drivers - still in the Linux kernel sources to this day. The FDC code is also already in the Linux floppy subsystem too - but since kernel drivers were well beyond my skills at the time, trying to glue these two items together wasn't something I was up for and I filed the project in the "someday" backlog.

## Renewed interest

Many years later I came across a cheap old external SCSI drive enclosure at the same swap meet that would make a perfect home for the combo drive and I decided it was finally time to finish it and strike the project from my backlog - especially with current tools (i.e. Claude), what would have been an exhaustive slog of learning the FDC/parport subsystems, ASM, hardware debugging, and trying to get it all glued together, was now a viable weekend project. After doing some work to mount the floppy and board inside the new enclosure (and a small board modification to remove the on-board voltage regulators and feed 5/12V directly from the enclosure's built-in power supply), the hardware assembly was ready for prime time.

![Backpack board and drive in the enclosure](scsi-open.jpg)

## The Plan

I took some time to survey the landscape and what information was available to me. _"Why not start with the official DOS/Win9x drivers?"_ you ask. It's a fair question, but unfortunately their license expressly prohibits disassembly and reverse-engineering. So that's off the table - we'll have to get our information elsewhere in a clean-room approach; time for some old-school "take it apart and look at it". Chuck(G)'s NECPACK code served as protocol documentation only, alongside the GPL-licensed CD-RW Linux drivers. A survey of NECPACK, the CD-RW drivers, and what's inside the USB cable/floppy revealed some interesting findings:

### Floppy Board

![Backpack floppy board: 50772A bridge, HY534256 DRAM and PC8477BV floppy controller](floppy-board.jpg)

The floppy board contains:
- a National PC8477BV floppy controller
- the 50772A custom bridge
- a HY534256 DRAM chip (256K × 4, i.e. a 128 KiB transfer buffer), next to an empty footprint (U3) of unknown purpose
- (not pictured) a small 93C46 EEPROM
- The FDC can support up to 4 drives, but in reality the board design doesn't allow this - some DMM probing revealed MTR2/3 are wired to pins 2 (Density select) and 6 (unused/Shugart DS3) of the floppy header, and DS2/DS3 are not connected at all. Four-drive mode is still theoretically possible with a custom cable and some mod wires, and a theoretical approach is called out in the [Project Wiki](https://github.com/vintagepc/backpack-floppy-linux/wiki/Four-Drive-Mode)

### CD-RW Board

![Backpack Series 6 CD-RW board: 60772B bridge, 93C46 EEPROM and empty MEMORY BUFFER socket](cd-board.jpg)

The CD-RW board has:
- the 60772B bridge
- a 93C46 EEPROM
- an empty socket labelled MEMORY BUFFER

### USB Board

- The USB cable houses a Cypress EZ-USB controller (CY7C64613) - a small microcontroller that can be programmed over USB and has the GPIO necessary to drive the DB25 pins as a true parallel port. The firmware is loaded into its RAM on every plug-in; the cable's boot EEPROM is never written, allowing the cable to return to stock as soon as it loses power.
- While the bridge chips in the CD-RW and floppy are different part numbers (50772 vs 60772), a scan of the NECPACK and `bpck6` kernel code showed significant overlap in the protocol - enough that it's actually viable to start the work and figure out the rest of the pieces through experimentation.

> **Note:** generic USB-to-printer parallel cables are NOT supported and can NEVER work. They only implement the printer-focused aspects and are not a true parallel port.

With this information in hand, the following plan started to congeal, each step building on the last so that we introduce unknowns incrementally rather than all at once:

1. Write a blank-slate firmware for the EZ-USB which drives the pins like a software driven parallel port.
2. Use Python and the documented protocol(s) from the Linux CD-RW driver to validate the cable firmware works as expected and can be used to speak to the CD-RW, read some data, and validate the read data against a read from the internal optical drive on the development machine.
3. Take a crack at talking to the floppy drive itself from Python - get images of an assortment of disk types using a Greaseweazle, and validate the data being read.
4. Debug, flesh out, and optimize the performance - bit-banging parallel over USB adds significant overhead and it makes sense to leverage the EZ-USB to offload certain routines.
5. Turn it into an actual set of kernel modules.
6. Integrate with udev/udisks and desktop environments for traditional removable-media-like interaction.

In practice, the order shifted a little with the optimizations interleaving the adjacent phases, rather than existing as a discrete step. The whole effort took about two days.

## The USB Cable

![Backpack USB cable board: CY7C64613 EZ-USB controller, boot EEPROM, 12 MHz crystal and LED](usb-cable.jpg)

Before anything can be done with the USB cable, we need to know how it's connected. Time to bust out the DMM and do some probing:

Pin | DB25 Name | EZ-USB Pin | |Pin | DB25 Name | EZ-USB Pin
----|-----------|------------|-|----|-----------|-----------
1 | /STROBE | 48  || 10 | /ACK | 10
2 |  D0 | 29 || 11 | BUSY | 42
3 | D1 | 30 || 12 | PE | 45
4 | D2 | 31 || 13 | SEL | 44
5 | D3 | 32 || 14 | /AUTOFD | 49
6 | D4 | 33 || 15 | /ERROR | 43
7 | D5 | 34 || 16 | /INIT | 50
8 | D6 | 35 || 17 | /SELIN | 51
9 | D7 | 36 || 18-25 | GND | GND

- There is also an orange LED on pin 11.
- There are no buffer chips: the controller's pins drive the connector directly.
- One quirk: BUSY lands on an EZ-USB input (RDY2) that can only be read while the controller is in its GPIF interface mode, necessitating the use of GPIF for the firmware.

Next, I connected the USB cable to the CD-RW, powered it up, and after a few minutes (and a slight detour to re-discover the drive ID defaults to the last two digits of its serial number) Claude had successfully written a firmware for the cable and used it to read a CD. So far so good!

This first version operated in a bit-bang style, and managed about 12 KiB/s. Before moving on to the floppy, block transfer loops were shifted into the cable firmware itself. This increased throughput to approximately 103 KiB/s - and verified by reading the entire reference disc (7,702 sectors) with zero mismatches.

## The Floppy

With the cable firmware validated, it was time to move on to the floppy drive. The floppy unit was chained behind the CD-RW on the same cable (cable → CD-RW → floppy), and both drives answer on the one port by their IDs (78 and 43) without disturbing each other. This ended up going quite quickly thanks to both Chuck(G)'s reference code and quick iterations; Claude was able to exercise the drive and test operations directly without needing to wait for manual tests. For safety, the configuration EEPROM was never written (only read), and the controller identified itself as an 82077-class part. It took a few hours to iron out various bugs and get things integrated smoothly, but it wasn't long before we had successful reads on a variety of disk formats that matched the reference images, quickly followed by write-backs on both drives. The floppy controller's command handling also moved into the cable firmware at this point, turning a full command exchange into a single USB transaction.

## The Kernel driver

Next, it was time to build the actual kernel driver. Linux's own floppy driver couldn't be reused after all: it assumes the controller sits directly on the ISA bus with ISA DMA and an interrupt line, so the Backpack driver runs its own floppy controller sequencing and talks to the unit through either the USB cable or a native parallel port. The first version brought cable firmware auto-loading and recovery from unplug/replug.

Performance wasn't great at first, but after a few more iterations (read the first sector that appears rather than waiting for sector 1 to come around, and drain the buffer while it's being filled by the next request) things were pretty close to the theoretical limit of the drive itself: on 720K disks, reads went from about 15 to 20 KiB/s and writes from about 11 to 18 KiB/s, against a ceiling of ~22.5 KiB/s.

Then came desktop integration: media change detection, udev/udisks support so the drives show up as removable media, and the floppy ioctls needed for formatting. Along the way, the MTR2 wiring from the board probing turned out to matter: the Teac's 3.5" drive treats pin 2 as density select, so the driver now drives that line from the data rate. Many drives can sense density and auto-select the correct value, but its implementation is offered for compatibilty with drives that do not. More testing, including on a true parallel port, and that was that - a Linux kernel driver for the Backpack floppy, and accompanying tools for your retro I/O needs.

## Disaster!

The final stage of testing would be to try the hardware and drivers on a real parallel port. Unfortunately, I never got that far. I reassembled the SCSI enclosure prior to this test, and during reassembly the +5V power rail and A3 address pins of the DRAM chip poked through three layers of kapton insulating tape and shorted to the metal enclosure. 

![Backpack floppy board with attached logic analyzer probes](probes.jpg)

This ended up being fatal for several components on the board, and brought the final stage of the project to a screeching halt:

- The FDC itself developed a 3 ohm short to ground and would get very hot, very quickly. 
- Removing the FDC cleared the short, but the board was still non-responsive. Some further probing revealed the EEPROM was no longer responding to read requests by the ASIC. At least it was a live, but without an EEPROM read, it would not respond on its usual address, and a full scan of addresses 0-99 did not get a response. Plausible; perhaps there is no fallback default address if one cannot be read. 
- The ASIC is at least partially alive - it tries to read the EEPROM and is running the DRAM refresh cycle. The missing FDC is unlikely to be a problem as the driver manually brings the controller out of reset during setup; the ASIC doesn't drive the controller on its own.
- Computer signals are reaching the chip just fine but there is zero activity on any of its output pins used to communicate back to the host PC.
- However, even after using an arduino to fake the correct EEPROM read response, the controller would not respond, and the conclusion drawn is that the ASIC is also damaged in some way. All investigative efforts suggest its operation is not dependent on a working FDC or DRAM, but a single dead input (such as the EEPROM output or handshake signals) means the same thing - it can't be repaired.


Enjoy your sticky tape and rust... unfortunately, I will have to wait a little longer :( 

![The enclosure front](scsi-front.jpg)

— VintagePC
