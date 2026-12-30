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

![External view of the 50772A unit](50772-unit.jpg)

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

Then came desktop integration: media change detection, udev/udisks support so the drives show up as removable media, and the floppy ioctls needed for formatting. Along the way, the MTR2 wiring from the board probing turned out to matter: the Teac's 3.5" drive treats pin 2 as density select, so the driver now drives that line from the data rate. Many drives can sense density and auto-select the correct value, but its implementation is offered for compatibility with drives that do not. More testing, and that was that - a Linux kernel driver for the Backpack floppy, and accompanying tools for your retro I/O needs.

## Disaster!

The final stage of testing would be to try the hardware and drivers on a real parallel port. Unfortunately, I never got that far. I reassembled the SCSI enclosure prior to this test, and during reassembly the +5V power rail and A3 address pins of the DRAM chip poked through three layers of kapton insulating tape and shorted to the metal enclosure. 

This ended up being fatal for several components on the board, and brought the final stage of the project to a screeching halt:

- The FDC itself developed a 3 ohm short to ground and would get very hot, very quickly. 
- Removing the FDC cleared the short, but the board was still non-responsive. Some further probing revealed the EEPROM was no longer responding to read requests by the ASIC. At least it was alive, but without an EEPROM read, it would not respond on its usual address, and a full scan of addresses 0-99 did not get a response. Plausible; perhaps there is no fallback default address if one cannot be read. 
- The ASIC is at least partially alive - it tries to read the EEPROM and is running the DRAM refresh cycle. The missing FDC is unlikely to be a problem as the driver manually brings the controller out of reset during setup; the ASIC doesn't drive the controller on its own.
- Computer signals are reaching the chip just fine but there is zero activity on any of its output pins used to communicate back to the host PC.
- However, even after using an arduino to fake the correct EEPROM read response, the controller would not respond, and the conclusion drawn is that the ASIC is also damaged in some way. All investigative efforts suggest its operation is not dependent on a working FDC or DRAM, but a single dead input (such as the EEPROM output or handshake signals) means the same thing - it can't be repaired.

![FDC removed, logic probes clipped on the EEPROM](probes.jpg)

Enjoy your sticky tape and rust... unfortunately, I will have to wait a little longer... :( 

## A Second Chance

... Fortunately, not that long. I spotted a listing for a pair of units on the usual auction site and made an offer. I was pleasantly surprised it was accepted and soon they were on their way to me. The end of the project was in sight - slap in the replacement board, finish the tests and call it a day... or so I thought.

![The new-to-me units](40772-units.jpg)

### Back to the drawing board...

Upon opening the drives, I was faced with an unexpected twist - both drives had a *different* design, featuring an older floppy controller and a different ASIC. We'd already encountered the 6- and 5-series controllers; the newcomer(s) were the `40772` and `40772A`:

![Board sporting a 40772 ASIC and MCS3201 FDC](40772-board.jpg)

Undeterred, I connected the USB cable and started attempting to communicate with the units. If I harbored any illusions that these boards might still be compatible with the same protocol as the 5-series, those were brought to an abrupt halt (with the obligatory cartoon screeching-crash sound effect) when nothing would elicit a response via any of the tools I'd spent time testing and refining.

I will admit it was disappointing and I was slightly worried the boards might actually be completely dead. After all, one of the units looked to be in pretty rough shape with a lot of rust so it could well have suffered water damage. Both failing the exact same way was plausible but a little unlikely. Was the USB adapter bad? It didn't seem to be, I could still talk to the CDRW just fine and it could read and verify the same CD-ROM image taken during previous testing. 

Time to take a step back - how _else_ can I know if the drives work and that I can even expect a response if I don't have the tools to talk to them? The logic analyzer did show me *something* was alive: as with the 5-series, the boards did wake up enough to read the EEPROM's ID byte, and therefore weren't completely dead. However, that's a far cry from being fully functional.

### A Lead

The initial suspicion was voltage levels - the USB cable can only drive 3.3v logic (but is 5v compatible on its inputs). Maybe the older ASICs needed actual 5v CMOS levels to respond?

On a whim, I reached out to one of the authors of the CD-RW `bpck6.c` Linux driver who appeared to have a presence on GitHub. I wasn't expecting a response, but I received one that revealed a few interesting tidbits - there was one more even older generation (the `30772` series), they had different selection modes, and later versions had additional features. It also netted a possible name and contact for more information and possibly even technical details. 

The 3.3 vs 5V level thought led me to shift my focus to using the machine with the true parallel port integrated into its motherboard; perhaps its voltage levels would be closer to what the drives expected. 

### More reasons to drop the VM

It occurred to me I had previously had success getting one of these units to work with a DOS VM passing through the parallel port; perhaps I could do the same purely to confirm basic functionality and not spend time chasing a possible dead-end. 

This revealed another issue with older drivers on modern computers - sometimes their timing assumptions just don't work. I'm not sure whether it's just modern CPU speeds or the overhead of passing a port through to the VM, but the official driver had trouble and would often hang when detecting if any drives were attached. This was still useful though - it only did so when the drive was powered up, meaning it saw *something* it thought was a floppy unit, even if it failed to finish its probe sequence.

This was good news though - it weakened the voltage level theory because the parallel port _also_ only drove 3.3V, but this was sufficient for the driver to see something. I didn't yet know what, but that meant we should be able to see it with the python tools as well. Indeed, the `-A` variant of the ASIC _actually responded_ to one of the python probe scripts over `/dev/parport0`. The non-A variant remained stubbornly silent.

```
$> python3 ./hsprobe.py --code 44 --port /dev/parport0
native port /dev/parport0 (ppdev)
necpack:
  target    44 #0: idle=78 0E=78 0C=f0  <-- 1 sample(s) differ from idle
  target    44 #1: idle=f0 0E=e0 0C=e0  <-- 2 sample(s) differ from idle
  target    44 #2: idle=e0 0E=e0 0C=e0
  negative  43 #0: idle=e0 0E=e0 0C=e0
  negative  43 #1: idle=e0 0E=e0 0C=e0
  negative  43 #2: idle=e0 0E=e0 0C=e0
  negative  45 #0: idle=e0 0E=e0 0C=e0
  negative  45 #1: idle=e0 0E=e0 0C=e0
  negative  45 #2: idle=e0 0E=e0 0C=e0
```

I kept at it and eventually found that some (undetermined) order of events involving the python handshake tool and restarting the VM, would _sometimes_ get it to connect. The early handshake tool did not yet know how to _release_ a selected drive, so I suspect the driver had better luck trying to handshake with an already selected drive. 

In any case, the DOS VM could detect a drive and proudly announce it as drive `B:` and I could read a floppy directory listing. Mixed results, of course - the board and drive were working well enough to transfer data, but this had an additional implication - _the official drivers in a DOS VM were __no longer reliable__ as a means to use the drive_.

Unfortunately there was _no_ reference code for these variants; NECPACK didn't have anything other than the 5-series code, and the Linux drivers only held information regarding the 6-series and the ATAPI interface specific to IDE and optical devices.

### A Breakthrough

Some targeted efforts uncovered additional behaviours that would be needed for normal operation:
- STROBE releases the unit
- INIT selects which nibble is returned over the LPT status lines
- The FDC's registers can be read via opcode 0x4.

While I didn't hear back from the additional contact, the name did lead me to some very useful information - namely two (expired) patents describing the exact generation of drives I had, along with a high level description of the communication protocol - confirming the behaviour already found above and 5 additional classes of commands for communication yet to be found (writes included)

### Logic Probe Time
It was time to pull out the big guns and take a look at the data buses on the unit to figure out how to trigger writes (to the FDC) and aid in identifying what the remaining unknown opcodes did. Continuing to guess more intricate sequences blindly carries some risk; the 5-series allows direct EEPROM access via the parallel port by bit-banging its lines over one of the registers, and a poorly timed sequence of events or probe attempts could inadvertently write to it or erase its contents before they could be backed up. The initial assumption was the 4-series would behave the same and the initial exploratory risk was minimal; this turned out to be quite wrong.

![An FX2-based logic analyzer attached to the Backpack board](probing.jpg)

Using the analyzer, several items were confirmed in quick succession - 0x4 was indeed accessing the FDC, 0x6 reading DRAM, 0x8 was _writing_ to the FDC, 0xA wrote the DRAM buffer, and 0x9 seemed to trigger a DMA train. It took some effort to determine how writes worked though - a combination of an INIT edge after the command, with the data-to-be-written on the data lines.

![Logic trace showing nIOR working, but no nIOW activity yet](iowrite.png)

Interestingly, the 5-series board seemed to have come back to life as well and was observed responding at its select code - despite previously being observed failing to respond, its EEPROM was once again supplying the device ID at power-up! The existing driver (naturally) rejected it since the FDC was missing entirely and could therefore not respond. Maybe there is a chance to revive it with an FDC replacement after all. But why wouldn't it answer before, even with a fake arduino EEPROM? (_foreshadowing...._)

### Danger, Will Robinson!

Shifting focus to the EEPROM's control and data lines with the goal of finding a read path revealed something concerning - CS and SK were _already following the printer port's data lines_. The passthrough on this generation was much more primitive **and dangerous** than previously suspected.

![EEPROM logic analyzer trace](40772-eeprom-read.png)

The specific pins were identified in short order (D0-2). This enabled extraction of the EEPROM's data, and it was determined to have the same layout as the 5-series. EEPROM dump in hand, more targeted probes identified that opcode 0xE had register-like behaviour and bit 5 was responsible for enabling/disabling EEPROM passthrough. That mitigated the danger and re-opened the path to more involved probes and tests to figure out the remaining features and functionality of the hardware.

The additional EEPROM dumps also helped identify or confirm the suspected meaning behind some additional fields, such as finding the serial number of the physical floppy module in the unit.

### Fleshing out the features

Armed with the findings, there was enough information to start attempting actual data transfers. As is typical with these projects, those efforts were not free of side-quests, including:

- Debugging failing DMA transfers from the FDC (this turned out to be a DACK pulse length issue, resolved via configuration bits with opcode 0xF). The FDC requires different pulse lengths depending on the disk's data rate, and those register bits extended it in single steps of the ASIC clock cycle.
![Logic trace showing the DMA/DACK cycle](40772-dma-cycle.png)
- Re-discovering the MOT2/DENSEL line wiring, since the drives in these units needed it to work correctly with 720K media. 
- The ASIC can handle 16 or 18 bit memory addressing. Observing the RAM accesses during a DMA suggested an LFSR was being used to calculate DRAM addresses. This was discovered while searching whether there was a way to explicitly set memory pointers instead of just resetting them. 
- Finally breaking the mystery of the silent `40772` unit; it ended up needing a fifth `AUTOFD` edge before it would respond. This was a combination of targeted attempts and studying the known 4, 5, and 6 series handshakes to determine there was a common pattern that would select both the 5 and 4 series. The additional `AUTOFD` meant there was a single handshake that could both _select_ the units, as well as _identify the hardware generation_, based on when and how the unit starts responding to the handshake.
![Logic analyzer trace showing the select handshake](40772-select.png)
- While the only DMA pointer control option is a "reset to 0" command, some targeted tests confirmed _the buffer is actually a reasonably useful FIFO with separate read and write pointers_, exactly as described by the patent. This becomes important later, when trying to improve the transfer rates.
- Troubleshooting a dead floppy drive with a runaway motor in one of the units. This turned out to be a failed SMT electrolytic in its speed-feedback circuit; replacing it brought the drive back to life and reading disks.
![Photo of the failed and replaced capacitor](capacitor.jpg)
- Solving the question of why the USB cable no longer worked - two of its driver pins were damaged and could no longer pull low (suspected from back-feeding with the USB end of the cable unplugged, but attached to a powered unit which has 5V pull-ups on several of the driven pins). They're still functional enough to talk to the CD-RW (or trigger a logic analyzer and mislead the viewer that signals are actually reaching the board...), but the level is too high for the floppy ASIC - no board ever saw them as a valid select-code.
- Adding a DRAM self-test to the python tooling (and eventually the driver). This also confirmed the 5-series DRAM had survived the short without any apparent ill effects. DRAMs of this age are known to fail and operating through a bad RAM chip would silently corrupt any disk I/O. 

### Speed it up and polish it!

With data transfers working in both directions and with a variety of media, it was time to focus on performance. The same tricks were adapted from the 5-series driver, made possible by the DMA FIFO findings above.

- Streaming transfers to/from the buffer while the FDC is working collapsed two serial steps into near-simultaneous operations, boosting the read and write speeds closer to the 5-series' performance.
- Starting operations at the _next_ sector to arrive at the head rather than waiting for sector 1 to come around boosted the I/O performance about as close to the theoretical maximum as is viable for this project. The numbers were confirmed through several tests across 360K, 720K, 1.2M and 1.44M reads and writes (where appropriate media for each test was available). 

![Comparison of I/O performance across iterations](speed-chart.png)

The capstone was just confirming the desktop integrations work, and these drives show as removable media when connected over the parallel port _(the first disk shown below is the computer's built-in USB floppy drive, used for independent read/write verification of images)_:

![KDE media notifier image](kde-floppy-mode.png) 

### What's next?

With that, the initial goal of easy dd/drag-and-drop (IBM-format) 5.25" floppy I/O on Linux is complete, but as you can guess from this write-up, it ended up becoming a much more fascinating journey into the innards of these little external floppy units and how they work, and now I probably know more about low level operation of FDCs, floppy drives, and the parallel port than is healthy to admit in this day and age. 

![The enclosure front with a 5.25" floppy](closer.jpg)

The project isn't quite over yet, there are still some dangling loose ends before it is time to call it "done":

- Trying daisy-chained units on the same computer. 
  - I don't currently have a second power adapter to run two units at once, 
  - After the shorted board incident I'm wary of modifying another board for the SCSI enclosure; the linear regulators are less likely to overshoot on a short recovery and this is the suspected cause of the FDC failure, though 
  - An inline fuse would make a short a one-and-done incident rather than hammering the supply rails over and over as the switchmode supply attempts to restart.
- Investigating marginal reads on one of the floppy units, which had trouble with 720K disks it had not written itself.
- Sourcing a new FDC for the 5-series board, now that this seems a viable repair again.
- Sourcing a replacement EZ-USB for the USB cable to repair it.
- Some proper buffer circuitry to prevent back-feed from damaging the USB cable again when used on a drive with 5V pull-ups
- Wrap the repaired 5-series board back up into an enclosure. 
- Round 3... if some enterprising individual encounters a 3-series ASIC and sends it to me or request assistance getting it supported. 

![The full family of Backpack units](family.jpg)

I hope you found this an interesting read, and maybe even a useful bit of code for your own projects if you have one of these units.

— VintagePC
