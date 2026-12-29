// SPDX-License-Identifier: GPL-2.0
/*
 * Floppy ioctl exerciser for bpfd block devices. Built both as a 64-bit and
 * as a 32-bit program (make -C tools), so that the native and the compat
 * ioctl paths of a 64-bit kernel can be compared.
 *
 *   fdioctl DEV                 FDGETDRVTYP, FDGETPRM, HDIO_GETGEO
 *   fdioctl DEV set S H T R [STEP]
 *                               FDSETPRM: sectors, heads, tracks, rate code,
 *                               step 2 = double-step (40 tracks in an 80-track drive)
 *   fdioctl DEV clr             FDCLRPRM
 *   fdioctl DEV fmt TRACK HEAD  FDFMTBEG, FDFMTTRK, FDFMTEND (destroys the track)
 */
#include <fcntl.h>
#include <linux/fd.h>
#include <linux/hdreg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

static int show(int fd)
{
	floppy_drive_name name = { 0 };
	struct floppy_struct f;
	struct hd_geometry g;

	printf("abi: %zu-bit, sizeof(floppy_struct)=%zu, FDGETPRM=0x%08lx\n",
	       sizeof(void *) * 8, sizeof(f), (unsigned long)FDGETPRM);
	if (ioctl(fd, FDGETDRVTYP, name) < 0)
		perror("FDGETDRVTYP");
	else
		printf("FDGETDRVTYP: %s\n", name);
	if (ioctl(fd, FDGETPRM, &f) < 0) {
		perror("FDGETPRM");
	} else {
		printf("FDGETPRM: size %u sect %u head %u track %u stretch %u gap 0x%02x "
		       "rate 0x%02x spec1 0x%02x fmt_gap 0x%02x\n", f.size, f.sect, f.head,
		       f.track, f.stretch, f.gap, f.rate, f.spec1, f.fmt_gap);
	}
	if (ioctl(fd, HDIO_GETGEO, &g) < 0)
		perror("HDIO_GETGEO");
	else
		printf("HDIO_GETGEO: heads %u sectors %u cylinders %u\n", g.heads, g.sectors,
		       g.cylinders);
	return 0;
}

int main(int argc, char **argv)
{
	int fd;

	setvbuf(stdout, NULL, _IOLBF, 0);
	if (argc < 2) {
		fprintf(stderr, "usage: %s DEV [set S H T R [STEP] | clr | fmt TRACK HEAD]\n", argv[0]);
		return 2;
	}
	fd = open(argv[1], O_RDWR | O_NDELAY);
	if (fd < 0) {
		perror(argv[1]);
		return 1;
	}
	if (argc >= 7 && !strcmp(argv[2], "set")) {
		struct floppy_struct f = { 0 };

		f.sect = atoi(argv[3]);
		f.head = atoi(argv[4]);
		f.track = atoi(argv[5]);
		f.rate = atoi(argv[6]);
		if (argc >= 8 && atoi(argv[7]) == 2)
			f.stretch = FD_STRETCH;
		f.size = f.sect * f.head * f.track;
		if (ioctl(fd, FDSETPRM, &f) < 0)
			perror("FDSETPRM");
	} else if (argc >= 3 && !strcmp(argv[2], "clr")) {
		if (ioctl(fd, FDCLRPRM) < 0)
			perror("FDCLRPRM");
	} else if (argc >= 5 && !strcmp(argv[2], "fmt")) {
		struct format_descr d = { 0, atoi(argv[4]), atoi(argv[3]) };

		if (ioctl(fd, FDFMTBEG) < 0 || ioctl(fd, FDFMTTRK, &d) < 0 ||
		    ioctl(fd, FDFMTEND) < 0)
			perror("format");
		else
			printf("formatted track %u head %u\n", d.track, d.head);
	}
	show(fd);
	close(fd);
	return 0;
}
