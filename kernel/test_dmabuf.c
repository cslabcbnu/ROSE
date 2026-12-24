// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/*
 * test_dmabuf.c — standalone check of dma-buf export and import.
 *
 * Proves the property the feature exists for: the dma-buf a device would DMA
 * into and the topic memory a subscriber reads are the SAME pages, with no copy
 * between them. It does that by writing through one mapping and reading through
 * the other, in both directions — if a copy were happening anywhere the second
 * mapping would not see the write.
 *
 * There is no hardware in the loop, deliberately: the exported fd is the entire
 * device-facing contract, so a userspace mapping of it exercises exactly what a
 * V4L2 capture node in V4L2_MEMORY_DMABUF mode or a GPU importer would touch.
 *
 * Also checks that the export pins the slot: freeing the slot while the fd is
 * open must NOT return the pages to the arena, because a device could still be
 * mid-transfer. Watch dmesg for the kernel side.
 *
 * Build:
 *   gcc -O2 -I. test_dmabuf.c -o test_dmabuf
 * Run:
 *   sudo insmod ./rose_core.ko          (once)
 *   sudo ./test_dmabuf
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

#include <sys/syscall.h>
#include <linux/udmabuf.h>
#include <linux/memfd.h>

#include "rose_ioctl.h"

#define PAYLOAD  (3u << 20)      /* 3 MB, the size the benchmarks care about */

static int fails;

static void check(int ok, const char *what)
{
	printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
	if (!ok)
		fails++;
}

int main(void)
{
	int fd = open("/dev/rose", O_RDWR);
	if (fd < 0) { perror("open /dev/rose"); return 1; }

	/* ── node + arena band ── */
	struct rose_node_info ni;
	memset(&ni, 0, sizeof(ni));
	strncpy(ni.name, "/dmabuf_test", sizeof(ni.name) - 1);
	if (ioctl(fd, ROSE_CREATE_NODE, &ni) != 0) { perror("CREATE_NODE"); return 1; }

	struct rose_p2_map_node mn;
	memset(&mn, 0, sizeof(mn));
	mn.node_id = ni.node_id;
	if (ioctl(fd, ROSE_MAP_NODE, &mn) != 0) { perror("MAP_NODE"); return 1; }

	void *want = (void *)(uintptr_t)mn.vaddr;
	uint8_t *arena = mmap(want, mn.size, PROT_READ | PROT_WRITE,
			      MAP_SHARED | MAP_FIXED_NOREPLACE, fd,
			      (off_t)ni.node_id * getpagesize());
	if (arena == MAP_FAILED || (void *)arena != want) {
		perror("mmap arena"); return 1;
	}
	printf("node id=%d, band at %p\n", ni.node_id, arena);

	/* ── allocate a slot, as a publisher would before pointing a device at it ── */
	struct rose_p2_alloc al;
	memset(&al, 0, sizeof(al));
	al.node_id = ni.node_id;
	al.size = PAYLOAD;
	if (ioctl(fd, ROSE_ALLOC_SLOT_P2, &al) != 0) { perror("ALLOC_SLOT_P2"); return 1; }
	uint8_t *slot = arena + al.payload_off;
	printf("slot id=%u at band offset %llu (%p)\n",
	       al.slot_id, (unsigned long long)al.payload_off, slot);

	/* ── export it as a dma-buf ── */
	struct rose_p2_dmabuf ex;
	memset(&ex, 0, sizeof(ex));
	ex.node_id = ni.node_id;
	ex.slot_id = al.slot_id;
	if (ioctl(fd, ROSE_EXPORT_DMABUF, &ex) != 0) { perror("EXPORT_DMABUF"); return 1; }
	printf("dma-buf fd=%d size=%llu, publish offset=%llu\n\n",
	       ex.fd, (unsigned long long)ex.size,
	       (unsigned long long)ex.payload_off);

	check(ex.payload_off == al.payload_off,
	      "exported buffer reports the slot's publish offset");

	/* ── map the dma-buf: this is what a device-side userspace library gets ── */
	uint8_t *dbuf = mmap(NULL, (size_t)ex.size, PROT_READ | PROT_WRITE,
			     MAP_SHARED, ex.fd, 0);
	if (dbuf == MAP_FAILED) { perror("mmap dma-buf"); return 1; }
	printf("dma-buf mapped at %p\n", dbuf);
	check(dbuf != (uint8_t *)slot,
	      "dma-buf mapping is a distinct virtual mapping");

	/* ── direction 1: device writes, topic memory sees it (the sensor path) ── */
	for (size_t i = 0; i < PAYLOAD; i++)
		dbuf[i] = (uint8_t)((i * 7 + 11) & 0xFF);

	size_t bad = (size_t)-1;
	for (size_t i = 0; i < PAYLOAD; i++) {
		if (slot[i] != (uint8_t)((i * 7 + 11) & 0xFF)) { bad = i; break; }
	}
	if (bad != (size_t)-1)
		printf("    first mismatch at %zu: arena=0x%02X want=0x%02X\n",
		       bad, slot[bad], (uint8_t)((bad * 7 + 11) & 0xFF));
	check(bad == (size_t)-1,
	      "3MB written via dma-buf is visible in topic memory (no copy in)");

	/* ── direction 2: topic memory written, device sees it ── */
	memset(slot, 0xA5, PAYLOAD);
	bad = (size_t)-1;
	for (size_t i = 0; i < PAYLOAD; i++) {
		if (dbuf[i] != 0xA5) { bad = i; break; }
	}
	check(bad == (size_t)-1,
	      "3MB written in topic memory is visible via dma-buf (no copy out)");

	/* ── the export must pin the slot against reclaim ──
	 * A publisher's free() while a device holds the buffer has to defer, not
	 * release: the device may still be writing. FREE_SLOT reports the slot it
	 * resolved; the kernel log shows whether it went ZOMBIE.        */
	struct rose_p2_free fr;
	memset(&fr, 0, sizeof(fr));
	fr.node_id = ni.node_id;
	fr.payload_off = al.payload_off;
	if (ioctl(fd, ROSE_FREE_SLOT, &fr) != 0) { perror("FREE_SLOT"); return 1; }
	check(fr.slot_id == al.slot_id, "free resolved the exported slot");

	/* Still readable through the dma-buf: the pages were not handed back. */
	bad = (size_t)-1;
	for (size_t i = 0; i < PAYLOAD; i++) {
		if (dbuf[i] != 0xA5) { bad = i; break; }
	}
	check(bad == (size_t)-1,
	      "buffer survives the publisher's free() while the fd is open");

	/* Allocating the same amount again must not hand out the pinned pages. */
	struct rose_p2_alloc al2;
	memset(&al2, 0, sizeof(al2));
	al2.node_id = ni.node_id;
	al2.size = PAYLOAD;
	if (ioctl(fd, ROSE_ALLOC_SLOT_P2, &al2) != 0) { perror("ALLOC_SLOT_P2 #2"); return 1; }
	check(al2.payload_off != al.payload_off,
	      "a new allocation does not reuse the pinned range");

	munmap(dbuf, (size_t)ex.size);
	close(ex.fd);
	printf("\ndma-buf closed (slot released to the arena)\n");

	/* ═════════════════════════════════════════════════════════════
	 * IMPORT: a buffer somebody else allocated becomes topic memory.
	 *
	 * udmabuf stands in for the device here. It is a genuine foreign dma-buf
	 * exporter — the pages come from a memfd, not from the ROSE arena — so the
	 * import path is exercised for real: attach, map, and expose the
	 * exporter's pages at a ROSE virtual address. A camera driver or GPU heap
	 * differs only in where the pages came from.
	 * ═════════════════════════════════════════════════════════════ */
	printf("\n--- import (udmabuf as a stand-in device) ---\n");
	int ufd = open("/dev/udmabuf", O_RDWR);
	if (ufd < 0) {
		perror("open /dev/udmabuf");
		printf("  [SKIP] import test (udmabuf unavailable)\n");
		goto done;
	}

	int mfd = memfd_create("rose_dev_buf", MFD_ALLOW_SEALING);
	if (mfd < 0) { perror("memfd_create"); return 1; }
	if (ftruncate(mfd, PAYLOAD) != 0) { perror("ftruncate"); return 1; }
	if (fcntl(mfd, F_ADD_SEALS, F_SEAL_SHRINK) != 0) { perror("F_ADD_SEALS"); return 1; }

	struct udmabuf_create uc = { .memfd = (uint32_t)mfd, .flags = 0,
				     .offset = 0, .size = PAYLOAD };
	int devbuf = ioctl(ufd, UDMABUF_CREATE, &uc);
	if (devbuf < 0) { perror("UDMABUF_CREATE"); return 1; }
	printf("foreign dma-buf created: fd=%d size=%u\n", devbuf, PAYLOAD);

	/* The "device" fills its own buffer, before ROSE ever sees it. */
	uint8_t *devmap = mmap(NULL, PAYLOAD, PROT_READ | PROT_WRITE,
			       MAP_SHARED, devbuf, 0);
	if (devmap == MAP_FAILED) { perror("mmap foreign dma-buf"); return 1; }
	for (size_t i = 0; i < PAYLOAD; i++)
		devmap[i] = (uint8_t)((i * 3 + 29) & 0xFF);

	struct rose_p2_dmabuf im;
	memset(&im, 0, sizeof(im));
	im.node_id = ni.node_id;
	im.fd = devbuf;
	im.size = PAYLOAD;
	if (ioctl(fd, ROSE_IMPORT_DMABUF, &im) != 0) { perror("IMPORT_DMABUF"); return 1; }
	printf("imported: slot=%u band offset=%llu size=%llu\n",
	       im.slot_id, (unsigned long long)im.payload_off,
	       (unsigned long long)im.size);

	check(im.payload_off >= (ROSE_NODE_STRIDE - (512ull << 20)),
	      "imported buffer lands in the band's import window");

	/* The decisive check: what the device wrote is readable at the ROSE
	 * address, with no copy having been made anywhere. */
	uint8_t *islot = arena + im.payload_off;
	bad = (size_t)-1;
	for (size_t i = 0; i < PAYLOAD; i++) {
		if (islot[i] != (uint8_t)((i * 3 + 29) & 0xFF)) { bad = i; break; }
	}
	if (bad != (size_t)-1)
		printf("    first mismatch at %zu: rose=0x%02X want=0x%02X\n",
		       bad, islot[bad], (uint8_t)((bad * 3 + 29) & 0xFF));
	check(bad == (size_t)-1,
	      "3MB the device wrote is readable at a ROSE address (no copy in)");

	/* And the reverse: a write at the ROSE address lands in the device's
	 * buffer, which is what makes the imported slot publishable in place. */
	memset(islot, 0x5C, PAYLOAD);
	bad = (size_t)-1;
	for (size_t i = 0; i < PAYLOAD; i++) {
		if (devmap[i] != 0x5C) { bad = i; break; }
	}
	check(bad == (size_t)-1,
	      "write at the ROSE address is visible to the device (same pages)");

	/* Releasing the slot must detach, not touch the arena bitmap. */
	memset(&fr, 0, sizeof(fr));
	fr.node_id = ni.node_id;
	fr.payload_off = im.payload_off;
	if (ioctl(fd, ROSE_FREE_SLOT, &fr) != 0) { perror("FREE_SLOT import"); return 1; }
	check(fr.slot_id == im.slot_id, "free resolved the imported slot");

	munmap(devmap, PAYLOAD);
	close(devbuf);
	close(mfd);
	close(ufd);

done:
	printf("\nsummary: fail=%d\n", fails);
	close(fd);
	return fails ? 1 : 0;
}
