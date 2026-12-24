// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/*
 * rose_dmatest_tool.c — drive rose_dmatest against a real PCIe device.
 *
 * Produces a dma-buf and asks the module to map it through a device that is actually
 * behind an IOMMU, which is the thing `vivid` cannot be. See rose_dmatest.c.
 *
 * Three buffer sources, because the answer is only meaningful in contrast:
 *
 *   rose     a ROSE arena slot, exported with ROSE_EXPORT_DMABUF. Pages come from
 *            alloc_page() one at a time, so the physical scatter list is one entry per
 *            page and nothing about it is contiguous. This is the case in question.
 *   udmabuf  a memfd wrapped as a dma-buf. A real foreign exporter, and a control for
 *            "is the coalescing we see a property of the IOMMU or of the buffer".
 *   heap     /dev/dma_heap/system. Another real exporter, allocated the way a driver
 *            would.
 *
 * Usage:
 *   rose_dmatest_tool --bdf 0000:01:00.0 [--size-mb N] [--src rose|udmabuf|heap]
 *       map the buffer through the PCI device at that BDF and report the layout
 *   rose_dmatest_tool --xfer [--size-mb N] [--src rose|udmabuf|heap]
 *       have a DMA_MEMCPY engine write the buffer and verify it byte for byte
 *   rose_dmatest_tool --sync [--size-mb N] [--src rose|udmabuf|heap]
 *       DMA_BUF_IOCTL_SYNC on the exported fd (no importer, no module needed)
 *   rose_dmatest_tool --import --src udmabuf|heap [--size-mb N]
 *       ROSE_IMPORT_DMABUF of a foreign buffer (rose_core only)
 *
 * --size-mb defaults to 4 and --src to rose. --import, --sync and --xfer take no value.
 */
#define _GNU_SOURCE
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <linux/udmabuf.h>
#include <linux/dma-heap.h>
#include <linux/memfd.h>
#include <linux/dma-buf.h>

#include "rose_ioctl.h"
#include "rose_dmatest.h"

static size_t PAGE;

/* ── a ROSE slot, exported ─────────────────────────────────────────────────── */
static int rose_slot_dmabuf(size_t bytes, int *keep_fd)
{
	struct rose_node_info ni;
	struct rose_p2_map_node mn;
	struct rose_p2_alloc a;
	struct rose_p2_dmabuf ex;
	void *want, *got;
	int fd;

	fd = open("/dev/rose", O_RDWR);
	if (fd < 0) { perror("open /dev/rose"); return -1; }

	memset(&ni, 0, sizeof(ni));
	strncpy(ni.name, "dmatest", sizeof(ni.name) - 1);
	if (ioctl(fd, ROSE_CREATE_NODE, &ni) != 0) { perror("CREATE_NODE"); return -1; }

	memset(&mn, 0, sizeof(mn));
	mn.node_id = ni.node_id;
	if (ioctl(fd, ROSE_MAP_NODE, &mn) != 0) { perror("MAP_NODE"); return -1; }
	want = (void *)(uintptr_t)mn.vaddr;
	got = mmap(want, mn.size, PROT_READ | PROT_WRITE,
		   MAP_SHARED | MAP_FIXED_NOREPLACE, fd, (off_t)ni.node_id * PAGE);
	if (got == MAP_FAILED) { perror("mmap arena"); return -1; }

	memset(&a, 0, sizeof(a));
	a.size = bytes;
	a.node_id = ni.node_id;
	if (ioctl(fd, ROSE_ALLOC_SLOT_P2, &a) != 0) { perror("ALLOC_SLOT_P2"); return -1; }

	/* Touch every page. The arena is demand-paged, so an untouched slot has no pages
	 * behind it yet and the export would describe a buffer that does not exist. */
	memset((uint8_t *)got + a.payload_off, 0xA5, bytes);

	memset(&ex, 0, sizeof(ex));
	ex.node_id = ni.node_id;
	ex.slot_id = a.slot_id;
	if (ioctl(fd, ROSE_EXPORT_DMABUF, &ex) != 0) { perror("EXPORT_DMABUF"); return -1; }

	*keep_fd = fd;          /* holding /dev/rose open keeps the node alive */
	return ex.fd;
}

/* ── controls ──────────────────────────────────────────────────────────────── */
static int udmabuf_dmabuf(size_t bytes)
{
	struct udmabuf_create c;
	int mfd, ufd, dfd;

	mfd = syscall(SYS_memfd_create, "dmatest", MFD_ALLOW_SEALING);
	if (mfd < 0) { perror("memfd_create"); return -1; }
	if (ftruncate(mfd, bytes) != 0) { perror("ftruncate"); return -1; }
	if (fcntl(mfd, F_ADD_SEALS, F_SEAL_SHRINK) < 0) { perror("F_ADD_SEALS"); return -1; }

	ufd = open("/dev/udmabuf", O_RDWR);
	if (ufd < 0) { perror("open /dev/udmabuf (modprobe udmabuf?)"); return -1; }
	memset(&c, 0, sizeof(c));
	c.memfd = mfd;
	c.offset = 0;
	c.size = bytes;
	dfd = ioctl(ufd, UDMABUF_CREATE, &c);
	if (dfd < 0) { perror("UDMABUF_CREATE"); return -1; }
	close(ufd);
	return dfd;
}

static int heap_dmabuf(size_t bytes)
{
	struct dma_heap_allocation_data d;
	int hfd;

	hfd = open("/dev/dma_heap/system", O_RDWR);
	if (hfd < 0) { perror("open /dev/dma_heap/system"); return -1; }
	memset(&d, 0, sizeof(d));
	d.len = bytes;
	d.fd_flags = O_RDWR | O_CLOEXEC;
	if (ioctl(hfd, DMA_HEAP_IOCTL_ALLOC, &d) != 0) { perror("DMA_HEAP_ALLOC"); return -1; }
	close(hfd);
	return d.fd;
}

int main(int argc, char **argv)
{
	const char *bdf = NULL, *src = "rose";
	size_t mb = 4;
	int do_import = 0, do_sync = 0, do_xfer = 0;
	struct rose_dmatest_req r;
	int dfd, tfd, keep = -1, rc;

	PAGE = (size_t)sysconf(_SC_PAGESIZE);
	/* Flags without values advance by 1; options with values advance by 2. */
	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "--import")) { do_import = 1; continue; }
		if (!strcmp(argv[i], "--sync")) { do_sync = 1; continue; }
		if (!strcmp(argv[i], "--xfer")) { do_xfer = 1; continue; }
		if (i + 1 >= argc) { fprintf(stderr, "%s needs a value\n", argv[i]); return 2; }
		if (!strcmp(argv[i], "--bdf")) bdf = argv[++i];
		else if (!strcmp(argv[i], "--size-mb")) mb = strtoul(argv[++i], NULL, 10);
		else if (!strcmp(argv[i], "--src")) src = argv[++i];
		else { fprintf(stderr, "unknown option %s\n", argv[i]); return 2; }
	}
	if (!bdf && !do_import && !do_sync && !do_xfer) {
		fprintf(stderr, "usage: %s --bdf 0000:01:00.0 [--size-mb 4] "
				"[--src rose|udmabuf|heap]\n"
				"       %s --xfer [--size-mb 4] [--src rose|udmabuf|heap]\n"
				"       %s --sync [--size-mb 4] [--src rose|udmabuf|heap]\n"
				"       %s --import --src udmabuf|heap [--size-mb 4]\n",
			argv[0], argv[0], argv[0], argv[0]);
		return 2;
	}
	const size_t bytes = mb << 20;

	if (!strcmp(src, "rose"))         dfd = rose_slot_dmabuf(bytes, &keep);
	else if (!strcmp(src, "udmabuf")) dfd = udmabuf_dmabuf(bytes);
	else if (!strcmp(src, "heap"))    dfd = heap_dmabuf(bytes);
	else { fprintf(stderr, "unknown --src %s\n", src); return 2; }
	if (dfd < 0) return 1;

	/* --import tests the other direction: a FOREIGN buffer becoming topic memory.
	 * test_dmabuf.c checks the same path against udmabuf; this adds the dma-heap
	 * exporter. ROSE attaches with its own bus-less device here and that is correct
	 * rather than a shortcut -- it wants the exporter's struct pages so subscribers can
	 * read them, not a device-visible IOVA it would never use. The real constraint is
	 * whether the exporter HAS struct pages; a pfn-only one is refused (-EOPNOTSUPP). */
	if (do_import) {
		struct rose_p2_dmabuf im;
		int rfd = open("/dev/rose", O_RDWR);
		struct rose_node_info ni;

		if (rfd < 0) { perror("open /dev/rose"); return 1; }
		memset(&ni, 0, sizeof(ni));
		strncpy(ni.name, "dmatest_imp", sizeof(ni.name) - 1);
		if (ioctl(rfd, ROSE_CREATE_NODE, &ni) != 0) { perror("CREATE_NODE"); return 1; }

		memset(&im, 0, sizeof(im));
		im.node_id = ni.node_id;
		im.fd = dfd;
		im.size = bytes;
		if (ioctl(rfd, ROSE_IMPORT_DMABUF, &im) != 0) {
			printf("src=%-8s size=%zu MB  IMPORT: FAILED (%s)\n",
			       src, mb, strerror(errno));
			return 1;
		}
		printf("src=%-8s size=%zu MB  IMPORT: OK  slot_id=%u payload_off=%llu\n",
		       src, mb, im.slot_id, (unsigned long long)im.payload_off);
		printf("  => a foreign exporter's pages are now topic memory, no copy\n");
		close(rfd);
		return 0;
	}

	/* The path a real application takes: DMA_BUF_IOCTL_SYNC on the exported fd. Goes
	 * straight to the exporter's begin/end_cpu_access, with no importer involved, so it
	 * checks the userspace-visible half of cache maintenance. */
	if (do_sync) {
		struct dma_buf_sync sy;
		int bad = 0;

		sy.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_RW;
		if (ioctl(dfd, DMA_BUF_IOCTL_SYNC, &sy) != 0) {
			printf("  DMA_BUF_IOCTL_SYNC(START): %s\n", strerror(errno));
			bad = 1;
		}
		sy.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_RW;
		if (ioctl(dfd, DMA_BUF_IOCTL_SYNC, &sy) != 0) {
			printf("  DMA_BUF_IOCTL_SYNC(END): %s\n", strerror(errno));
			bad = 1;
		}
		printf("src=%-8s size=%zu MB  DMA_BUF_IOCTL_SYNC: %s\n",
		       src, mb, bad ? "FAILED" : "OK (reaches begin/end_cpu_access)");
		return bad;
	}

	tfd = open("/dev/rose_dmatest", O_RDWR);
	if (tfd < 0) { perror("open /dev/rose_dmatest (insmod rose_dmatest.ko?)"); return 1; }

	/* The strongest test available without a camera: real silicon bus-masters into the
	 * slot, then the CPU reads it back and every byte is compared. */
	if (do_xfer) {
		struct rose_dmatest_xfer x;

		memset(&x, 0, sizeof(x));
		x.dmabuf_fd = dfd;
		x.len = 0;
		x.pattern = 0x5A;
		if (ioctl(tfd, ROSE_DMATEST_XFER, &x) != 0) {
			printf("src=%-8s XFER FAILED: %s  (engine=%s)\n",
			       src, strerror(errno), x.engine[0] ? x.engine : "none");
			return 1;
		}
		printf("src=%-8s size=%zu MB\n", src, mb);
		printf("  engine         : %s on %s\n", x.engine, x.engine_dev);
		printf("  iommu          : %s\n", x.iommu_present ? "YES" : "NO");
		printf("  transferred    : %llu bytes in %u descriptors, %llu ns (%.1f MB/s)\n",
		       (unsigned long long)x.bytes, x.segments, (unsigned long long)x.ns,
		       x.ns ? (double)x.bytes / (double)x.ns * 1000.0 : 0.0);
		printf("  READ BACK      : %s%s\n",
		       x.verified ? "ALL BYTES MATCH" : "MISMATCH at offset ",
		       x.verified ? "" : "see first_bad");
		if (!x.verified)
			printf("                   first_bad=%u\n", x.first_bad);
		printf("\n  => %s\n", x.verified
		       ? "real PCIe hardware DMA'd into a ROSE topic slot through the IOMMU,\n"
			 "     and the bytes are there. No camera required to show this."
		       : "the engine ran but the bytes did not land where expected");
		return x.verified ? 0 : 1;
	}

	memset(&r, 0, sizeof(r));
	r.dmabuf_fd = dfd;
	strncpy(r.bdf, bdf, sizeof(r.bdf) - 1);
	rc = ioctl(tfd, ROSE_DMATEST_PROBE, &r);

	printf("src=%-8s size=%zu MB  dev=%s\n", src, mb, bdf);
	printf("  iommu          : %s (domain type %u)\n",
	       r.iommu_present ? "YES" : "NO  <-- dma-direct: a pass here proves nothing",
	       r.iommu_type);
	if (rc != 0) {
		printf("  RESULT         : MAP FAILED (%s)\n", strerror(errno));
		printf("                   <-- this is the interesting kind of failure;\n"
		       "                       it is what a device would hit in the field\n");
		return 1;
	}
	printf("  buffer         : %llu bytes, %u physical segments from the exporter\n",
	       (unsigned long long)r.buf_size, r.orig_nents);
	printf("  after mapping  : %u segment(s), %llu bytes\n",
	       r.nents, (unsigned long long)r.mapped_bytes);
	printf("  longest run    : %llu bytes  (what vb2_dc rejects on)\n",
	       (unsigned long long)r.longest_run);
	printf("  max segment    : %llu   device limit %llu, boundary 0x%llx\n",
	       (unsigned long long)r.max_seg, (unsigned long long)r.dev_seg_max,
	       (unsigned long long)r.dev_seg_boundary);
	printf("  CONTIGUOUS     : %s\n", r.contiguous ? "YES - one IOVA range" : "no");
	if (r.sync_tested)
		printf("  cpu_access     : begin=%d end=%d %s\n",
		       r.sync_begin_ret, r.sync_end_ret,
		       (r.sync_begin_ret == 0 && r.sync_end_ret == 0)
		       ? "(callbacks wired; no-ops on x86 coherent DMA)"
		       : "<-- FAILED");
	printf("\n  => %s\n", r.contiguous
	       ? "a real device sees ONE contiguous buffer; vivid's contiguity wall is\n"
		 "     vivid's, not ROSE's, and scattered arena pages are fine for hardware"
	       : "the device does NOT see one range; a contiguity-demanding driver would\n"
		 "     reject this, and the arena's page-at-a-time allocation is a real limit");

	if (keep >= 0) close(keep);
	close(dfd);
	close(tfd);
	return 0;
}
