/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/* Copyright (c) 2026 Heeseung Jo, AngryOvO */
/*
 * Shared contract for rose_dmatest: hand the module a dma-buf fd and the BDF of a real
 * PCIe device, get back what that device's IOMMU did with the pages. See rose_dmatest.c
 * for why this exists.
 */
#ifndef ROSE_DMATEST_H
#define ROSE_DMATEST_H

#include <linux/types.h>
#include <linux/ioctl.h>

struct rose_dmatest_req {
	/* in */
	__s32 dmabuf_fd;
	__u32 _pad;
	char  bdf[16];          /* "0000:01:00.0" or "01:00.0" */

	/* out: the device */
	__u32 iommu_present;    /* 0 = dma-direct, so a success here proves nothing */
	__u32 iommu_type;       /* iommu_domain::type */
	__u64 dev_seg_max;      /* dma_get_max_seg_size() */
	__u64 dev_seg_boundary; /* dma_get_seg_boundary() */

	/* out: the mapping */
	__u64 buf_size;
	__u32 orig_nents;       /* physical segments the exporter built */
	__u32 nents;            /* segments after mapping; 1 == fully coalesced */
	__u64 mapped_bytes;
	__u64 longest_run;      /* longest contiguous DMA-address run: what vb2_dc checks */
	__u64 max_seg;
	__u64 first_dma;
	__u32 contiguous;       /* longest_run == mapped_bytes */

	/* out: cache-maintenance callbacks, called with the attachment mapped */
	__u32 sync_tested;
	__s32 sync_begin_ret;   /* dma_buf_begin_cpu_access() */
	__s32 sync_end_ret;     /* dma_buf_end_cpu_access() */
};

/*
 * A REAL hardware DMA engine writing into a ROSE slot.
 *
 * PROBE answers "would a real device's IOMMU accept these pages". This answers the
 * stronger question the project actually rests on: does real silicon, bus-mastering
 * through VT-d, land bytes in topic memory that a subscriber then reads? No camera
 * needed -- Intel I/OAT is a real PCIe DMA engine and it stands in for the capture
 * device's DMA, which is the only part of a camera that matters here.
 *
 * Sequence: fill a source buffer with a pattern -> hardware DMA into the exported
 * dma-buf -> begin_cpu_access -> read back and compare. That is exactly the order a
 * capture driver and its consumer use, so it exercises the cache-maintenance callbacks
 * in their real position rather than in isolation.
 */
struct rose_dmatest_xfer {
	/* in */
	__s32 dmabuf_fd;
	__u32 _pad;
	__u64 len;              /* 0 = whole buffer */
	__u32 pattern;          /* seed; byte i = (i + pattern) & 0xFF */
	__u32 _pad2;

	/* out */
	char  engine[32];       /* dma_chan_name() of the channel used */
	char  engine_dev[32];   /* the DMA device -- a real PCIe function */
	__u32 iommu_present;
	__u32 segments;         /* descriptors issued */
	__u64 bytes;            /* bytes the engine moved */
	__u64 ns;               /* submit -> completion */
	__u32 verified;         /* 1 = every byte read back matched */
	__u32 first_bad;        /* offset of the first mismatch, if any */
};

#define ROSE_DMATEST_MAGIC 'R'
#define ROSE_DMATEST_PROBE _IOWR(ROSE_DMATEST_MAGIC, 1, struct rose_dmatest_req)
#define ROSE_DMATEST_XFER  _IOWR(ROSE_DMATEST_MAGIC, 2, struct rose_dmatest_xfer)

#endif /* ROSE_DMATEST_H */
