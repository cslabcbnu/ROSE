// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/*
 * rose_dmatest.c — does a REAL device behind an IOMMU accept ROSE's arena pages?
 *
 * The claim under test: ROSE owns the arena, so a slot can be handed to a device as a
 * dma-buf and the device writes into topic memory directly -- no copy anywhere between
 * the sensor and the subscriber. The arena is demand-paged one page at a time, so the
 * physical scatter list of a slot is one entry per page.
 *
 * The V4L2 test driver (vivid) cannot answer that question. Platform devices have no
 * IOMMU group, so vivid's DMA goes through swiotlb, whose single-mapping limit is
 * 256 KB; and vb2's dma-contig backend wants ONE physically contiguous chunk covering
 * the whole buffer, which the buddy allocator cannot supply for frame-sized slots. With
 * allocators=0 vivid reaches the buffer through a CPU mapping instead, exercising
 * neither the scatter-gather layout nor a device mapping.
 *
 * The import direction is covered separately: test_dmabuf.c imports a udmabuf into a
 * slot, and rose_import_dmabuf() attaches to ROSE's own bus-less device, which maps
 * through dma-direct with no segment limit and so cannot fail on layout. This module is
 * the missing half: it attaches a dma-buf to a real PCIe device's struct device -- one
 * with an IOMMU domain -- and maps it.
 *
 * Behind an IOMMU, dma_map_sgtable() allocates ONE IOVA range and programs the page
 * table so scattered physical pages appear to the device as one contiguous span. If
 * that holds, the contiguity wall is vivid's, not ROSE's, and page-at-a-time backing is
 * fine for real hardware.
 *
 * The probe reports the number of mapped segments against the number of pages, whether
 * the DMA addresses form a single contiguous range, and the longest run -- the quantity
 * vb2_dc rejects on.
 *
 * The device is BORROWED, not driven. Attaching and mapping a dma-buf touches the IOMMU
 * domain and the device's DMA mask; it issues no MMIO, no reset, and no traffic, so a
 * device whose driver is loaded and idle is unaffected. Point it at an idle function
 * anyway (`ip link` down), and never at the one carrying your session.
 *
 * Usage (see rose_dmatest_tool.c for the option list):
 *   insmod rose_dmatest.ko
 *   rose_dmatest_tool --bdf 0000:01:00.0 --size-mb 4                (probe a ROSE slot)
 *   rose_dmatest_tool --bdf 0000:01:00.0 --size-mb 4 --src udmabuf  (control exporter)
 *   rose_dmatest_tool --xfer [--src rose|udmabuf|heap]              (DMA engine writes
 *                                                                    into the slot)
 *   rose_dmatest_tool --sync                                         (DMA_BUF_IOCTL_SYNC)
 *   rose_dmatest_tool --import --src udmabuf|heap                    (ROSE_IMPORT_DMABUF;
 *                                                                    needs only rose_core)
 */
#define pr_fmt(fmt) "rose_dmatest: " fmt

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/pci.h>
#include <linux/uaccess.h>
#include <linux/scatterlist.h>
#include <linux/iommu.h>
#include <linux/dmaengine.h>
#include <linux/iosys-map.h>
#include <linux/ktime.h>

#include "rose_dmatest.h"

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Map a dma-buf through a real PCIe device to see what an IOMMU does with it");
/* dma_buf_attach and friends live in the DMA_BUF symbol namespace; importing it is what
 * every in-tree dma-buf consumer does, and modpost refuses the module otherwise. */
MODULE_IMPORT_NS(DMA_BUF);

static int parse_bdf(const char *s, unsigned int *dom, unsigned int *bus,
		     unsigned int *dev, unsigned int *fn)
{
	if (sscanf(s, "%x:%x:%x.%x", dom, bus, dev, fn) == 4)
		return 0;
	if (sscanf(s, "%x:%x.%x", bus, dev, fn) == 3) {
		*dom = 0;
		return 0;
	}
	return -EINVAL;
}

static int do_probe(struct rose_dmatest_req *r)
{
	unsigned int dom, bus, dev, fn;
	struct pci_dev *pdev = NULL;
	struct dma_buf *dmabuf = NULL;
	struct dma_buf_attachment *attach = NULL;
	struct sg_table *sgt = NULL;
	struct scatterlist *sg;
	struct iommu_domain *idom;
	dma_addr_t expect = 0;
	u64 longest = 0, cur = 0, total = 0, maxseg = 0;
	unsigned int i, nents = 0;
	int ret = 0;

	r->bdf[sizeof(r->bdf) - 1] = '\0';
	if (parse_bdf(r->bdf, &dom, &bus, &dev, &fn))
		return -EINVAL;

	pdev = pci_get_domain_bus_and_slot(dom, bus, PCI_DEVFN(dev, fn));
	if (!pdev) {
		pr_warn("no PCI device at %s\n", r->bdf);
		return -ENODEV;
	}

	/* Is this device actually behind an IOMMU? Reported rather than assumed, because
	 * the whole point is to distinguish a real translated mapping from dma-direct
	 * handing back physical addresses -- which is what the synthetic g_device gets and
	 * what makes its success meaningless. */
	idom = iommu_get_domain_for_dev(&pdev->dev);
	r->iommu_present = idom ? 1 : 0;
	r->iommu_type = idom ? idom->type : 0;

	dmabuf = dma_buf_get(r->dmabuf_fd);
	if (IS_ERR(dmabuf)) {
		ret = PTR_ERR(dmabuf);
		dmabuf = NULL;
		goto out;
	}
	r->buf_size = dmabuf->size;

	attach = dma_buf_attach(dmabuf, &pdev->dev);
	if (IS_ERR(attach)) {
		ret = PTR_ERR(attach);
		attach = NULL;
		pr_warn("dma_buf_attach(%s) failed: %d\n", r->bdf, ret);
		goto out;
	}

	sgt = dma_buf_map_attachment_unlocked(attach, DMA_FROM_DEVICE);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		sgt = NULL;
		pr_warn("dma_buf_map_attachment(%s) failed: %d\n", r->bdf, ret);
		goto out;
	}

	/* orig_nents is the physical scatter list the exporter built -- for ROSE, one entry
	 * per arena page unless contiguous backing merged some. nents is what survived
	 * mapping: an IOMMU that coalesces returns 1. That single number is the answer. */
	r->orig_nents = sgt->orig_nents;

	for_each_sgtable_dma_sg(sgt, sg, i) {
		dma_addr_t a = sg_dma_address(sg);
		u64 len = sg_dma_len(sg);

		if (!len)
			continue;
		nents++;
		total += len;
		if (len > maxseg)
			maxseg = len;
		if (nents == 1 || a != expect) {
			if (cur > longest)
				longest = cur;
			cur = len;
		} else {
			cur += len;
		}
		expect = a + len;
		if (i == 0)
			r->first_dma = a;
	}
	if (cur > longest)
		longest = cur;

	/* Exercise the exporter's cache-maintenance callbacks WHILE a real device
	 * attachment is mapped, which is the only state in which they do anything: they
	 * iterate live attachments and sync each one's sg_table. Calling them with
	 * nothing attached would return 0 without proving the path exists.
	 *
	 * On x86 the DMA layer makes these no-ops, so a pass here is not evidence that
	 * cache maintenance is correct on a non-coherent SoC -- it is evidence that the
	 * callbacks are wired, reachable, and do not deadlock against the map path,
	 * which is what can be checked on this hardware. */
	r->sync_begin_ret = dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE);
	r->sync_end_ret = dma_buf_end_cpu_access(dmabuf, DMA_FROM_DEVICE);
	r->sync_tested = 1;

	r->nents = nents;
	r->mapped_bytes = total;
	r->longest_run = longest;
	r->max_seg = maxseg;
	r->contiguous = (nents && longest == total) ? 1 : 0;
	r->dev_seg_max = dma_get_max_seg_size(&pdev->dev);
	r->dev_seg_boundary = dma_get_seg_boundary(&pdev->dev);

	pr_info("%s: iommu=%s pages~%u -> nents=%u contiguous=%s total=%llu longest_run=%llu\n",
		r->bdf, idom ? "yes" : "no", r->orig_nents, nents,
		r->contiguous ? "YES" : "no", total, longest);

out:
	if (sgt)
		dma_buf_unmap_attachment_unlocked(attach, sgt, DMA_FROM_DEVICE);
	if (attach)
		dma_buf_detach(dmabuf, attach);
	if (dmabuf)
		dma_buf_put(dmabuf);
	pci_dev_put(pdev);
	return ret;
}

/* ── a real DMA engine writing into a ROSE slot ───────────────────────────────
 *
 * Intel I/OAT is a PCIe bus-master DMA engine that exists on this class of Xeon and is
 * idle. It is not an emulation of a capture device: it is real silicon issuing real bus
 * transactions through the real IOMMU into the real arena pages. For the question "can a
 * device write into ROSE topic memory without a copy", it is the same test a camera would
 * be, minus the sensor.
 */
static void xfer_done(void *arg)
{
	complete((struct completion *)arg);
}

static int do_xfer(struct rose_dmatest_xfer *x)
{
	struct dma_buf *dmabuf = NULL;
	struct dma_buf_attachment *attach = NULL;
	struct sg_table *sgt = NULL;
	struct dma_chan *chan = NULL;
	struct iosys_map vmap = {};
	struct scatterlist *sg;
	dma_cap_mask_t mask;
	void *src_cpu = NULL;
	dma_addr_t src_dma = 0;
	struct completion done;
	dma_cookie_t cookie = 0;
	size_t chunk_max = 0;
	u64 moved = 0, len, t0;
	unsigned int i, segs = 0;
	bool vmapped = false;
	int ret = 0;

	dma_cap_zero(mask);
	dma_cap_set(DMA_MEMCPY, mask);
	chan = dma_request_chan_by_mask(&mask);
	if (IS_ERR(chan)) {
		ret = PTR_ERR(chan);
		chan = NULL;
		pr_warn("no DMA_MEMCPY channel: %d\n", ret);
		goto out;
	}
	strscpy(x->engine, dma_chan_name(chan), sizeof(x->engine));
	strscpy(x->engine_dev, dev_name(chan->device->dev), sizeof(x->engine_dev));
	x->iommu_present = iommu_get_domain_for_dev(chan->device->dev) ? 1 : 0;

	dmabuf = dma_buf_get(x->dmabuf_fd);
	if (IS_ERR(dmabuf)) {
		ret = PTR_ERR(dmabuf);
		dmabuf = NULL;
		goto out;
	}
	len = x->len ? min_t(u64, x->len, dmabuf->size) : dmabuf->size;

	/* Attach to the ENGINE's device, so the IOVAs below are the ones that engine will
	 * actually drive onto the bus. */
	attach = dma_buf_attach(dmabuf, chan->device->dev);
	if (IS_ERR(attach)) {
		ret = PTR_ERR(attach);
		attach = NULL;
		goto out;
	}
	sgt = dma_buf_map_attachment_unlocked(attach, DMA_FROM_DEVICE);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		sgt = NULL;
		goto out;
	}

	chunk_max = dma_get_max_seg_size(chan->device->dev);
	src_cpu = dma_alloc_coherent(chan->device->dev, chunk_max, &src_dma, GFP_KERNEL);
	if (!src_cpu) {
		ret = -ENOMEM;
		goto out;
	}

	init_completion(&done);
	t0 = ktime_get_ns();

	/* One descriptor per scatter segment. The source is refilled per segment so the
	 * pattern is continuous across the whole destination, which is what makes the
	 * read-back check able to catch a segment landing at the wrong offset -- the
	 * failure mode a wrong IOVA would actually produce. */
	for_each_sgtable_dma_sg(sgt, sg, i) {
		dma_addr_t dst = sg_dma_address(sg);
		u64 seglen = min_t(u64, sg_dma_len(sg), len - moved);
		struct dma_async_tx_descriptor *tx;
		size_t k;

		if (!seglen)
			break;
		if (seglen > chunk_max)
			seglen = chunk_max;
		for (k = 0; k < seglen; k++)
			((u8 *)src_cpu)[k] = (u8)((moved + k + x->pattern) & 0xFF);

		tx = dmaengine_prep_dma_memcpy(chan, dst, src_dma, seglen,
					       DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
		if (!tx) {
			ret = -EIO;
			goto out;
		}
		reinit_completion(&done);
		tx->callback = xfer_done;
		tx->callback_param = &done;
		cookie = dmaengine_submit(tx);
		if (dma_submit_error(cookie)) {
			ret = -EIO;
			goto out;
		}
		dma_async_issue_pending(chan);
		if (!wait_for_completion_timeout(&done, msecs_to_jiffies(5000))) {
			pr_warn("DMA timed out at offset %llu\n", moved);
			ret = -ETIMEDOUT;
			goto out;
		}
		moved += seglen;
		segs++;
		if (moved >= len)
			break;
	}
	x->ns = ktime_get_ns() - t0;
	x->bytes = moved;
	x->segments = segs;

	/* The device is done; now read as the CPU. begin_cpu_access is what makes that
	 * safe on a non-coherent system, and this is its real position in the sequence. */
	dma_buf_end_cpu_access(dmabuf, DMA_FROM_DEVICE);
	ret = dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE);
	if (ret)
		goto out;

	ret = dma_buf_vmap_unlocked(dmabuf, &vmap);
	if (ret)
		goto out;
	vmapped = true;

	x->verified = 1;
	x->first_bad = 0;
	for (i = 0; i < moved; i++) {
		u8 want = (u8)((i + x->pattern) & 0xFF);

		if (((u8 *)vmap.vaddr)[i] != want) {
			x->verified = 0;
			x->first_bad = i;
			break;
		}
	}
	dma_buf_end_cpu_access(dmabuf, DMA_FROM_DEVICE);

	pr_info("%s (%s): moved %llu B in %u segs, %llu ns, verified=%u\n",
		x->engine, x->engine_dev, moved, segs, x->ns, x->verified);

out:
	if (vmapped)
		dma_buf_vunmap_unlocked(dmabuf, &vmap);
	if (src_cpu)
		dma_free_coherent(chan->device->dev, chunk_max, src_cpu, src_dma);
	if (sgt)
		dma_buf_unmap_attachment_unlocked(attach, sgt, DMA_FROM_DEVICE);
	if (attach)
		dma_buf_detach(dmabuf, attach);
	if (dmabuf)
		dma_buf_put(dmabuf);
	if (chan)
		dma_release_channel(chan);
	return ret;
}

static long dmatest_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	int ret;

	if (cmd == ROSE_DMATEST_PROBE) {
		struct rose_dmatest_req r;

		if (copy_from_user(&r, (void __user *)arg, sizeof(r)))
			return -EFAULT;
		ret = do_probe(&r);
		/* Copy back even on failure: the caller wants iommu_present and buf_size
		 * to interpret the errno, and losing them turns a diagnosable refusal
		 * into "it failed". */
		if (copy_to_user((void __user *)arg, &r, sizeof(r)))
			return -EFAULT;
		return ret;
	}
	if (cmd == ROSE_DMATEST_XFER) {
		struct rose_dmatest_xfer x;

		if (copy_from_user(&x, (void __user *)arg, sizeof(x)))
			return -EFAULT;
		ret = do_xfer(&x);
		if (copy_to_user((void __user *)arg, &x, sizeof(x)))
			return -EFAULT;
		return ret;
	}
	return -ENOTTY;
}

static const struct file_operations dmatest_fops = {
	.owner		= THIS_MODULE,
	.unlocked_ioctl	= dmatest_ioctl,
	.llseek		= no_llseek,
};

static struct miscdevice dmatest_misc = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "rose_dmatest",
	.fops	= &dmatest_fops,
	.mode	= 0600,
};

static int __init dmatest_init(void)
{
	int ret = misc_register(&dmatest_misc);

	if (ret)
		return ret;
	pr_info("loaded [/dev/rose_dmatest]\n");
	return 0;
}

static void __exit dmatest_exit(void)
{
	misc_deregister(&dmatest_misc);
	pr_info("unloaded\n");
}

module_init(dmatest_init);
module_exit(dmatest_exit);
