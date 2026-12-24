// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/*
 * rose_cp210x.c - CP210x USB-UART bridge driver that receives into ROSE slots.
 *
 * See rose_cp210x.h for the contract. One bulk IN URB is in flight at a time,
 * sized to one USB packet and aimed at the current buffer's next free byte, so the
 * host controller writes the device's bytes into the dma-buf (a ROSE slot) and
 * the CPU never touches them until the application parses them in place. Each
 * packet's position and arrival time go to the mmap'd ring (no syscall); a buffer
 * is handed back to the reader only when it is full.
 *
 * Bind: unbind the interface from cp210x, then bind it here (the id table
 * matches the same VID:PID, so an explicit bind is needed while cp210x is
 * loaded). One misc device per interface: /dev/rose_cp210x_<usb path>.
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/usb.h>
#include <linux/slab.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/poll.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/scatterlist.h>
#include <linux/spinlock.h>
#include <linux/mutex.h>
#include <linux/wait.h>
#include <linux/ktime.h>
#include <linux/mm.h>
#include "rose_cp210x.h"

/* CP210x vendor requests (drivers/usb/serial/cp210x.c) */
#define CP210X_IFC_ENABLE      0x00
#define CP210X_SET_LINE_CTL    0x03
#define CP210X_SET_MHS         0x07
#define CP210X_PURGE           0x12
#define CP210X_SET_BAUDRATE    0x1E
#define REQTYPE_HOST_TO_INTERFACE 0x41
#define UART_ENABLE            0x0001
#define BITS_DATA_8            0x0800
#define CONTROL_DTR            0x0001
#define CONTROL_RTS            0x0002
#define CONTROL_WRITE_DTR      0x0100
#define CONTROL_WRITE_RTS      0x0200
#define PURGE_ALL              0x000f

enum { B_FREE = 0, B_ATTACHED, B_QUEUED, B_FILLING, B_DONE };

struct rcp_buf {
	struct dma_buf *db;
	struct dma_buf_attachment *att;
	struct sg_table *sgt;
	dma_addr_t dma;
	void *kva;              /* linear-map address of the first page (transfer_buffer) */
	u32 len;
	u32 filled;
	u64 t_ns;
	u32 seq;
	int state;
};

struct rcp {
	struct usb_device *udev;
	struct usb_interface *intf;
	struct device *dmadev;  /* the host controller's DMA device */
	unsigned int pipe_in, pipe_out;
	u16 in_maxp;
	u8 ifnum;
	struct miscdevice misc;
	char name[40];
	struct mutex lock;      /* ioctl-level */
	spinlock_t slock;       /* queues + urb state */
	struct rcp_buf bufs[ROSE_CP_NBUF];
	u32 qd[ROSE_CP_NBUF], qd_head, qd_tail;   /* queued idx FIFO */
	int cur;                /* buffer the in-flight URB targets, or -1 */
	bool streaming, urb_busy, gone;
	struct urb *urb;
	wait_queue_head_t wq;
	u32 seq;
	u32 errors;
	atomic_t opened;
	struct rose_cp_ring *ring;      /* one zeroed page, mmap'd by the reader */
	u32 ring_nrec;
};

/* Post one packet's record. Called with slock held. */
static void rcp_ring_push(struct rcp *d, u32 idx, u32 off, u32 len, u32 flags, u64 t)
{
	struct rose_cp_ring *r = d->ring;
	u32 head = r->head, tail = READ_ONCE(r->tail);

	if (head - tail >= d->ring_nrec) {
		r->dropped++;
		return;
	}
	r->rec[head & (d->ring_nrec - 1)] = (struct rose_cp_rec){
		.idx = idx, .off = off, .len = len, .flags = flags, .t_ns = t };
	smp_store_release(&r->head, head + 1);
}

static void rcp_in_complete(struct urb *urb);

static inline u32 fifo_count(u32 head, u32 tail) { return (tail - head) & (ROSE_CP_NBUF - 1); }

static void rcp_submit_next_locked(struct rcp *d)
{
	struct rcp_buf *b;
	u32 len;

	if (!d->streaming || d->urb_busy || d->gone)
		return;
	/* Backpressure: a packet needs a record; with none free, let the device hold its bytes
	 * and wait for the reader's KICK after it drains the ring. */
	if (READ_ONCE(d->ring->head) - READ_ONCE(d->ring->tail) >= d->ring_nrec)
		return;
	if (d->cur < 0) {
		if (!fifo_count(d->qd_head, d->qd_tail))
			return;
		d->cur = d->qd[d->qd_head];
		d->qd_head = (d->qd_head + 1) & (ROSE_CP_NBUF - 1);
		d->bufs[d->cur].filled = 0;
		d->bufs[d->cur].state = B_FILLING;
	}
	b = &d->bufs[d->cur];
	len = min_t(u32, d->in_maxp, b->len - b->filled);
	dma_sync_single_for_device(d->dmadev, b->dma + b->filled, len, DMA_FROM_DEVICE);
	usb_fill_bulk_urb(d->urb, d->udev, d->pipe_in, b->kva + b->filled, len, rcp_in_complete, d);
	d->urb->transfer_dma = b->dma + b->filled;
	d->urb->transfer_flags |= URB_NO_TRANSFER_DMA_MAP;
	d->urb_busy = true;
	if (usb_submit_urb(d->urb, GFP_ATOMIC)) {
		d->urb_busy = false;
		d->errors++;
	}
}

static void rcp_in_complete(struct urb *urb)
{
	struct rcp *d = urb->context;
	struct rcp_buf *b;
	unsigned long fl;

	spin_lock_irqsave(&d->slock, fl);
	d->urb_busy = false;
	if (urb->status == -ENOENT || urb->status == -ECONNRESET || urb->status == -ESHUTDOWN) {
		spin_unlock_irqrestore(&d->slock, fl);
		return;                                 /* unlinked: streamoff / disconnect */
	}
	if (d->cur >= 0) {
		b = &d->bufs[d->cur];
		if (urb->status == 0 && urb->actual_length) {
			u32 off = b->filled, flags = 0;

			dma_sync_single_for_cpu(d->dmadev, b->dma + off, urb->actual_length,
						DMA_FROM_DEVICE);
			b->filled += urb->actual_length;
			b->t_ns = ktime_get_ns();
			b->seq = d->seq++;
			/* Full, or too little room for a whole USB packet: a shorter transfer would
			 * babble (-EOVERFLOW) as soon as the device has a full packet pending, so the
			 * buffer is finished early and the reader requeues it once consumed. */
			if (b->len - b->filled < d->in_maxp) {
				b->state = B_DONE;
				flags |= ROSE_CP_REC_LAST;
				d->cur = -1;
			}
			rcp_ring_push(d, (u32)(b - d->bufs), off, urb->actual_length, flags, b->t_ns);
			wake_up_interruptible(&d->wq);
		} else if (urb->status) {
			d->errors++;
			d->ring->errors++;
			dev_warn_ratelimited(&d->udev->dev, "rose_cp210x: in urb status %d\n", urb->status);
			if (urb->status == -EOVERFLOW) {    /* should not happen: give up on this buffer */
				b->state = B_DONE;
				rcp_ring_push(d, (u32)(b - d->bufs), b->filled, 0, ROSE_CP_REC_LAST, ktime_get_ns());
				d->cur = -1;
				wake_up_interruptible(&d->wq);
			}
		}
	}
	rcp_submit_next_locked(d);
	spin_unlock_irqrestore(&d->slock, fl);
}

/* ── control ──────────────────────────────────────────────────────────────── */
static int rcp_ctrl(struct rcp *d, u8 req, u16 value, void *data, u16 len)
{
	void *buf = NULL;
	int ret;

	if (len) {
		buf = kmemdup(data, len, GFP_KERNEL);
		if (!buf)
			return -ENOMEM;
	}
	ret = usb_control_msg(d->udev, usb_sndctrlpipe(d->udev, 0), req, REQTYPE_HOST_TO_INTERFACE,
			      value, d->ifnum, buf, len, 1000);
	kfree(buf);
	return ret < 0 ? ret : 0;
}

static int rcp_setup(struct rcp *d, const struct rose_cp_setup *s)
{
	__le32 baud = cpu_to_le32(s->baud);
	u16 mhs = CONTROL_WRITE_DTR | CONTROL_WRITE_RTS |
		  (s->dtr ? CONTROL_DTR : 0) | (s->rts ? CONTROL_RTS : 0);
	int ret;

	ret = rcp_ctrl(d, CP210X_IFC_ENABLE, UART_ENABLE, NULL, 0);
	if (ret) return ret;
	ret = rcp_ctrl(d, CP210X_SET_BAUDRATE, 0, &baud, sizeof(baud));
	if (ret) return ret;
	ret = rcp_ctrl(d, CP210X_SET_LINE_CTL, BITS_DATA_8, NULL, 0);   /* 8N1 */
	if (ret) return ret;
	ret = rcp_ctrl(d, CP210X_SET_MHS, mhs, NULL, 0);
	if (ret) return ret;
	return rcp_ctrl(d, CP210X_PURGE, PURGE_ALL, NULL, 0);
}

/* ── buffers ──────────────────────────────────────────────────────────────── */
static void rcp_detach_buf(struct rcp *d, struct rcp_buf *b)
{
	if (b->sgt)
		dma_buf_unmap_attachment_unlocked(b->att, b->sgt, DMA_FROM_DEVICE);
	if (b->att)
		dma_buf_detach(b->db, b->att);
	if (b->db)
		dma_buf_put(b->db);
	memset(b, 0, sizeof(*b));
}

static int rcp_attach_buf(struct rcp *d, int fd, u32 len, u32 *idx_out)
{
	struct rcp_buf *b = NULL;
	struct dma_buf *db;
	int i, ret;

	for (i = 0; i < ROSE_CP_NBUF; i++)
		if (d->bufs[i].state == B_FREE) { b = &d->bufs[i]; break; }
	if (!b)
		return -ENOSPC;
	db = dma_buf_get(fd);
	if (IS_ERR(db))
		return PTR_ERR(db);
	b->db = db;
	b->att = dma_buf_attach(db, d->dmadev);
	if (IS_ERR(b->att)) { ret = PTR_ERR(b->att); b->att = NULL; goto err; }
	b->sgt = dma_buf_map_attachment_unlocked(b->att, DMA_FROM_DEVICE);
	if (IS_ERR(b->sgt)) { ret = PTR_ERR(b->sgt); b->sgt = NULL; goto err; }
	if (b->sgt->nents != 1 || !len || len > sg_dma_len(b->sgt->sgl)) {
		dev_warn(&d->intf->dev, "dma-buf must be one contiguous segment of >= %u bytes (nents=%u seglen=%u)\n",
			 len, b->sgt->nents, sg_dma_len(b->sgt->sgl));
		ret = -EINVAL; goto err;
	}
	b->dma = sg_dma_address(b->sgt->sgl);
	b->kva = page_address(sg_page(b->sgt->sgl));
	b->len = len;
	b->state = B_ATTACHED;
	*idx_out = i;
	return 0;
err:
	rcp_detach_buf(d, b);
	return ret;
}

static int rcp_queue(struct rcp *d, u32 idx)
{
	unsigned long fl;
	struct rcp_buf *b;

	if (idx >= ROSE_CP_NBUF)
		return -EINVAL;
	spin_lock_irqsave(&d->slock, fl);
	b = &d->bufs[idx];
	if (b->state != B_ATTACHED && b->state != B_DONE) {
		spin_unlock_irqrestore(&d->slock, fl);
		return -EBUSY;
	}
	if (fifo_count(d->qd_head, d->qd_tail) >= ROSE_CP_NBUF - 1) {
		spin_unlock_irqrestore(&d->slock, fl);
		return -ENOSPC;
	}
	b->state = B_QUEUED; b->filled = 0;
	d->qd[d->qd_tail] = idx;
	d->qd_tail = (d->qd_tail + 1) & (ROSE_CP_NBUF - 1);
	rcp_submit_next_locked(d);
	spin_unlock_irqrestore(&d->slock, fl);
	return 0;
}

static void rcp_streamoff(struct rcp *d)
{
	unsigned long fl;
	int i;

	spin_lock_irqsave(&d->slock, fl);
	d->streaming = false;
	spin_unlock_irqrestore(&d->slock, fl);
	usb_kill_urb(d->urb);
	spin_lock_irqsave(&d->slock, fl);
	d->urb_busy = false; d->cur = -1;
	d->qd_head = d->qd_tail = 0;
	d->ring->head = 0; d->ring->tail = 0;
	for (i = 0; i < ROSE_CP_NBUF; i++)
		if (d->bufs[i].state > B_ATTACHED)
			d->bufs[i].state = B_ATTACHED;
	spin_unlock_irqrestore(&d->slock, fl);
	wake_up_interruptible(&d->wq);
}

/* ── file ops ─────────────────────────────────────────────────────────────── */
static int rcp_open(struct inode *ino, struct file *f)
{
	struct rcp *d = container_of(f->private_data, struct rcp, misc);
	if (atomic_cmpxchg(&d->opened, 0, 1))
		return -EBUSY;
	f->private_data = d;
	return 0;
}

static int rcp_release(struct inode *ino, struct file *f)
{
	struct rcp *d = f->private_data;
	int i;

	mutex_lock(&d->lock);
	rcp_streamoff(d);
	for (i = 0; i < ROSE_CP_NBUF; i++)
		if (d->bufs[i].state != B_FREE)
			rcp_detach_buf(d, &d->bufs[i]);
	mutex_unlock(&d->lock);
	atomic_set(&d->opened, 0);
	return 0;
}

static long rcp_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct rcp *d = f->private_data;
	void __user *uarg = (void __user *)arg;
	long ret = 0;

	if (d->gone)
		return -ENODEV;
	switch (cmd) {
	case ROSE_CP_SETUP: {
		struct rose_cp_setup s;
		if (copy_from_user(&s, uarg, sizeof(s))) return -EFAULT;
		mutex_lock(&d->lock);
		ret = rcp_setup(d, &s);
		mutex_unlock(&d->lock);
		return ret;
	}
	case ROSE_CP_QBUF: {
		struct rose_cp_qbuf q;
		if (copy_from_user(&q, uarg, sizeof(q))) return -EFAULT;
		mutex_lock(&d->lock);
		if (q.fd >= 0)
			ret = rcp_attach_buf(d, q.fd, q.len, &q.idx);
		if (!ret)
			ret = rcp_queue(d, q.idx);
		mutex_unlock(&d->lock);
		if (ret) return ret;
		if (copy_to_user(uarg, &q, sizeof(q))) return -EFAULT;
		return 0;
	}
	case ROSE_CP_DQBUF:
		return -ENOTTY;                         /* packets are read from the mmap'd ring now */
	case ROSE_CP_WRITE: {
		struct rose_cp_write w;
		void *kb; int actual = 0;
		if (copy_from_user(&w, uarg, sizeof(w))) return -EFAULT;
		if (!w.len || w.len > 4096) return -EINVAL;
		kb = memdup_user((void __user *)(uintptr_t)w.ptr, w.len);
		if (IS_ERR(kb)) return PTR_ERR(kb);
		mutex_lock(&d->lock);
		ret = usb_bulk_msg(d->udev, d->pipe_out, kb, w.len, &actual, 1000);
		mutex_unlock(&d->lock);
		kfree(kb);
		return ret ? ret : actual;
	}
	case ROSE_CP_STREAMON: {
		unsigned long fl;
		mutex_lock(&d->lock);
		spin_lock_irqsave(&d->slock, fl);
		d->streaming = true;
		rcp_submit_next_locked(d);
		spin_unlock_irqrestore(&d->slock, fl);
		mutex_unlock(&d->lock);
		return 0;
	}
	case ROSE_CP_STREAMOFF:
		mutex_lock(&d->lock);
		rcp_streamoff(d);
		mutex_unlock(&d->lock);
		return 0;
	case ROSE_CP_KICK: {
		unsigned long fl;
		spin_lock_irqsave(&d->slock, fl);
		rcp_submit_next_locked(d);
		spin_unlock_irqrestore(&d->slock, fl);
		return 0;
	}
	default:
		return -ENOTTY;
	}
}

static __poll_t rcp_poll(struct file *f, poll_table *wait)
{
	struct rcp *d = f->private_data;
	__poll_t m = 0;
	poll_wait(f, &d->wq, wait);
	if (READ_ONCE(d->ring->head) != READ_ONCE(d->ring->tail))
		m |= EPOLLIN | EPOLLRDNORM;
	if (d->gone)
		m |= EPOLLERR;
	return m;
}

static int rcp_mmap(struct file *f, struct vm_area_struct *vma)
{
	struct rcp *d = f->private_data;

	if (vma->vm_end - vma->vm_start != PAGE_SIZE || vma->vm_pgoff)
		return -EINVAL;
	return vm_insert_page(vma, vma->vm_start, virt_to_page(d->ring));
}

static const struct file_operations rcp_fops = {
	.owner = THIS_MODULE,
	.open = rcp_open,
	.release = rcp_release,
	.unlocked_ioctl = rcp_ioctl,
	.poll = rcp_poll,
	.mmap = rcp_mmap,
	.llseek = no_llseek,
};

/* ── usb driver ───────────────────────────────────────────────────────────── */
static int rcp_probe(struct usb_interface *intf, const struct usb_device_id *id)
{
	struct usb_endpoint_descriptor *ep_in = NULL, *ep_out = NULL;
	struct rcp *d;
	int ret;

	ret = usb_find_common_endpoints(intf->cur_altsetting, &ep_in, &ep_out, NULL, NULL);
	if (ret)
		return ret;
	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->udev = usb_get_dev(interface_to_usbdev(intf));
	d->intf = intf;
	d->dmadev = d->udev->bus->sysdev;
	d->ifnum = intf->cur_altsetting->desc.bInterfaceNumber;
	d->pipe_in = usb_rcvbulkpipe(d->udev, ep_in->bEndpointAddress);
	d->pipe_out = usb_sndbulkpipe(d->udev, ep_out->bEndpointAddress);
	d->in_maxp = usb_endpoint_maxp(ep_in);
	mutex_init(&d->lock); spin_lock_init(&d->slock); init_waitqueue_head(&d->wq);
	d->cur = -1;
	d->ring = (struct rose_cp_ring *)get_zeroed_page(GFP_KERNEL);
	if (!d->ring) { ret = -ENOMEM; goto err; }
	d->ring_nrec = 64;                                  /* power of two <= ROSE_CP_RING_NREC */
	d->ring->magic = ROSE_CP_RING_MAGIC; d->ring->nrec = d->ring_nrec;
	d->urb = usb_alloc_urb(0, GFP_KERNEL);
	if (!d->urb) { ret = -ENOMEM; goto err; }
	d->urb->complete = rcp_in_complete;
	snprintf(d->name, sizeof(d->name), "rose_cp210x_%s", dev_name(&d->udev->dev));
	d->misc.minor = MISC_DYNAMIC_MINOR;
	d->misc.name = d->name;
	d->misc.fops = &rcp_fops;
	d->misc.parent = &intf->dev;
	ret = misc_register(&d->misc);
	if (ret)
		goto err;
	usb_set_intfdata(intf, d);
	dev_info(&intf->dev, "rose_cp210x: /dev/%s (bulk in 0x%02x maxp %u, dma dev %s)\n",
		 d->name, ep_in->bEndpointAddress, d->in_maxp, dev_name(d->dmadev));
	return 0;
err:
	usb_free_urb(d->urb);
	if (d->ring) free_page((unsigned long)d->ring);
	usb_put_dev(d->udev);
	kfree(d);
	return ret;
}

static void rcp_disconnect(struct usb_interface *intf)
{
	struct rcp *d = usb_get_intfdata(intf);
	unsigned long fl;
	int i;

	spin_lock_irqsave(&d->slock, fl);
	d->gone = true; d->streaming = false;
	spin_unlock_irqrestore(&d->slock, fl);
	usb_kill_urb(d->urb);
	wake_up_interruptible(&d->wq);
	misc_deregister(&d->misc);
	mutex_lock(&d->lock);
	for (i = 0; i < ROSE_CP_NBUF; i++)
		if (d->bufs[i].state != B_FREE)
			rcp_detach_buf(d, &d->bufs[i]);
	mutex_unlock(&d->lock);
	usb_free_urb(d->urb);
	free_page((unsigned long)d->ring);
	usb_put_dev(d->udev);
	kfree(d);
}

static const struct usb_device_id rcp_ids[] = {
	{ USB_DEVICE(0x10c4, 0xea60) },   /* CP2102 / CP2109 */
	{ }
};
MODULE_DEVICE_TABLE(usb, rcp_ids);

static struct usb_driver rcp_driver = {
	.name = "rose_cp210x",
	.probe = rcp_probe,
	.disconnect = rcp_disconnect,
	.id_table = rcp_ids,
};
module_usb_driver(rcp_driver);

MODULE_IMPORT_NS(DMA_BUF);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("CP210x USB-UART receive into ROSE slots (dma-buf)");
