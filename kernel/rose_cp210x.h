/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/* Copyright (c) 2026 Heeseung Jo, AngryOvO */
/*
 * rose_cp210x.h - user/kernel contract of rose_cp210x.ko, a CP210x USB-UART
 * bridge driver that receives into ROSE slots.
 *
 * The usual path for a USB serial sensor is: host controller DMAs each bulk
 * packet into a URB buffer, usb-serial copies it into the tty buffer, the tty
 * layer copies it again on read(). This driver instead takes a dma-buf that
 * the application exported from a loaned ROSE message (rose_export_loaned_dmabuf)
 * and points the bulk IN URBs at its pages, so the host controller writes the
 * device's bytes straight into the message slot. Every completed packet is
 * handed back with its arrival time (DQBUF), which keeps the byte-level latency
 * of the tty path without its copies.
 */
#ifndef ROSE_CP210X_H
#define ROSE_CP210X_H

#include <linux/types.h>
#include <linux/ioctl.h>

#define ROSE_CP_MAGIC 'c'
#define ROSE_CP_NBUF  16          /* attached slots per device */

struct rose_cp_setup {
	__u32 baud;               /* e.g. 230400 */
	__u32 dtr;                /* 0 / 1 */
	__u32 rts;                /* 0 / 1 */
	__u32 flags;              /* 0 */
};

/* fd >= 0: attach this dma-buf as a new receive buffer (idx out). fd < 0: requeue
 * the already attached buffer idx (after DQBUF). A buffer completes as soon as a
 * packet with data lands in it (eager), or when it is full. */
struct rose_cp_qbuf {
	__s32 fd;
	__u32 len;                /* bytes of the dma-buf to use (<= one sg segment) */
	__u32 flags;
	__u32 idx;                /* out (fd >= 0) / in (fd < 0) */
};

struct rose_cp_dqbuf {
	__u32 idx;
	__u32 bytes;              /* bytes received into the buffer */
	__u64 t_ns;               /* CLOCK_MONOTONIC when the last packet completed */
	__u32 seq;                /* completion counter */
	__u32 reserved;
};

/* The completion ring, one page mmap'd from the device (offset 0). Packets accumulate in
 * a queued buffer (a slot used as a ring buffer); every completed USB packet appends one
 * record here with its position and arrival time, and the driver wakes poll(). The
 * reader consumes bytes straight out of the slot and advances `tail`; it requeues a
 * buffer (ROSE_CP_QBUF, fd < 0) once it has consumed a record carrying ROSE_CP_REC_LAST,
 * i.e. the buffer is full. No syscall per packet: one wake per burst, one requeue per
 * buffer. The ring is bounded and never dropped from: when it is full the driver stops
 * submitting URBs (the device holds its bytes in its own FIFO), and the reader, after
 * draining a full ring, issues ROSE_CP_KICK to resume. `dropped` stays 0 by design. */
#define ROSE_CP_RING_MAGIC 0x52435052u   /* "RCPR" */
#define ROSE_CP_REC_LAST   1u            /* the buffer is full after this packet */

struct rose_cp_rec {
	__u32 idx;                /* buffer */
	__u32 off;                /* byte offset of this packet in the buffer */
	__u32 len;                /* bytes in this packet */
	__u32 flags;              /* ROSE_CP_REC_* */
	__u64 t_ns;               /* CLOCK_MONOTONIC at URB completion */
	__u64 reserved;
};

struct rose_cp_ring {
	__u32 magic;
	__u32 nrec;               /* records in rec[] (power of two) */
	__u32 head;               /* driver: next record to write */
	__u32 tail;               /* reader: next record to consume */
	__u32 dropped;
	__u32 errors;
	__u8  pad[40];
	struct rose_cp_rec rec[];
};
#define ROSE_CP_RING_NREC  ((4096 - 64) / sizeof(struct rose_cp_rec))   /* 126 */

struct rose_cp_write {
	__u64 ptr;                /* user pointer */
	__u32 len;
	__u32 reserved;
};

#define ROSE_CP_SETUP     _IOW (ROSE_CP_MAGIC, 1, struct rose_cp_setup)
#define ROSE_CP_QBUF      _IOWR(ROSE_CP_MAGIC, 2, struct rose_cp_qbuf)
#define ROSE_CP_DQBUF     _IOR (ROSE_CP_MAGIC, 3, struct rose_cp_dqbuf)
#define ROSE_CP_WRITE     _IOW (ROSE_CP_MAGIC, 4, struct rose_cp_write)
#define ROSE_CP_STREAMON  _IO  (ROSE_CP_MAGIC, 5)
#define ROSE_CP_STREAMOFF _IO  (ROSE_CP_MAGIC, 6)
#define ROSE_CP_KICK      _IO  (ROSE_CP_MAGIC, 7)   /* ring was full and the reader drained it: resume */

#endif
