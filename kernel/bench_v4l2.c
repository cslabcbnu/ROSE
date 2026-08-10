// SPDX-License-Identifier: Apache-2.0
/*
 * bench_v4l2.c — the sensor-to-topic path, measured against a real V4L2 driver.
 *
 * Every userspace zero-copy transport (iceoryx, agnocast, FastDDS data-sharing)
 * makes the PUBLISHER->SUBSCRIBER hop copy-free. None of them can make the
 * DRIVER->PUBLISHER hop copy-free, because the transport's memory is the
 * publisher's heap and the driver cannot be told to DMA into it: the transport does
 * not own those pages. So a camera pipeline on any of them pays one full frame copy
 * before the zero-copy part even begins.
 *
 * ROSE owns the arena, so it can export a slot as a dma-buf and hand that fd to the
 * driver, which then DMAs the frame directly into topic memory. The copy is not
 * reduced, it is absent. This measures exactly that difference:
 *
 *   mmap    V4L2_MEMORY_MMAP: the driver DMAs into ITS buffers, the publisher
 *           memcpy's a frame into an arena slot, then publishes.
 *           (the path every other transport is restricted to)
 *   dmabuf  V4L2_MEMORY_DMABUF: arena slots are exported and queued to the driver,
 *           which DMAs straight into them; publish hands over the slot.
 *           (no copy anywhere from sensor to subscriber)
 *
 * The driver is `vivid`, the in-tree V4L2 test driver -- a real driver with real
 * videobuf2 queues and real DMABUF import, generating frames on a timer like a
 * camera. It is not a shim over memcpy: the same code path a UVC or CSI-2 capture
 * device uses is exercised, minus the physical bus.
 *
 * Timing starts at DQBUF returning, which is when the frame is ready and owned by
 * userspace, and that is where the two paths diverge. The timestamp is written into
 * the frame's first 8 bytes so the subscriber can report end-to-end; in the mmap
 * path it is stamped before the memcpy so the copy is inside the measured interval.
 *
 * Usage: bench_v4l2 [frames] [/dev/videoN]
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/eventfd.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "rose_ioctl.h"

#define NBUF 4

static uint64_t now_ns(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static int cmp_u64(const void *a, const void *b)
{
	uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;
	return (x > y) - (x < y);
}

static void stats(const char *label, const char *what, uint64_t *v, unsigned n)
{
	if (!n) { printf("  %-7s %-4s no samples\n", label, what); return; }
	qsort(v, n, sizeof(uint64_t), cmp_u64);
	printf("  %-7s %-4s p50=%8.1f us  p99=%8.1f us  max=%8.1f us  (n=%u)\n",
	       label, what, v[n / 2] / 1000.0, v[(n * 99) / 100] / 1000.0,
	       v[n - 1] / 1000.0, n);
}

struct part {
	int fd;
	int node_id;
	uint8_t *base;
};

static int part_open(struct part *p, const char *name)
{
	struct rose_node_info ni;
	struct rose_p2_map_node mn;
	void *want, *got;

	p->fd = open("/dev/rose", O_RDWR);
	if (p->fd < 0) { perror("open /dev/rose"); return -1; }
	memset(&ni, 0, sizeof(ni));
	strncpy(ni.name, name, sizeof(ni.name) - 1);
	if (ioctl(p->fd, ROSE_CREATE_NODE, &ni) != 0) { perror("CREATE_NODE"); return -1; }
	p->node_id = ni.node_id;
	memset(&mn, 0, sizeof(mn));
	mn.node_id = ni.node_id;
	if (ioctl(p->fd, ROSE_MAP_NODE, &mn) != 0) { perror("MAP_NODE"); return -1; }
	want = (void *)(uintptr_t)mn.vaddr;
	got = mmap(want, mn.size, PROT_READ | PROT_WRITE,
		   MAP_SHARED | MAP_FIXED_NOREPLACE, p->fd,
		   (off_t)ni.node_id * getpagesize());
	if (got == MAP_FAILED || got != want) { perror("mmap arena"); return -1; }
	p->base = got;
	return 0;
}

static uint8_t *map_peer(struct part *self, int peer_node)
{
	struct rose_p2_map_node mn;
	void *want, *got;
	memset(&mn, 0, sizeof(mn));
	mn.node_id = peer_node;
	if (ioctl(self->fd, ROSE_MAP_NODE, &mn) != 0) return NULL;
	want = (void *)(uintptr_t)mn.vaddr;
	got = mmap(want, mn.size, PROT_READ | PROT_WRITE,
		   MAP_SHARED | MAP_FIXED_NOREPLACE, self->fd,
		   (off_t)peer_node * getpagesize());
	if (got == MAP_FAILED) return (uint8_t *)want;
	return got;
}

enum mode { M_MMAP, M_DMABUF };
static const char *mode_name[] = { "mmap", "dmabuf" };

int main(int argc, char **argv)
{
	const unsigned frames = argc > 1 ? (unsigned)atoi(argv[1]) : 200;
	const char *devname = argc > 2 ? argv[2] : "/dev/video0";
	int pipefd[2];

	if (pipe(pipefd) != 0) { perror("pipe"); return 1; }

	for (int mi = M_MMAP; mi <= M_DMABUF; mi++) {
		struct part pub, sub;
		struct v4l2_format fmt;
		struct v4l2_requestbuffers rb;
		struct rose_p2_alloc slot[NBUF];
		int dmafd[NBUF];
		uint8_t *drvmap[NBUF];
		size_t frame_size;
		int vfd, topic = -1;
		pid_t child;
		char tname[64];
		enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

		snprintf(tname, sizeof(tname), "/v4l2bench%d", mi);

		vfd = open(devname, O_RDWR);
		if (vfd < 0) { perror("open video"); return 1; }
		memset(&fmt, 0, sizeof(fmt));
		fmt.type = type;
		if (ioctl(vfd, VIDIOC_G_FMT, &fmt) != 0) { perror("G_FMT"); return 1; }
		frame_size = fmt.fmt.pix.sizeimage;
		if (mi == M_MMAP) {
			printf("bench_v4l2: %s  %ux%u  frame=%zu bytes (%.1f MB)  frames=%u\n\n",
			       devname, fmt.fmt.pix.width, fmt.fmt.pix.height,
			       frame_size, frame_size / 1048576.0, frames);
		}

		if (part_open(&pub, "v4l2bench_pub") != 0) return 1;
		{
			struct rose_topic_info ti;
			memset(&ti, 0, sizeof(ti));
			strncpy(ti.topic_name, tname, ROSE_TOPIC_NAME_MAX - 1);
			ti.node_id = pub.node_id;
			ti.qos.history = ROSE_HISTORY_KEEP_LAST;
			ti.qos.depth = NBUF;
			if (ioctl(pub.fd, ROSE_CREATE_TOPIC, &ti) != 0) {
				perror("CREATE_TOPIC"); return 1;
			}
			topic = ti.topic_id;
		}

		/* ── set up the driver queue in the mode under test ── */
		memset(&rb, 0, sizeof(rb));
		rb.count = NBUF;
		rb.type = type;
		rb.memory = (mi == M_MMAP) ? V4L2_MEMORY_MMAP : V4L2_MEMORY_DMABUF;
		if (ioctl(vfd, VIDIOC_REQBUFS, &rb) != 0) { perror("REQBUFS"); return 1; }

		for (int i = 0; i < NBUF; i++) {
			struct v4l2_buffer buf;
			memset(&buf, 0, sizeof(buf));
			buf.type = type;
			buf.memory = rb.memory;
			buf.index = i;

			if (mi == M_MMAP) {
				if (ioctl(vfd, VIDIOC_QUERYBUF, &buf) != 0) {
					perror("QUERYBUF"); return 1;
				}
				drvmap[i] = mmap(NULL, buf.length, PROT_READ | PROT_WRITE,
						 MAP_SHARED, vfd, buf.m.offset);
				if (drvmap[i] == MAP_FAILED) { perror("mmap driver buf"); return 1; }
				/* One arena slot per driver buffer, so the publish side
				 * cycles slots the same way in both modes and the only
				 * difference is who wrote the bytes. */
				memset(&slot[i], 0, sizeof(slot[i]));
				slot[i].node_id = pub.node_id;
				slot[i].size = frame_size;
				if (ioctl(pub.fd, ROSE_ALLOC_SLOT_P2, &slot[i]) != 0) {
					perror("ALLOC"); return 1;
				}
			} else {
				/* Arena slot -> dma-buf fd -> the driver's queue. From here
				 * the driver writes frames into topic memory itself. */
				struct rose_p2_dmabuf ex;
				memset(&slot[i], 0, sizeof(slot[i]));
				slot[i].node_id = pub.node_id;
				slot[i].size = frame_size;
				if (ioctl(pub.fd, ROSE_ALLOC_SLOT_P2, &slot[i]) != 0) {
					perror("ALLOC"); return 1;
				}
				memset(&ex, 0, sizeof(ex));
				ex.node_id = pub.node_id;
				ex.slot_id = slot[i].slot_id;
				if (ioctl(pub.fd, ROSE_EXPORT_DMABUF, &ex) != 0) {
					perror("EXPORT_DMABUF"); return 1;
				}
				dmafd[i] = ex.fd;
				buf.m.fd = dmafd[i];
				buf.length = frame_size;
			}
			if (ioctl(vfd, VIDIOC_QBUF, &buf) != 0) {
				fprintf(stderr, "QBUF(%s) failed: %m\n", mode_name[mi]);
				return 1;
			}
		}

		/* ── subscriber, real second process ── */
		fflush(stdout);   /* or the child inherits and re-emits pending output */
		child = fork();
		if (child == 0) {
			struct rose_topic_info ti;
			uint64_t *lat = calloc(frames, sizeof(uint64_t));
			unsigned got = 0, spins = 0;
			int efd;

			close(vfd);
			if (part_open(&sub, "v4l2bench_sub") != 0) _exit(1);
			efd = eventfd(0, EFD_NONBLOCK);
			memset(&ti, 0, sizeof(ti));
			strncpy(ti.topic_name, tname, ROSE_TOPIC_NAME_MAX - 1);
			ti.node_id = sub.node_id;
			ti.qos.history = ROSE_HISTORY_KEEP_LAST;
			ti.qos.depth = NBUF;
			ti.eventfd = efd;
			if (ioctl(sub.fd, ROSE_SUBSCRIBE, &ti) != 0) { perror("SUBSCRIBE"); _exit(1); }
			if (write(pipefd[1], "r", 1) != 1) _exit(1);

			/* Bounded: a frame the publisher overwrote before we took it is
			 * lost by design (KEEP_LAST), so waiting for exactly `frames`
			 * would hang. Give up after a long silence instead. */
			while (got < frames && spins < 2000000) {
				struct rose_p2_take tk;
				memset(&tk, 0, sizeof(tk));
				tk.topic_id = ti.topic_id;
				tk.sub_id = ti.sub_id;
				if (ioctl(sub.fd, ROSE_TAKE_P2, &tk) != 0 || !tk.taken) {
					spins++;
					continue;
				}
				spins = 0;
				map_peer(&sub, tk.src_node_id);
				{
					const uint8_t *p = (const uint8_t *)(uintptr_t)tk.vaddr;
					uint64_t t = now_ns(), stamp;
					volatile uint8_t sink = p[0] ^ p[tk.msg_size - 1];
					(void)sink;
					memcpy(&stamp, p, sizeof(stamp));
					if (stamp && t > stamp && (t - stamp) < 5000000000ull)
						lat[got++] = t - stamp;
				}
				{
					struct rose_p2_return rt;
					memset(&rt, 0, sizeof(rt));
					rt.src_node_id = tk.src_node_id;
					rt.slot_id = tk.slot_id;
					ioctl(sub.fd, ROSE_RETURN_SLOT_P2, &rt);
				}
			}
			stats(mode_name[mi], "e2e", lat, got);
			fflush(stdout);   /* _exit() does NOT flush stdio -- the child's
					   * report was being written into a buffer and
					   * then discarded, which is why every e2e line
					   * was missing while pub lines printed fine. */
			_exit(0);
		}
		{ char c; if (read(pipefd[0], &c, 1) != 1) return 1; }

		if (ioctl(vfd, VIDIOC_STREAMON, &type) != 0) { perror("STREAMON"); return 1; }

		uint64_t *pubcost = calloc(frames, sizeof(uint64_t));
		unsigned n = 0;
		while (n < frames) {
			struct v4l2_buffer buf;
			uint64_t t0, t1;
			int idx;

			memset(&buf, 0, sizeof(buf));
			buf.type = type;
			buf.memory = rb.memory;
			if (ioctl(vfd, VIDIOC_DQBUF, &buf) != 0) {
				if (errno == EAGAIN || errno == EINTR) continue;
				perror("DQBUF"); return 1;
			}
			idx = buf.index;
			t0 = now_ns();                     /* frame ready in userspace */

			if (mi == M_MMAP) {
				uint8_t *dst = pub.base + slot[idx].payload_off;
				memcpy(drvmap[idx], &t0, sizeof(t0));
				memcpy(dst, drvmap[idx], frame_size);   /* THE copy */
			} else {
				/* The driver already wrote the frame into this slot. Only the
				 * stamp is written, and it lands in topic memory directly. */
				memcpy(pub.base + slot[idx].payload_off, &t0, sizeof(t0));
			}
			{
				struct rose_p2_publish pm;
				memset(&pm, 0, sizeof(pm));
				pm.node_id = pub.node_id;
				pm.topic_id = topic;
				pm.slot_id = slot[idx].slot_id;
				pm.msg_size = frame_size;
				if (ioctl(pub.fd, ROSE_PUBLISH_P2, &pm) != 0) {
					perror("PUBLISH"); return 1;
				}
			}
			t1 = now_ns();
			pubcost[n++] = t1 - t0;

			if (ioctl(vfd, VIDIOC_QBUF, &buf) != 0) { perror("QBUF"); return 1; }
		}
		stats(mode_name[mi], "pub", pubcost, n);
		free(pubcost);

		ioctl(vfd, VIDIOC_STREAMOFF, &type);
		waitpid(child, NULL, 0);
		if (mi == M_DMABUF) {
			for (int i = 0; i < NBUF; i++) close(dmafd[i]);
		} else {
			for (int i = 0; i < NBUF; i++) munmap(drvmap[i], frame_size);
		}
		close(vfd);
		close(pub.fd);
		printf("\n");
	}
	return 0;
}
