// SPDX-License-Identifier: Apache-2.0
/*
 * bench_dmabuf.c — what does dma-buf import actually save?
 *
 * Design item 5 was implemented and gated (test_dmabuf.c) but never measured.
 * It is the one capability that follows from being IN the kernel rather than in a
 * library over shared memory: a userspace transport maps a publisher's heap, so it
 * does not own the pages and cannot lend them to a device or accept a device's
 * pages as topic memory. ROSE owns the arena, so it can do both.
 *
 * The claim to test is narrow and mechanical: when a device already owns the
 * frame, ROSE can publish it without copying, where every other transport must
 * copy it into its own memory first. So three publish paths, same everything else:
 *
 *   copy      device buffer -> memcpy -> arena slot -> publish
 *             (what a DDS/iceoryx/agnocast publisher must do: the transport's
 *              memory is not the device's memory)
 *   import    IMPORT_DMABUF(device fd) -> publish the imported slot
 *             (naive: one import per frame)
 *   reuse     import ONCE, publish the same imported slot every frame
 *             (what a real V4L2 pipeline does -- a small pool of buffers is
 *              imported at setup and cycled)
 *
 * udmabuf stands in for the device. It is a real foreign dma-buf exporter -- the
 * pages come from a memfd, not from the arena -- so the import path is exercised
 * for real. What it does NOT reproduce is a device writing over PCIe while the CPU
 * is idle; here the "DMA" is a memset by this thread, and its cost is excluded
 * from the timings by stamping after it completes.
 *
 * Latency is measured from FRAME READY (the device has finished writing) to the
 * subscriber having the bytes, because that is the interval the copy sits in. The
 * timestamp is written into the first 8 bytes of the device buffer before the
 * publish path runs, so both paths carry it: in `copy` it is copied along with
 * everything else, in `import`/`reuse` the subscriber reads the device's own page.
 *
 * Usage: bench_dmabuf [frames] [size_mb]
 */
#define _GNU_SOURCE
#include <fcntl.h>
#include <linux/udmabuf.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <sys/eventfd.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "rose_ioctl.h"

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
	if (got == MAP_FAILED) return (uint8_t *)want;    /* already mapped */
	return got;
}

/* ── the stand-in device ──────────────────────────────────────────────────── */
struct device {
	int dmabuf_fd;
	uint8_t *map;
	size_t size;
};

static int device_open(struct device *d, size_t size)
{
	int ufd = open("/dev/udmabuf", O_RDWR);
	struct udmabuf_create uc;
	int mfd;

	if (ufd < 0) { perror("open /dev/udmabuf"); return -1; }
	mfd = memfd_create("rose_dev_buf", MFD_ALLOW_SEALING);
	if (mfd < 0) { perror("memfd_create"); return -1; }
	if (ftruncate(mfd, size) != 0) { perror("ftruncate"); return -1; }
	if (fcntl(mfd, F_ADD_SEALS, F_SEAL_SHRINK) != 0) { perror("F_ADD_SEALS"); return -1; }
	memset(&uc, 0, sizeof(uc));
	uc.memfd = (uint32_t)mfd;
	uc.size = size;
	d->dmabuf_fd = ioctl(ufd, UDMABUF_CREATE, &uc);
	close(ufd);
	if (d->dmabuf_fd < 0) { perror("UDMABUF_CREATE"); return -1; }
	d->map = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, d->dmabuf_fd, 0);
	if (d->map == MAP_FAILED) { perror("mmap device dma-buf"); return -1; }
	d->size = size;
	return 0;
}

/* "DMA": the device fills its own buffer. Timed separately and excluded, since a
 * real device does this without the CPU. */
static void device_capture(struct device *d, uint8_t frame)
{
	memset(d->map, frame, d->size);
}

enum path { P_COPY, P_IMPORT, P_REUSE };
static const char *path_name[] = { "copy", "import", "reuse" };

int main(int argc, char **argv)
{
	const unsigned frames = argc > 1 ? (unsigned)atoi(argv[1]) : 300;
	const size_t size = (argc > 2 ? (size_t)atoi(argv[2]) : 1) << 20;
	int pipefd[2];

	printf("bench_dmabuf: %u frames of %zu MB\n\n", frames, size >> 20);
	if (pipe(pipefd) != 0) { perror("pipe"); return 1; }

	for (int pi = 0; pi <= P_REUSE; pi++) {
		struct part pub, sub;
		struct device dev;
		struct rose_p2_alloc slot;
		struct rose_p2_dmabuf im;
		int topic = -1, sub_topic = -1, sub_id = -1, efd = -1;
		char tname[64];
		pid_t child;

		snprintf(tname, sizeof(tname), "/dmabench%d", pi);

		if (part_open(&pub, "dmabench_pub") != 0) return 1;
		{
			struct rose_topic_info ti;
			memset(&ti, 0, sizeof(ti));
			strncpy(ti.topic_name, tname, ROSE_TOPIC_NAME_MAX - 1);
			ti.node_id = pub.node_id;
			ti.qos.history = ROSE_HISTORY_KEEP_LAST;
			ti.qos.depth = 4;
			if (ioctl(pub.fd, ROSE_CREATE_TOPIC, &ti) != 0) {
				perror("CREATE_TOPIC"); return 1;
			}
			topic = ti.topic_id;
		}
		if (device_open(&dev, size) != 0) return 1;

		/* Subscriber in a real second process: a same-process reader would map
		 * the band already and hide the peer-mapping cost. */
		fflush(stdout);   /* or the child inherits and re-emits pending output */
		child = fork();
		if (child == 0) {
			struct rose_topic_info ti;
			uint64_t *lat = calloc(frames, sizeof(uint64_t));
			unsigned got = 0;
			uint8_t *peer = NULL;

			if (part_open(&sub, "dmabench_sub") != 0) _exit(1);
			efd = eventfd(0, EFD_NONBLOCK);
			memset(&ti, 0, sizeof(ti));
			strncpy(ti.topic_name, tname, ROSE_TOPIC_NAME_MAX - 1);
			ti.node_id = sub.node_id;
			ti.qos.history = ROSE_HISTORY_KEEP_LAST;
			ti.qos.depth = 4;
			ti.eventfd = efd;
			if (ioctl(sub.fd, ROSE_SUBSCRIBE, &ti) != 0) { perror("SUBSCRIBE"); _exit(1); }
			sub_topic = ti.topic_id;
			sub_id = ti.sub_id;
			write(pipefd[1], "r", 1);      /* subscription is live */

			while (got < frames) {
				struct rose_p2_take tk;
				uint64_t t;
				memset(&tk, 0, sizeof(tk));
				tk.topic_id = sub_topic;
				tk.sub_id = sub_id;
				if (ioctl(sub.fd, ROSE_TAKE_P2, &tk) != 0 || !tk.taken) {
					continue;      /* spin: the publish rate is the test */
				}
				if (!peer) peer = map_peer(&sub, tk.src_node_id);
				t = now_ns();
				{
					/* Touch both ends so the mapping is really faulted
					 * in; reading only the header would let a lazy
					 * mapping hide behind the timestamp. */
					const uint8_t *p = (const uint8_t *)(uintptr_t)tk.vaddr;
					volatile uint8_t sink = p[0] ^ p[size - 1];
					(void)sink;
					uint64_t stamp;
					memcpy(&stamp, p, sizeof(stamp));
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
			qsort(lat, got, sizeof(uint64_t), cmp_u64);
			printf("  %-7s e2e  p50=%7.1f us  p99=%7.1f us  (n=%u)\n",
			       path_name[pi], lat[got / 2] / 1000.0,
			       lat[(got * 99) / 100] / 1000.0, got);
			fflush(stdout);   /* _exit() does NOT flush stdio -- the child's
					   * report was being written into a buffer and
					   * then discarded, which is why every e2e line
					   * was missing while pub lines printed fine. */
			_exit(0);
		}

		{ char c; read(pipefd[0], &c, 1); }

		/* Publish loop. Only the publish-side path differs. */
		uint64_t *pubcost = calloc(frames, sizeof(uint64_t));
		int imported_once = 0;
		for (unsigned f = 0; f < frames; f++) {
			uint64_t t0, t1;
			uint32_t slot_id;
			uint64_t off;

			device_capture(&dev, (uint8_t)(f & 0xFF));
			t0 = now_ns();                      /* frame ready */
			memcpy(dev.map, &t0, sizeof(t0));   /* stamp inside the frame */

			if (pi == P_COPY) {
				memset(&slot, 0, sizeof(slot));
				slot.node_id = pub.node_id;
				slot.size = size;
				if (ioctl(pub.fd, ROSE_ALLOC_SLOT_P2, &slot) != 0) {
					perror("ALLOC"); return 1;
				}
				memcpy(pub.base + slot.payload_off, dev.map, size);
				slot_id = slot.slot_id;
				off = slot.payload_off;
			} else {
				if (pi == P_IMPORT || !imported_once) {
					memset(&im, 0, sizeof(im));
					im.node_id = pub.node_id;
					im.fd = dev.dmabuf_fd;
					im.size = size;
					if (ioctl(pub.fd, ROSE_IMPORT_DMABUF, &im) != 0) {
						perror("IMPORT_DMABUF"); return 1;
					}
					imported_once = 1;
				}
				slot_id = im.slot_id;
				off = im.payload_off;
			}
			(void)off;
			{
				struct rose_p2_publish pm;
				memset(&pm, 0, sizeof(pm));
				pm.node_id = pub.node_id;
				pm.topic_id = topic;
				pm.slot_id = slot_id;
				pm.msg_size = size;
				if (ioctl(pub.fd, ROSE_PUBLISH_P2, &pm) != 0) {
					perror("PUBLISH"); return 1;
				}
			}
			t1 = now_ns();
			pubcost[f] = t1 - t0;

			/* An imported slot re-published every frame in P_IMPORT must be
			 * released, or each import leaks a slot. P_REUSE keeps it. */
			if (pi == P_IMPORT) {
				struct rose_p2_free fr;
				memset(&fr, 0, sizeof(fr));
				fr.node_id = pub.node_id;
				fr.payload_off = im.payload_off;
				ioctl(pub.fd, ROSE_FREE_SLOT, &fr);
			}
		}
		qsort(pubcost, frames, sizeof(uint64_t), cmp_u64);
		printf("  %-7s pub  p50=%7.1f us  p99=%7.1f us\n",
		       path_name[pi], pubcost[frames / 2] / 1000.0,
		       pubcost[(frames * 99) / 100] / 1000.0);
		free(pubcost);

		waitpid(child, NULL, 0);
		munmap(dev.map, dev.size);
		close(dev.dmabuf_fd);
		close(pub.fd);
		printf("\n");
	}
	return 0;
}
