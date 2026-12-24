// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* ROSE_DMABUF_READER: a subscriber exports a message it has taken as a
 * read-only dma-buf, the bytes match what the publisher wrote, the pin keeps
 * the pages alive after the reader returns the slot until the fd closes, and
 * an fd without a subscription is refused. Build with `make tests`, run with
 * sudo. */
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include "rose_ioctl.h"

#define PAYLOAD 8192u

static int fails;
#define CHECK(cond, msg) do { if (cond) printf("  [PASS] %s\n", msg); \
	else { printf("  [FAIL] %s (errno=%d %s)\n", msg, errno, strerror(errno)); fails++; } } while (0)

static int map_band(int fd, int node_id)
{
	struct rose_p2_map_node mn = { (__u32)node_id, 0, 0, 0 };

	if (ioctl(fd, ROSE_MAP_NODE, &mn)) { perror("MAP_NODE"); return -1; }
	if (mmap((void *)(uintptr_t)mn.vaddr, mn.size, PROT_READ | PROT_WRITE,
		 MAP_SHARED | MAP_FIXED_NOREPLACE, fd,
		 (off_t)node_id * getpagesize()) == MAP_FAILED && errno != EEXIST) {
		perror("mmap");   /* EEXIST: this process already maps the band */
		return -1;
	}
	return 0;
}

int main(void)
{
	int pub = open("/dev/rose", O_RDWR), sub = open("/dev/rose", O_RDWR),
	    other = open("/dev/rose", O_RDWR);
	struct rose_node_info ni;
	struct rose_topic_info ti, si;
	struct rose_p2_alloc a;
	struct rose_p2_publish pm;
	struct rose_p2_take tk;
	struct rose_p2_dmabuf ex;
	struct rose_p2_slot_info sinfo;
	uint8_t *slot, *view;
	int r, dfd;
	unsigned i;

	if (pub < 0 || sub < 0 || other < 0) { perror("open /dev/rose"); return 1; }
	memset(&ni, 0, sizeof(ni)); strcpy(ni.name, "reader_export_pub");
	if (ioctl(pub, ROSE_CREATE_NODE, &ni)) { perror("CREATE_NODE"); return 1; }
	if (map_band(pub, ni.node_id)) return 1;

	memset(&ti, 0, sizeof(ti));
	strcpy(ti.topic_name, "/reader_export"); ti.node_id = ni.node_id; ti.eventfd = -1;
	ti.qos.history = ROSE_HISTORY_KEEP_LAST; ti.qos.depth = 4;
	if (ioctl(pub, ROSE_CREATE_TOPIC, &ti)) { perror("CREATE_TOPIC"); return 1; }
	si = ti;
	if (ioctl(sub, ROSE_SUBSCRIBE, &si)) { perror("SUBSCRIBE"); return 1; }

	/* publisher fills a slot and publishes it, releasing its ownership */
	memset(&a, 0, sizeof(a)); a.node_id = ni.node_id; a.size = PAYLOAD;
	if (ioctl(pub, ROSE_ALLOC_SLOT_P2, &a)) { perror("ALLOC"); return 1; }
	slot = (uint8_t *)(uintptr_t)(ROSE_NODE_BASE_VADDR(ni.node_id) + a.payload_off);
	for (i = 0; i < PAYLOAD; i++)
		slot[i] = (uint8_t)((i * 7 + 3) & 0xFF);
	memset(&pm, 0, sizeof(pm));
	pm.slot_id = a.slot_id; pm.topic_id = ti.topic_id; pm.node_id = ni.node_id;
	pm.msg_size = PAYLOAD; pm.flags = ROSE_P2_PUB_RELEASE;
	if (ioctl(pub, ROSE_PUBLISH_P2, &pm)) { perror("PUBLISH"); return 1; }

	/* subscriber takes it (it maps the band lazily; the test maps explicitly) */
	if (map_band(sub, ni.node_id)) return 1;
	memset(&tk, 0, sizeof(tk)); tk.topic_id = ti.topic_id; tk.sub_id = si.sub_id;
	if (ioctl(sub, ROSE_TAKE_P2, &tk) || !tk.taken) { perror("TAKE"); return 1; }

	printf("A. the subscriber exports the taken payload and a device sees the bytes\n");
	memset(&ex, 0, sizeof(ex));
	ex.node_id = tk.src_node_id; ex.slot_id = tk.slot_id;
	ex.flags = ROSE_DMABUF_SUBRANGE | ROSE_DMABUF_READER;
	ex.payload_off = tk.vaddr - ROSE_NODE_BASE_VADDR(tk.src_node_id);
	ex.size = PAYLOAD;
	r = ioctl(sub, ROSE_EXPORT_DMABUF, &ex);
	CHECK(r == 0 && ex.fd >= 0, "READER export by a subscriber");
	CHECK(r == 0 && ex.slot_id == tk.slot_id, "the pinned slot is the payload's slot");
	dfd = ex.fd;
	view = mmap(NULL, PAYLOAD, PROT_READ, MAP_SHARED, dfd, 0);
	CHECK(view != MAP_FAILED, "dma-buf fd maps read-only");
	if (view != MAP_FAILED) {
		for (i = 0; i < PAYLOAD; i++)
			if (view[i] != (uint8_t)((i * 7 + 3) & 0xFF)) break;
		CHECK(i == PAYLOAD, "bytes through the dma-buf equal what the publisher wrote");
		munmap(view, PAYLOAD);
	}
	view = mmap(NULL, PAYLOAD, PROT_READ | PROT_WRITE, MAP_SHARED, dfd, 0);
	CHECK(view == MAP_FAILED, "a writable mapping of a reader export is refused");
	if (view != MAP_FAILED) munmap(view, PAYLOAD);

	printf("B. the pin outlives the reader's return, and ends with the fd\n");
	{
		struct rose_p2_return rt = { tk.src_node_id, tk.slot_id };
		ioctl(sub, ROSE_RETURN_SLOT_P2, &rt);
	}
	memset(&sinfo, 0, sizeof(sinfo)); sinfo.node_id = ni.node_id; sinfo.payload_off = a.payload_off;
	r = ioctl(pub, ROSE_SLOT_INFO, &sinfo);
	CHECK(r == 0 && sinfo.state != ROSE_S_FREE, "slot still held while the device fd is open");
	close(dfd);
	memset(&sinfo, 0, sizeof(sinfo)); sinfo.node_id = ni.node_id; sinfo.payload_off = a.payload_off;
	errno = 0; r = ioctl(pub, ROSE_SLOT_INFO, &sinfo);
	CHECK((r < 0 && errno == ENOENT) || (r == 0 && sinfo.state == ROSE_S_FREE),
	      "slot reclaimed once the device fd closed");

	printf("C. refusals\n");
	/* a fresh message, so there is something live to refuse against */
	memset(&a, 0, sizeof(a)); a.node_id = ni.node_id; a.size = PAYLOAD;
	if (ioctl(pub, ROSE_ALLOC_SLOT_P2, &a)) { perror("ALLOC"); return 1; }
	memset(&pm, 0, sizeof(pm));
	pm.slot_id = a.slot_id; pm.topic_id = ti.topic_id; pm.node_id = ni.node_id;
	pm.msg_size = PAYLOAD; pm.flags = ROSE_P2_PUB_RELEASE;
	if (ioctl(pub, ROSE_PUBLISH_P2, &pm)) { perror("PUBLISH"); return 1; }
	memset(&tk, 0, sizeof(tk)); tk.topic_id = ti.topic_id; tk.sub_id = si.sub_id;
	if (ioctl(sub, ROSE_TAKE_P2, &tk) || !tk.taken) { perror("TAKE"); return 1; }

	memset(&ex, 0, sizeof(ex));
	ex.node_id = tk.src_node_id; ex.slot_id = tk.slot_id;
	ex.flags = ROSE_DMABUF_SUBRANGE | ROSE_DMABUF_READER;
	ex.payload_off = tk.vaddr - ROSE_NODE_BASE_VADDR(tk.src_node_id); ex.size = PAYLOAD;
	errno = 0; r = ioctl(other, ROSE_EXPORT_DMABUF, &ex);
	CHECK(r < 0 && errno == EPERM, "an fd without a subscription is EPERM");
	ex.flags = ROSE_DMABUF_READER;
	errno = 0; r = ioctl(sub, ROSE_EXPORT_DMABUF, &ex);
	CHECK(r < 0 && errno == EINVAL, "READER without SUBRANGE is EINVAL");
	ex.flags = ROSE_DMABUF_SUBRANGE | ROSE_DMABUF_READER;
	ex.payload_off += 0x10000000;   /* not a payload address */
	errno = 0; r = ioctl(sub, ROSE_EXPORT_DMABUF, &ex);
	CHECK(r < 0 && errno == EINVAL, "an address that is not the message's payload is EINVAL");
	{
		struct rose_p2_return rt = { tk.src_node_id, tk.slot_id };
		ioctl(sub, ROSE_RETURN_SLOT_P2, &rt);
	}

	close(other); close(sub); close(pub);
	printf("summary: fail=%d\n", fails);
	return fails ? 1 : 0;
}
