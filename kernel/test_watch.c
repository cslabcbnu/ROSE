// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* ROSE_SLOT_WATCH: the eventfd fires exactly when the slot is reclaimed - not
 * at publish, not at take, but when the last reader has returned it; a FREE
 * slot cannot be watched, a slot has one watcher, and tearing the owner's fd
 * down wakes a waiter. Build with `make tests`, run with sudo. */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include "rose_ioctl.h"

static int fails;
#define CHECK(cond, msg) do { if (cond) printf("  [PASS] %s\n", msg); \
	else { printf("  [FAIL] %s (errno=%d %s)\n", msg, errno, strerror(errno)); fails++; } } while (0)

static int fired(int efd, int ms)
{
	struct pollfd p = { efd, POLLIN, 0 };
	uint64_t v;
	int r = poll(&p, 1, ms);

	if (r > 0)
		(void)!read(efd, &v, sizeof(v));
	return r > 0;
}

static int watch(int fd, int node, __u32 slot, int efd)
{
	struct rose_slot_watch w = { (__u32)node, slot, efd, 0 };

	return ioctl(fd, ROSE_SLOT_WATCH, &w);
}

int main(void)
{
	int pub = open("/dev/rose", O_RDWR), sub = open("/dev/rose", O_RDWR);
	struct rose_node_info ni;
	struct rose_topic_info ti, si;
	struct rose_p2_alloc a;
	struct rose_p2_publish pm;
	struct rose_p2_take tk;
	struct rose_p2_map_node mn;
	int efd, efd2, r;

	if (pub < 0 || sub < 0) { perror("open /dev/rose"); return 1; }
	memset(&ni, 0, sizeof(ni)); strcpy(ni.name, "watch_test");
	if (ioctl(pub, ROSE_CREATE_NODE, &ni)) { perror("CREATE_NODE"); return 1; }
	memset(&mn, 0, sizeof(mn)); mn.node_id = ni.node_id;
	if (ioctl(pub, ROSE_MAP_NODE, &mn)) { perror("MAP_NODE"); return 1; }
	if (mmap((void *)(uintptr_t)mn.vaddr, mn.size, PROT_READ | PROT_WRITE,
		 MAP_SHARED | MAP_FIXED_NOREPLACE, pub, (off_t)ni.node_id * getpagesize()) == MAP_FAILED) {
		perror("mmap"); return 1;
	}
	memset(&ti, 0, sizeof(ti));
	strcpy(ti.topic_name, "/watch_test"); ti.node_id = ni.node_id; ti.eventfd = -1;
	ti.qos.history = ROSE_HISTORY_KEEP_LAST; ti.qos.depth = 4;
	if (ioctl(pub, ROSE_CREATE_TOPIC, &ti)) { perror("CREATE_TOPIC"); return 1; }
	si = ti;
	if (ioctl(sub, ROSE_SUBSCRIBE, &si)) { perror("SUBSCRIBE"); return 1; }

	printf("A. the watch fires when the last reader returns the slot\n");
	memset(&a, 0, sizeof(a)); a.node_id = ni.node_id; a.size = 4096;
	if (ioctl(pub, ROSE_ALLOC_SLOT_P2, &a)) { perror("ALLOC"); return 1; }
	efd = eventfd(0, EFD_NONBLOCK);
	CHECK(watch(pub, ni.node_id, a.slot_id, efd) == 0, "arm a watch on a BORROWED slot");
	memset(&pm, 0, sizeof(pm));
	pm.slot_id = a.slot_id; pm.topic_id = ti.topic_id; pm.node_id = ni.node_id;
	pm.msg_size = 64; pm.flags = ROSE_P2_PUB_RELEASE;
	CHECK(ioctl(pub, ROSE_PUBLISH_P2, &pm) == 0, "publish and release ownership");
	CHECK(!fired(efd, 50), "not fired at publish: a subscriber has not read it");
	memset(&tk, 0, sizeof(tk)); tk.topic_id = ti.topic_id; tk.sub_id = si.sub_id;
	CHECK(ioctl(sub, ROSE_TAKE_P2, &tk) == 0 && tk.taken, "subscriber takes it");
	CHECK(!fired(efd, 50), "not fired while the reader holds it");
	{
		struct rose_p2_return rt = { tk.src_node_id, tk.slot_id };
		ioctl(sub, ROSE_RETURN_SLOT_P2, &rt);
	}
	CHECK(fired(efd, 500), "fired when the reader returned it");
	CHECK(!fired(efd, 50), "fired exactly once");

	printf("B. limits\n");
	errno = 0; r = watch(pub, ni.node_id, a.slot_id, efd);
	CHECK(r < 0 && errno == ENOENT, "a FREE slot cannot be watched (ENOENT)");
	memset(&a, 0, sizeof(a)); a.node_id = ni.node_id; a.size = 4096;
	if (ioctl(pub, ROSE_ALLOC_SLOT_P2, &a)) { perror("ALLOC"); return 1; }
	CHECK(watch(pub, ni.node_id, a.slot_id, efd) == 0, "arm again on a fresh slot");
	efd2 = eventfd(0, EFD_NONBLOCK);
	errno = 0; r = watch(pub, ni.node_id, a.slot_id, efd2);
	CHECK(r < 0 && errno == EBUSY, "a second watcher is EBUSY");
	errno = 0; r = watch(sub, ni.node_id, a.slot_id, efd2);
	CHECK(r < 0 && errno == ENODEV, "a non-owner cannot arm a watch");
	{
		struct rose_p2_free fr = { .node_id = (__u32)ni.node_id, .payload_off = a.payload_off };
		ioctl(pub, ROSE_FREE_SLOT, &fr);
	}
	CHECK(fired(efd, 500), "a plain FREE_SLOT with no readers fires immediately");

	printf("C. the owner's fd going away wakes a waiter\n");
	{
		int owner = open("/dev/rose", O_RDWR);
		struct rose_node_info n2;
		struct rose_p2_map_node m2;
		struct rose_p2_alloc a2;
		int efd3 = eventfd(0, EFD_NONBLOCK);

		memset(&n2, 0, sizeof(n2)); strcpy(n2.name, "watch_test_2");
		if (ioctl(owner, ROSE_CREATE_NODE, &n2)) { perror("CREATE_NODE"); return 1; }
		memset(&m2, 0, sizeof(m2)); m2.node_id = n2.node_id;
		if (ioctl(owner, ROSE_MAP_NODE, &m2)) { perror("MAP_NODE"); return 1; }
		memset(&a2, 0, sizeof(a2)); a2.node_id = n2.node_id; a2.size = 4096;
		if (ioctl(owner, ROSE_ALLOC_SLOT_P2, &a2)) { perror("ALLOC"); return 1; }
		CHECK(watch(owner, n2.node_id, a2.slot_id, efd3) == 0, "arm on a slot of a second node");
		close(owner);
		CHECK(fired(efd3, 500), "fired when the owner's fd closed and the arena went away");
		close(efd3);
	}

	close(efd); close(efd2); close(sub); close(pub);
	printf("summary: fail=%d\n", fails);
	return fails ? 1 : 0;
}
