// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* ROSE_PUBLISH_FENCED against sw_sync fences (debugfs, CONFIG_SW_SYNC): a
 * publish behind an unsignalled fence is deferred and lands the moment the
 * fence signals; an already-signalled fence publishes immediately; a fence
 * that never signals drops the publish at the timeout and releases the slot.
 * Build with `make tests`, run with sudo (needs /sys/kernel/debug mounted). */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include "rose_ioctl.h"

/* drivers/dma-buf/sync_debug.h - not a UAPI header, so spelled out here. */
struct sw_sync_create_fence_data {
	__u32 value;
	char  name[32];
	__s32 fence;
};
#define SW_SYNC_IOC_MAGIC        'W'
#define SW_SYNC_IOC_CREATE_FENCE _IOWR(SW_SYNC_IOC_MAGIC, 0, struct sw_sync_create_fence_data)
#define SW_SYNC_IOC_INC          _IOW(SW_SYNC_IOC_MAGIC, 1, __u32)

static int fails;
#define CHECK(cond, msg) do { if (cond) printf("  [PASS] %s\n", msg); \
	else { printf("  [FAIL] %s (errno=%d %s)\n", msg, errno, strerror(errno)); fails++; } } while (0)

static int fd, node_id, topic_id, sub_id, efd, timeline;
static __u32 timeline_value;
static __u32 last_seq;   /* topic labels persist across runs, so sequences do too */

static int make_fence(__u32 value)
{
	struct sw_sync_create_fence_data d;

	memset(&d, 0, sizeof(d));
	d.value = value;
	strcpy(d.name, "rose_test");
	if (ioctl(timeline, SW_SYNC_IOC_CREATE_FENCE, &d) != 0) { perror("SW_SYNC_IOC_CREATE_FENCE"); return -1; }
	return d.fence;
}

static int alloc_slot(struct rose_p2_alloc *a)
{
	memset(a, 0, sizeof(*a));
	a->node_id = node_id;
	a->size = 4096;
	if (ioctl(fd, ROSE_ALLOC_SLOT_P2, a) != 0) { perror("ALLOC_SLOT_P2"); return -1; }
	return 0;
}

static void fill_pub(struct rose_p2_publish *p, const struct rose_p2_alloc *a)
{
	memset(p, 0, sizeof(*p));
	p->slot_id  = a->slot_id;
	p->topic_id = topic_id;
	p->node_id  = node_id;
	p->msg_size = 64;
	p->flags    = ROSE_P2_PUB_RELEASE;
}

static int take(struct rose_p2_take *tk)
{
	memset(tk, 0, sizeof(*tk));
	tk->topic_id = topic_id;
	tk->sub_id = sub_id;
	return ioctl(fd, ROSE_TAKE_P2, tk);
}

static void return_slot(const struct rose_p2_take *tk)
{
	struct rose_p2_return r = { tk->src_node_id, tk->slot_id };

	ioctl(fd, ROSE_RETURN_SLOT_P2, &r);
}

/* Wait up to ms for the subscriber eventfd, then drain it. */
static int wakeup_within(int ms)
{
	struct pollfd pfd = { efd, POLLIN, 0 };
	uint64_t v;
	int r = poll(&pfd, 1, ms);

	if (r > 0)
		(void)!read(efd, &v, sizeof(v));
	return r > 0;
}

static __u32 slot_state(const struct rose_p2_alloc *a)
{
	struct rose_p2_slot_info si;

	memset(&si, 0, sizeof(si));
	si.node_id = node_id;
	si.payload_off = a->payload_off;
	if (ioctl(fd, ROSE_SLOT_INFO, &si) != 0)
		return 0xffffffffu;
	return si.state;
}

int main(void)
{
	struct rose_node_info ni;
	struct rose_topic_info ti;
	struct rose_p2_alloc a;
	struct rose_p2_publish_fenced pf;
	struct rose_p2_take tk;
	struct rose_query q;
	int fence, r;

	timeline = open("/sys/kernel/debug/sync/sw_sync", O_RDWR);
	if (timeline < 0) { printf("  [SKIP] sw_sync not available: %s\n", strerror(errno)); return 0; }
	fd = open("/dev/rose", O_RDWR);
	if (fd < 0) { perror("open /dev/rose"); return 1; }
	memset(&q, 0, sizeof(q));
	CHECK(ioctl(fd, ROSE_QUERY, &q) == 0 && (q.features & ROSE_FEAT_FENCED_PUBLISH),
	      "module reports ROSE_FEAT_FENCED_PUBLISH");

	memset(&ni, 0, sizeof(ni)); strcpy(ni.name, "fence_test");
	if (ioctl(fd, ROSE_CREATE_NODE, &ni)) { perror("CREATE_NODE"); return 1; }
	node_id = ni.node_id;
	efd = eventfd(0, EFD_NONBLOCK);
	memset(&ti, 0, sizeof(ti));
	strcpy(ti.topic_name, "/fence_test"); ti.node_id = node_id;
	ti.qos.history = ROSE_HISTORY_KEEP_LAST; ti.qos.depth = 8; ti.eventfd = efd;
	if (ioctl(fd, ROSE_SUBSCRIBE, &ti)) { perror("SUBSCRIBE"); return 1; }
	topic_id = ti.topic_id; sub_id = ti.sub_id;
	ti.eventfd = -1;
	if (ioctl(fd, ROSE_CREATE_TOPIC, &ti)) { perror("CREATE_TOPIC"); return 1; }
	/* The arena must be mapped before a slot can be borrowed from it. */
	{
		struct rose_p2_map_node mn = { (__u32)node_id, 0, 0, 0 };
		if (ioctl(fd, ROSE_MAP_NODE, &mn)) { perror("MAP_NODE"); return 1; }
		if (mmap((void *)(uintptr_t)mn.vaddr, mn.size, PROT_READ | PROT_WRITE,
			 MAP_SHARED | MAP_FIXED_NOREPLACE, fd,
			 (off_t)node_id * getpagesize()) == MAP_FAILED) { perror("mmap"); return 1; }
	}

	printf("A. publish behind an unsignalled fence is deferred until it signals\n");
	if (alloc_slot(&a)) return 1;
	fence = make_fence(++timeline_value);
	memset(&pf, 0, sizeof(pf)); fill_pub(&pf.pub, &a); pf.fence_fd = fence;
	r = ioctl(fd, ROSE_PUBLISH_FENCED, &pf);
	CHECK(r == 0 && pf.deferred == 1 && pf.pub.seq == 0, "PUBLISH_FENCED accepted and deferred");
	close(fence);
	CHECK(take(&tk) == 0 && !tk.taken, "nothing to take while the fence is pending");
	CHECK(!wakeup_within(100), "no subscriber wakeup while the fence is pending");
	CHECK(ioctl(timeline, SW_SYNC_IOC_INC, &(__u32){1}) == 0, "signal the fence");
	CHECK(wakeup_within(2000), "subscriber woken after the fence signalled");
	CHECK(take(&tk) == 0 && tk.taken && tk.slot_id == a.slot_id, "the deferred publish landed");
	last_seq = tk.seq;
	if (tk.taken) return_slot(&tk);

	printf("B. an already-signalled fence publishes immediately\n");
	if (alloc_slot(&a)) return 1;
	fence = make_fence(timeline_value);   /* timeline already at this value */
	memset(&pf, 0, sizeof(pf)); fill_pub(&pf.pub, &a); pf.fence_fd = fence;
	r = ioctl(fd, ROSE_PUBLISH_FENCED, &pf);
	CHECK(r == 0 && pf.deferred == 0 && pf.pub.seq == last_seq + 1, "published now with the next sequence");
	close(fence);
	CHECK(take(&tk) == 0 && tk.taken && tk.seq == last_seq + 1, "taken immediately");
	if (tk.taken) return_slot(&tk);

	printf("C. a fence that never signals drops the publish and releases the slot\n");
	if (alloc_slot(&a)) return 1;
	fence = make_fence(timeline_value + 100);
	memset(&pf, 0, sizeof(pf)); fill_pub(&pf.pub, &a); pf.fence_fd = fence; pf.timeout_ms = 100;
	r = ioctl(fd, ROSE_PUBLISH_FENCED, &pf);
	CHECK(r == 0 && pf.deferred == 1, "deferred with a 100 ms timeout");
	close(fence);
	usleep(400 * 1000);
	CHECK(take(&tk) == 0 && !tk.taken, "nothing was published");
	/* A released slot has no page->slot mapping any more, so SLOT_INFO on its
	 * old offset answers ENOENT; a still-borrowed one answers BORROWED. */
	errno = 0; r = (int)slot_state(&a);
	CHECK((r == -1 && errno == ENOENT) || r == ROSE_S_FREE,
	      "the borrowed slot was released (PUB_RELEASE)");

	printf("D. bad requests fail in the caller's context\n");
	if (alloc_slot(&a)) return 1;
	memset(&pf, 0, sizeof(pf)); fill_pub(&pf.pub, &a); pf.fence_fd = fd;   /* not a sync_file */
	errno = 0; r = ioctl(fd, ROSE_PUBLISH_FENCED, &pf);
	CHECK(r < 0 && errno == EBADF, "an fd that is not a sync_file is EBADF");
	fence = make_fence(timeline_value + 200);
	memset(&pf, 0, sizeof(pf)); fill_pub(&pf.pub, &a); pf.fence_fd = fence; pf.pub.flags |= 0x80;
	errno = 0; r = ioctl(fd, ROSE_PUBLISH_FENCED, &pf);
	CHECK(r < 0 && errno == EINVAL, "an unknown publish flag is EINVAL");
	memset(&pf, 0, sizeof(pf)); fill_pub(&pf.pub, &a); pf.fence_fd = fence; pf.pub.slot_id = a.slot_id + 1000;
	errno = 0; r = ioctl(fd, ROSE_PUBLISH_FENCED, &pf);
	CHECK(r < 0 && (errno == EINVAL), "a slot that is not BORROWED is refused");
	close(fence);
	{
		struct rose_p2_free fr = { .node_id = (__u32)node_id, .payload_off = a.payload_off };
		ioctl(fd, ROSE_FREE_SLOT, &fr);
	}

	close(timeline);
	close(fd);
	printf("summary: fail=%d\n", fails);
	return fails ? 1 : 0;
}
