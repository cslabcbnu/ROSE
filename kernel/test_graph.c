// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* ROSE_GET_TOPICS: lists live topics with type and counts, reports the total
 * even when the caller's array is too small, and reflects publisher and
 * subscriber registrations. Build with `make tests`, run with sudo. */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include "rose_ioctl.h"

static int fails;
#define CHECK(cond, msg) do { if (cond) printf("  [PASS] %s\n", msg); \
	else { printf("  [FAIL] %s (errno=%d %s)\n", msg, errno, strerror(errno)); fails++; } } while (0)

static const struct rose_graph_topic *find(const struct rose_graph_topic *v, __u32 n, const char *name)
{
	for (__u32 i = 0; i < n; i++)
		if (strcmp(v[i].name, name) == 0)
			return &v[i];
	return NULL;
}

int main(void)
{
	int fd = open("/dev/rose", O_RDWR);
	struct rose_node_info ni;
	struct rose_topic_info ti;
	struct rose_get_topics gt;
	struct rose_graph_topic *v;
	const struct rose_graph_topic *g;
	__u32 total;

	if (fd < 0) { perror("open /dev/rose"); return 1; }
	memset(&ni, 0, sizeof(ni)); strcpy(ni.name, "graph_test");
	if (ioctl(fd, ROSE_CREATE_NODE, &ni)) { perror("CREATE_NODE"); return 1; }

	/* one publisher and two subscribers on a typed topic */
	memset(&ti, 0, sizeof(ti));
	strcpy(ti.topic_name, "/graph_test"); strcpy(ti.type_name, "pkg/msg/G");
	ti.node_id = ni.node_id; ti.eventfd = -1; ti.layout_hash = 0x77;
	ti.qos.history = ROSE_HISTORY_KEEP_LAST; ti.qos.depth = 3;
	ti.qos.durability = ROSE_DURABILITY_TRANSIENT_LOCAL;
	if (ioctl(fd, ROSE_CREATE_TOPIC, &ti)) { perror("CREATE_TOPIC"); return 1; }
	if (ioctl(fd, ROSE_SUBSCRIBE, &ti)) { perror("SUBSCRIBE"); return 1; }
	if (ioctl(fd, ROSE_SUBSCRIBE, &ti)) { perror("SUBSCRIBE"); return 1; }

	printf("A. a too-small array still reports the total\n");
	memset(&gt, 0, sizeof(gt));
	gt.entries = 0; gt.capacity = 0;
	CHECK(ioctl(fd, ROSE_GET_TOPICS, &gt) == 0 && gt.count >= 1, "capacity 0 returns the live count");
	total = gt.count;

	printf("B. a large enough array lists every topic\n");
	v = calloc(total + 8, sizeof(*v));
	memset(&gt, 0, sizeof(gt));
	gt.entries = (__u64)(uintptr_t)v; gt.capacity = total + 8;
	CHECK(ioctl(fd, ROSE_GET_TOPICS, &gt) == 0 && gt.count == total, "count is stable across calls");
	g = find(v, gt.count, "/graph_test");
	CHECK(g != NULL, "/graph_test is listed");
	CHECK(g && strcmp(g->type_name, "pkg/msg/G") == 0, "with its type");
	CHECK(g && g->publisher_count == 1 && g->subscriber_count == 2, "with 1 publisher and 2 subscribers");
	CHECK(g && g->durability == ROSE_DURABILITY_TRANSIENT_LOCAL, "with the durability in force");
	CHECK(g && g->topic_id == (__u32)ti.topic_id, "with its topic id");

	printf("C. counts follow unsubscribe\n");
	if (ioctl(fd, ROSE_UNSUBSCRIBE, &ti)) perror("UNSUBSCRIBE");
	memset(&gt, 0, sizeof(gt));
	gt.entries = (__u64)(uintptr_t)v; gt.capacity = total + 8;
	CHECK(ioctl(fd, ROSE_GET_TOPICS, &gt) == 0, "GET_TOPICS again");
	g = find(v, gt.count, "/graph_test");
	CHECK(g && g->subscriber_count == 1, "one subscriber left");

	printf("D. a bad array pointer is EFAULT, capacity without an array is EINVAL\n");
	memset(&gt, 0, sizeof(gt));
	gt.entries = 0x10; gt.capacity = 4;
	errno = 0;
	CHECK(ioctl(fd, ROSE_GET_TOPICS, &gt) < 0 && errno == EFAULT, "EFAULT on an unmapped array");
	memset(&gt, 0, sizeof(gt));
	gt.entries = 0; gt.capacity = 4;
	errno = 0;
	CHECK(ioctl(fd, ROSE_GET_TOPICS, &gt) < 0 && errno == EINVAL, "EINVAL on NULL with capacity");

	free(v);
	close(fd);
	printf("summary: fail=%d\n", fails);
	return fails ? 1 : 0;
}
