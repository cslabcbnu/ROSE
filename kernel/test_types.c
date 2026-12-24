// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* Type identity on a topic label: the first endpoint fixes type_name and
 * layout_hash, a later endpoint that disagrees is refused with EPROTO and told
 * what the topic carries, unknown (empty / 0) is always accepted and filled in.
 * Build with `make tests`, run with sudo. */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include "rose_ioctl.h"

static int fails;
#define CHECK(cond, msg) do { if (cond) printf("  [PASS] %s\n", msg); \
	else { printf("  [FAIL] %s (errno=%d %s)\n", msg, errno, strerror(errno)); fails++; } } while (0)

static struct rose_topic_info ti(const char *topic, const char *type, __u64 hash, int node)
{
	struct rose_topic_info i;

	memset(&i, 0, sizeof(i));
	strcpy(i.topic_name, topic);
	if (type)
		strcpy(i.type_name, type);
	i.layout_hash = hash;
	i.node_id = node;
	i.eventfd = -1;
	i.qos.depth = 4;
	i.qos.history = ROSE_HISTORY_KEEP_LAST;
	return i;
}

int main(void)
{
	int fd = open("/dev/rose", O_RDWR);
	struct rose_node_info ni;
	struct rose_topic_info t;
	int r;

	if (fd < 0) { perror("open /dev/rose"); return 1; }
	memset(&ni, 0, sizeof(ni)); strcpy(ni.name, "types_test");
	if (ioctl(fd, ROSE_CREATE_NODE, &ni)) { perror("CREATE_NODE"); return 1; }

	printf("A. first publisher fixes the identity\n");
	t = ti("/types_a", "pkg/msg/A", 0x1111, ni.node_id);
	CHECK(ioctl(fd, ROSE_CREATE_TOPIC, &t) == 0, "create /types_a as pkg/msg/A");

	printf("B. a different type is refused and told what it collided with\n");
	t = ti("/types_a", "pkg/msg/B", 0x2222, ni.node_id);
	errno = 0; r = ioctl(fd, ROSE_CREATE_TOPIC, &t);
	CHECK(r < 0 && errno == EPROTO, "publisher pkg/msg/B on /types_a is EPROTO");
	CHECK(strcmp(t.type_name, "pkg/msg/A") == 0 && t.layout_hash == 0x1111,
	      "the refusal reports the topic's type and layout");
	t = ti("/types_a", "pkg/msg/A", 0x2222, ni.node_id);
	errno = 0; r = ioctl(fd, ROSE_SUBSCRIBE, &t);
	CHECK(r < 0 && errno == EPROTO, "same name, different layout hash is EPROTO");

	printf("C. matching and unknown identities are accepted\n");
	t = ti("/types_a", "pkg/msg/A", 0x1111, ni.node_id);
	CHECK(ioctl(fd, ROSE_SUBSCRIBE, &t) == 0, "subscriber with the same identity");
	ioctl(fd, ROSE_UNSUBSCRIBE, &t);
	t = ti("/types_a", NULL, 0, ni.node_id);
	CHECK(ioctl(fd, ROSE_SUBSCRIBE, &t) == 0, "subscriber with unknown identity (raw tool)");
	ioctl(fd, ROSE_UNSUBSCRIBE, &t);

	printf("D. an unknown first creator is filled in by the first typed endpoint\n");
	t = ti("/types_raw", NULL, 0, ni.node_id);
	CHECK(ioctl(fd, ROSE_CREATE_TOPIC, &t) == 0, "create /types_raw with no type");
	t = ti("/types_raw", "pkg/msg/C", 0x3333, ni.node_id);
	CHECK(ioctl(fd, ROSE_SUBSCRIBE, &t) == 0, "typed subscriber adopts the identity");
	ioctl(fd, ROSE_UNSUBSCRIBE, &t);
	t = ti("/types_raw", "pkg/msg/D", 0x4444, ni.node_id);
	errno = 0; r = ioctl(fd, ROSE_CREATE_TOPIC, &t);
	CHECK(r < 0 && errno == EPROTO && strcmp(t.type_name, "pkg/msg/C") == 0,
	      "a second type is then refused against the adopted one");

	ioctl(fd, ROSE_DESTROY_NODE, (unsigned long)ni.node_id);
	close(fd);
	printf("summary: fail=%d\n", fails);
	return fails ? 1 : 0;
}
