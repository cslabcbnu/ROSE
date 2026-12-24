// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* Best-effort loss is counted: a subscriber that lags more than the ring depth
 * skips the overwritten entries, and lapped_total rises by one per skipped
 * entry. Depth 2, six publishes before the first take: four are gone, the two
 * newest arrive in order. Build with `make tests`, run with sudo. */
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include "rose_ioctl.h"

static int fails;
#define CHECK(cond, msg) do { if (cond) printf("  [PASS] %s\n", msg); \
	else { printf("  [FAIL] %s (errno=%d %s)\n", msg, errno, strerror(errno)); fails++; } } while (0)

static unsigned long counter(void)
{
	FILE *f = fopen("/sys/module/rose_core/parameters/lapped_total", "r");
	unsigned long v = 0;

	if (f) { if (fscanf(f, "%lu", &v) != 1) v = 0; fclose(f); }
	return v;
}

int main(void)
{
	int fd = open("/dev/rose", O_RDWR);
	struct rose_node_info ni;
	struct rose_topic_info ti, si;
	struct rose_p2_map_node mn;
	struct rose_p2_take tk;
	unsigned long before, after;
	unsigned i, got = 0;
	uint32_t seqs[8];

	if (fd < 0) { perror("open /dev/rose"); return 1; }
	memset(&ni, 0, sizeof(ni)); strcpy(ni.name, "lapped_test");
	if (ioctl(fd, ROSE_CREATE_NODE, &ni)) { perror("CREATE_NODE"); return 1; }
	memset(&mn, 0, sizeof(mn)); mn.node_id = ni.node_id;
	if (ioctl(fd, ROSE_MAP_NODE, &mn)) { perror("MAP_NODE"); return 1; }
	if (mmap((void *)(uintptr_t)mn.vaddr, mn.size, PROT_READ | PROT_WRITE,
		 MAP_SHARED | MAP_FIXED_NOREPLACE, fd, (off_t)ni.node_id * getpagesize()) == MAP_FAILED &&
	    errno != EEXIST) { perror("mmap"); return 1; }

	memset(&ti, 0, sizeof(ti));
	strcpy(ti.topic_name, "/lapped_test"); ti.node_id = ni.node_id; ti.eventfd = -1;
	ti.qos.history = ROSE_HISTORY_KEEP_LAST; ti.qos.depth = 2;
	si = ti;
	if (ioctl(fd, ROSE_SUBSCRIBE, &si)) { perror("SUBSCRIBE"); return 1; }
	if (ioctl(fd, ROSE_CREATE_TOPIC, &ti)) { perror("CREATE_TOPIC"); return 1; }
	CHECK(ti.ring_depth == 2, "ring depth 2 in force");

	before = counter();
	for (i = 0; i < 6; i++) {
		struct rose_p2_alloc a;
		struct rose_p2_publish pm;

		memset(&a, 0, sizeof(a)); a.node_id = ni.node_id; a.size = 4096;
		if (ioctl(fd, ROSE_ALLOC_SLOT_P2, &a)) { perror("ALLOC"); return 1; }
		memset(&pm, 0, sizeof(pm));
		pm.slot_id = a.slot_id; pm.topic_id = ti.topic_id; pm.node_id = ni.node_id;
		pm.msg_size = 64; pm.flags = ROSE_P2_PUB_RELEASE;
		if (ioctl(fd, ROSE_PUBLISH_P2, &pm)) { perror("PUBLISH"); return 1; }
	}
	after = counter();
	CHECK(after - before == 4, "four overwrites with one lagging subscriber -> lapped_total += 4");

	for (;;) {
		memset(&tk, 0, sizeof(tk)); tk.topic_id = ti.topic_id; tk.sub_id = si.sub_id;
		if (ioctl(fd, ROSE_TAKE_P2, &tk) || !tk.taken) break;
		if (got < 8) seqs[got] = tk.seq;
		got++;
		{
			struct rose_p2_return rt = { tk.src_node_id, tk.slot_id };
			ioctl(fd, ROSE_RETURN_SLOT_P2, &rt);
		}
	}
	CHECK(got == 2, "the lagging subscriber receives exactly the two newest");
	CHECK(got == 2 && seqs[1] == seqs[0] + 1, "in order");
	CHECK(counter() == after, "taking what remains adds nothing to lapped_total");

	printf("  (received seqs %u,%u of the last six; lapped_total %lu -> %lu)\n",
	       got > 0 ? seqs[0] : 0, got > 1 ? seqs[1] : 0, before, counter());
	close(fd);
	printf("summary: fail=%d\n", fails);
	return fails ? 1 : 0;
}
