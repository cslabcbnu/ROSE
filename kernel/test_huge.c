// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* Huge-page zone: the first huge_after large allocations take 4 KB pages
 * (and queue the zone's population), later ones come from the zone, rounded to
 * 2 MB, and touching such a slot costs a handful of faults instead of one per
 * page. A subscriber reading it sees the bytes and pays the same few faults.
 * Build with `make tests`, run with sudo (module loaded with huge_mb > 0). */
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include "rose_ioctl.h"

#define FRAME (3u << 20)   /* 3 MB, like a PointCloud2 from the test talker */

static int fails;
#define CHECK(cond, msg) do { if (cond) printf("  [PASS] %s\n", msg); \
	else { printf("  [FAIL] %s (errno=%d %s)\n", msg, errno, strerror(errno)); fails++; } } while (0)

static unsigned long param(const char *name)
{
	char path[128];
	unsigned long v = 0;
	FILE *f;

	snprintf(path, sizeof(path), "/sys/module/rose_core/parameters/%s", name);
	f = fopen(path, "r");
	if (f) { if (fscanf(f, "%lu", &v) != 1) v = 0; fclose(f); }
	return v;
}

static long minflt(void)
{
	struct rusage ru;

	getrusage(RUSAGE_SELF, &ru);
	return ru.ru_minflt;
}

static int alloc_slot(int fd, int node, uint32_t size, struct rose_p2_alloc *a)
{
	memset(a, 0, sizeof(*a));
	a->node_id = node;
	a->size = size;
	return ioctl(fd, ROSE_ALLOC_SLOT_P2, a);
}

/* Touch every page of the slot with a write; return the minor faults it cost. */
static long touch(uint8_t *p, size_t len, uint8_t pattern)
{
	long before = minflt();
	size_t i;

	for (i = 0; i < len; i += 4096)
		p[i] = (uint8_t)(pattern + i / 4096);
	return minflt() - before;
}

int main(void)
{
	int fd = open("/dev/rose", O_RDWR);
	struct rose_node_info ni;
	struct rose_p2_map_node mn;
	struct rose_query q;
	struct rose_p2_alloc a4k, ah;
	uint8_t *base;
	long f4k, fh, fh_read;
	unsigned long slots0, faults0, kb0, after = param("huge_after");
	unsigned i;

	if (fd < 0) { perror("open /dev/rose"); return 1; }
	memset(&q, 0, sizeof(q));
	if (ioctl(fd, ROSE_QUERY, &q) || !(q.features & ROSE_FEAT_HUGE)) {
		printf("  [SKIP] module loaded without a huge zone (huge_mb=0)\n");
		return 0;
	}
	memset(&ni, 0, sizeof(ni)); strcpy(ni.name, "huge_test");
	if (ioctl(fd, ROSE_CREATE_NODE, &ni)) { perror("CREATE_NODE"); return 1; }
	memset(&mn, 0, sizeof(mn)); mn.node_id = ni.node_id;
	if (ioctl(fd, ROSE_MAP_NODE, &mn)) { perror("MAP_NODE"); return 1; }
	if (mmap((void *)(uintptr_t)mn.vaddr, mn.size, PROT_READ | PROT_WRITE,
		 MAP_SHARED | MAP_FIXED_NOREPLACE, fd, (off_t)ni.node_id * getpagesize()) == MAP_FAILED) {
		perror("mmap"); return 1;
	}
	base = (uint8_t *)(uintptr_t)ROSE_NODE_BASE_VADDR(ni.node_id);
	slots0 = param("huge_slots_total");
	faults0 = param("huge_faults_total");
	kb0 = param("huge_kb_total");   /* module-wide counters: measure deltas */

	printf("A. before promotion a 3 MB slot is 4 KB-backed: one fault per page\n");
	if (alloc_slot(fd, ni.node_id, FRAME, &a4k)) { perror("ALLOC"); return 1; }
	f4k = touch(base + a4k.payload_off, FRAME, 1);
	printf("  (%ld minor faults for %u KB)\n", f4k, FRAME >> 10);
	CHECK(f4k >= (long)(FRAME / 4096) * 9 / 10, "roughly one fault per 4 KB page");
	CHECK(a4k.size == FRAME, "size not rounded in the 4 KB zone");

	printf("B. %lu large allocations later the zone is populated and used\n", after);
	for (i = 1; i < after + 1; i++) {
		struct rose_p2_alloc t;
		if (alloc_slot(fd, ni.node_id, FRAME, &t)) { perror("ALLOC"); return 1; }
	}
	/* the worker populates in the background */
	for (i = 0; i < 200 && param("huge_kb_total") < kb0 + 4096; i++)
		usleep(20 * 1000);
	CHECK(param("huge_kb_total") >= kb0 + 4096, "worker populated at least two 2 MB chunks for this node");
	if (alloc_slot(fd, ni.node_id, FRAME, &ah)) { perror("ALLOC"); return 1; }
	CHECK(param("huge_slots_total") == slots0 + 1, "this allocation came from the huge zone");
	CHECK(ah.size == (4u << 20), "size rounded up to whole 2 MB chunks");
	CHECK(ah.payload_off % (2u << 20) == 0, "slot is 2 MB-aligned in the band");
	CHECK(ah.payload_off > a4k.payload_off, "huge zone sits above the 4 KB zone");

	printf("C. touching a huge-backed slot costs a couple of faults, not hundreds\n");
	fh = touch(base + ah.payload_off, 4u << 20, 7);
	printf("  (%ld minor faults for %u KB)\n", fh, 4u << 10);
	CHECK(fh <= 4, "at most a fault per 2 MB chunk");
	CHECK(param("huge_faults_total") >= faults0 + 2, "huge_faults_total counted the PMD mappings");

	printf("D. a second mapping of the same band (a reader) pays the same\n");
	{
		int fd2 = open("/dev/rose", O_RDWR);
		struct rose_p2_map_node m2;
		pid_t pid;
		int status = 1;

		memset(&m2, 0, sizeof(m2)); m2.node_id = ni.node_id;
		if (fd2 < 0 || ioctl(fd2, ROSE_MAP_NODE, &m2)) { perror("MAP_NODE reader"); return 1; }
		/* a child has its own page tables, like a subscriber process */
		pid = fork();
		if (pid == 0) {
			if (mmap((void *)(uintptr_t)m2.vaddr, m2.size, PROT_READ,
				 MAP_SHARED | MAP_FIXED_NOREPLACE, fd2,
				 (off_t)ni.node_id * getpagesize()) == MAP_FAILED &&
			    errno != EEXIST) _exit(3);
			{
				volatile uint8_t *p = base + ah.payload_off;
				long before = minflt();
				unsigned k, ok = 1;

				for (k = 0; k < (4u << 20); k += 4096)
					ok &= (p[k] == (uint8_t)(7 + k / 4096));
				fh_read = minflt() - before;
				printf("  (reader: %ld minor faults, bytes %s)\n", fh_read, ok ? "match" : "MISMATCH");
				_exit(ok && fh_read <= 4 ? 0 : 2);
			}
		}
		waitpid(pid, &status, 0);
		CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0,
		      "reader sees the bytes through its own PMD mapping with <= 4 faults");
		close(fd2);
	}

	close(fd);
	printf("summary: fail=%d\n", fails);
	return fails ? 1 : 0;
}
