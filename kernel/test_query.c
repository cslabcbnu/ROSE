// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* ROSE_QUERY: the module's ABI signature must equal the one this header
 * computes, and the reported geometry must agree with the module parameters
 * and the address-band constants. Build with `make tests`, run with sudo. */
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
	else { printf("  [FAIL] %s\n", msg); fails++; } } while (0)

static char sysfs_char(const char *path)
{
	FILE *f = fopen(path, "r");
	int c;

	if (!f)
		return 0;
	c = fgetc(f);
	fclose(f);
	return c == EOF ? 0 : (char)c;
}

static unsigned long sysfs_ulong(const char *path)
{
	FILE *f = fopen(path, "r");
	unsigned long v = 0;

	if (!f)
		return 0;
	if (fscanf(f, "%lu", &v) != 1)
		v = 0;
	fclose(f);
	return v;
}

int main(void)
{
	struct rose_query q;
	int fd = open("/dev/rose", O_RDWR);
	unsigned long arena_mb;

	if (fd < 0) { perror("open /dev/rose"); return 1; }
	memset(&q, 0, sizeof(q));
	if (ioctl(fd, ROSE_QUERY, &q) != 0) {
		printf("  [FAIL] ROSE_QUERY: %s (module predates the header?)\n", strerror(errno));
		return 1;
	}
	printf("  abi=%08x v%u features=%08x nodes=%u topics=%u ring<=%u imports=%u\n"
	       "  arena=%llu MB import=[%#llx, +%llu MB) quarantine=%llu MB retain=%llu MB\n",
	       q.abi_signature, q.abi_version, q.features, q.max_nodes, q.max_topics,
	       q.max_ring_depth, q.max_imports, (unsigned long long)(q.arena_bytes >> 20),
	       (unsigned long long)q.import_off, (unsigned long long)(q.import_size >> 20),
	       (unsigned long long)(q.quarantine_bytes >> 20),
	       (unsigned long long)(q.retain_bytes >> 20));

	CHECK(q.abi_signature == rose_abi_signature(), "abi signature matches this header");
	CHECK(q.abi_version == ROSE_ABI_VERSION, "abi version matches");
	CHECK(q.max_nodes == ROSE_MAX_NODES, "max_nodes is the band count");
	CHECK(q.max_ring_depth == ROSE_MAX_RING_DEPTH, "max_ring_depth is the header's");
	CHECK(q.page_size == (unsigned)sysconf(_SC_PAGESIZE), "page size");
	CHECK(q.import_off + q.import_size == ROSE_NODE_STRIDE,
	      "import window ends at the top of the band");
	CHECK(q.import_off % q.page_size == 0, "import window is page-aligned");
	arena_mb = sysfs_ulong("/sys/module/rose_core/parameters/arena_mb");
	CHECK(arena_mb && q.arena_bytes == (arena_mb << 20), "arena_bytes equals arena_mb");
	CHECK(q.quarantine_bytes == (sysfs_ulong("/sys/module/rose_core/parameters/quarantine_mb") << 20),
	      "quarantine_bytes equals quarantine_mb");
	CHECK(q.retain_bytes == (sysfs_ulong("/sys/module/rose_core/parameters/retain_mb") << 20),
	      "retain_bytes equals retain_mb");
	CHECK(!!(q.features & ROSE_FEAT_PFN_MAP) ==
	      (sysfs_char("/sys/module/rose_core/parameters/pfn_map") == 'Y'),
	      "pfn_map feature bit follows the module parameter");
	CHECK(!!(q.features & ROSE_FEAT_STALE_DETECT) ==
	      (sysfs_char("/sys/module/rose_core/parameters/stale_detect") == 'Y'),
	      "stale_detect feature bit follows the module parameter");
	CHECK(!(q.features & ROSE_FEAT_DMABUF_EXPORT) || (q.features & ROSE_FEAT_PFN_MAP),
	      "dma-buf export implies pfn_map");
	CHECK(q.reserved[0] == 0 && q.reserved[1] == 0 && q.reserved[2] == 0, "reserved words are zero");

	close(fd);
	printf("summary: fail=%d\n", fails);
	return fails ? 1 : 0;
}
