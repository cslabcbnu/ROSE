// SPDX-License-Identifier: Apache-2.0
/*
 * test_heaphook.c — standalone check that the ROSE heap hook routes large
 * allocations into the node arena and that free reclaims them.
 *
 * This does NOT use rmw. It opens /dev/rose, creates a node, tells the hook to
 * attach, then does a few allocations and frees, printing where each pointer
 * landed. Watch dmesg for the kernel side.
 *
 * Build (linked against the hook so its malloc/free win):
 *   gcc -O2 -I../kernel test_heaphook.c -o test_heaphook \
 *       -L. -lrose_heaphook -Wl,-rpath,.
 * Run:
 *   sudo insmod ../kernel/rose_core.ko ; sudo chmod 666 /dev/rose   (once)
 *   ./test_heaphook
 *   sudo dmesg | grep ROSE | tail -20
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

#include "rose_ioctl.h"

/* provided by librose_heaphook.so */
extern void rose_heaphook_attach(int fd, int node_id);
extern void rose_heaphook_detach(void);
extern void rose_heaphook_publish_enable(void);

static int in_band(void *p, int node_id)
{
	uintptr_t v = (uintptr_t)p;
	uintptr_t base = ROSE_NODE_BASE_VADDR(node_id);
	return v >= base && v < base + ROSE_NODE_STRIDE;
}

int main(void)
{
	int fd = open("/dev/rose", O_RDWR);
	if (fd < 0) { perror("open /dev/rose"); return 1; }

	/* create a node */
	struct rose_node_info ni;
	memset(&ni, 0, sizeof(ni));
	strncpy(ni.name, "/heaphook_test", sizeof(ni.name) - 1);
	if (ioctl(fd, ROSE_CREATE_NODE, &ni) != 0) {
		perror("CREATE_NODE");
		return 1;
	}
	printf("node created: id=%d, band base=0x%llx\n",
	       ni.node_id,
	       (unsigned long long)ROSE_NODE_BASE_VADDR(ni.node_id));

	/* map the node arena at its fixed band so arena pointers are dereferenceable.
	 * The hook returns pointers in this band; we must map it to touch them. */
	struct rose_p2_map_node mn;
	memset(&mn, 0, sizeof(mn));
	mn.node_id = ni.node_id;
	if (ioctl(fd, ROSE_MAP_NODE, &mn) != 0) { perror("MAP_NODE"); return 1; }
	void *want = (void *)(uintptr_t)mn.vaddr;
	void *got = mmap(want, mn.size, PROT_READ | PROT_WRITE,
			 MAP_SHARED | MAP_FIXED_NOREPLACE, fd,
			 (off_t)ni.node_id * getpagesize());
	if (got == MAP_FAILED || got != want) {
		perror("mmap arena");
		fprintf(stderr, "wanted %p got %p\n", want, got);
		return 1;
	}
	printf("arena mapped at %p (size=%llu)\n", got,
	       (unsigned long long)mn.size);

	/* turn the hook on */
	rose_heaphook_attach(fd, ni.node_id);
	/* Arena routing is additionally gated on a native publisher existing in
	 * this process — rmw calls this when one is created. Without it the hook
	 * is attached but every allocation still goes to libc. */
	rose_heaphook_publish_enable();
	printf("hook attached + routing enabled\n\n");

	/* small allocation -> should stay in libc (below threshold) */
	void *small = malloc(64);
	printf("malloc(64)      -> %p  [%s]\n", small,
	       in_band(small, ni.node_id) ? "ARENA?!" : "libc (ok)");
	memset(small, 0xab, 64);
	free(small);

	/* large allocation -> should land in the arena band */
	size_t big = 1 << 20;   /* 1 MB */
	void *p = malloc(big);
	printf("malloc(1MB)     -> %p  [%s]\n", p,
	       in_band(p, ni.node_id) ? "ARENA (ok)" : "libc?!");
	if (in_band(p, ni.node_id)) {
		/* it must be writable (backed by the mapped arena) */
		memset(p, 0x5a, big);
		printf("  wrote 1MB into arena slot, first byte=0x%02x\n",
		       *(unsigned char *)p);
	}

	/* second large allocation -> distinct slot, higher address */
	void *q = malloc(big);
	printf("malloc(1MB) #2  -> %p  [%s]\n", q,
	       in_band(q, ni.node_id) ? "ARENA (ok)" : "libc?!");

	/* free them -> kernel should reclaim (no subscribers, ref=0) */
	free(p);
	printf("free(p)         -> requested reclaim\n");
	free(q);
	printf("free(q)         -> requested reclaim\n");

	/* allocate again -> should reuse freed space (bump won't, but slots free) */
	void *r = malloc(big);
	printf("malloc(1MB) #3  -> %p  [%s]\n", r,
	       in_band(r, ni.node_id) ? "ARENA (ok)" : "libc?!");
	free(r);

	/* realloc on an arena pointer must preserve the bytes.
	 *
	 * This used to allocate a new slot, free the old one, and copy NOTHING —
	 * a silent loss of the caller's data, on the reasoning that arena buffers
	 * are never realloc'd in practice. The kernel knows the old size
	 * (ROSE_SLOT_INFO), so there is no reason to guess. */
	printf("\n-- realloc on arena memory --\n");
	{
		const size_t n0 = 256 * 1024, n1 = 512 * 1024;
		unsigned char *a = malloc(n0);
		int ok = 1;
		size_t i;

		if (!a || !in_band(a, ni.node_id)) {
			printf("realloc test skipped: %zu B did not land in the arena\n", n0);
		} else {
			for (i = 0; i < n0; i++)
				a[i] = (unsigned char)((i * 31 + 7) & 0xFF);

			unsigned char *b = realloc(a, n1);
			if (!b) {
				printf("  [FAIL] realloc returned NULL\n");
				ok = 0;
			} else {
				for (i = 0; i < n0; i++) {
					if (b[i] != (unsigned char)((i * 31 + 7) & 0xFF)) {
						printf("  [FAIL] byte %zu lost: got 0x%02X\n",
						       i, b[i]);
						ok = 0;
						break;
					}
				}
				if (ok)
					printf("  [PASS] all %zu bytes survived the grow to %zu\n",
					       n0, n1);
				printf("  new pointer %p [%s]\n", (void *)b,
				       in_band(b, ni.node_id) ? "ARENA" : "libc");
				free(b);
			}
		}
	}

	rose_heaphook_detach();
	printf("\nhook detached. check: sudo dmesg | grep ROSE | tail -20\n");
	close(fd);
	return 0;
}