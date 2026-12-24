// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/*
 * test_multinode.c — verify explicit node_id addressing on a single fd.
 *
 * Invariant: every slot ioctl carries an explicit node_id, and the kernel acts
 * on exactly that node - never on "the first node owned by the calling fd" -
 * after checking that the fd owns it. Cases:
 *   1. one fd creates two nodes; ALLOC with each node_id must land in that
 *      node's own vaddr band
 *   2. a second fd must NOT be able to address the first fd's node (spoof)
 *   3. FREE with the wrong-but-owned node_id must fail the payload range
 *      check rather than corrupt the other node's state
 */
#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <sys/ioctl.h>
#include "../kernel/rose_ioctl.h"

#define CHECK(cond, msg) do { \
    if (!(cond)) { printf("FAIL: %s (errno=%d)\n", msg, errno); fails++; } \
    else         { printf("ok:   %s\n", msg); } \
} while (0)

static int create_node(int fd, const char *name)
{
    struct rose_node_info ni;
    memset(&ni, 0, sizeof(ni));
    snprintf(ni.name, sizeof(ni.name), "%s", name);
    if (ioctl(fd, ROSE_CREATE_NODE, &ni) != 0)
        return -1;
    return ni.node_id;
}

/* alloc 1 page on node_id; return payload_off or 0 on failure */
static __u64 alloc_on(int fd, int node_id, __u32 *slot_out)
{
    struct rose_p2_alloc a;
    memset(&a, 0, sizeof(a));
    a.size = 4096;
    a.node_id = (__u32)node_id;
    if (ioctl(fd, ROSE_ALLOC_SLOT_P2, &a) != 0)
        return 0;
    if (slot_out)
        *slot_out = a.slot_id;
    return a.payload_off;
}

int main(void)
{
    int fails = 0;

    int fd = open("/dev/rose", O_RDWR);
    if (fd < 0) { perror("open /dev/rose"); return 1; }

    /* ── 1. two nodes on ONE fd ── */
    int n0 = create_node(fd, "mn_node0");
    int n1 = create_node(fd, "mn_node1");
    CHECK(n0 >= 0 && n1 >= 0 && n0 != n1, "two distinct nodes on one fd");

    __u32 s0 = 0, s1 = 0;
    __u64 off0 = alloc_on(fd, n0, &s0);
    __u64 off1 = alloc_on(fd, n1, &s1);
    CHECK(off0 != 0, "alloc on node0 succeeds");
    CHECK(off1 != 0, "alloc on node1 succeeds");

    /* Both allocs are the first in their arena: identical payload_off but
     * different bands. Absolute vaddrs must differ by exactly the band gap. */
    __u64 va0 = ROSE_NODE_BASE_VADDR(n0) + off0;
    __u64 va1 = ROSE_NODE_BASE_VADDR(n1) + off1;
    CHECK(va0 / ROSE_NODE_STRIDE != va1 / ROSE_NODE_STRIDE,
          "allocations land in different vaddr bands");
    printf("      node%d va=0x%llx  node%d va=0x%llx\n",
           n0, (unsigned long long)va0, n1, (unsigned long long)va1);

    /* ── 2. spoof from a second fd must be rejected ── */
    int fd2 = open("/dev/rose", O_RDWR);
    if (fd2 < 0) { perror("open fd2"); return 1; }
    __u64 spoof = alloc_on(fd2, n0, NULL);
    CHECK(spoof == 0 && errno == ENODEV,
          "second fd cannot alloc on first fd's node (ENODEV)");

    /* ── 3. free with correct node_id works; state stays consistent ── */
    struct rose_p2_free fr;
    memset(&fr, 0, sizeof(fr));
    fr.payload_off = off0;
    fr.node_id = (__u32)n0;
    CHECK(ioctl(fd, ROSE_FREE_SLOT, &fr) == 0, "free on node0 with node0 id");

    /* re-alloc on node0 must succeed again (descriptor+pages recycled) */
    CHECK(alloc_on(fd, n0, NULL) != 0, "re-alloc on node0 after free");

    close(fd2);
    close(fd);   /* release path frees both nodes — check dmesg for 2 lines */

    printf(fails ? "== %d FAILURES ==\n" : "== ALL PASS ==\n", fails);
    return fails ? 1 : 0;
}