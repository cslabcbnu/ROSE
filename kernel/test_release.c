// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* Lifetime accounting when a process goes away (the v1.4.1 fixes):
 *
 *   1. a subscription that ends (UNSUBSCRIBE, or its fd closing) no longer
 *      leaves its not-yet-taken and in-take references behind, so a slot the
 *      publisher has released is reclaimed instead of staying ZOMBIE;
 *   2. an owner's fd closing while a reader still holds one of its slots keeps
 *      the arena alive (an orphan) until that reference goes, and the reader
 *      keeps seeing the published bytes meanwhile; the arena is torn down by
 *      the last release.
 *
 * Observed through SLOT_INFO (FREE clears the LUT, so a reclaimed slot answers
 * ENOENT) and the module's counters. Build with `make tests`, run with sudo. */
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include "rose_ioctl.h"

static int fails;
#define CHECK(cond, msg) do { if (cond) printf("  [PASS] %s\n", msg); \
	else { printf("  [FAIL] %s (errno=%d %s)\n", msg, errno, strerror(errno)); fails++; } } while (0)

static unsigned long param(const char *name)
{
	char path[128];
	FILE *f;
	unsigned long v = 0;

	snprintf(path, sizeof(path), "/sys/module/rose_core/parameters/%s", name);
	f = fopen(path, "r");
	if (f) { if (fscanf(f, "%lu", &v) != 1) v = 0; fclose(f); }
	return v;
}

/* An owner fd with a node, its band mapped, and a topic on it. */
struct owner {
	int fd;
	struct rose_node_info ni;
	struct rose_topic_info ti;
};

static int map_band(int fd, int node_id)
{
	struct rose_p2_map_node mn;

	memset(&mn, 0, sizeof(mn)); mn.node_id = node_id;
	if (ioctl(fd, ROSE_MAP_NODE, &mn)) return -1;
	if (mmap((void *)(uintptr_t)mn.vaddr, mn.size, PROT_READ | PROT_WRITE,
		 MAP_SHARED | MAP_FIXED_NOREPLACE, fd, (off_t)node_id * getpagesize()) == MAP_FAILED &&
	    errno != EEXIST)
		return -1;
	return 0;
}

static int owner_open(struct owner *o, const char *name, const char *topic, int depth)
{
	o->fd = open("/dev/rose", O_RDWR);
	if (o->fd < 0) { perror("open /dev/rose"); return -1; }
	memset(&o->ni, 0, sizeof(o->ni)); strcpy(o->ni.name, name);
	if (ioctl(o->fd, ROSE_CREATE_NODE, &o->ni)) { perror("CREATE_NODE"); return -1; }
	if (map_band(o->fd, o->ni.node_id)) { perror("MAP_NODE/mmap"); return -1; }
	memset(&o->ti, 0, sizeof(o->ti));
	strcpy(o->ti.topic_name, topic); o->ti.node_id = o->ni.node_id; o->ti.eventfd = -1;
	o->ti.qos.history = ROSE_HISTORY_KEEP_LAST; o->ti.qos.depth = depth;
	if (ioctl(o->fd, ROSE_CREATE_TOPIC, &o->ti)) { perror("CREATE_TOPIC"); return -1; }
	return 0;
}

/* Allocate one slot, write a marker into it, publish it with the owner's
 * ownership released in the same call. Returns the payload offset. */
static uint64_t publish_one(struct owner *o, uint32_t marker)
{
	struct rose_p2_alloc a;
	struct rose_p2_publish pm;
	uint32_t *p;

	memset(&a, 0, sizeof(a)); a.node_id = o->ni.node_id; a.size = 4096;
	if (ioctl(o->fd, ROSE_ALLOC_SLOT_P2, &a)) { perror("ALLOC"); exit(1); }
	p = (uint32_t *)(uintptr_t)(ROSE_NODE_BASE_VADDR(o->ni.node_id) + a.payload_off);
	p[0] = marker;
	memset(&pm, 0, sizeof(pm));
	pm.slot_id = a.slot_id; pm.topic_id = o->ti.topic_id; pm.node_id = o->ni.node_id;
	pm.msg_size = 64; pm.flags = ROSE_P2_PUB_RELEASE;
	if (ioctl(o->fd, ROSE_PUBLISH_P2, &pm)) { perror("PUBLISH"); exit(1); }
	return a.payload_off;
}

/* SLOT_INFO state, or -1 (ENOENT: reclaimed, LUT cleared). */
static int slot_state(struct owner *o, uint64_t payload_off)
{
	struct rose_p2_slot_info si;

	memset(&si, 0, sizeof(si)); si.node_id = o->ni.node_id; si.payload_off = payload_off;
	if (ioctl(o->fd, ROSE_SLOT_INFO, &si))
		return errno == ENOENT ? -1 : -2;
	return (int)si.state;
}

static int subscribe(int fd, struct owner *o, struct rose_topic_info *si)
{
	*si = o->ti; si->eventfd = -1;
	return ioctl(fd, ROSE_SUBSCRIBE, si);
}

static int take(int fd, struct rose_topic_info *si, struct rose_p2_take *tk)
{
	memset(tk, 0, sizeof(*tk)); tk->topic_id = si->topic_id; tk->sub_id = si->sub_id;
	if (ioctl(fd, ROSE_TAKE_P2, tk)) return -1;
	return tk->taken ? 0 : -1;
}

int main(void)
{
	struct owner A;
	struct rose_topic_info si;
	struct rose_p2_take tk;
	uint64_t off;
	int B, st;
	unsigned long c0;

	/* ── 1a. subscriber fd closes with a message it never took ── */
	printf("1a. subscriber closes without taking\n");
	if (owner_open(&A, "release_pub", "/release_1a", 4)) return 1;
	B = open("/dev/rose", O_RDWR);
	if (subscribe(B, &A, &si)) { perror("SUBSCRIBE"); return 1; }
	off = publish_one(&A, 0x1a);
	st = slot_state(&A, off);
	CHECK(st == ROSE_S_ZOMBIE, "published + released with one subscriber pending: ZOMBIE");
	c0 = param("settled_unrecv_total");
	close(B);
	st = slot_state(&A, off);
	CHECK(st == -1, "after the subscriber's fd closes the slot is reclaimed (SLOT_INFO ENOENT)");
	CHECK(param("settled_unrecv_total") == c0 + 1, "settled_unrecv_total += 1");
	close(A.fd);

	/* ── 1b. subscriber fd closes holding a taken message ── */
	printf("1b. subscriber closes holding a take\n");
	if (owner_open(&A, "release_pub", "/release_1b", 4)) return 1;
	B = open("/dev/rose", O_RDWR);
	if (subscribe(B, &A, &si)) { perror("SUBSCRIBE"); return 1; }
	off = publish_one(&A, 0x1b);
	CHECK(take(B, &si, &tk) == 0, "subscriber takes the message");
	st = slot_state(&A, off);
	CHECK(st == ROSE_S_ZOMBIE, "taken, owner released: ZOMBIE (ref_count 1)");
	c0 = param("settled_ref_total");
	close(B);
	st = slot_state(&A, off);
	CHECK(st == -1, "after the holder's fd closes the slot is reclaimed");
	CHECK(param("settled_ref_total") == c0 + 1, "settled_ref_total += 1");
	close(A.fd);

	/* ── 1c. UNSUBSCRIBE settles the same way ── */
	printf("1c. UNSUBSCRIBE with one pending and one held\n");
	if (owner_open(&A, "release_pub", "/release_1c", 4)) return 1;
	B = open("/dev/rose", O_RDWR);
	if (subscribe(B, &A, &si)) { perror("SUBSCRIBE"); return 1; }
	off = publish_one(&A, 0x1c);
	CHECK(take(B, &si, &tk) == 0, "subscriber takes message 1");
	{
		uint64_t off2 = publish_one(&A, 0x1d);
		unsigned long u0 = param("settled_unrecv_total"), r0 = param("settled_ref_total");

		CHECK(slot_state(&A, off) == ROSE_S_ZOMBIE && slot_state(&A, off2) == ROSE_S_ZOMBIE,
		      "both ZOMBIE: one held, one pending");
		CHECK(ioctl(B, ROSE_UNSUBSCRIBE, &si) == 0, "UNSUBSCRIBE");
		CHECK(slot_state(&A, off) == -1 && slot_state(&A, off2) == -1,
		      "both reclaimed by the unsubscribe");
		CHECK(param("settled_unrecv_total") == u0 + 1 && param("settled_ref_total") == r0 + 1,
		      "one unrecv and one ref settled");
	}
	close(B); close(A.fd);

	/* ── 2. owner process exits while a reader holds its slot ──
	 * The owner runs in a child: a band mapping pins the fd, so only process
	 * exit (every mapping gone) reaches rose_release, as it does for a node. */
	printf("2. owner process exits while a reader holds a take\n");
	{
		int to_child[2], to_parent[2];
		struct owner S;                  /* the reader's own node */
		pid_t pid;
		char c;

		if (pipe(to_child) || pipe(to_parent)) { perror("pipe"); return 1; }
		if (owner_open(&S, "release_sub", "/release_2", 4)) return 1;
		if (subscribe(S.fd, &S, &si)) { perror("SUBSCRIBE"); return 1; }
		pid = fork();
		if (pid == 0) {
			struct owner P;

			if (owner_open(&P, "release_pub2", "/release_2", 4)) _exit(2);
			publish_one(&P, 0x2222);
			if (write(to_parent[1], "p", 1) != 1) _exit(3);
			if (read(to_child[0], &c, 1) != 1) _exit(4);
			_exit(0);               /* mappings and fd go with the process */
		}
		CHECK(read(to_parent[0], &c, 1) == 1 && c == 'p', "owner child published");
		CHECK(take(S.fd, &si, &tk) == 0, "reader takes the message");
		CHECK(map_band(S.fd, tk.src_node_id) == 0, "reader maps the publisher's band");
		{
			volatile uint32_t *p = (uint32_t *)(uintptr_t)tk.vaddr;
			unsigned long o0 = param("orphan_nodes"), t0 = param("orphan_teardowns_total");
			struct rose_p2_return rt;
			int i, status;

			CHECK(p[0] == 0x2222, "reader sees the published bytes");
			if (write(to_child[1], "x", 1) != 1) { perror("write"); return 1; }
			waitpid(pid, &status, 0);
			for (i = 0; i < 50 && param("orphan_nodes") == o0; i++)
				usleep(10000);
			CHECK(param("orphan_nodes") == o0 + 1, "owner exited with a live take: arena kept as an orphan");
			CHECK(p[0] == 0x2222, "the bytes are still there after the owner exited");
			rt.src_node_id = tk.src_node_id; rt.slot_id = tk.slot_id;
			CHECK(ioctl(S.fd, ROSE_RETURN_SLOT_P2, &rt) == 0, "reader returns the slot");
			for (i = 0; i < 50 && param("orphan_teardowns_total") == t0; i++)
				usleep(10000);
			CHECK(param("orphan_teardowns_total") == t0 + 1, "last reference gone: the orphan is torn down");
			CHECK(param("orphan_nodes") == o0, "orphan_nodes back to where it was");
			CHECK(take(S.fd, &si, &tk) != 0, "nothing left to take: the orphan's ring entries were invalidated");
		}
		close(S.fd);
	}

	/* ── 3. owner process exits with nothing referenced: freed at once ── */
	printf("3. owner process exits with no live reference\n");
	{
		unsigned long o0 = param("orphan_nodes");
		pid_t pid = fork();
		int status;

		if (pid == 0) {
			struct owner P;
			struct rose_p2_alloc a;
			struct rose_p2_free fr;

			if (owner_open(&P, "release_pub3", "/release_3", 4)) _exit(2);
			memset(&a, 0, sizeof(a)); a.node_id = P.ni.node_id; a.size = 4096;
			if (ioctl(P.fd, ROSE_ALLOC_SLOT_P2, &a)) _exit(3);
			memset(&fr, 0, sizeof(fr)); fr.node_id = P.ni.node_id; fr.payload_off = a.payload_off;
			if (ioctl(P.fd, ROSE_FREE_SLOT, &fr)) _exit(4);
			_exit(0);
		}
		waitpid(pid, &status, 0);
		CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0, "owner child ran");
		usleep(50000);
		CHECK(param("orphan_nodes") == o0, "no orphan: the arena went with the process");
	}

	printf("summary: fail=%d\n", fails);
	return fails ? 1 : 0;
}
