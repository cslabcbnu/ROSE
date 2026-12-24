// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/*
 * test_multirel.c — the publisher/topic relationships beyond 1:1.
 *
 * Everything else in the tree exercises one publisher on one topic. Real graphs
 * are not shaped like that: a node publishes several topics, several nodes
 * publish one topic, and the same payload buffer can back messages on more than
 * one topic. This runs those paths at the ioctl level, so no ROS 2 processes
 * are needed.
 *
 * Cases:
 *   A  one publisher -> many topics
 *   B  many publishers (separate fds/nodes) -> one topic, one subscriber
 *   C  one payload referenced by two published messages on two topics
 *   D  case C with TRANSIENT_LOCAL on both topics — a payload must track every
 *      retaining master, so one write to it breaks BOTH snapshots
 *   E  the master-list overflow guard: a retention the payload cannot track is
 *      refused (retain_refused_total rises) rather than recorded incompletely
 *
 * Build: gcc -O2 -I. test_multirel.c -o test_multirel
 * Run:   sudo insmod ./rose_core.ko ; sudo ./test_multirel
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdarg.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/eventfd.h>

#include "rose_ioctl.h"

#define PAYLOAD  (256u << 10)      /* 256 KB: above the hook threshold, small
                                    * enough that many fit in one arena */

static int fails;

static void check(int ok, const char *fmt, ...)
{
	va_list ap;
	printf("  [%s] ", ok ? "PASS" : "FAIL");
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
	printf("\n");
	if (!ok)
		fails++;
}

/* A ROSE participant: its own fd, node and arena band. Separate fds are what
 * make two publishers genuinely independent — the kernel keys ownership on the
 * fd, so this is the same isolation two processes would have. */
struct part {
	int fd;
	int node_id;
	uint8_t *base;
};

static int part_open(struct part *p, const char *name)
{
	struct rose_node_info ni;
	struct rose_p2_map_node mn;
	void *want, *got;

	p->fd = open("/dev/rose", O_RDWR);
	if (p->fd < 0) { perror("open /dev/rose"); return -1; }

	memset(&ni, 0, sizeof(ni));
	strncpy(ni.name, name, sizeof(ni.name) - 1);
	if (ioctl(p->fd, ROSE_CREATE_NODE, &ni) != 0) { perror("CREATE_NODE"); return -1; }
	p->node_id = ni.node_id;

	memset(&mn, 0, sizeof(mn));
	mn.node_id = ni.node_id;
	if (ioctl(p->fd, ROSE_MAP_NODE, &mn) != 0) { perror("MAP_NODE"); return -1; }

	want = (void *)(uintptr_t)mn.vaddr;
	got = mmap(want, mn.size, PROT_READ | PROT_WRITE,
		   MAP_SHARED | MAP_FIXED_NOREPLACE, p->fd,
		   (off_t)ni.node_id * getpagesize());
	if (got == MAP_FAILED || got != want) { perror("mmap arena"); return -1; }
	p->base = got;
	return 0;
}

/* Map another participant's band into this process so its payloads are
 * readable — what a subscriber does on take. */
static uint8_t *map_peer(struct part *self, int peer_node)
{
	struct rose_p2_map_node mn;
	void *want, *got;

	memset(&mn, 0, sizeof(mn));
	mn.node_id = peer_node;
	if (ioctl(self->fd, ROSE_MAP_NODE, &mn) != 0) return NULL;
	want = (void *)(uintptr_t)mn.vaddr;
	got = mmap(want, mn.size, PROT_READ | PROT_WRITE,
		   MAP_SHARED | MAP_FIXED_NOREPLACE, self->fd,
		   (off_t)peer_node * getpagesize());
	if (got == MAP_FAILED) return (uint8_t *)want;   /* already mapped */
	return got;
}

static int make_topic(struct part *p, const char *name, uint32_t depth,
		      uint32_t durability, int *topic_id)
{
	struct rose_topic_info ti;

	memset(&ti, 0, sizeof(ti));
	strncpy(ti.topic_name, name, ROSE_TOPIC_NAME_MAX - 1);
	ti.node_id = p->node_id;
	ti.qos.history = ROSE_HISTORY_KEEP_LAST;
	ti.qos.depth = depth;
	ti.qos.durability = durability;
	if (ioctl(p->fd, ROSE_CREATE_TOPIC, &ti) != 0) { perror("CREATE_TOPIC"); return -1; }
	*topic_id = ti.topic_id;
	return 0;
}

static int subscribe(struct part *p, const char *name, uint32_t depth,
		     uint32_t durability, int *topic_id, int *sub_id, int *efd)
{
	struct rose_topic_info ti;

	*efd = eventfd(0, EFD_NONBLOCK);
	memset(&ti, 0, sizeof(ti));
	strncpy(ti.topic_name, name, ROSE_TOPIC_NAME_MAX - 1);
	ti.node_id = p->node_id;
	ti.qos.history = ROSE_HISTORY_KEEP_LAST;
	ti.qos.depth = depth;
	ti.qos.durability = durability;
	ti.eventfd = *efd;
	if (ioctl(p->fd, ROSE_SUBSCRIBE, &ti) != 0) { perror("SUBSCRIBE"); return -1; }
	*topic_id = ti.topic_id;
	*sub_id = ti.sub_id;
	return 0;
}

/* Allocate a payload and fill it with a pattern derived from `tag`. */
static int alloc_payload(struct part *p, uint32_t size, uint8_t tag,
			 struct rose_p2_alloc *out)
{
	memset(out, 0, sizeof(*out));
	out->node_id = p->node_id;
	out->size = size;
	if (ioctl(p->fd, ROSE_ALLOC_SLOT_P2, out) != 0) { perror("ALLOC"); return -1; }
	memset(p->base + out->payload_off, tag, size);
	return 0;
}

static int publish(struct part *p, int topic_id, uint32_t slot_id,
		   uint64_t msg_size, const uint64_t *refs, uint32_t nrefs)
{
	struct rose_p2_publish pm;

	memset(&pm, 0, sizeof(pm));
	pm.node_id = p->node_id;
	pm.topic_id = topic_id;
	pm.slot_id = slot_id;
	pm.msg_size = msg_size;
	pm.ref_count = nrefs;
	for (uint32_t i = 0; i < nrefs; i++)
		pm.ref_vaddrs[i] = refs[i];
	if (ioctl(p->fd, ROSE_PUBLISH_P2, &pm) != 0) { perror("PUBLISH"); return -1; }
	return 0;
}

static int take(struct part *p, int topic_id, int sub_id, struct rose_p2_take *tk)
{
	memset(tk, 0, sizeof(*tk));
	tk->topic_id = topic_id;
	tk->sub_id = sub_id;
	if (ioctl(p->fd, ROSE_TAKE_P2, tk) != 0) { perror("TAKE"); return -1; }
	return 0;
}

static void return_slot(struct part *p, const struct rose_p2_take *tk)
{
	struct rose_p2_return rt;
	memset(&rt, 0, sizeof(rt));
	rt.src_node_id = tk->src_node_id;
	rt.slot_id = tk->slot_id;
	ioctl(p->fd, ROSE_RETURN_SLOT_P2, &rt);
}

static unsigned read_counter(const char *name)
{
	char path[128];
	unsigned v = 0;
	FILE *f;

	snprintf(path, sizeof(path), "/sys/module/rose_core/parameters/%s", name);
	f = fopen(path, "r");
	if (!f) return 0;
	if (fscanf(f, "%u", &v) != 1) v = 0;
	fclose(f);
	return v;
}

int main(void)
{
	struct part pubA, pubB, sub;

	if (part_open(&pubA, "/mr_pubA") || part_open(&pubB, "/mr_pubB") ||
	    part_open(&sub, "/mr_sub"))
		return 1;
	printf("participants: pubA=node%d pubB=node%d sub=node%d\n\n",
	       pubA.node_id, pubB.node_id, sub.node_id);

	/* ── A: one publisher, many topics ─────────────────────────────── */
	printf("A. one publisher -> many topics\n");
	{
		const int NT = 4;
		int tid[NT], stid[NT], sid[NT], efd[NT];
		char name[64];
		int delivered = 0;

		for (int i = 0; i < NT; i++) {
			snprintf(name, sizeof(name), "/mr/a%d", i);
			if (make_topic(&pubA, name, 8, ROSE_DURABILITY_VOLATILE, &tid[i]))
				return 1;
			if (subscribe(&sub, name, 8, ROSE_DURABILITY_VOLATILE,
				      &stid[i], &sid[i], &efd[i]))
				return 1;
		}
		map_peer(&sub, pubA.node_id);

		for (int i = 0; i < NT; i++) {
			struct rose_p2_alloc a;
			if (alloc_payload(&pubA, PAYLOAD, (uint8_t)(0xA0 + i), &a))
				return 1;
			if (publish(&pubA, tid[i], a.slot_id, PAYLOAD, NULL, 0))
				return 1;
		}
		for (int i = 0; i < NT; i++) {
			struct rose_p2_take tk;
			if (take(&sub, stid[i], sid[i], &tk)) return 1;
			if (!tk.taken) continue;
			const uint8_t *d = (const uint8_t *)(uintptr_t)tk.vaddr;
			if (d[0] == (uint8_t)(0xA0 + i) && d[PAYLOAD - 1] == (uint8_t)(0xA0 + i))
				delivered++;
			return_slot(&sub, &tk);
		}
		check(delivered == NT,
		      "%d/%d topics delivered the right payload from one publisher",
		      delivered, NT);
	}

	/* ── B: many publishers, one topic ─────────────────────────────── */
	printf("\nB. many publishers -> one topic\n");
	{
		int tA, tB, st, sid, efd;
		int from_a = 0, from_b = 0, seen = 0;

		if (make_topic(&pubA, "/mr/shared", 8, ROSE_DURABILITY_VOLATILE, &tA)) return 1;
		if (make_topic(&pubB, "/mr/shared", 8, ROSE_DURABILITY_VOLATILE, &tB)) return 1;
		check(tA == tB, "both publishers resolved the same topic id (%d)", tA);
		if (subscribe(&sub, "/mr/shared", 8, ROSE_DURABILITY_VOLATILE,
			      &st, &sid, &efd)) return 1;
		map_peer(&sub, pubA.node_id);
		map_peer(&sub, pubB.node_id);

		for (int r = 0; r < 3; r++) {
			struct rose_p2_alloc a, b;
			if (alloc_payload(&pubA, PAYLOAD, 0xAA, &a)) return 1;
			if (publish(&pubA, tA, a.slot_id, PAYLOAD, NULL, 0)) return 1;
			if (alloc_payload(&pubB, PAYLOAD, 0xBB, &b)) return 1;
			if (publish(&pubB, tB, b.slot_id, PAYLOAD, NULL, 0)) return 1;
		}
		for (;;) {
			struct rose_p2_take tk;
			if (take(&sub, st, sid, &tk)) return 1;
			if (!tk.taken) break;
			seen++;
			const uint8_t *d = (const uint8_t *)(uintptr_t)tk.vaddr;
			if ((int)tk.src_node_id == pubA.node_id && d[0] == 0xAA) from_a++;
			if ((int)tk.src_node_id == pubB.node_id && d[0] == 0xBB) from_b++;
			return_slot(&sub, &tk);
		}
		check(seen == 6, "subscriber saw all 6 messages (%d)", seen);
		check(from_a == 3 && from_b == 3,
		      "each message carried its own source band and payload (A=%d B=%d)",
		      from_a, from_b);
	}

	/* ── C: one payload, two messages, two topics ──────────────────── */
	printf("\nC. one payload referenced by two messages on two topics\n");
	{
		int t1, t2, st1, st2, s1, s2, e1, e2;
		struct rose_p2_alloc data, m1, m2;
		uint64_t ref;
		int ok1 = 0, ok2 = 0;

		if (make_topic(&pubA, "/mr/c1", 8, ROSE_DURABILITY_VOLATILE, &t1)) return 1;
		if (make_topic(&pubA, "/mr/c2", 8, ROSE_DURABILITY_VOLATILE, &t2)) return 1;
		if (subscribe(&sub, "/mr/c1", 8, ROSE_DURABILITY_VOLATILE, &st1, &s1, &e1)) return 1;
		if (subscribe(&sub, "/mr/c2", 8, ROSE_DURABILITY_VOLATILE, &st2, &s2, &e2)) return 1;
		map_peer(&sub, pubA.node_id);

		if (alloc_payload(&pubA, PAYLOAD, 0xCC, &data)) return 1;
		ref = ROSE_NODE_BASE_VADDR(pubA.node_id) + data.payload_off;

		if (alloc_payload(&pubA, 4096, 0x11, &m1)) return 1;
		if (alloc_payload(&pubA, 4096, 0x22, &m2)) return 1;
		if (publish(&pubA, t1, m1.slot_id, 4096, &ref, 1)) return 1;
		if (publish(&pubA, t2, m2.slot_id, 4096, &ref, 1)) return 1;

		/* The publisher lets go of everything straight after publishing —
		 * the normal rclcpp pattern. The shared payload must survive until
		 * BOTH subscribers have taken it. */
		struct rose_p2_free fr;
		memset(&fr, 0, sizeof(fr));
		fr.node_id = pubA.node_id;
		fr.payload_off = data.payload_off;
		ioctl(pubA.fd, ROSE_FREE_SLOT, &fr);

		struct rose_p2_take tk;
		if (take(&sub, st1, s1, &tk)) return 1;
		if (tk.taken) {
			const uint8_t *d = (const uint8_t *)(uintptr_t)ref;
			ok1 = (d[0] == 0xCC && d[PAYLOAD - 1] == 0xCC);
			return_slot(&sub, &tk);
		}
		if (take(&sub, st2, s2, &tk)) return 1;
		if (tk.taken) {
			const uint8_t *d = (const uint8_t *)(uintptr_t)ref;
			ok2 = (d[0] == 0xCC && d[PAYLOAD - 1] == 0xCC);
			return_slot(&sub, &tk);
		}
		check(ok1 && ok2,
		      "shared payload survived the publisher's free() for both takers (%d,%d)",
		      ok1, ok2);
	}

	/* ── D: case C with durability on both topics ──────────────────── */
	printf("\nD. shared payload, TRANSIENT_LOCAL on two topics\n");
	{
		unsigned refused_before = read_counter("retain_refused_total");
		unsigned broken_before = read_counter("retain_broken_total");
		int t1, t2, st1, st2, s1, s2, e1, e2;
		struct rose_p2_alloc data, m1, m2;
		uint64_t ref;
		int got1 = 0, got2 = 0;

		if (make_topic(&pubA, "/mr/d1", 4, ROSE_DURABILITY_TRANSIENT_LOCAL, &t1)) return 1;
		if (make_topic(&pubA, "/mr/d2", 4, ROSE_DURABILITY_TRANSIENT_LOCAL, &t2)) return 1;

		if (alloc_payload(&pubA, PAYLOAD, 0xDD, &data)) return 1;
		ref = ROSE_NODE_BASE_VADDR(pubA.node_id) + data.payload_off;
		if (alloc_payload(&pubA, 4096, 0x33, &m1)) return 1;
		if (alloc_payload(&pubA, 4096, 0x44, &m2)) return 1;
		if (publish(&pubA, t1, m1.slot_id, 4096, &ref, 1)) return 1;
		if (publish(&pubA, t2, m2.slot_id, 4096, &ref, 1)) return 1;

		check(read_counter("retain_refused_total") == refused_before,
		      "both retentions accepted (no mistracking fallback)");

		/* Late joiners on both topics must each receive their message. */
		if (subscribe(&sub, "/mr/d1", 8, ROSE_DURABILITY_TRANSIENT_LOCAL,
			      &st1, &s1, &e1)) return 1;
		if (subscribe(&sub, "/mr/d2", 8, ROSE_DURABILITY_TRANSIENT_LOCAL,
			      &st2, &s2, &e2)) return 1;
		map_peer(&sub, pubA.node_id);

		struct rose_p2_take tk;
		if (take(&sub, st1, s1, &tk)) return 1;
		got1 = tk.taken;
		if (tk.taken) return_slot(&sub, &tk);
		if (take(&sub, st2, s2, &tk)) return 1;
		got2 = tk.taken;
		if (tk.taken) return_slot(&sub, &tk);
		check(got1 && got2,
		      "a late joiner on each topic received the retained message (%d,%d)",
		      got1, got2);

		/* Now rewrite the shared payload in place. BOTH snapshots are
		 * destroyed by that one write; with a single-master field only one
		 * was ever reported. */
		memset(pubA.base + data.payload_off, 0xEE, PAYLOAD);
		unsigned broken = read_counter("retain_broken_total") - broken_before;
		check(broken >= 2,
		      "one write to a shared payload broke BOTH snapshots (broken=%u)",
		      broken);
	}

	/* ── E: master-list overflow is refused, not mistracked ────────── */
	printf("\nE. more retaining messages than a payload can track\n");
	{
		unsigned refused_before = read_counter("retain_refused_total");
		/* 8 is ROSE_RETAIN_MAX_MASTERS, the per-payload master list length.
		 * It is kernel-internal (rose_core.c), not in rose_ioctl.h, so it is
		 * repeated here; two topics past it must be refused. */
		const int NT = 8 + 2;
		struct rose_p2_alloc data;
		uint64_t ref;
		char name[64];
		int accepted = 0;

		if (alloc_payload(&pubA, PAYLOAD, 0xFF, &data)) return 1;
		ref = ROSE_NODE_BASE_VADDR(pubA.node_id) + data.payload_off;

		for (int i = 0; i < NT; i++) {
			struct rose_p2_alloc m;
			int t;
			snprintf(name, sizeof(name), "/mr/e%d", i);
			if (make_topic(&pubA, name, 4, ROSE_DURABILITY_TRANSIENT_LOCAL, &t))
				return 1;
			if (alloc_payload(&pubA, 4096, (uint8_t)i, &m)) return 1;
			if (publish(&pubA, t, m.slot_id, 4096, &ref, 1) == 0)
				accepted++;
		}
		unsigned refused = read_counter("retain_refused_total") - refused_before;
		check(accepted == NT,
		      "every publish still succeeded (%d/%d) — overflow degrades "
		      "durability, it does not fail the message", accepted, NT);
		check(refused >= 1,
		      "the excess retentions were refused and counted (refused=%u)",
		      refused);
	}

	printf("\nsummary: fail=%d\n", fails);
	close(pubA.fd); close(pubB.fd); close(sub.fd);
	return fails ? 1 : 0;
}
