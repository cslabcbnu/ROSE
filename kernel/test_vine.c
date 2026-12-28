// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* test_vine.c : one topic across a Vine link, checked at the far end.
 *
 *   test_vine recv tcp|udp PORT TOPIC EXPECT SECONDS [HOLD]
 *   test_vine send tcp|udp IP PORT TOPIC COUNT SIZE HZ [REFSIZE]
 *   test_vine sub  TOPIC EXPECT SECONDS [HOLD]        the subscriber alone
 *   test_vine pub  TOPIC COUNT SIZE HZ [REFSIZE]      the publisher alone
 *
 * sub and pub open no link: they are what a program on a host with links
 * already up (see rose_vine_tool.c) looks like. pub waits VINE_PUB_DELAY
 * seconds (default 3) before its first message.
 *
 * send: a publisher that knows nothing about the network (CREATE_NODE,
 * ALLOC_SLOT, PUBLISH) and, on a second fd, the link (VINE_CONNECT,
 * VINE_EXPORT). It publishes once the other host has asked for the topic, or
 * after VINE_WAIT_REQ seconds (default 10) regardless, in which case nothing
 * should be sent. Each message records the address it lives at; with REFSIZE it
 * also points into a second slot, as a message with a data vector does.
 *
 * recv: the link's receiving end (VINE_LISTEN) and, on a second fd, an
 * ordinary subscriber. For every message it checks that the address it is
 * handed is the one the message had on the sender, that the bytes are the
 * sender's, and that the pointer inside leads to the referenced data. It stops
 * after EXPECT messages, after SECONDS, or once nothing has arrived for three
 * seconds after the first message. HOLD keeps that many messages unreturned
 * to the end and then reads them again: whatever arrives for their addresses
 * meanwhile must have been dropped, not written over them.
 *
 * VINE_REUSE_REF=1 (both ends): the sender keeps ONE referenced slot and fills
 * it again for every message, as a publisher that keeps its message object
 * does. A reader of an earlier message then sees the later data, here as on
 * the sender; what it must never be left with is a mix of two messages. The
 * receiver counts referenced data that stays such a mix ("torn").
 *
 * Both ends need the module loaded with a range of their own, e.g.
 *   insmod rose_core.ko host_id=0 host_nodes=32     (and host_id=1 on the other) */
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include "rose_ioctl.h"

#define MAGIC 0x56494e4554455354ull   /* "VINETEST" */

struct tmsg {
	uint64_t magic;
	uint32_t seq;
	uint32_t body_len;
	uint64_t self;       /* where this message lives on the sender */
	uint64_t ref;        /* pointer into the referenced slot, or 0 */
	uint64_t ref_len;
	uint8_t  body[];
};

static uint8_t pat(uint32_t seq, uint64_t i, uint8_t salt)
{
	return (uint8_t)(seq * 31 + i * 7 + salt);
}

static double now_s(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

static int map_node(int fd, uint32_t node, int prot, uint64_t *base)
{
	struct rose_p2_map_node mn;

	memset(&mn, 0, sizeof(mn));
	mn.node_id = node;
	if (ioctl(fd, ROSE_MAP_NODE, &mn))
		return -1;
	if (mmap((void *)(uintptr_t)mn.vaddr, mn.size, prot, MAP_SHARED | MAP_FIXED_NOREPLACE, fd,
		 (off_t)node * getpagesize()) == MAP_FAILED && errno != EEXIST)
		return -1;
	if (base)
		*base = mn.vaddr;
	return 0;
}

static int endpoint(struct rose_vine_endpoint *ep, const char *proto, const char *ip, const char *port)
{
	memset(ep, 0, sizeof(*ep));
	ep->proto = !strcmp(proto, "tcp") ? ROSE_VINE_TCP : !strcmp(proto, "udp") ? ROSE_VINE_UDP : 0;
	ep->port = (uint16_t)atoi(port);
	if (ip && inet_pton(AF_INET, ip, &ep->addr) != 1)
		return -1;
	return ep->proto && ep->port ? 0 : -1;
}

static void status_line(int fl, const char *who)
{
	static const char *st[] = { "idle", "up", "refused" };
	struct rose_vine_status s;

	if (ioctl(fl, ROSE_VINE_STATUS, &s))
		return;
	printf("  %s link: %s, peer host %u, topics %u asked %u | tx %llu msgs in %llu sends (%llu pieces) %llu bytes skipped %llu | rx %llu msgs %llu bytes, dropped: conflict %llu incomplete %llu refused %llu bad %llu\n",
	       who, s.state < 3 ? st[s.state] : "?", s.peer.host_id, s.exports, s.requested,
	       (unsigned long long)s.tx_msgs, (unsigned long long)s.tx_sends, (unsigned long long)s.tx_records, (unsigned long long)s.tx_bytes, (unsigned long long)s.tx_skipped,
	       (unsigned long long)s.rx_msgs, (unsigned long long)s.rx_bytes, (unsigned long long)s.rx_conflict,
	       (unsigned long long)s.rx_incomplete, (unsigned long long)s.rx_refused, (unsigned long long)s.rx_bad);
}

static int reuse_ref;

/* With a reused buffer: 0 if the referenced data is one message's, whole. */
static int ref_whole(const uint8_t *r, uint64_t len)
{
	uint8_t s = (uint8_t)((uint8_t)(r[0] - 2) * 223);   /* 31 * 223 = 1 (mod 256) */
	uint64_t i;

	for (i = 0; i < len; i++)
		if (r[i] != pat(s, i, 2))
			return 1;
	return 0;
}

/* 0 if the message at vaddr is exactly what the sender wrote for its seq. */
static int verify(uint64_t vaddr, uint32_t *seq_out, int *addr_ok)
{
	const struct tmsg *m = (const void *)(uintptr_t)vaddr;
	uint64_t i;

	if (m->magic != MAGIC)
		return 1;
	*seq_out = m->seq;
	*addr_ok = m->self == vaddr;
	for (i = 0; i < m->body_len; i++)
		if (m->body[i] != pat(m->seq, i, 1))
			return 2;
	if (m->ref) {
		const uint8_t *r = (const void *)(uintptr_t)m->ref;

		if (reuse_ref) {
			/* being replaced right now is not torn: look again */
			for (i = 0; i < 10 && ref_whole(r, m->ref_len); i++)
				usleep(10000);
			return i < 10 ? 0 : 4;
		}
		for (i = 0; i < m->ref_len; i++)
			if (r[i] != pat(m->seq, i, 2))
				return 3;
	}
	return 0;
}

static int do_recv(int argc, char **argv)
{
	double t_sub = 0, t_first = 0;
	struct rose_vine_endpoint ep;
	struct rose_node_info ni;
	struct rose_topic_info si;
	struct rose_vine_status st;
	int link = !strcmp(argv[1], "recv");
	int fl = -1, fs, efd, expect = atoi(argv[5]), hold = argc > 7 ? atoi(argv[7]) : 0;
	double deadline = now_s() + atof(argv[6]), last_rx = 0;
	unsigned char mapped[ROSE_MAX_NODES] = { 0 };
	struct { uint32_t node, slot; uint64_t vaddr; uint32_t seq; } held[64];
	int got = 0, bad = 0, addr_bad = 0, order_bad = 0, ptr_msgs = 0, nheld = 0, i;
	uint32_t first = 0, last = 0, held_bad = 0, torn = 0;

	if (link && endpoint(&ep, argv[2], NULL, argv[3])) { fprintf(stderr, "bad endpoint\n"); return 2; }
	if (hold > 64) hold = 64;
	fs = open("/dev/rose", O_RDWR);
	if (link) fl = open("/dev/rose", O_RDWR);
	if ((link && fl < 0) || fs < 0) { perror("open /dev/rose"); return 2; }
	if (link && ioctl(fl, ROSE_VINE_LISTEN, &ep)) { perror("VINE_LISTEN"); return 2; }

	memset(&ni, 0, sizeof(ni)); strcpy(ni.name, "vine_recv");
	if (ioctl(fs, ROSE_CREATE_NODE, &ni)) { perror("CREATE_NODE"); return 2; }
	efd = eventfd(0, EFD_NONBLOCK);
	memset(&si, 0, sizeof(si));
	snprintf(si.topic_name, sizeof(si.topic_name), "%s", argv[4]);
	si.node_id = ni.node_id; si.eventfd = efd;
	si.qos.history = ROSE_HISTORY_KEEP_LAST; si.qos.depth = 16;
	if (ioctl(fs, ROSE_SUBSCRIBE, &si)) { perror("SUBSCRIBE"); return 2; }
	t_sub = now_s();

	while (got < expect && now_s() < deadline && !(got && now_s() - last_rx > 3.0)) {
		struct pollfd p = { .fd = efd, .events = POLLIN };
		uint64_t v;

		poll(&p, 1, reuse_ref ? 50 : 100);
		if (read(efd, &v, sizeof(v)) < 0 && errno != EAGAIN) break;
		/* A message given up half-way leaves its mark until the next whole
		 * one arrives: look in between (send slowly for this). */
		for (i = 0; reuse_ref && i < nheld; i++) {
			uint32_t seq = 0;
			int aok = 0;

			if (verify(held[i].vaddr, &seq, &aok) == 4) { torn++; break; }
		}
		for (;;) {
			struct rose_p2_take tk;
			uint32_t seq = 0;
			int aok = 0, r;

			memset(&tk, 0, sizeof(tk)); tk.topic_id = si.topic_id; tk.sub_id = si.sub_id;
			if (ioctl(fs, ROSE_TAKE_P2, &tk) || !tk.taken) break;
			/* the sender's band, mapped here at the address it has there */
			if (!mapped[tk.src_node_id]) {
				if (map_node(fs, tk.src_node_id, PROT_READ, NULL)) { perror("MAP_NODE (mirror)"); return 2; }
				mapped[tk.src_node_id] = 1;
			}
			r = verify(tk.vaddr, &seq, &aok);
			if (r == 4) torn++;
			if (r) bad++;
			else {
				if (!aok) addr_bad++;
				if (got && seq <= last) order_bad++;
				if (!got) { first = seq; t_first = now_s(); }
				last = seq;
				if (((const struct tmsg *)(uintptr_t)tk.vaddr)->ref) ptr_msgs++;
			}
			got++;
			last_rx = now_s();
			if (!r && nheld < hold) {
				held[nheld].node = tk.src_node_id; held[nheld].slot = tk.slot_id;
				held[nheld].vaddr = tk.vaddr; held[nheld].seq = seq; nheld++;
			} else {
				struct rose_p2_return rt = { tk.src_node_id, tk.slot_id };
				ioctl(fs, ROSE_RETURN_SLOT_P2, &rt);
			}
		}
	}
	/* The held messages were never returned: they must still read as the
	 * messages they were, whatever the sender did with those addresses. */
	for (i = 0; i < nheld; i++) {
		uint32_t seq = 0;
		int aok = 0;

		int r = verify(held[i].vaddr, &seq, &aok);

		if (r == 4) torn++;
		if (r || seq != held[i].seq || !aok) held_bad++;
	}
	memset(&st, 0, sizeof(st));
	if (link) status_line(fl, "receiving");
	if (t_first > 0)
		printf("  first message %.1f ms after subscribing\n", (t_first - t_sub) * 1e3);
	printf("RECV %s %s: got %d of %d (seq %u..%u), corrupt %d, wrong address %d, out of order %d, with pointer %d, held %d (changed while held %u), torn %u\n",
	       argv[2], argv[4], got, expect, first, last, bad, addr_bad, order_bad, ptr_msgs, nheld, held_bad, torn);
	close(fs); if (link) close(fl);
	return (bad || addr_bad || order_bad || held_bad || !got) ? 1 : 0;
}

static int do_send(int argc, char **argv)
{
	struct rose_vine_endpoint ep;
	struct rose_vine_export ex;
	struct rose_vine_status st;
	struct rose_node_info ni;
	struct rose_topic_info ti;
	uint64_t base = 0, size = strtoull(argv[7], NULL, 0), ref = argc > 9 ? strtoull(argv[9], NULL, 0) : 0;
	int link = !strcmp(argv[1], "send");
	int fl = -1, fp, count = atoi(argv[6]), i, tries;
	uint8_t *keep_ref = NULL;
	double hz = atof(argv[8]), t0, wait_req = getenv("VINE_WAIT_REQ") ? atof(getenv("VINE_WAIT_REQ")) : 10.0;

	if (link && endpoint(&ep, argv[2], argv[3], argv[4])) { fprintf(stderr, "bad endpoint\n"); return 2; }
	if (size < 16) size = 16;
	fp = open("/dev/rose", O_RDWR);
	if (link) fl = open("/dev/rose", O_RDWR);
	if ((link && fl < 0) || fp < 0) { perror("open /dev/rose"); return 2; }

	/* the publisher: nothing here knows about the link */
	memset(&ni, 0, sizeof(ni)); strcpy(ni.name, "vine_send");
	if (ioctl(fp, ROSE_CREATE_NODE, &ni)) { perror("CREATE_NODE"); return 2; }
	if (map_node(fp, ni.node_id, PROT_READ | PROT_WRITE, &base)) { perror("MAP_NODE"); return 2; }
	memset(&ti, 0, sizeof(ti));
	snprintf(ti.topic_name, sizeof(ti.topic_name), "%s", argv[5]);
	snprintf(ti.type_name, sizeof(ti.type_name), "vine_test/msg/T");
	ti.layout_hash = 0x1122334455667788ull;
	ti.node_id = ni.node_id; ti.eventfd = -1;
	ti.qos.history = ROSE_HISTORY_KEEP_LAST; ti.qos.depth = 16;
	if (ioctl(fp, ROSE_CREATE_TOPIC, &ti)) { perror("CREATE_TOPIC"); return 2; }

	/* the link */
	memset(&st, 0, sizeof(st));
	if (link) {
		if (ioctl(fl, ROSE_VINE_CONNECT, &ep)) { perror("VINE_CONNECT"); return 2; }
		memset(&ex, 0, sizeof(ex));
		snprintf(ex.topic_name, sizeof(ex.topic_name), "%s", argv[5]);
		if (ioctl(fl, ROSE_VINE_EXPORT, &ex)) { perror("VINE_EXPORT"); return 2; }
		for (tries = 0; tries < 150; tries++) {
			memset(&st, 0, sizeof(st)); ioctl(fl, ROSE_VINE_STATUS, &st);
			if (st.state != ROSE_VINE_ST_IDLE) break;
			usleep(100000);
		}
		if (st.state != ROSE_VINE_ST_UP) {
			status_line(fl, "sending");
			printf("SEND %s %s: link not up (%s)\n", argv[2], argv[5],
			       st.state == ROSE_VINE_ST_REFUSED ? "refused: profiles differ" : "no answer");
			return st.state == ROSE_VINE_ST_REFUSED ? 3 : 4;
		}
		/* nothing is sent until the other host asks for the topic */
		for (t0 = now_s(); now_s() - t0 < wait_req; usleep(50000)) {
			memset(&st, 0, sizeof(st)); ioctl(fl, ROSE_VINE_STATUS, &st);
			if (st.requested) break;
		}
		if (!st.requested)
			printf("SEND %s %s: the other host has not asked for the topic; publishing anyway\n", argv[2], argv[5]);
	} else {
		usleep((useconds_t)((getenv("VINE_PUB_DELAY") ? atof(getenv("VINE_PUB_DELAY")) : 3.0) * 1e6));
	}

	t0 = now_s();
	for (i = 0; i < count; i++) {
		struct rose_p2_alloc a, r;
		struct rose_p2_publish pm;
		struct tmsg *m;
		uint64_t k, body = size > sizeof(*m) ? size - sizeof(*m) : 0;
		double due = t0 + i / hz, n = now_s();

		if (due > n) usleep((useconds_t)((due - n) * 1e6));
		memset(&a, 0, sizeof(a)); a.node_id = ni.node_id; a.size = sizeof(*m) + body;
		if (ioctl(fp, ROSE_ALLOC_SLOT_P2, &a)) { perror("ALLOC"); return 2; }
		m = (void *)(uintptr_t)(base + a.payload_off);
		m->magic = MAGIC; m->seq = (uint32_t)i; m->body_len = (uint32_t)body;
		m->self = (uint64_t)(uintptr_t)m; m->ref = 0; m->ref_len = 0;
		for (k = 0; k < body; k++) m->body[k] = pat((uint32_t)i, k, 1);
		memset(&pm, 0, sizeof(pm));
		if (ref) {
			uint8_t *rp;

			if (keep_ref) {
				rp = keep_ref;
			} else {
				memset(&r, 0, sizeof(r)); r.node_id = ni.node_id; r.size = ref;
				if (ioctl(fp, ROSE_ALLOC_SLOT_P2, &r)) { perror("ALLOC ref"); return 2; }
				rp = (void *)(uintptr_t)(base + r.payload_off);
				if (reuse_ref) keep_ref = rp;
			}
			for (k = 0; k < ref; k++) rp[k] = pat((uint32_t)i, k, 2);
			m->ref = (uint64_t)(uintptr_t)rp; m->ref_len = ref;
			pm.ref_vaddrs[0] = m->ref; pm.ref_count = 1;
		}
		pm.slot_id = a.slot_id; pm.topic_id = ti.topic_id; pm.node_id = ni.node_id;
		pm.msg_size = sizeof(*m) + body;
		pm.flags = ROSE_P2_PUB_RELEASE | (reuse_ref ? 0 : ROSE_P2_PUB_RELEASE_REFS);
		if (ioctl(fp, ROSE_PUBLISH_P2, &pm)) { perror("PUBLISH"); return 2; }
	}
	/* publishing does not wait for the link; give it time to drain */
	for (tries = 0; link && tries < 100; tries++) {
		uint64_t before;

		memset(&st, 0, sizeof(st)); ioctl(fl, ROSE_VINE_STATUS, &st);
		before = st.tx_msgs + st.tx_skipped;
		usleep(100000);
		memset(&st, 0, sizeof(st)); ioctl(fl, ROSE_VINE_STATUS, &st);
		if (st.tx_msgs + st.tx_skipped == before && !st.held && tries >= 3) break;
	}
	if (link) status_line(fl, "sending");
	else sleep(2);       /* stay a publisher until a link has read the last messages */
	printf("SEND %s %s: published %d x %llu bytes%s at %.0f Hz in %.2f s", argv[2], argv[5],
	       count, (unsigned long long)size, ref ? " + referenced slot" : "", hz, now_s() - t0);
	if (link) printf(", link sent %llu, still held %u", (unsigned long long)st.tx_msgs, st.held);
	printf("\n");
	close(fp); if (link) close(fl);
	return 0;
}

int main(int argc, char **argv)
{
	char *a[11] = { argv[0], argv[1], "local", "-", "-" };
	int i;

	setvbuf(stdout, NULL, _IOLBF, 0);
	reuse_ref = getenv("VINE_REUSE_REF") && atoi(getenv("VINE_REUSE_REF"));
	if (argc >= 7 && !strcmp(argv[1], "recv")) return do_recv(argc, argv);
	if (argc >= 9 && !strcmp(argv[1], "send")) return do_send(argc, argv);
	if (argc >= 5 && argc <= 6 && !strcmp(argv[1], "sub")) {
		for (i = 2; i < argc; i++) a[i + 2] = argv[i];
		return do_recv(argc + 2, a);
	}
	if (argc >= 6 && argc <= 7 && !strcmp(argv[1], "pub")) {
		for (i = 2; i < argc; i++) a[i + 3] = argv[i];
		return do_send(argc + 3, a);
	}
	fprintf(stderr, "usage: %s recv tcp|udp PORT TOPIC EXPECT SECONDS [HOLD]\n"
			"       %s send tcp|udp IP PORT TOPIC COUNT SIZE HZ [REFSIZE]\n"
			"       %s sub TOPIC EXPECT SECONDS [HOLD]\n"
			"       %s pub TOPIC COUNT SIZE HZ [REFSIZE]\n", argv[0], argv[0], argv[0], argv[0]);
	return 2;
}
