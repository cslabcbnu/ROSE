// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* rose_vine.c : links between hosts. Part of rose_core (included by
 * rose_core.c, since it works on the module's internal structures).
 *
 * A link is one direction between two hosts, opened from the host that has the
 * publishers. That host advertises its topics; the other asks for those it has
 * subscribers on; from then on the sending end, a kernel thread, reads the
 * topic's ring as a subscriber and writes each message to the peer, and the
 * receiving end, another kernel thread, places each message in the mirror of
 * the band it came from, at the address it had on the sender, and registers it
 * in the local topic's ring. Neither a publisher nor a subscriber takes part.
 *
 *   A (publishers)                            B (subscribers)
 *     TOPIC   "I publish /t"            -->   is anyone here subscribed to /t?
 *                                       <--   REQUEST  "send me /t" (renewed)
 *     checks the layout, subscribes
 *     DATA    ring entry + pages        -->   same address, local ring, wake
 *
 * Three layers, and only the last differs between transports:
 *   what is said    wire messages (rose_vine_wire.h): HELLO, TOPIC, REQUEST, DATA
 *   what is done    the sender's take/send/return loop, the receiver's
 *                   begin/fill/commit of a mirrored message
 *   how bytes move  struct rose_vine_xport: a stream (TCP) or datagrams (UDP)
 *
 * The publish ring is the link's queue. A sender that cannot keep up does not
 * slow the publisher: the ring laps it and it continues with the newest
 * message, as a slow local subscriber would.
 *
 * The sending end does not copy: it hands the network stack references to the
 * message's pages, and keeps the message (as a subscriber that has not returned
 * it) until the stack has let go of them. The receiving end copies once, from
 * the socket to where the message lives. On datagrams, messages that are
 * waiting together leave in one datagram. */
#include <linux/kthread.h>
#include <linux/net.h>
#include <linux/in.h>
#include <linux/tcp.h>
#include <linux/udp.h>
#include <linux/random.h>
#include <linux/delay.h>
#include <linux/nsproxy.h>
#include <linux/bvec.h>
#include <linux/uio.h>
#include <linux/stringhash.h>
#include <net/sock.h>
#include <net/tcp.h>
#include <net/net_namespace.h>
#include <net/route.h>
#include "rose_vine_wire.h"

/* Receive buffer of a UDP link's socket. A message is thousands of datagrams
 * arriving faster than one thread places them, and the system default (about
 * 200 KB) holds a fraction of one large message. Set directly, so it is not
 * capped by net.core.rmem_max. 0 = leave the system default. */
/* A message of many fragments costs one trip through the network stack per
 * datagram when each is sent by itself (about 750 for 1 MB). With this on, the
 * fragments of such a message are made the same size and handed over many at a
 * time; the stack, or the device, cuts them into datagrams (UDP GSO). The
 * receiving end sees ordinary datagrams. The bytes are copied once on the way,
 * as a socket buffer cannot reference that many separate pieces. */
static bool vine_udp_gso = true;
module_param(vine_udp_gso, bool, 0644);
MODULE_PARM_DESC(vine_udp_gso, "Send the fragments of a large message many per send call (UDP GSO); 0 = one send call per datagram");

/* The other half: let the stack hand a run of same-size datagrams from one
 * sender to the link as one read (UDP GRO) instead of one read per datagram. */
static bool vine_udp_gro = true;
module_param(vine_udp_gro, bool, 0644);
MODULE_PARM_DESC(vine_udp_gro, "Take runs of datagrams from a UDP link in one read (UDP GRO); 0 = one read per datagram");

/* A datagram socket lets only so many bytes wait for the device at a time
 * (about 208 KB by default) and the sender sleeps until some have left, several
 * times per large message. 0 leaves the system default. */
static unsigned int vine_udp_sndbuf_kb;
module_param(vine_udp_sndbuf_kb, uint, 0644);
MODULE_PARM_DESC(vine_udp_sndbuf_kb, "Send buffer of a UDP Vine link, in KB (0 = system default)");

static unsigned int vine_udp_rcvbuf_kb = 4096;
module_param(vine_udp_rcvbuf_kb, uint, 0644);
MODULE_PARM_DESC(vine_udp_rcvbuf_kb, "Receive buffer of a UDP Vine link, in KB (0 = system default)");

/* Send page references instead of copies (see vine_tx_reap for what that asks
 * of slot lifetime). 0 copies into the socket, as a user program's send does.
 * Read when a link is opened. */
/* Two thread hand-offs a small message does not need.
 *
 * Sending: a publish of up to this many KB sends on the link from the
 * publisher's own context when the link is free, instead of waking the link's
 * thread to do it. 0 = always the thread.
 *
 * Receiving: when data arrives the socket wakes the topic's subscribers
 * directly, and the first of them to call take places what arrived (see
 * rose_vine_pump), instead of the link's thread being woken to place it and
 * to wake them. The thread remains for what no take picks up. */
static unsigned int vine_inline_tx_kb = 16;
module_param(vine_inline_tx_kb, uint, 0644);
MODULE_PARM_DESC(vine_inline_tx_kb, "Publishes up to this size are sent on a Vine link from the publisher's context (KB, 0 = never)");
static bool vine_inline_rx = true;
module_param(vine_inline_rx, bool, 0644);
MODULE_PARM_DESC(vine_inline_rx, "Arriving Vine data wakes subscribers directly and is placed by their take");

/* The address of a message must not come back while the other host may still
 * hold the message before it. The publisher's allocator reuses a freed range
 * at once when it is larger than quarantine_mb, a subscriber there holds a
 * message until its next take, and what arrives at an address still held is
 * refused: so every message after the first was refused, and the take that
 * would have let go never came.
 *
 * The sending end therefore keeps the message it sent last on each topic,
 * as a reader that has not returned it, until it has taken the next one. The
 * next one was allocated while the last was still kept, so two messages in a
 * row never share an address, whatever their size. A subscriber more than one
 * message behind can still be refused a message, as it can be lapped. */
static bool vine_keep_last = true;
module_param(vine_keep_last, bool, 0644);
/* A referenced segment that is the slot an earlier message left (a publisher
 * that keeps its data buffer) is written again in place, under whoever still
 * reads the earlier message. If the new message is then given up, a fragment
 * lost, the slot would stay part old, part new: the earlier message is damaged
 * and nothing replaces it. Such a segment is therefore collected beside the
 * arena and copied in once the message is whole, which costs one more copy of
 * it. 0: never (write in place), 1: on datagram links, where giving up is
 * ordinary, 2: on every link (a stream gives up only when it breaks, but
 * writes for as long as the message takes to arrive). */
static unsigned int vine_stage_shared = 1;
module_param(vine_stage_shared, uint, 0644);
/* Testing only: a receiving datagram link throws away every Nth data fragment. */
static unsigned int vine_test_drop;
module_param(vine_test_drop, uint, 0644);
MODULE_PARM_DESC(vine_keep_last, "A sending Vine link keeps each topic's last sent message until the next is taken");

static bool vine_zerocopy = true;
module_param(vine_zerocopy, bool, 0644);
MODULE_PARM_DESC(vine_zerocopy, "Vine links send references to message pages instead of copying them");

#define ROSE_VINE_ROLE_TX      1
#define ROSE_VINE_ROLE_RX      2
#define ROSE_VINE_MAX_EXPORTS  64       /* topics a link advertises */
#define ROSE_VINE_MAX_NAMES    32       /* topics named by VINE_EXPORT */
#define ROSE_VINE_ASM_MAX      8        /* messages being put together at once */
#define ROSE_VINE_DGRAM_MAX    1472     /* UDP payload that fits a 1500-byte Ethernet frame */
#define ROSE_VINE_THDR_MAX     sizeof(struct rose_vine_wtopic)
#define ROSE_VINE_FRAG_MAX     (1u << 20)
#define ROSE_VINE_OUT_BV       128
#define ROSE_VINE_RXBUF        65536    /* a datagram, or a run of them joined by the stack */      /* pieces in one send call: headers and page runs */
#define ROSE_VINE_HELD_MAX     24       /* messages sent whose pages may still be referenced */
#define ROSE_VINE_REQ_LIFE     (7 * HZ / 2)   /* a request not renewed for this long has lapsed */
#define ROSE_VINE_ANNOUNCE     HZ       /* how often topics (and, on datagrams, HELLO) are repeated */
#define ROSE_VINE_PEERS_MAX    32       /* hosts a group link keeps the requests of */

struct rose_vine_link;

/* How bytes move. Everything else is shared. */
struct rose_vine_xport {
	const char *name;
	bool stream;         /* wire messages follow one another, all arrive, in order */
	int  sock_type;
	int  sock_proto;
};

static const struct rose_vine_xport rose_vine_tcp = {
	.name = "tcp", .stream = true,  .sock_type = SOCK_STREAM, .sock_proto = IPPROTO_TCP,
};
static const struct rose_vine_xport rose_vine_udp = {
	.name = "udp", .stream = false, .sock_type = SOCK_DGRAM,  .sock_proto = IPPROTO_UDP,
};

/* What the next send call will carry. Headers are written into a page of
 * their own so that they can be referenced exactly like payload. */
struct vine_out {
	struct page *hp;
	u32 hoff;
	struct bio_vec bv[ROSE_VINE_OUT_BV];
	u32 n, recs;
	size_t len;
};

/* A message being put together on the receiving end. */
struct rose_vine_asm {
	bool used;
	bool dropped;        /* refused (conflict, bad): skip the rest of its fragments */
	u32  node_id, topic_ref, msg_seq;
	u32  frag_cnt, got;
	u64  msg_size, bytes, total;
	int  topic_id;
	unsigned long *bits; /* fragments seen */
	unsigned long stamp;
	void *stage[ROSE_MIRROR_MAX_SEGS];   /* vine_stage_shared: a shared segment until the message is whole */
	struct rose_mirror_msg mm;
};

struct rose_vine_link {
	struct file *f;                 /* the owner: every subscription, mirror and slot is its */
	struct net  *net;
	const struct rose_vine_xport *x;
	u32 role, proto;
	struct sockaddr_in addr;        /* tx: the peer, or the group; rx: where we listen */
	bool group;                     /* addr is a multicast group: one send reaches every host that joined */
	__be32 local;                   /* group: this host's address on the interface to use */
	bool grp_gso;                   /* group, tx: the interface takes runs of datagrams */
	struct { bool used; u32 host_id, boot; unsigned long seen; } peers[ROSE_VINE_PEERS_MAX];   /* group, tx */
	u32 peers_n;

	struct mutex sock_lock;         /* sock, lsock, stopping */
	struct socket *sock;            /* tx: to the peer; rx: the datagram socket or the accepted stream */
	struct socket *lsock;           /* rx stream: the listener */
	bool stopping;

	struct task_struct *task;
	wait_queue_head_t wq;
	atomic_t kicked;
	struct list_head links;         /* g_vine_links */
	struct mutex ctl_lock;          /* rx: one control message at a time on the socket */
	struct mutex tx_lock;           /* tx: the thread's pass, or a publisher sending inline */
	struct mutex rx_lock;           /* rx: the thread, or a take, reading the socket */
	atomic_t rx_pending;            /* rx: the socket has something nobody has read */
	struct timer_list rx_timer;     /* rx: wakes the thread for what no take picked up */
	bool wk_direct;                 /* rx: every local subscriber can be woken from the socket */
	u64 tx_inline, rx_inline;
	void (*saved_data_ready)(struct sock *sk);   /* tx: the socket's own, see vine_tx_data_ready() */

	/* sending end. exp[] is the thread's alone. */
	struct mutex lock;              /* names[] */
	char (*names)[ROSE_TOPIC_NAME_MAX];   /* VINE_EXPORT */
	u32 names_n;
	bool all;                       /* advertise every topic with a local publisher */
	bool zc;
	struct {
		bool valid;
		bool refused;           /* the other host expects another layout */
		int  topic_id;
		u32  name_hash;         /* the topic id could have been given to another topic since */
		int  sub_id;            /* -1 until the other host asks for the topic */
		unsigned long req_stamp;
		u32  want;              /* group: bit per peers[] slot that asks for it ... */
		unsigned long want_at[ROSE_VINE_PEERS_MAX];   /* ... and when it last did */
	} exp[ROSE_VINE_MAX_EXPORTS];
	u32 *scan_hash;
	u32 exp_n, req_n;
	bool announce_now;
	unsigned long next_announce;
	struct vine_out out;
	struct { u32 node_id, slot_id, end_seq; int topic_id; bool last; } held[ROSE_VINE_HELD_MAX];   /* oldest first */
	struct { bool valid; int topic_id; u32 node_id, slot_id; } keep[ROSE_VINE_MAX_EXPORTS];  /* vine_keep_last */
	bool rx_bulk;                   /* rx: a message is arriving in pieces; its pieces go to the thread */
	u32 held_n;

	/* the peer */
	u32 state;
	bool peer_seen;
	u32 peer_boot;
	struct rose_vine_profile peer;
	struct sockaddr_in peer_addr;   /* rx datagrams: where HELLO came from */

	/* receiving end */
	s16 *tmap;                      /* peer's topic_ref -> local topic id + 1; 0 unknown, -1 refused */
	unsigned long *lreg;            /* local topics this link is registered on as publisher */
	unsigned long *asked;           /* peer's topic_refs we have asked for */
	struct { u32 seq; bool has; } *done;   /* per topic_ref: the last message registered (datagram links) */
	u64 rx_stale;                   /* dropped: older than one already registered */
	u64 rx_unasked;                 /* group: for a topic another host asked for, not this one */
	u32 asked_n;
	struct rose_vine_asm *parts;
	u8 *buf;                        /* a datagram, or a stream's headers and skipped bytes */

	u64 tx_msgs, tx_bytes, tx_skipped, tx_sends, tx_records, tx_gso;
	bool gro;                /* the socket hands over runs of datagrams */
	u64 rx_reads, rx_dgrams;
	bool gso_off;            /* a batched send failed: one send call per datagram from then on */
	u64 rx_msgs, rx_bytes, rx_conflict, rx_incomplete, rx_refused, rx_bad;
	u64 rx_staged;                  /* bytes that went through a stage buffer */
	u32 test_n;
};

static u32 g_vine_boot;

static void rose_vine_kick(struct rose_vine_link *l)
{
	atomic_set(&l->kicked, 1);
	wake_up(&l->wq);
}

/* Every link of this host, for the two events that should not wait for the
 * next periodic advertisement: a publisher or a subscriber appearing here. */
static LIST_HEAD(g_vine_links);
static DEFINE_MUTEX(g_vine_links_lock);

/* Also asked from a publisher's or a reader's context (inline send, pump),
 * which is no kernel thread. */
static bool vine_stop(struct rose_vine_link *l)
{
	return READ_ONCE(l->stopping) ||
	       ((current->flags & PF_KTHREAD) && kthread_should_stop());
}

/* The subscribers a receiving link's socket wakes directly: their eventfds.
 * One table for all links, under a lock the socket callback can take. An entry
 * is added under its topic's lock and removed, under the same lock, before the
 * subscription's eventfd is let go (rose_vine_efd_gone). */
#define ROSE_VINE_WK_MAX 64
static DEFINE_SPINLOCK(g_vine_wk_lock);
static struct { struct rose_vine_link *l; struct eventfd_ctx *e; } g_vine_wk[ROSE_VINE_WK_MAX];
static u32 g_vine_wk_n;

static void vine_wk_drop(struct rose_vine_link *l, struct eventfd_ctx *e)
{
	u32 i = 0;

	spin_lock_bh(&g_vine_wk_lock);
	while (i < g_vine_wk_n) {
		if ((l && g_vine_wk[i].l == l) || (e && g_vine_wk[i].e == e))
			g_vine_wk[i] = g_vine_wk[--g_vine_wk_n];
		else
			i++;
	}
	spin_unlock_bh(&g_vine_wk_lock);
}

static void rose_vine_efd_gone(struct eventfd_ctx *e)
{
	if (READ_ONCE(g_vine_wk_n))
		vine_wk_drop(NULL, e);
}

/* Rebuild the link's entries from the subscribers of the topics it publishes
 * here. Reads lreg without the link's lock: bits are only ever set. */
static void vine_wk_refresh(struct rose_vine_link *l)
{
	bool direct = true;
	u32 n = 0, topics = 0;
	unsigned long id;
	int i;

	if (!vine_inline_rx || l->role != ROSE_VINE_ROLE_RX || !l->lreg)
		return;
	vine_wk_drop(l, NULL);
	for_each_set_bit(id, l->lreg, MAX_TOPICS) {
		struct rose_topic *t = &g_topics[id];
		bool readers = false;

		mutex_lock(&t->lock);
		for (i = 0; t->valid && i < ROSE_MAX_SUBS; i++) {
			struct rose_sub *sub = &t->subs[i];

			if (!sub->valid || sub->klink)
				continue;
			readers = true;
			if (!sub->efd || sub->ucmd) {
				direct = false;
				continue;
			}
			spin_lock_bh(&g_vine_wk_lock);
			if (g_vine_wk_n < ROSE_VINE_WK_MAX) {
				g_vine_wk[g_vine_wk_n].l = l;
				g_vine_wk[g_vine_wk_n++].e = sub->efd;
				n++;
			} else {
				direct = false;
			}
			spin_unlock_bh(&g_vine_wk_lock);
		}
		mutex_unlock(&t->lock);
		/* lreg keeps every topic this link ever published here; what
		 * counts is those somebody reads now, so that a link is back to
		 * one topic when the readers of its second one have gone. */
		if (readers)
			topics++;
	}
	/* What arrives is not known to be for a topic until it is read, so waking
	 * readers directly wakes those of every topic of the link: with 8 topics
	 * of 4 readers, 32 wake-ups a message. Only a link carrying one topic
	 * wakes its readers; with more, the thread reads and wakes the topic's. */
	if (topics > 1) {
		vine_wk_drop(l, NULL);
		direct = false;
	}
	WRITE_ONCE(l->wk_direct, direct && n);
}

/* Data for a receiving link. Its subscribers are woken from here and one of
 * them places it; the timer wakes the thread for what is still unread a few
 * milliseconds on (a subscriber busy in a callback, a message too large to
 * place from a take). */
static void vine_rx_data_ready(struct sock *sk)
{
	struct rose_vine_link *l;
	void (*ready)(struct sock *sk) = NULL;
	u32 i;

	read_lock_bh(&sk->sk_callback_lock);
	l = sk->sk_user_data;
	if (l) {
		ready = l->saved_data_ready;
		atomic_set(&l->rx_pending, 1);
		if (vine_inline_rx && READ_ONCE(l->wk_direct) && !READ_ONCE(l->rx_bulk)) {
			atomic_set(&g_vine_rx_hint, 1);
			spin_lock_bh(&g_vine_wk_lock);
			for (i = 0; i < g_vine_wk_n; i++)
				if (g_vine_wk[i].l == l)
					rose_eventfd_signal(g_vine_wk[i].e);
			spin_unlock_bh(&g_vine_wk_lock);
			if (!timer_pending(&l->rx_timer))
				mod_timer(&l->rx_timer, jiffies + 2);
		} else {
			rose_vine_kick(l);
		}
	}
	read_unlock_bh(&sk->sk_callback_lock);
	if (ready)
		ready(sk);
}

static void vine_rx_timer(struct timer_list *tm)
{
	struct rose_vine_link *l = from_timer(l, tm, rx_timer);

	if (atomic_read(&l->rx_pending))
		rose_vine_kick(l);
}

/* ── sockets ── */

/* The sending end sleeps on its wait queue, not on the socket, so what the
 * other host sends against the data (a request, "my subscribers changed")
 * has to wake it: otherwise it is noticed at the next tick. */
static void vine_tx_data_ready(struct sock *sk)
{
	struct rose_vine_link *l;
	void (*ready)(struct sock *sk) = NULL;

	read_lock_bh(&sk->sk_callback_lock);
	l = sk->sk_user_data;
	if (l) {
		ready = l->saved_data_ready;
		rose_vine_kick(l);
	}
	read_unlock_bh(&sk->sk_callback_lock);
	if (ready)
		ready(sk);
}

static void vine_sock_hook(struct rose_vine_link *l, struct socket *s)
{
	write_lock_bh(&s->sk->sk_callback_lock);
	l->saved_data_ready = s->sk->sk_data_ready;
	s->sk->sk_user_data = l;
	s->sk->sk_data_ready = l->role == ROSE_VINE_ROLE_TX ? vine_tx_data_ready : vine_rx_data_ready;
	write_unlock_bh(&s->sk->sk_callback_lock);
}

static void vine_sock_unhook(struct rose_vine_link *l, struct socket *s)
{
	write_lock_bh(&s->sk->sk_callback_lock);
	if (s->sk->sk_user_data == l) {
		s->sk->sk_data_ready = l->saved_data_ready;
		s->sk->sk_user_data = NULL;
	}
	write_unlock_bh(&s->sk->sk_callback_lock);
}

static void vine_sock_drop(struct rose_vine_link *l)
{
	struct socket *s;

	mutex_lock(&l->sock_lock);
	s = l->sock;
	l->sock = NULL;
	mutex_unlock(&l->sock_lock);
	if (s) {
		vine_sock_unhook(l, s);
		sock_release(s);
	}
}

/* Install a socket the thread just opened, unless the link is going away. */
static int vine_sock_set(struct rose_vine_link *l, struct socket *s)
{
	int ret = 0;

	mutex_lock(&l->sock_lock);
	if (l->stopping)
		ret = -ESHUTDOWN;
	else
		l->sock = s;
	mutex_unlock(&l->sock_lock);
	if (ret)
		sock_release(s);
	return ret;
}

static void vine_sock_tune(struct rose_vine_link *l, struct socket *s)
{
	/* Receives wake up regularly so the thread can notice it should stop. */
	s->sk->sk_rcvtimeo = HZ / 5;
	if (l->x->stream) {
		tcp_sock_set_nodelay(s->sk);
	} else if (vine_udp_rcvbuf_kb) {
		lock_sock(s->sk);
		s->sk->sk_userlocks |= SOCK_RCVBUF_LOCK;
		WRITE_ONCE(s->sk->sk_rcvbuf, (int)min_t(u64, (u64)vine_udp_rcvbuf_kb << 10, INT_MAX / 2));
		release_sock(s->sk);
	}
	if (!l->x->stream && vine_udp_sndbuf_kb) {
		lock_sock(s->sk);
		s->sk->sk_userlocks |= SOCK_SNDBUF_LOCK;
		WRITE_ONCE(s->sk->sk_sndbuf, (int)min_t(u64, (u64)vine_udp_sndbuf_kb << 10, INT_MAX / 2));
		release_sock(s->sk);
	}
	if (!l->x->stream && vine_udp_gro) {
		int one = 1;

		l->gro = !s->ops->setsockopt(s, SOL_UDP, UDP_GRO, KERNEL_SOCKPTR(&one), sizeof(one));
	}
}

/* Write whole kvecs. A blocking stream send returns everything or an error;
 * a datagram is all or nothing. */
static int vine_send(struct rose_vine_link *l, struct socket *s, struct kvec *v, int n,
		     size_t len, int flags, struct sockaddr_in *to)
{
	struct msghdr msg = { .msg_flags = flags | MSG_NOSIGNAL };
	int r;

	if (!to && l->group && l->role == ROSE_VINE_ROLE_TX)
		to = &l->addr;
	if (to) {
		msg.msg_name = to;
		msg.msg_namelen = sizeof(*to);
	}
	r = kernel_sendmsg(s, &msg, v, n, len);
	if (r < 0)
		return r;
	return (size_t)r == len ? 0 : -EIO;
}

/* Read exactly len bytes of a stream. */
static int vine_recv_all(struct rose_vine_link *l, struct socket *s, void *buf, size_t len)
{
	while (len) {
		struct msghdr msg = { .msg_flags = MSG_NOSIGNAL };
		struct kvec v = { .iov_base = buf, .iov_len = len };
		int r;

		if (vine_stop(l))
			return -EINTR;
		r = kernel_recvmsg(s, &msg, &v, 1, len, 0);
		if (r == -EAGAIN || r == -EINTR || r == -ERESTARTSYS)
			continue;
		if (r == 0)
			return -ECONNRESET;
		if (r < 0)
			return r;
		buf += r;
		len -= r;
	}
	return 0;
}

static void vine_whdr(struct rose_vine_whdr *h, u8 type, u32 hdr_len, u32 body_len)
{
	h->magic    = cpu_to_le32(ROSE_VINE_WIRE_MAGIC);
	h->version  = ROSE_VINE_WIRE_VERSION;
	h->type     = type;
	h->hdr_len  = cpu_to_le16((u16)hdr_len);
	h->body_len = cpu_to_le32(body_len);
	h->boot     = cpu_to_le32(g_vine_boot);
}

/* A wire message without a body. */
static int vine_send_ctrl(struct rose_vine_link *l, struct socket *s, u8 type,
			  void *th, u32 th_len, struct sockaddr_in *to)
{
	struct rose_vine_whdr h;
	struct kvec v[2] = { { &h, sizeof(h) }, { th, th_len } };

	vine_whdr(&h, type, th_len, 0);
	return vine_send(l, s, v, 2, sizeof(h) + th_len, 0, to);
}

static int vine_send_hello(struct rose_vine_link *l, struct socket *s, struct sockaddr_in *to)
{
	struct rose_vine_profile p;

	rose_vine_fill_profile(&p);
	return vine_send_ctrl(l, s, ROSE_VINE_W_HELLO, &p, sizeof(p), to);
}

/* ── the peer ── */

static void vine_asm_unstage(struct rose_vine_asm *a)
{
	u32 i;

	for (i = 0; i < ROSE_MIRROR_MAX_SEGS; i++) {
		kvfree(a->stage[i]);
		a->stage[i] = NULL;
	}
}

/* Move the staged segments to where they live. From the first byte to the
 * last a reader of the earlier message sees a mix, as it does on the sending
 * host while the publisher fills the buffer; it ends as the new message. */
static int vine_asm_land(struct rose_vine_link *l, struct rose_vine_asm *a)
{
	u32 i;

	for (i = 0; i < a->mm.seg_count; i++) {
		u64 off;

		if (!a->stage[i])
			continue;
		for (off = 0; off < a->mm.size[i]; off += PAGE_SIZE) {
			struct page *page = rose_mirror_page(&a->mm, i, off);
			u32 chunk = (u32)min_t(u64, PAGE_SIZE, a->mm.size[i] - off);

			if (!page)
				return -ENOMEM;
			memcpy(page_address(page), a->stage[i] + off, chunk);
			flush_dcache_page(page);
		}
		l->rx_staged += a->mm.size[i];
	}
	vine_asm_unstage(a);
	return 0;
}

static void vine_asm_free(struct rose_vine_link *l, struct rose_vine_asm *a, bool unwind)
{
	if (!a->used)
		return;
	vine_asm_unstage(a);
	if (unwind && !a->dropped)
		rose_mirror_unwind(&a->mm);
	bitmap_free(a->bits);
	memset(a, 0, sizeof(*a));
}

/* Forget what the peer told us: it is a new peer (another host, or the same
 * one restarted), and its topic numbers and sequence numbers start over. */
static void vine_rx_reset(struct rose_vine_link *l)
{
	int i;

	if (l->role != ROSE_VINE_ROLE_RX)
		return;
	for (i = 0; i < ROSE_VINE_ASM_MAX; i++) {
		if (l->parts[i].used && !l->parts[i].dropped)
			l->rx_incomplete++;
		vine_asm_free(l, &l->parts[i], true);
	}
	memset(l->tmap, 0, MAX_TOPICS * sizeof(*l->tmap));
	bitmap_zero(l->asked, MAX_TOPICS);
	l->asked_n = 0;
	memset(l->done, 0, MAX_TOPICS * sizeof(*l->done));
}

/* The slot of a host on a group link's sending end (-1: no room). A host not
 * heard from for a while gives its slot up to a new one. */
static int vine_peer_slot(struct rose_vine_link *l, u32 hid)
{
	int i, k, free = -1;

	if (!l->group)
		return 0;
	for (i = 0; i < ROSE_VINE_PEERS_MAX; i++) {
		if (l->peers[i].used && l->peers[i].host_id == hid) {
			l->peers[i].seen = jiffies;
			return i;
		}
		if (free < 0 && (!l->peers[i].used ||
				 time_after(jiffies, l->peers[i].seen + 4 * ROSE_VINE_REQ_LIFE)))
			free = i;
	}
	if (free < 0)
		return -1;
	if (!l->peers[free].used)
		l->peers_n++;
	for (k = 0; k < ROSE_VINE_MAX_EXPORTS; k++)
		l->exp[k].want &= ~BIT(free);
	l->peers[free].used = true;
	l->peers[free].host_id = hid;
	l->peers[free].boot = 0;
	l->peers[free].seen = jiffies;
	return free;
}

/* A HELLO on a group link's sending end: one of the hosts that joined. The
 * link is up once any host with our profile answered; a host with another
 * profile is not sent to because it does not ask (it refuses us on its side),
 * and what it would ask for is ignored. */
static void vine_group_hello(struct rose_vine_link *l, const struct rose_vine_whdr *h,
			     const struct rose_vine_profile *p)
{
	u32 boot = le32_to_cpu(h->boot);
	int slot, k;

	if (rose_vine_profile_check(p) || p->host_id == host_id) {
		pr_warn_ratelimited("ROSE: vine group link: host %u ignored (its profile differs, or it has our host_id)\n",
				    p->host_id);
		return;
	}
	slot = vine_peer_slot(l, p->host_id);
	if (slot < 0)
		return;
	if (l->peers[slot].boot != boot) {
		/* New, or restarted: what it asked for before no longer counts. */
		for (k = 0; k < ROSE_VINE_MAX_EXPORTS; k++)
			l->exp[k].want &= ~BIT(slot);
		l->peers[slot].boot = boot;
		pr_info("ROSE: vine group link: host %u joined [%pI4, boot %08x], %u host(s)\n",
			p->host_id, &l->addr.sin_addr, boot, l->peers_n);
	}
	l->peer = *p;
	l->peer_boot = boot;
	l->peer_seen = true;
	WRITE_ONCE(l->state, ROSE_VINE_ST_UP);
}

/* A HELLO arrived. The link is up only if the other host's profile equals
 * ours in everything a message image depends on. */
static void vine_peer_hello(struct rose_vine_link *l, const struct rose_vine_whdr *h,
			    const struct rose_vine_profile *p)
{
	u32 boot = le32_to_cpu(h->boot);
	bool changed = !l->peer_seen || l->peer_boot != boot ||
		       memcmp(&l->peer, p, sizeof(*p)) != 0;
	int ret;

	if (l->group && l->role == ROSE_VINE_ROLE_TX) {
		vine_group_hello(l, h, p);
		return;
	}
	if (!changed)
		return;
	l->peer = *p;
	l->peer_boot = boot;
	l->peer_seen = true;
	vine_rx_reset(l);

	ret = rose_vine_profile_check(p);
	if (!ret && p->host_id == host_id) {
		pr_warn("ROSE: vine link refused, both hosts are host_id=%u\n", host_id);
		ret = -EPROTO;
	}
	WRITE_ONCE(l->state, ret ? ROSE_VINE_ST_REFUSED : ROSE_VINE_ST_UP);
	if (!ret)
		pr_info("ROSE: vine %s link up [%s host %u, %s, boot %08x]\n",
			l->role == ROSE_VINE_ROLE_TX ? "sending" : "receiving",
			l->role == ROSE_VINE_ROLE_TX ? "to" : "from", p->host_id, l->x->name, boot);
}

/* ── receiving end ── */

/* Where the body of a wire message comes from: the rest of a datagram already
 * in memory, or the stream. */
struct vine_src {
	struct rose_vine_link *l;
	struct socket *sock;     /* stream */
	const u8 *buf;           /* datagram */
	u32 left;
};

static int vine_src_read(struct vine_src *src, void *dst, u32 len)
{
	if (len > src->left)
		return -EBADMSG;
	src->left -= len;
	if (src->sock)
		return vine_recv_all(src->l, src->sock, dst, len);
	memcpy(dst, src->buf, len);
	src->buf += len;
	return 0;
}

/* Leave the stream at the start of the next wire message. */
static int vine_src_skip(struct vine_src *src)
{
	int ret = 0;

	while (src->sock && src->left && !ret)
		ret = vine_src_read(src, src->l->buf + 1024, min_t(u32, src->left, 1024));
	src->left = 0;
	return ret;
}

/* Subscribers of a topic on this host that are programs, not links. */
static int vine_local_subs(struct rose_topic *t)
{
	int i, n = 0;

	mutex_lock(&t->lock);
	for (i = 0; i < ROSE_MAX_SUBS; i++)
		if (t->subs[i].valid && !t->subs[i].klink)
			n++;
	mutex_unlock(&t->lock);
	return n;
}

static void vine_send_request(struct rose_vine_link *l, struct socket *s, u32 ref, bool want,
			      struct rose_topic *t)
{
	struct rose_vine_wreq q = {
		.topic_ref   = cpu_to_le32(ref),
		.want        = cpu_to_le32(want),
		.depth       = cpu_to_le32(t ? t->entry_cap : 0),
		.host_id     = cpu_to_le32(host_id),
		.layout_hash = cpu_to_le64(t ? t->layout_hash : 0),
	};

	mutex_lock(&l->ctl_lock);
	(void)vine_send_ctrl(l, s, ROSE_VINE_W_REQUEST, &q, sizeof(q),
			     l->x->stream ? NULL : &l->peer_addr);
	mutex_unlock(&l->ctl_lock);
}

/* An advertisement. If a program on this host subscribes to the topic, this
 * end becomes the topic's publisher here and asks the other host to send;
 * otherwise nothing is asked for and nothing will come. Advertisements repeat,
 * so this is also where a subscriber that appeared later is noticed and where
 * a standing request is renewed. */
static void vine_rx_topic(struct rose_vine_link *l, struct socket *s,
			  const struct rose_vine_wtopic *w)
{
	struct rose_topic_info info;
	struct rose_topic *t;
	u32 ref = le32_to_cpu(w->topic_ref);
	bool clash;
	int ret;

	if (ref >= MAX_TOPICS) {
		l->rx_bad++;
		return;
	}
	if (l->tmap[ref] < 0)
		return;      /* refused before; the peer has to come back as a new one */

	memset(&info, 0, sizeof(info));
	memcpy(info.topic_name, w->name, sizeof(info.topic_name));
	memcpy(info.type_name, w->type_name, sizeof(info.type_name));
	info.topic_name[ROSE_TOPIC_NAME_MAX - 1] = '\0';
	info.type_name[ROSE_MAX_TYPE_NAME - 1] = '\0';
	info.layout_hash     = le64_to_cpu(w->layout_hash);
	info.qos.history     = le32_to_cpu(w->qos_history);
	info.qos.depth       = le32_to_cpu(w->qos_depth);
	info.qos.reliability = le32_to_cpu(w->qos_reliability);
	info.qos.durability  = le32_to_cpu(w->qos_durability);
	info.node_id = -1;
	info.eventfd = -1;
	if (!info.topic_name[0]) {
		l->rx_bad++;
		return;
	}

	mutex_lock(&g_topics_lock);
	t = rose_find_topic_locked(info.topic_name);
	clash = t && rose_topic_type_clash(t, &info);
	mutex_unlock(&g_topics_lock);
	if (clash) {
		l->tmap[ref] = -1;
		pr_warn("ROSE: vine topic %s from host %u refused: its type or layout differs from the topic here\n",
			info.topic_name, l->peer.host_id);
		return;
	}
	if (!t || !vine_local_subs(t)) {
		/* Nobody here wants it (any more). */
		if (test_and_clear_bit(ref, l->asked)) {
			l->asked_n--;
			vine_send_request(l, s, ref, false, t);
		}
		return;
	}

	/* The receiving end stands in as the topic's publisher on this host. The
	 * type and layout check is the one every local endpoint goes through. */
	if (!test_bit(t->id, l->lreg)) {
		ret = rose_do_create_topic(l->f, &info);
		if (ret) {
			l->tmap[ref] = -1;
			pr_warn("ROSE: vine topic %s from host %u refused (%d)\n",
				info.topic_name, l->peer.host_id, ret);
			return;
		}
		t = &g_topics[info.topic_id];
		set_bit(t->id, l->lreg);
		pr_info("ROSE: vine topic %s from host %u is local topic %d\n",
			info.topic_name, l->peer.host_id, t->id);
	}
	l->tmap[ref] = (s16)(t->id + 1);
	if (!test_and_set_bit(ref, l->asked)) {
		l->asked_n++;
		l->done[ref].has = false;    /* asked anew: whatever comes is news */
	}
	vine_send_request(l, s, ref, true, t);
	vine_wk_refresh(l);
}

/* The message a fragment belongs to, setting it up at its first fragment. */
static struct rose_vine_asm *vine_asm_get(struct rose_vine_link *l,
					  const struct rose_vine_wdata *w,
					  const struct rose_vine_wseg *segs, int topic_id)
{
	u32 node = le32_to_cpu(w->node_id), ref = le32_to_cpu(w->topic_ref);
	u32 seq = le32_to_cpu(w->msg_seq), frag_cnt = le32_to_cpu(w->frag_cnt);
	u32 segc = le16_to_cpu(w->seg_count), i;
	struct rose_vine_asm *a = NULL, *oldest = NULL;
	struct rose_node *n;
	int ret;

	for (i = 0; i < ROSE_VINE_ASM_MAX; i++) {
		struct rose_vine_asm *c = &l->parts[i];

		if (!c->used) {
			if (!a)
				a = c;
			continue;
		}
		if (c->node_id == node && c->topic_ref == ref) {
			if (c->msg_seq == seq)
				return c;
			if ((s32)(seq - c->msg_seq) < 0)
				return NULL;     /* a late fragment of a message already given up */
			/* The publisher's next message has started: the one before it
			 * will not be completed. */
			if (!c->dropped)
				l->rx_incomplete++;
			vine_asm_free(l, c, true);
			if (!a)
				a = c;
			continue;
		}
		if (!oldest || time_before(c->stamp, oldest->stamp))
			oldest = c;
	}
	/* Datagrams can overtake each other. A message older than one already
	 * registered would be handed to the readers after it, and at an address
	 * the newer one may now occupy: it is too late for it. (Far behind is
	 * not old but a topic that started over on the sender.) */
	if (!l->x->stream && l->done[ref].has && (u32)(l->done[ref].seq - seq) < 4096) {
		l->rx_stale++;
		return NULL;
	}
	if (!a) {
		if (!oldest->dropped)
			l->rx_incomplete++;
		vine_asm_free(l, oldest, true);
		a = oldest;
	}

	a->used = true;
	a->dropped = true;       /* until it has been admitted */
	a->node_id = node;
	a->topic_ref = ref;
	a->msg_seq = seq;
	a->frag_cnt = frag_cnt;
	a->msg_size = le64_to_cpu(w->msg_size);
	a->topic_id = topic_id;
	a->stamp = jiffies;

	/* The band's mirror, created when its first message arrives. */
	n = &g_nodes[node];
	if (!n->valid) {
		ret = rose_do_mirror_create(l->f, node, &l->peer, "vine");
		if (ret && ret != -EEXIST) {
			l->rx_refused++;
			return a;
		}
	}
	n = rose_get_owned_node(l->f, node);
	if (!n || !n->mirror) {
		l->rx_refused++;     /* the band is mirrored by another link */
		return a;
	}

	a->mm.seg_count = segc;
	for (i = 0; i < segc; i++) {
		a->mm.virt_off[i] = le64_to_cpu(segs[i].virt_off);
		a->mm.size[i]     = le64_to_cpu(segs[i].size);
		a->total += a->mm.size[i];
	}
	ret = rose_mirror_begin(l->f, n, &a->mm);
	if (ret) {
		if (ret == -EADDRINUSE)
			l->rx_conflict++;
		else
			l->rx_bad++;
		return a;
	}
	a->bits = bitmap_zalloc(frag_cnt, GFP_KERNEL);
	if (!a->bits) {
		rose_mirror_unwind(&a->mm);
		l->rx_bad++;
		return a;
	}
	if (vine_stage_shared > 1 || (vine_stage_shared && !l->x->stream)) {
		for (i = 0; i < segc; i++) {
			if (!(a->mm.shared & BIT(i)))
				continue;
			a->stage[i] = kvmalloc(a->mm.size[i], GFP_KERNEL);
			if (!a->stage[i]) {
				vine_asm_unstage(a);
				rose_mirror_unwind(&a->mm);
				l->rx_bad++;
				return a;
			}
		}
	}
	a->dropped = false;
	return a;
}

/* A DATA wire message: place its body, and register the message once all of
 * it is here. Returns non-zero only when the stream itself failed. */
static int vine_rx_data(struct rose_vine_link *l, const struct rose_vine_whdr *h,
			const u8 *th, struct vine_src *src)
{
	const struct rose_vine_wdata *w = (const void *)th;
	const struct rose_vine_wseg *segs = (const void *)(w + 1);
	u32 hdr_len = le16_to_cpu(h->hdr_len), left = src->left;
	u32 segc, ref, node, frag_idx, frag_cnt, si;
	struct rose_vine_asm *a;
	u64 off;
	int ret;

	if (hdr_len < sizeof(*w))
		goto bad;
	segc = le16_to_cpu(w->seg_count);
	frag_idx = le32_to_cpu(w->frag_idx);
	frag_cnt = le32_to_cpu(w->frag_cnt);
	if (!segc || segc > ROSE_MIRROR_MAX_SEGS || hdr_len != sizeof(*w) + segc * sizeof(*segs) ||
	    !frag_cnt || frag_cnt > ROSE_VINE_FRAG_MAX || frag_idx >= frag_cnt || !left)
		goto bad;

	ref = le32_to_cpu(w->topic_ref);
	node = le32_to_cpu(w->node_id);
	/* Only from a peer whose profile matched, only for a topic it announced
	 * and we accepted, and only into a band that is that host's. */
	if (l->group && ref < MAX_TOPICS && !test_bit(ref, l->asked)) {
		/* The group carries what any host asked for. */
		l->rx_unasked++;
		return vine_src_skip(src);
	}
	if (READ_ONCE(l->state) != ROSE_VINE_ST_UP || ref >= MAX_TOPICS || l->tmap[ref] <= 0 ||
	    node >= MAX_NODES || node / host_nodes != l->peer.host_id) {
		l->rx_refused++;
		return vine_src_skip(src);
	}

	if (vine_test_drop && !l->x->stream && ++l->test_n % vine_test_drop == 0)
		return vine_src_skip(src);

	a = vine_asm_get(l, w, segs, l->tmap[ref] - 1);
	if (!a || a->dropped || a->frag_cnt != frag_cnt || test_and_set_bit(frag_idx, a->bits)) {
		ret = vine_src_skip(src);
		goto done;
	}

	si = le16_to_cpu(w->seg_idx);
	off = le64_to_cpu(w->seg_off);
	while (left) {
		struct page *page;
		u32 chunk;

		if (si >= segc || off >= a->mm.size[si])
			goto bad_msg;
		chunk = (u32)min3((u64)left, a->mm.size[si] - off, (u64)(PAGE_SIZE - (off & ~PAGE_MASK)));
		if (a->stage[si]) {
			ret = vine_src_read(src, a->stage[si] + off, chunk);
		} else {
			page = rose_mirror_page(&a->mm, si, off);
			if (!page)
				goto bad_msg;
			/* The one copy of the receive path: from the socket (or
			 * the datagram) to where the message lives. */
			ret = vine_src_read(src, page_address(page) + (off & ~PAGE_MASK), chunk);
			if (!ret)
				flush_dcache_page(page);
		}
		if (ret) {
			vine_asm_free(l, a, true);
			return ret;
		}
		left -= chunk;
		a->bytes += chunk;
		off += chunk;
		if (off == a->mm.size[si]) {
			si++;
			off = 0;
		}
	}

	WRITE_ONCE(l->rx_bulk, a->got + 1 < a->frag_cnt);
	if (++a->got == a->frag_cnt) {
		/* Every fragment is here; the bytes have to add up too, or part of
		 * the message would be whatever the pages held before. */
		if (a->bytes != a->total || vine_asm_land(l, a))
			goto bad_msg;
		ret = rose_mirror_commit(l->f, &a->mm, (u32)a->topic_id, a->msg_size, NULL);
		if (ret) {
			l->rx_bad++;
			vine_asm_free(l, a, true);
		} else {
			l->rx_msgs++;
			l->rx_bytes += a->total;
			l->done[a->topic_ref].seq = a->msg_seq;
			l->done[a->topic_ref].has = true;
			vine_asm_free(l, a, false);
		}
	}
	return 0;

bad_msg:
	l->rx_bad++;
	vine_asm_unstage(a);
	rose_mirror_unwind(&a->mm);
	a->dropped = true;
	ret = vine_src_skip(src);
done:
	/* A stream carries a message whole, so nothing more of a dropped one
	 * will come: there is nothing to remember it for. */
	if (a && a->dropped && l->x->stream)
		vine_asm_free(l, a, false);
	return ret;
bad:
	l->rx_bad++;
	return vine_src_skip(src);
}

static void vine_tx_request(struct rose_vine_link *l, struct socket *s,
			    const struct rose_vine_wreq *q);

/* One wire message whose header and type header have been read. */
static int vine_rx_dispatch(struct rose_vine_link *l, struct socket *s,
			    const struct rose_vine_whdr *h, const u8 *th, struct vine_src *src)
{
	u32 hdr_len = le16_to_cpu(h->hdr_len);

	switch (h->type) {
	case ROSE_VINE_W_HELLO:
		if (hdr_len != sizeof(struct rose_vine_profile))
			break;
		vine_peer_hello(l, h, (const void *)th);
		/* Answer with ours, so the other end can make the same check. */
		if (l->role == ROSE_VINE_ROLE_RX)
			(void)vine_send_hello(l, s, l->x->stream ? NULL : &l->peer_addr);
		return vine_src_skip(src);
	case ROSE_VINE_W_TOPIC:
		if (hdr_len != sizeof(struct rose_vine_wtopic) || l->role != ROSE_VINE_ROLE_RX)
			break;
		if (READ_ONCE(l->state) == ROSE_VINE_ST_UP)
			vine_rx_topic(l, s, (const void *)th);
		return vine_src_skip(src);
	case ROSE_VINE_W_REQUEST:
		if (hdr_len != sizeof(struct rose_vine_wreq) || l->role != ROSE_VINE_ROLE_TX)
			break;
		if (READ_ONCE(l->state) == ROSE_VINE_ST_UP)
			vine_tx_request(l, s, (const void *)th);
		return vine_src_skip(src);
	case ROSE_VINE_W_CHANGED:
		if (hdr_len != sizeof(__le32) || l->role != ROSE_VINE_ROLE_TX)
			break;
		l->announce_now = true;
		return vine_src_skip(src);
	case ROSE_VINE_W_DATA:
		if (l->role != ROSE_VINE_ROLE_RX)
			break;
		return vine_rx_data(l, h, th, src);
	}
	l->rx_bad++;
	return vine_src_skip(src);
}

static bool vine_whdr_ok(const struct rose_vine_whdr *h)
{
	return le32_to_cpu(h->magic) == ROSE_VINE_WIRE_MAGIC &&
	       h->version == ROSE_VINE_WIRE_VERSION &&
	       le16_to_cpu(h->hdr_len) <= ROSE_VINE_THDR_MAX;
}

/* The next wire message of a stream. */
static int vine_rx_stream_one(struct rose_vine_link *l, struct socket *s)
{
	struct rose_vine_whdr h;
	struct vine_src src = { .l = l, .sock = s };
	int ret;

	ret = vine_recv_all(l, s, &h, sizeof(h));
	if (ret)
		return ret;
	if (!vine_whdr_ok(&h))
		return -EBADMSG;     /* lost framing: the connection is of no further use */
	ret = vine_recv_all(l, s, l->buf, le16_to_cpu(h.hdr_len));
	if (ret)
		return ret;
	src.left = le32_to_cpu(h.body_len);
	return vine_rx_dispatch(l, s, &h, l->buf, &src);
}

/* One datagram: one or more whole wire messages. */
static void vine_rx_dgram(struct rose_vine_link *l, struct socket *s, u8 *buf, u32 r,
			  const struct sockaddr_in *from)
{
	u32 pos = 0;

	l->rx_dgrams++;
	while (pos < r) {
		struct rose_vine_whdr *h = (void *)(buf + pos);
		struct vine_src src = { .l = l };
		u32 hdr_len, len;

		if (r - pos < sizeof(*h) || !vine_whdr_ok(h)) {
			l->rx_bad++;
			break;
		}
		hdr_len = le16_to_cpu(h->hdr_len);
		len = sizeof(*h) + hdr_len + le32_to_cpu(h->body_len);
		if (len > r - pos || len < sizeof(*h) + hdr_len) {
			l->rx_bad++;
			break;
		}
		if (l->role == ROSE_VINE_ROLE_RX && h->type == ROSE_VINE_W_HELLO)
			l->peer_addr = *from;
		src.buf = buf + pos + sizeof(*h) + hdr_len;
		src.left = le32_to_cpu(h->body_len);
		(void)vine_rx_dispatch(l, s, h, buf + pos + sizeof(*h), &src);
		pos += len;
	}
}

/* The next read: a datagram, or a run of datagrams of one size (the last may
 * be shorter) that the stack joined; it says so with the size of each. */
static int vine_rx_dgram_one(struct rose_vine_link *l, struct socket *s)
{
	struct msghdr msg = { .msg_flags = MSG_NOSIGNAL };
	struct kvec v = { .iov_base = l->buf, .iov_len = ROSE_VINE_RXBUF };
	char cbuf[CMSG_SPACE(sizeof(int))];
	struct sockaddr_in from;
	struct cmsghdr *cm;
	u32 seg = 0, pos;
	int r;

	msg.msg_name = &from;
	msg.msg_namelen = sizeof(from);
	if (l->gro) {
		msg.msg_control = cbuf;
		msg.msg_controllen = sizeof(cbuf);
	}
	r = kernel_recvmsg(s, &msg, &v, 1, ROSE_VINE_RXBUF, MSG_DONTWAIT);
	/* 0 is the socket being shut down under us, not a datagram. */
	if (r == 0 || r == -EAGAIN || r == -EINTR || r == -ERESTARTSYS)
		return -EAGAIN;
	if (r < 0)
		return r;
	l->rx_reads++;
	if (l->gro) {
		/* What is left of the control buffer tells how much was written. */
		size_t used = sizeof(cbuf) - msg.msg_controllen;

		cm = (struct cmsghdr *)cbuf;
		if (used >= CMSG_LEN(sizeof(int)) && cm->cmsg_level == SOL_UDP && cm->cmsg_type == UDP_GRO)
			seg = (u32)*(int *)CMSG_DATA(cm);
	}
	if (!seg || seg >= (u32)r) {
		vine_rx_dgram(l, s, l->buf, (u32)r, &from);
		return 0;
	}
	for (pos = 0; pos < (u32)r; pos += seg)
		vine_rx_dgram(l, s, l->buf + pos, min_t(u32, seg, (u32)r - pos), &from);
	return 0;
}

/* Read what the socket holds. A take (block false) leaves a stream message
 * that has not arrived whole to the thread, which may wait for the rest.
 * 0: nothing more, 1: something left for the thread, <0: the stream failed. */
static int vine_rx_drain(struct rose_vine_link *l, struct socket *s, bool block)
{
	int ret, n = 0;

	if (!l->x->stream) {
		while ((ret = vine_rx_dgram_one(l, s)) == 0)
			if (!block && ++n == 64)
				return 1;
		return 0;
	}
	for (;;) {
		struct msghdr msg = { .msg_flags = MSG_NOSIGNAL };
		struct rose_vine_whdr h;
		struct kvec v = { .iov_base = &h, .iov_len = sizeof(h) };
		int r;

		r = kernel_recvmsg(s, &msg, &v, 1, sizeof(h), MSG_PEEK | MSG_DONTWAIT);
		if (r == -EAGAIN || r == -EINTR || r == -ERESTARTSYS)
			return 0;
		if (r == 0)
			return -ECONNRESET;
		if (r < 0)
			return r;
		if (!block) {
			u64 need = sizeof(h) + le16_to_cpu(h.hdr_len) + (u64)le32_to_cpu(h.body_len);

			if (r < (int)sizeof(h) || !vine_whdr_ok(&h) || tcp_inq(s->sk) < need || ++n == 64)
				return 1;
		}
		ret = vine_rx_stream_one(l, s);
		if (ret)
			return ret;
	}
}

/* Called by a take when a receiving link's socket has data (g_vine_rx_hint):
 * the reader the socket woke places it, in its own context, and then takes
 * it. A link whose thread or another take is already reading is left to it. */
static void rose_vine_pump(void)
{
	struct rose_vine_link *l;

	if (!atomic_xchg(&g_vine_rx_hint, 0))
		return;
	mutex_lock(&g_vine_links_lock);
	list_for_each_entry(l, &g_vine_links, links) {
		struct socket *s;

		if (l->role != ROSE_VINE_ROLE_RX || !atomic_read(&l->rx_pending))
			continue;
		if (!mutex_trylock(&l->rx_lock))
			continue;
		atomic_set(&l->rx_pending, 0);
		s = l->sock;
		if (s && !READ_ONCE(l->stopping)) {
			l->rx_inline++;
			if (vine_rx_drain(l, s, false)) {
				/* a message not here whole: the thread reads it, and
				 * its further pieces wake the thread, not readers */
				WRITE_ONCE(l->rx_bulk, true);
				atomic_set(&l->rx_pending, 1);
				rose_vine_kick(l);
			}
		}
		mutex_unlock(&l->rx_lock);
	}
	mutex_unlock(&g_vine_links_lock);
}

static int vine_rx_thread(void *arg)
{
	struct rose_vine_link *l = arg;
	int ret;

	while (!vine_stop(l)) {
		struct socket *s = l->sock;

		if (l->x->stream && !s) {
			struct socket *ns;

			/* One sending host at a time: the next is accepted when
			 * this one is gone. */
			ret = kernel_accept(l->lsock, &ns, 0);
			if (ret) {
				if (ret != -EAGAIN)
					msleep(100);
				continue;
			}
			vine_sock_tune(l, ns);
			vine_sock_hook(l, ns);
			if (vine_sock_set(l, ns) == 0)
				atomic_set(&l->rx_pending, 1);
			continue;
		}
		/* Woken by the socket, directly or through the timer; the timeout
		 * is for a stream's end, which does not announce itself as data. */
		if (!atomic_read(&l->rx_pending))
			wait_event_timeout(l->wq, atomic_xchg(&l->kicked, 0) || vine_stop(l) ||
					   atomic_read(&l->rx_pending), HZ);
		if (vine_stop(l))
			break;
		mutex_lock(&l->rx_lock);
		atomic_set(&l->rx_pending, 0);
		ret = vine_rx_drain(l, s, true);
		if (ret < 0 && l->x->stream) {
			/* The connection ended or lost its framing. What was half
			 * received is gone with it. */
			vine_sock_drop(l);
			l->peer_seen = false;
			vine_rx_reset(l);
			WRITE_ONCE(l->state, ROSE_VINE_ST_IDLE);
		}
		mutex_unlock(&l->rx_lock);
	}
	while (!kthread_should_stop())
		msleep(20);
	return 0;
}

/* ── sending end ── */

struct vine_seg {
	u64 virt_off, size;
	unsigned long pg0;       /* first arena page */
};

static void vine_out_reset(struct vine_out *o)
{
	if (o->hp)
		put_page(o->hp);
	memset(o, 0, sizeof(*o));
}

/* Room for a header in what is being put together; NULL if there is none. */
static void *vine_out_hdr(struct vine_out *o, u32 len)
{
	void *p;

	if (!o->hp) {
		o->hp = alloc_page(GFP_KERNEL);
		if (!o->hp)
			return NULL;
		o->hoff = 0;
	}
	if (o->hoff + len > PAGE_SIZE || o->n >= ROSE_VINE_OUT_BV)
		return NULL;
	p = page_address(o->hp) + o->hoff;
	bvec_set_page(&o->bv[o->n++], o->hp, len, o->hoff);
	o->hoff += ALIGN(len, 8);
	o->len += len;
	return p;
}

static void vine_out_page(struct vine_out *o, struct page *page, u32 off, u32 len)
{
	bvec_set_page(&o->bv[o->n++], page, len, off);
	o->len += len;
}

/* Hand what has been put together to the socket: one send call, one datagram
 * on a datagram transport. With zc the stack takes references to the pages
 * instead of copying them (and copies after all where the device cannot
 * gather). */
static int vine_out_flush_gso(struct rose_vine_link *l, struct socket *s, int flags, u16 gso)
{
	struct vine_out *o = &l->out;
	struct msghdr msg = { .msg_flags = MSG_NOSIGNAL | flags | (l->zc && !gso ? MSG_SPLICE_PAGES : 0) };
	char cbuf[CMSG_SPACE(sizeof(u16))];
	size_t len = o->len;
	int r;

	if (!o->n)
		return 0;
	if (gso && len > gso) {
		struct cmsghdr *cm = (struct cmsghdr *)cbuf;

		memset(cbuf, 0, sizeof(cbuf));
		cm->cmsg_level = SOL_UDP;
		cm->cmsg_type = UDP_SEGMENT;
		cm->cmsg_len = CMSG_LEN(sizeof(u16));
		*(u16 *)CMSG_DATA(cm) = gso;
		msg.msg_control = cbuf;
		msg.msg_controllen = sizeof(cbuf);
		l->tx_gso++;
	}
	if (l->group) {
		msg.msg_name = &l->addr;
		msg.msg_namelen = sizeof(l->addr);
	}
	iov_iter_bvec(&msg.msg_iter, ITER_SOURCE, o->bv, o->n, len);
	r = sock_sendmsg(s, &msg);
	if (o->recs) {
		l->tx_sends++;
		l->tx_records += o->recs;
	}
	vine_out_reset(o);
	if (r < 0)
		return r;
	return (size_t)r == len ? 0 : -EIO;
}

static int vine_out_flush(struct rose_vine_link *l, struct socket *s, int flags)
{
	return vine_out_flush_gso(l, s, flags, 0);
}

/* Return the kept message of a topic (-1: of every topic). */
static void vine_keep_return(struct rose_vine_link *l, int topic_id)
{
	u32 i;

	for (i = 0; i < ROSE_VINE_MAX_EXPORTS; i++) {
		if (!l->keep[i].valid || (topic_id >= 0 && l->keep[i].topic_id != topic_id))
			continue;
		(void)rose_do_return(l->f, l->keep[i].node_id, l->keep[i].slot_id);
		l->keep[i].valid = false;
	}
}

/* The stack is done with a topic's last sent message: keep it instead of
 * returning it. */
static void vine_keep_park(struct rose_vine_link *l, int topic_id, u32 node_id, u32 slot_id)
{
	u32 i;

	vine_keep_return(l, topic_id);
	for (i = 0; i < ROSE_VINE_MAX_EXPORTS; i++) {
		if (l->keep[i].valid)
			continue;
		l->keep[i].valid = true;
		l->keep[i].topic_id = topic_id;
		l->keep[i].node_id = node_id;
		l->keep[i].slot_id = slot_id;
		return;
	}
	(void)rose_do_return(l->f, node_id, slot_id);
}

static void vine_tx_return_all(struct rose_vine_link *l)
{
	u32 i;

	for (i = 0; i < l->held_n; i++)
		(void)rose_do_return(l->f, l->held[i].node_id, l->held[i].slot_id);
	l->held_n = 0;
	vine_keep_return(l, -1);
}

#define VINE_REAP_NOW   0    /* what can be returned already */
#define VINE_REAP_ROOM  1    /* wait until another message can be held */
#define VINE_REAP_ALL   2    /* send what is pending and wait for all of it */

/* Return the messages that were sent. The link holds each as a subscriber that
 * has taken it and not returned it, which is what keeps the publisher from
 * reusing its pages; and the pages are what the network stack was handed. So a
 * message is returned only when the stack will not read its pages again:
 *   stream     the other host has acknowledged its last byte. A copy of an
 *              acknowledged segment may still be on its way out, but the other
 *              host discards it as a repeat, whatever it holds by then.
 *   datagrams  nothing the socket was given is still with the stack or the
 *              device. */
static int vine_tx_reap(struct rose_vine_link *l, struct socket *s, int need)
{
	unsigned long deadline = jiffies + 3 * HZ;
	u32 i, k;
	int ret;

	if (!l->held_n)
		return 0;
	if (l->out.n) {
		if (need != VINE_REAP_ALL)
			return 0;        /* their pages are in what has not been sent yet */
		ret = vine_out_flush(l, s, 0);
		if (ret && l->x->stream)
			return ret;
	}
	for (;;) {
		k = 0;
		if (!l->zc) {
			k = l->held_n;
		} else if (l->x->stream) {
			u32 una = READ_ONCE(tcp_sk(s->sk)->snd_una);

			while (k < l->held_n && !before(una, l->held[k].end_seq))
				k++;
		} else if (!sk_wmem_alloc_get(s->sk)) {
			k = l->held_n;
		}
		for (i = 0; i < k; i++) {
			if (l->held[i].last)
				vine_keep_park(l, l->held[i].topic_id, l->held[i].node_id,
					       l->held[i].slot_id);
			else
				(void)rose_do_return(l->f, l->held[i].node_id, l->held[i].slot_id);
		}
		if (k) {
			memmove(&l->held[0], &l->held[k], (l->held_n - k) * sizeof(l->held[0]));
			l->held_n -= k;
		}
		if (need == VINE_REAP_NOW || !l->held_n ||
		    (need == VINE_REAP_ROOM && l->held_n < ROSE_VINE_HELD_MAX))
			return 0;
		if (vine_stop(l) || time_after(jiffies, deadline))
			return -ETIMEDOUT;
		usleep_range(100, 300);
	}
}

/* Stop reading a topic for the other host. */
static int vine_tx_unsub(struct rose_vine_link *l, struct socket *s, int i)
{
	int ret;

	if (l->exp[i].sub_id < 0)
		return 0;
	/* What was taken through this subscription goes back through it. */
	if (s) {
		ret = vine_tx_reap(l, s, VINE_REAP_ALL);
		if (ret)
			return ret;
	}
	vine_keep_return(l, l->exp[i].topic_id);
	(void)rose_do_unsubscribe(l->f, l->exp[i].topic_id, l->exp[i].sub_id);
	l->exp[i].sub_id = -1;
	l->exp[i].want = 0;
	l->req_n--;
	return 0;
}

/* The connection is of no further use. Closing it discards what it had not
 * sent (a stream is opened without linger), after which nothing refers to the
 * pages of the messages still held. The other host's requests end with it: it
 * asks again when it hears from us. */
static void vine_tx_fail(struct rose_vine_link *l)
{
	int i;

	vine_out_reset(&l->out);
	if (l->sock) {
		vine_sock_drop(l);
		msleep(20);          /* frames already with the device */
	}
	vine_tx_return_all(l);
	for (i = 0; i < ROSE_VINE_MAX_EXPORTS; i++)
		if (l->exp[i].valid)
			(void)vine_tx_unsub(l, NULL, i);
	WRITE_ONCE(l->state, ROSE_VINE_ST_IDLE);
}

/* A request from the other host: it has subscribers on a topic we advertised
 * (or no longer has). The layout its subscribers expect is checked here, before
 * anything is sent. */
static void vine_tx_request(struct rose_vine_link *l, struct socket *s,
			    const struct rose_vine_wreq *q)
{
	u32 ref = le32_to_cpu(q->topic_ref);
	u64 hash = le64_to_cpu(q->layout_hash);
	struct rose_topic_info info;
	struct rose_topic *t;
	int i, k, slot;

	for (i = 0; i < ROSE_VINE_MAX_EXPORTS; i++)
		if (l->exp[i].valid && (u32)l->exp[i].topic_id == ref)
			break;
	if (i == ROSE_VINE_MAX_EXPORTS || l->exp[i].refused)
		return;
	slot = vine_peer_slot(l, le32_to_cpu(q->host_id));
	if (slot < 0 || (l->group && !l->peers[slot].boot))
		return;      /* a group link hears a host's profile before its requests */
	if (!le32_to_cpu(q->want)) {
		/* On a group the topic is read until the last host stops asking. */
		l->exp[i].want &= ~BIT(slot);
		for (k = 0; k < ROSE_VINE_PEERS_MAX; k++)
			if ((l->exp[i].want & BIT(k)) &&
			    !time_after(jiffies, l->exp[i].want_at[k] + ROSE_VINE_REQ_LIFE))
				return;
		(void)vine_tx_unsub(l, s, i);
		return;
	}

	t = &g_topics[ref];
	memset(&info, 0, sizeof(info));
	mutex_lock(&g_topics_lock);
	if (!t->valid || full_name_hash(NULL, t->name, strlen(t->name)) != l->exp[i].name_hash) {
		mutex_unlock(&g_topics_lock);
		return;
	}
	if (hash && t->layout_hash && hash != t->layout_hash) {
		mutex_unlock(&g_topics_lock);
		if (l->group) {
			/* The other hosts of the group keep the topic. */
			pr_warn_ratelimited("ROSE: vine request for %s from host %u ignored: its subscribers expect another layout\n",
					    t->name, le32_to_cpu(q->host_id));
			return;
		}
		l->exp[i].refused = true;
		pr_warn("ROSE: vine request for %s from host %u refused: its subscribers expect another layout\n",
			t->name, l->peer.host_id);
		return;
	}
	l->exp[i].req_stamp = jiffies;
	l->exp[i].want |= BIT(slot);
	l->exp[i].want_at[slot] = jiffies;
	if (l->exp[i].sub_id >= 0) {
		mutex_unlock(&g_topics_lock);
		return;
	}
	strscpy(info.topic_name, t->name, sizeof(info.topic_name));
	strscpy(info.type_name, t->type_name, sizeof(info.type_name));
	info.layout_hash = t->layout_hash;
	info.qos = t->qos;
	mutex_unlock(&g_topics_lock);
	info.node_id = -1;
	info.eventfd = -1;

	/* The link reads the topic as a subscriber does: a subscription owned by
	 * this fd, with the link's thread in place of an eventfd. */
	if (rose_do_subscribe(l->f, &info) || info.topic_id != (int)ref)
		return;
	mutex_lock(&t->lock);
	t->subs[info.sub_id].klink = l;
	mutex_unlock(&t->lock);
	l->exp[i].sub_id = info.sub_id;
	l->req_n++;
	pr_info("ROSE: vine host %u asked for %s\n", le32_to_cpu(q->host_id), info.topic_name);
}

/* The message's segments: the master slot and the slots it points into. The
 * subscription's take holds them all, so the description stays true until the
 * return. */
static int vine_tx_collect(struct rose_node *sn, u32 slot_id, u64 msg_size,
			   struct vine_seg *segs, u32 *cnt)
{
	struct rose_slot *ms;
	u32 i, n = 0;
	int ret = 0;

	mutex_lock(&sn->lock);
	ms = &sn->slots[slot_id];
	if (!sn->pages || ms->ref_cnt > ROSE_P2_MAX_REFS) {
		ret = -EINVAL;
		goto out;
	}
	for (i = 0; i <= ms->ref_cnt; i++) {
		struct rose_slot *s = i ? &sn->slots[ms->ref_slots[i - 1]] : ms;
		u32 k;

		/* An imported device buffer is not arena pages; sending those is
		 * the device-to-device path, not this one. */
		if (s->is_import || !s->size) {
			ret = -EOPNOTSUPP;
			goto out;
		}
		/* a message may name one slot more than once (two fields in one
		 * allocation): it travels once */
		for (k = 0; k < n; k++)
			if (segs[k].virt_off == s->virt_off)
				break;
		if (k < n)
			continue;
		segs[n].virt_off = s->virt_off;
		/* The message's own slot travels up to the message's end: a slot
		 * from the huge zone is rounded up to 2 MB, and the rest of it
		 * holds nothing. */
		segs[n].size     = (!i && msg_size && msg_size < s->size) ? msg_size : s->size;
		segs[n].pg0      = (unsigned long)((s->payload_off - sn->payload_off) >> PAGE_SHIFT);
		n++;
	}
	*cnt = n;
out:
	mutex_unlock(&sn->lock);
	return ret;
}

/* Fragments a datagram transport needs for these segments. A fragment stays
 * within one page of one segment, so either end handles it as one piece. */
static u32 vine_frag_max(u32 segc)
{
	return ROSE_VINE_DGRAM_MAX - sizeof(struct rose_vine_whdr) -
	       sizeof(struct rose_vine_wdata) - segc * sizeof(struct rose_vine_wseg);
}

/* Can the device this link sends through take a run of datagrams as one
 * packet? The stack refuses such a send unless the device fills in checksums,
 * and builds it only from separate pieces. */
static bool vine_gso_ok(struct rose_vine_link *l, struct socket *s)
{
	struct dst_entry *d;
	bool ok = false;

	if (l->group)
		return l->grp_gso;   /* no connected route to ask: looked up when the link opened */
	d = sk_dst_get(s->sk);
	if (d) {
		ok = d->dev && (d->dev->features & (NETIF_F_IP_CSUM | NETIF_F_HW_CSUM)) &&
		     (d->dev->features & NETIF_F_SG);
		dst_release(d);
	}
	return ok;
}

static u32 vine_frag_count(const struct vine_seg *segs, u32 segc, u32 max)
{
	u32 i, n = 0;

	for (i = 0; i < segc; i++) {
		u64 full = segs[i].size >> PAGE_SHIFT;
		u32 tail = (u32)(segs[i].size & ~PAGE_MASK);

		n += (u32)(full * DIV_ROUND_UP(PAGE_SIZE, max)) + DIV_ROUND_UP(tail, max);
	}
	return n;
}

/* Send one message. 1: sent (on datagrams possibly still waiting in the
 * datagram being put together), 0: not sent, <0: the link failed. */
static int vine_tx_msg(struct rose_vine_link *l, struct socket *s, int topic_id,
		       struct rose_node *sn, const struct rose_p2_take *tk)
{
	struct {
		struct rose_vine_whdr h;
		struct rose_vine_wdata w;
		struct rose_vine_wseg seg[ROSE_MIRROR_MAX_SEGS];
	} __packed hd;
	struct vine_seg segs[ROSE_MIRROR_MAX_SEGS];
	struct vine_out *o = &l->out;
	u32 segc = 0, i, th_len, hlen, frag = 0, frag_cnt, max;
	u64 total = 0;
	void *p;
	int ret;

	ret = vine_tx_collect(sn, tk->slot_id, tk->msg_size, segs, &segc);
	if (ret)
		goto skip;
	th_len = sizeof(hd.w) + segc * sizeof(hd.seg[0]);
	hlen = sizeof(hd.h) + th_len;
	memset(&hd, 0, sizeof(hd));
	hd.w.topic_ref = cpu_to_le32((u32)topic_id);
	hd.w.node_id   = cpu_to_le32((u32)sn->id);
	hd.w.msg_seq   = cpu_to_le32(tk->seq);
	hd.w.seg_count = cpu_to_le16((u16)segc);
	hd.w.msg_size  = cpu_to_le64(tk->msg_size);
	for (i = 0; i < segc; i++) {
		hd.seg[i].virt_off = cpu_to_le64(segs[i].virt_off);
		hd.seg[i].size     = cpu_to_le64(segs[i].size);
		total += segs[i].size;
	}

	if (l->x->stream) {
		/* One wire message: the header, then every segment in order, as
		 * many page references per send call as fit. */
		if (total > U32_MAX)
			goto skip;
		hd.w.frag_cnt = cpu_to_le32(1);
		vine_whdr(&hd.h, ROSE_VINE_W_DATA, th_len, (u32)total);
		p = vine_out_hdr(o, hlen);
		if (!p)
			return -ENOMEM;
		memcpy(p, &hd, hlen);
		o->recs = 1;
		for (i = 0; i < segc; i++) {
			u64 off = 0;

			while (off < segs[i].size) {
				struct page *page = rose_payload_page(sn, segs[i].pg0 + (off >> PAGE_SHIFT));
				u32 c = (u32)min_t(u64, segs[i].size - off, PAGE_SIZE);

				if (!page)
					return -ENOMEM;
				if (o->n == ROSE_VINE_OUT_BV) {
					ret = vine_out_flush(l, s, MSG_MORE);
					if (ret)
						return ret;
				}
				vine_out_page(o, page, 0, c);
				off += c;
			}
		}
		ret = vine_out_flush(l, s, 0);
		if (ret)
			return ret;
	} else {
		/* Fragments, each carrying the segment table so that it can be
		 * placed whichever arrives first. A fragment joins the datagram
		 * being put together if it fits, so small messages that are
		 * waiting together travel together. */
		max = vine_frag_max(segc);
		frag_cnt = vine_frag_count(segs, segc, max);
		if (!frag_cnt || frag_cnt > ROSE_VINE_FRAG_MAX)
			goto skip;
		if (vine_udp_gso && !l->gso_off && frag_cnt >= 4 && vine_gso_ok(l, s)) {
			/* Fragments of one size that divides a page, so that every
			 * datagram but the last of a run is the same length. */
			u32 fsz = min_t(u32, rounddown_pow_of_two(max), PAGE_SIZE);
			u16 gso = (u16)(hlen + fsz);

			frag_cnt = vine_frag_count(segs, segc, fsz);
			if (!frag_cnt || frag_cnt > ROSE_VINE_FRAG_MAX)
				goto skip;
			hd.w.frag_cnt = cpu_to_le32(frag_cnt);
			if (vine_out_flush(l, s, 0))
				goto skip;
			for (i = 0; i < segc; i++) {
				u64 off = 0;

				while (off < segs[i].size) {
					struct page *page = rose_payload_page(sn, segs[i].pg0 + (off >> PAGE_SHIFT));
					u32 c = (u32)min3((u64)fsz, segs[i].size - off,
							  (u64)(PAGE_SIZE - (off & ~PAGE_MASK)));

					if (!page)
						return -ENOMEM;
					hd.w.seg_idx  = cpu_to_le16((u16)i);
					hd.w.seg_off  = cpu_to_le64(off);
					hd.w.frag_idx = cpu_to_le32(frag++);
					vine_whdr(&hd.h, ROSE_VINE_W_DATA, th_len, c);
					p = NULL;
					if (o->n + 2 <= ROSE_VINE_OUT_BV && o->len + gso <= 65000 && o->recs < 64)
						p = vine_out_hdr(o, hlen);
					if (!p) {
						if (vine_out_flush_gso(l, s, 0, gso))
							goto gso_fail;
						p = vine_out_hdr(o, hlen);
						if (!p)
							return -ENOMEM;
					}
					memcpy(p, &hd, hlen);
					vine_out_page(o, page, (u32)(off & ~PAGE_MASK), c);
					o->recs++;
					off += c;
					/* A short fragment can only be the last of a run. */
					if (c < fsz && vine_out_flush_gso(l, s, 0, gso))
						goto gso_fail;
				}
			}
			if (vine_out_flush_gso(l, s, 0, gso))
				goto gso_fail;
			l->tx_msgs++;
			l->tx_bytes += total;
			return 1;
gso_fail:
			/* The device or route cannot do it: this message is lost,
			 * the next ones go a datagram at a time. */
			if (READ_ONCE(l->stopping))
				return -ESHUTDOWN;
			l->gso_off = true;
			goto skip;
		}
		hd.w.frag_cnt = cpu_to_le32(frag_cnt);
		for (i = 0; i < segc; i++) {
			u64 off = 0;

			while (off < segs[i].size) {
				struct page *page = rose_payload_page(sn, segs[i].pg0 + (off >> PAGE_SHIFT));
				u32 c = (u32)min3((u64)max, segs[i].size - off,
						  (u64)(PAGE_SIZE - (off & ~PAGE_MASK)));

				if (!page)
					return -ENOMEM;
				hd.w.seg_idx  = cpu_to_le16((u16)i);
				hd.w.seg_off  = cpu_to_le64(off);
				hd.w.frag_idx = cpu_to_le32(frag++);
				vine_whdr(&hd.h, ROSE_VINE_W_DATA, th_len, c);
				p = NULL;
				if (o->n + 2 <= ROSE_VINE_OUT_BV && o->len + hlen + c <= ROSE_VINE_DGRAM_MAX)
					p = vine_out_hdr(o, hlen);
				if (!p) {
					/* Nothing is resent, so a datagram the stack would
					 * not take is a message the receiver will drop:
					 * the rest of it is not worth sending. */
					if (vine_out_flush(l, s, 0)) {
						if (READ_ONCE(l->stopping))
							return -ESHUTDOWN;
						goto skip;
					}
					p = vine_out_hdr(o, hlen);
					if (!p)
						return -ENOMEM;
				}
				memcpy(p, &hd, hlen);
				vine_out_page(o, page, (u32)(off & ~PAGE_MASK), c);
				o->recs++;
				off += c;
			}
		}
	}
	l->tx_msgs++;
	l->tx_bytes += total;
	return 1;
skip:
	l->tx_skipped++;
	return 0;
}

/* Take the next message of one requested topic and send it. 1: handled one,
 * 0: nothing waiting, <0: the link failed. */
static int vine_tx_one(struct rose_vine_link *l, struct socket *s, int topic_id, int sub_id)
{
	struct rose_topic *t = &g_topics[topic_id];
	struct rose_sub *sub;
	struct rose_p2_take tk;
	struct rose_node *sn;
	u32 held;
	int ret;

	memset(&tk, 0, sizeof(tk));
	mutex_lock(&t->lock);
	sub = &t->subs[sub_id];
	if (!sub->valid || sub->owner != l->f || !rose_take_available(t, sub)) {
		mutex_unlock(&t->lock);
		return 0;
	}
	rose_take_locked(t, sub, &tk);
	mutex_unlock(&t->lock);

	sn = &g_nodes[tk.src_node_id];
	/* A message that arrived over a link stays on this host: sending it on
	 * would hand it back to where it came from. */
	if (!sn->valid || tk.slot_id >= sn->slot_cap || sn->mirror) {
		(void)rose_do_return(l->f, tk.src_node_id, tk.slot_id);
		return 1;
	}
	/* Held from here until the stack is done with its pages (vine_tx_reap),
	 * also when sending fails part way: some of it may have gone out. */
	if (l->held_n == ROSE_VINE_HELD_MAX) {
		/* On datagrams the pending datagram has to go first: it refers
		 * to pages of the messages we are waiting on. */
		ret = vine_tx_reap(l, s, l->x->stream ? VINE_REAP_ROOM : VINE_REAP_ALL);
		if (ret) {
			(void)rose_do_return(l->f, tk.src_node_id, tk.slot_id);
			return ret;
		}
	}
	/* This one is the topic's last sent message now: the one before it,
	 * kept so that this one could not be given its address, can go. */
	for (held = 0; held < l->held_n; held++)
		if (l->held[held].topic_id == topic_id)
			l->held[held].last = false;
	vine_keep_return(l, topic_id);
	held = l->held_n++;
	l->held[held].node_id = tk.src_node_id;
	l->held[held].slot_id = tk.slot_id;
	l->held[held].end_seq = 0;
	l->held[held].topic_id = topic_id;
	l->held[held].last = vine_keep_last;
	ret = vine_tx_msg(l, s, topic_id, sn, &tk);
	if (l->x->stream)
		l->held[held].end_seq = READ_ONCE(tcp_sk(s->sk)->write_seq);
	return ret < 0 ? ret : 1;
}

/* Does a program on this host publish the topic? A link's receiving end is a
 * publisher too, of what another host sent; that is not ours to advertise. */
static bool vine_local_pub(struct rose_topic *t)
{
	bool yes = false;
	int i;

	mutex_lock(&t->lock);
	for (i = 0; i < ROSE_MAX_SUBS && !yes; i++)
		yes = t->pubs[i].valid && !READ_ONCE(t->pubs[i].owner->private_data);
	mutex_unlock(&t->lock);
	return yes;
}

/* Bring exp[] in line with the topics this host publishes now: those named by
 * VINE_EXPORT, or all of them. */
static int vine_tx_scan(struct rose_vine_link *l, struct socket *s)
{
	DECLARE_BITMAP(adv, MAX_TOPICS);
	int id, i, ret = 0;
	u32 k, n = 0;

	bitmap_zero(adv, MAX_TOPICS);
	mutex_lock(&l->lock);
	mutex_lock(&g_topics_lock);
	for (id = 0; id < MAX_TOPICS; id++) {
		struct rose_topic *t = &g_topics[id];
		bool named = l->all;

		if (!t->valid)
			continue;
		for (k = 0; k < l->names_n && !named; k++)
			named = !strcmp(l->names[k], t->name);
		if (!named)
			continue;
		l->scan_hash[id] = full_name_hash(NULL, t->name, strlen(t->name));
		set_bit(id, adv);
	}
	mutex_unlock(&g_topics_lock);
	mutex_unlock(&l->lock);
	for_each_set_bit(id, adv, MAX_TOPICS)
		if (!vine_local_pub(&g_topics[id]))
			clear_bit(id, adv);

	for (i = 0; i < ROSE_VINE_MAX_EXPORTS; i++) {
		if (!l->exp[i].valid)
			continue;
		id = l->exp[i].topic_id;
		if (test_bit(id, adv) && l->scan_hash[id] == l->exp[i].name_hash) {
			clear_bit(id, adv);      /* known */
			/* A request lasts until its next renewal is overdue. */
			if (l->exp[i].sub_id >= 0 &&
			    time_after(jiffies, l->exp[i].req_stamp + ROSE_VINE_REQ_LIFE)) {
				pr_info("ROSE: vine request of host %u for topic %d lapsed\n",
					l->peer.host_id, id);
				ret = vine_tx_unsub(l, s, i);
				if (ret)
					return ret;
			}
			n++;
			continue;
		}
		/* Its publishers are gone. */
		ret = vine_tx_unsub(l, s, i);
		if (ret)
			return ret;
		l->exp[i].valid = false;
	}
	for_each_set_bit(id, adv, MAX_TOPICS) {
		for (i = 0; i < ROSE_VINE_MAX_EXPORTS && l->exp[i].valid; i++)
			;
		if (i == ROSE_VINE_MAX_EXPORTS)
			break;
		l->exp[i].valid = true;
		l->exp[i].refused = false;
		l->exp[i].topic_id = id;
		l->exp[i].name_hash = l->scan_hash[id];
		l->exp[i].sub_id = -1;
		l->exp[i].want = 0;
		n++;
	}
	l->exp_n = n;
	return 0;
}

/* Advertise: which topics this host publishes. */
static int vine_tx_announce(struct rose_vine_link *l, struct socket *s)
{
	int i, ret;

	l->announce_now = false;
	l->next_announce = jiffies + ROSE_VINE_ANNOUNCE;
	/* Datagrams repeat HELLO as well: it is how a receiver that started
	 * later, or lost the first one, gets to know us. */
	if (!l->x->stream)
		(void)vine_send_hello(l, s, NULL);
	ret = vine_tx_scan(l, s);
	for (i = 0; i < ROSE_VINE_MAX_EXPORTS && !ret; i++) {
		struct rose_vine_wtopic w;
		struct rose_topic *t;

		if (!l->exp[i].valid)
			continue;
		t = &g_topics[l->exp[i].topic_id];
		memset(&w, 0, sizeof(w));
		mutex_lock(&g_topics_lock);
		w.topic_ref       = cpu_to_le32((u32)t->id);
		w.qos_history     = cpu_to_le32(t->qos.history);
		w.qos_depth       = cpu_to_le32(t->entry_cap);
		w.qos_reliability = cpu_to_le32(t->qos.reliability);
		w.qos_durability  = cpu_to_le32(t->qos.durability);
		w.layout_hash     = cpu_to_le64(t->layout_hash);
		strscpy(w.name, t->name, sizeof(w.name));
		strscpy(w.type_name, t->type_name, sizeof(w.type_name));
		mutex_unlock(&g_topics_lock);
		ret = vine_send_ctrl(l, s, ROSE_VINE_W_TOPIC, &w, sizeof(w), NULL);
		if (!l->x->stream)
			ret = 0;
	}
	return ret;
}

/* What the other host has sent back: its HELLO, and its requests. */
static int vine_tx_poll(struct rose_vine_link *l, struct socket *s)
{
	if (!l->x->stream) {
		while (vine_rx_dgram_one(l, s) == 0)
			;
		return 0;
	}
	for (;;) {
		struct msghdr msg = { .msg_flags = MSG_NOSIGNAL };
		struct rose_vine_whdr h;
		struct kvec v = { .iov_base = &h, .iov_len = sizeof(h) };
		int r, ret;

		r = kernel_recvmsg(s, &msg, &v, 1, sizeof(h), MSG_PEEK | MSG_DONTWAIT);
		if (r == -EAGAIN || r == -EINTR || r == -ERESTARTSYS)
			return 0;
		if (r == 0)
			return -ECONNRESET;
		if (r < 0)
			return r;
		if (r < (int)sizeof(h))
			return 0;
		ret = vine_rx_stream_one(l, s);
		if (ret)
			return ret;
	}
}

/* The sending end of a group link: datagrams leave by the chosen interface,
 * reach the hosts on its network only, and do not come back to this host. */
static int vine_group_tx_setup(struct rose_vine_link *l, struct socket *s)
{
	struct ip_mreqn mr = { .imr_address.s_addr = l->local };
	struct flowi4 fl4 = { .daddr = l->addr.sin_addr.s_addr, .saddr = l->local };
	struct rtable *rt;
	int zero = 0, ret;

	ret = s->ops->setsockopt(s, SOL_IP, IP_MULTICAST_LOOP, KERNEL_SOCKPTR(&zero), sizeof(zero));
	if (!ret && l->local)
		ret = s->ops->setsockopt(s, SOL_IP, IP_MULTICAST_IF, KERNEL_SOCKPTR(&mr), sizeof(mr));
	if (ret)
		return ret;
	rt = ip_route_output_key(l->net, &fl4);
	if (IS_ERR(rt))
		return PTR_ERR(rt);
	l->grp_gso = rt->dst.dev && (rt->dst.dev->features & (NETIF_F_IP_CSUM | NETIF_F_HW_CSUM)) &&
		     (rt->dst.dev->features & NETIF_F_SG);
	ip_rt_put(rt);
	return 0;
}

/* Open the socket to the peer and exchange profiles. */
static int vine_tx_open(struct rose_vine_link *l)
{
	struct socket *s;
	unsigned long deadline;
	int ret;

	ret = sock_create_kern(l->net, AF_INET, l->x->sock_type, l->x->sock_proto, &s);
	if (ret)
		return ret;
	vine_sock_tune(l, s);
	if (l->x->stream)
		sock_no_linger(s->sk);       /* closing discards what was not sent: see vine_tx_fail */
	if (l->group) {
		/* Not connected: the answers come from each host's own address.
		 * Every send names the group. */
		ret = vine_group_tx_setup(l, s);
		if (ret) {
			sock_release(s);
			return ret;
		}
		vine_sock_hook(l, s);
		ret = vine_sock_set(l, s);
		if (ret)
			return ret;
		/* Nobody need be there yet: the link is up when the first host
		 * answers one of the periodic HELLOs. */
		l->peer_seen = false;
		WRITE_ONCE(l->state, ROSE_VINE_ST_IDLE);
		l->announce_now = true;
		return 0;
	}
	s->sk->sk_sndtimeo = 2 * HZ;         /* bounds the connect */
	ret = kernel_connect(s, (struct sockaddr *)&l->addr, sizeof(l->addr), 0);
	s->sk->sk_sndtimeo = MAX_SCHEDULE_TIMEOUT;
	if (ret) {
		sock_release(s);
		return ret;
	}
	vine_sock_hook(l, s);
	ret = vine_sock_set(l, s);
	if (ret)
		return ret;

	l->peer_seen = false;
	WRITE_ONCE(l->state, ROSE_VINE_ST_IDLE);
	ret = vine_send_hello(l, s, NULL);
	deadline = jiffies + 2 * HZ;
	while (!ret && READ_ONCE(l->state) == ROSE_VINE_ST_IDLE) {
		if (vine_stop(l) || time_after(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			break;
		}
		if (l->x->stream) {
			ret = vine_rx_stream_one(l, s);
		} else {
			ret = vine_rx_dgram_one(l, s);
			if (ret == -EAGAIN) {
				msleep(50);
				ret = vine_send_hello(l, s, NULL);
			}
		}
	}
	if (ret) {
		vine_sock_drop(l);
		return ret;
	}
	l->announce_now = true;
	return 0;
}

static int vine_tx_thread(void *arg)
{
	struct rose_vine_link *l = arg;
	int ret, i;

	while (!vine_stop(l)) {
		struct socket *s;
		int handled = 0, progress;

		mutex_lock(&l->tx_lock);
		s = l->sock;
		if (!s) {
			ret = vine_tx_open(l);
			mutex_unlock(&l->tx_lock);
			if (ret)
				wait_event_timeout(l->wq, vine_stop(l), HZ / 2);
			continue;
		}
		ret = vine_tx_poll(l, s);
		if (!ret && (l->announce_now || time_after(jiffies, l->next_announce)))
			ret = vine_tx_announce(l, s);

		if (!ret && READ_ONCE(l->state) == ROSE_VINE_ST_UP) {
			/* One message per topic per pass, so a busy topic does not
			 * hold the others back; passes repeat while there is work,
			 * which is what fills a datagram with waiting messages. */
			do {
				progress = 0;
				for (i = 0; i < ROSE_VINE_MAX_EXPORTS && ret >= 0; i++) {
					if (!l->exp[i].valid || l->exp[i].sub_id < 0)
						continue;
					ret = vine_tx_one(l, s, l->exp[i].topic_id, l->exp[i].sub_id);
					if (ret > 0)
						progress++;
				}
				handled += progress;
			} while (ret >= 0 && progress && handled < 256);
			if (ret > 0)
				ret = 0;
		}
		/* Nothing more is waiting: what was put together leaves now. */
		if (!ret) {
			ret = vine_out_flush(l, s, 0);
			if (ret && !l->x->stream) {
				l->tx_skipped++;
				ret = 0;
			}
		}
		if (!ret)
			ret = vine_tx_reap(l, s, VINE_REAP_NOW);
		if (ret) {
			/* The connection failed. */
			vine_tx_fail(l);
			mutex_unlock(&l->tx_lock);
			continue;
		}
		mutex_unlock(&l->tx_lock);
		if (!handled) {
			/* A publish, the socket and a local change all wake us; the
			 * timeout is only for the next advertisement, and for
			 * messages whose pages the stack may still read. */
			long left = (long)(l->next_announce - jiffies);

			wait_event_timeout(l->wq, atomic_xchg(&l->kicked, 0) || vine_stop(l) ||
					   l->announce_now,
					   l->held_n ? 1 : clamp_t(long, left, 1, ROSE_VINE_ANNOUNCE));
		}
	}
	mutex_lock(&l->tx_lock);
	vine_tx_fail(l);
	mutex_unlock(&l->tx_lock);
	while (!kthread_should_stop())
		msleep(20);
	return 0;
}

/* A publish, under the topic's lock: may this message leave from the
 * publisher's context? Yes takes the link's send lock, which
 * rose_vine_tx_inline() gives back. */
static bool rose_vine_tx_grab(struct rose_vine_link *l, u64 msg_size)
{
	return vine_inline_tx_kb && msg_size <= ((u64)vine_inline_tx_kb << 10) &&
	       READ_ONCE(l->state) == ROSE_VINE_ST_UP && !READ_ONCE(l->stopping) &&
	       mutex_trylock(&l->tx_lock);
}

/* Send the topic's next message from here. Messages whose pages the stack
 * still reads stay held until the next send or the thread's next pass; the
 * thread is not woken for them. */
static void rose_vine_tx_inline(struct rose_vine_link *l, int topic_id, int sub_id)
{
	struct socket *s = l->sock;
	int ret = -ENOTCONN;

	if (s && !READ_ONCE(l->stopping)) {
		(void)vine_tx_reap(l, s, VINE_REAP_NOW);
		ret = vine_tx_one(l, s, topic_id, sub_id);
		if (ret >= 0) {
			ret = vine_out_flush(l, s, 0);
			if (ret && !l->x->stream) {
				l->tx_skipped++;
				ret = 0;
			}
		}
		l->tx_inline++;
	}
	mutex_unlock(&l->tx_lock);
	if (ret < 0)
		rose_vine_kick(l);
}

/* ── the ioctls ── */

static void vine_link_free(struct rose_vine_link *l)
{
	int i;

	vine_wk_drop(l, NULL);
	if (l->sock) {
		vine_sock_unhook(l, l->sock);
		sock_release(l->sock);
	}
	del_timer_sync(&l->rx_timer);
	if (l->lsock)
		sock_release(l->lsock);
	if (l->parts)
		for (i = 0; i < ROSE_VINE_ASM_MAX; i++)
			bitmap_free(l->parts[i].bits);
	kvfree(l->parts);
	kvfree(l->tmap);
	bitmap_free(l->lreg);
	bitmap_free(l->asked);
	kvfree(l->done);
	vine_out_reset(&l->out);
	kvfree(l->names);
	kvfree(l->scan_hash);
	kvfree(l->buf);
	if (l->net)
		put_net(l->net);
	kfree(l);
}

static int rose_vine_open(struct file *f, struct rose_vine_endpoint __user *uarg, u32 role)
{
	struct rose_vine_endpoint ep;
	struct rose_vine_link *l;
	struct socket *s = NULL;
	int ret;

	if (copy_from_user(&ep, uarg, sizeof(ep)))
		return -EFAULT;
	if ((ep.proto != ROSE_VINE_TCP && ep.proto != ROSE_VINE_UDP) || !ep.port ||
	    (ep.flags & ~ROSE_VINE_F_ALL) ||
	    (role == ROSE_VINE_ROLE_TX ? !ep.addr : ep.flags))
		return -EINVAL;
	/* A group is for datagrams; only a group link names an interface. */
	if (ipv4_is_multicast(ep.addr) ? ep.proto != ROSE_VINE_UDP : ep.local != 0)
		return -EINVAL;
	/* Without a range of its own this host has no room for another host's
	 * bands, and its own would collide with the other's. */
	if (host_nodes >= MAX_NODES)
		return -ENOSPC;

	l = kzalloc(sizeof(*l), GFP_KERNEL);
	if (!l)
		return -ENOMEM;
	l->f = f;
	l->role = role;
	l->proto = ep.proto;
	l->all = ep.flags & ROSE_VINE_F_ALL;
	l->zc = vine_zerocopy;
	l->x = ep.proto == ROSE_VINE_TCP ? &rose_vine_tcp : &rose_vine_udp;
	l->net = get_net(current->nsproxy->net_ns);
	l->addr.sin_family = AF_INET;
	l->addr.sin_addr.s_addr = ep.addr;
	l->addr.sin_port = htons(ep.port);
	l->group = ipv4_is_multicast(ep.addr);
	l->local = ep.local;
	mutex_init(&l->sock_lock);
	mutex_init(&l->ctl_lock);
	mutex_init(&l->tx_lock);
	mutex_init(&l->rx_lock);
	timer_setup(&l->rx_timer, vine_rx_timer, 0);
	INIT_LIST_HEAD(&l->links);
	mutex_init(&l->lock);
	init_waitqueue_head(&l->wq);
	l->buf = kvmalloc(ROSE_VINE_RXBUF, GFP_KERNEL);
	ret = -ENOMEM;
	if (!l->buf)
		goto err;
	if (!g_vine_boot)
		g_vine_boot = get_random_u32() | 1;

	if (role == ROSE_VINE_ROLE_RX) {
		l->parts  = kvcalloc(ROSE_VINE_ASM_MAX, sizeof(*l->parts), GFP_KERNEL);
		l->tmap = kvcalloc(MAX_TOPICS, sizeof(*l->tmap), GFP_KERNEL);
		l->lreg = bitmap_zalloc(MAX_TOPICS, GFP_KERNEL);
		l->asked = bitmap_zalloc(MAX_TOPICS, GFP_KERNEL);
		l->done = kvcalloc(MAX_TOPICS, sizeof(*l->done), GFP_KERNEL);
		if (!l->parts || !l->tmap || !l->lreg || !l->asked || !l->done)
			goto err;
		ret = sock_create_kern(l->net, AF_INET, l->x->sock_type, l->x->sock_proto, &s);
		if (ret)
			goto err;
		sock_set_reuseaddr(s->sk);
		ret = kernel_bind(s, (struct sockaddr *)&l->addr, sizeof(l->addr));
		if (!ret && l->group) {
			/* Bound to the group: only what is sent to it arrives here. */
			struct ip_mreqn mr = { .imr_multiaddr.s_addr = ep.addr, .imr_address.s_addr = ep.local };

			ret = s->ops->setsockopt(s, SOL_IP, IP_ADD_MEMBERSHIP, KERNEL_SOCKPTR(&mr), sizeof(mr));
		}
		if (!ret && l->x->stream)
			ret = kernel_listen(s, 4);
		if (ret) {
			sock_release(s);
			goto err;
		}
		vine_sock_tune(l, s);
		if (l->x->stream) {
			l->lsock = s;
		} else {
			vine_sock_hook(l, s);
			l->sock = s;
			atomic_set(&l->rx_pending, 1);
		}
	}

	if (role == ROSE_VINE_ROLE_TX) {
		l->names = kvcalloc(ROSE_VINE_MAX_NAMES, sizeof(*l->names), GFP_KERNEL);
		l->scan_hash = kvcalloc(MAX_TOPICS, sizeof(*l->scan_hash), GFP_KERNEL);
		if (!l->names || !l->scan_hash)
			goto err;
	}

	/* One link per fd. */
	if (cmpxchg(&f->private_data, NULL, l) != NULL) {
		ret = -EBUSY;
		goto err;
	}
	l->task = kthread_run(role == ROSE_VINE_ROLE_TX ? vine_tx_thread : vine_rx_thread, l,
			      role == ROSE_VINE_ROLE_TX ? "rose_vine_tx" : "rose_vine_rx");
	if (IS_ERR(l->task)) {
		ret = PTR_ERR(l->task);
		f->private_data = NULL;
		goto err;
	}
	mutex_lock(&g_vine_links_lock);
	list_add_tail(&l->links, &g_vine_links);
	mutex_unlock(&g_vine_links_lock);
	pr_info("ROSE: vine %s link opened [%s %pI4:%u%s]\n",
		role == ROSE_VINE_ROLE_TX ? "sending" : "receiving", l->x->name,
		&l->addr.sin_addr, ep.port, l->group ? ", group" : "");
	return 0;
err:
	vine_link_free(l);
	return ret;
}

/* A program on this host began to publish (pub) or to subscribe. Sending ends
 * advertise at once; receiving ends tell the other host to advertise at once,
 * and its advertisement is what this host answers with a request. Without
 * this either would wait for the next periodic advertisement. */
static void rose_vine_local_change(bool pub)
{
	struct rose_vine_link *l;

	mutex_lock(&g_vine_links_lock);
	list_for_each_entry(l, &g_vine_links, links) {
		if (pub) {
			if (l->role != ROSE_VINE_ROLE_TX)
				continue;
			l->announce_now = true;
			wake_up(&l->wq);
			continue;
		}
		if (l->role != ROSE_VINE_ROLE_RX)
			continue;
		vine_wk_refresh(l);
		if (READ_ONCE(l->state) != ROSE_VINE_ST_UP)
			continue;
		mutex_lock(&l->sock_lock);
		if (l->sock && !l->stopping) {
			__le32 zero = 0;

			mutex_lock(&l->ctl_lock);
			(void)vine_send_ctrl(l, l->sock, ROSE_VINE_W_CHANGED, &zero, sizeof(zero),
					     l->x->stream ? NULL : &l->peer_addr);
			mutex_unlock(&l->ctl_lock);
		}
		mutex_unlock(&l->sock_lock);
	}
	mutex_unlock(&g_vine_links_lock);
}

static int rose_vine_export(struct file *f, struct rose_vine_export __user *uarg)
{
	struct rose_vine_link *l = f->private_data;
	struct rose_vine_export *e;
	u32 k;
	int ret = 0;

	if (!l || l->role != ROSE_VINE_ROLE_TX)
		return -ENOTCONN;
	e = memdup_user(uarg, sizeof(*e));
	if (IS_ERR(e))
		return PTR_ERR(e);
	e->topic_name[ROSE_TOPIC_NAME_MAX - 1] = '\0';
	if (!e->topic_name[0]) {
		kfree(e);
		return -EINVAL;
	}
	/* Only the name is kept: the topic is advertised while it has a
	 * publisher here, and read once the other host asks for it. */
	mutex_lock(&l->lock);
	for (k = 0; k < l->names_n; k++)
		if (!strcmp(l->names[k], e->topic_name))
			ret = -EEXIST;
	if (!ret && l->names_n == ROSE_VINE_MAX_NAMES)
		ret = -ENOSPC;
	if (!ret)
		strscpy(l->names[l->names_n++], e->topic_name, ROSE_TOPIC_NAME_MAX);
	mutex_unlock(&l->lock);
	kfree(e);
	if (ret)
		return ret;
	l->announce_now = true;
	rose_vine_kick(l);
	return 0;
}

static int rose_vine_status(struct file *f, struct rose_vine_status __user *uarg)
{
	struct rose_vine_link *l = f->private_data;
	struct rose_vine_status st;

	memset(&st, 0, sizeof(st));
	if (l) {
		st.role  = l->role;
		st.proto = l->proto;
		st.state = READ_ONCE(l->state);
		st.exports = l->exp_n;
		st.requested = l->role == ROSE_VINE_ROLE_TX ? l->req_n : l->asked_n;
		st.held = l->held_n;
		st.tx_sends = l->tx_sends;
		st.tx_records = l->tx_records;
		if (st.state != ROSE_VINE_ST_IDLE)
			st.peer = l->peer;
		st.tx_msgs = l->tx_msgs;
		st.tx_bytes = l->tx_bytes;
		st.tx_skipped = l->tx_skipped;
		st.rx_msgs = l->rx_msgs;
		st.rx_bytes = l->rx_bytes;
		st.rx_conflict = l->rx_conflict;
		st.rx_incomplete = l->rx_incomplete;
		st.rx_refused = l->rx_refused;
		st.rx_bad = l->rx_bad;
	}
	return copy_to_user(uarg, &st, sizeof(st)) ? -EFAULT : 0;
}

/* The fd is being released: end its link before the owner's subscriptions,
 * mirrors and slots are dropped, so the threads never see them go. */
static void rose_vine_close(struct file *f)
{
	struct rose_vine_link *l = f->private_data;
	int i;

	if (!l)
		return;
	mutex_lock(&g_vine_links_lock);
	list_del_init(&l->links);
	mutex_unlock(&g_vine_links_lock);
	/* By now the sending thread has returned what it held and ended its
	 * subscriptions (vine_tx_fail); the loop below finds nothing unless that
	 * could not be done. */
	mutex_lock(&l->sock_lock);
	l->stopping = true;
	if (l->sock)
		kernel_sock_shutdown(l->sock, SHUT_RDWR);
	if (l->lsock)
		kernel_sock_shutdown(l->lsock, SHUT_RDWR);
	mutex_unlock(&l->sock_lock);
	wake_up(&l->wq);
	kthread_stop(l->task);

	/* A publish must not kick a link that is gone. */
	for (i = 0; i < ROSE_VINE_MAX_EXPORTS; i++) {
		struct rose_topic *t;

		if (!l->exp[i].valid || l->exp[i].sub_id < 0)
			continue;
		t = &g_topics[l->exp[i].topic_id];
		mutex_lock(&t->lock);
		if (t->subs[l->exp[i].sub_id].klink == l)
			t->subs[l->exp[i].sub_id].klink = NULL;
		mutex_unlock(&t->lock);
	}
	/* ... and a publisher that grabbed it before that is let finish. */
	mutex_lock(&l->tx_lock);
	mutex_unlock(&l->tx_lock);
	f->private_data = NULL;
	pr_info("ROSE: vine %s link closed [tx=%llu rx=%llu conflict=%llu incomplete=%llu refused=%llu bad=%llu inline=%llu staged=%lluKB stale=%llu gso=%llu reads=%llu dgrams=%llu unasked=%llu hosts=%u]\n",
		l->role == ROSE_VINE_ROLE_TX ? "sending" : "receiving", l->tx_msgs, l->rx_msgs,
		l->rx_conflict, l->rx_incomplete, l->rx_refused, l->rx_bad,
		l->role == ROSE_VINE_ROLE_TX ? l->tx_inline : l->rx_inline, l->rx_staged >> 10, l->rx_stale, l->tx_gso, l->rx_reads, l->rx_dgrams, l->rx_unasked, l->peers_n);
	vine_link_free(l);
}
