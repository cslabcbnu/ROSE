// SPDX-License-Identifier: GPL-2.0
/* rose_vine.c : links between hosts. Part of rose_core (included by
 * rose_core.c, since it works on the module's internal structures).
 *
 * A link is one direction between two hosts. The sending end is a kernel
 * thread that reads the exported topics' rings as a subscriber and writes each
 * message to the peer; the receiving end is a kernel thread that places each
 * message in the mirror of the band it came from, at the address it had on the
 * sender, and registers it in the local topic's ring. Neither a publisher nor
 * a subscriber takes part.
 *
 * Three layers, and only the last differs between transports:
 *   what is said    wire messages (rose_vine_wire.h): HELLO, TOPIC, DATA
 *   what is done    the sender's take/send/return loop, the receiver's
 *                   begin/fill/commit of a mirrored message
 *   how bytes move  struct rose_vine_xport: a stream (TCP) or datagrams (UDP)
 *
 * The publish ring is the link's queue. A sender that cannot keep up does not
 * slow the publisher: the ring laps it and it continues with the newest
 * message, as a slow local subscriber would.
 *
 * This step copies on both sides (pages to socket, socket to pages). Sending
 * page references instead of copies needs the slot held until the network
 * stack lets go of the pages and is left for later. */
#include <linux/kthread.h>
#include <linux/net.h>
#include <linux/in.h>
#include <linux/tcp.h>
#include <linux/random.h>
#include <linux/delay.h>
#include <linux/nsproxy.h>
#include <net/sock.h>
#include <net/net_namespace.h>
#include "rose_vine_wire.h"

/* Receive buffer of a UDP link's socket. A message is thousands of datagrams
 * arriving faster than one thread places them, and the system default (about
 * 200 KB) holds a fraction of one large message. Set directly, so it is not
 * capped by net.core.rmem_max. 0 = leave the system default. */
static unsigned int vine_udp_rcvbuf_kb = 4096;
module_param(vine_udp_rcvbuf_kb, uint, 0644);
MODULE_PARM_DESC(vine_udp_rcvbuf_kb, "Receive buffer of a UDP Vine link, in KB (0 = system default)");

#define ROSE_VINE_ROLE_TX      1
#define ROSE_VINE_ROLE_RX      2
#define ROSE_VINE_MAX_EXPORTS  32
#define ROSE_VINE_ASM_MAX      8        /* messages being put together at once */
#define ROSE_VINE_DGRAM_MAX    1472     /* UDP payload that fits a 1500-byte Ethernet frame */
#define ROSE_VINE_THDR_MAX     sizeof(struct rose_vine_wtopic)
#define ROSE_VINE_FRAG_MAX     (1u << 20)
#define ROSE_VINE_BATCH_PAGES  16       /* pages handed to a stream per send call */
#define ROSE_VINE_ANNOUNCE     HZ       /* how often topics (and, on datagrams, HELLO) are repeated */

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
	struct rose_mirror_msg mm;
};

struct rose_vine_link {
	struct file *f;                 /* the owner: every subscription, mirror and slot is its */
	struct net  *net;
	const struct rose_vine_xport *x;
	u32 role, proto;
	struct sockaddr_in addr;        /* tx: the peer; rx: where we listen */

	struct mutex sock_lock;         /* sock, lsock, stopping */
	struct socket *sock;            /* tx: to the peer; rx: the datagram socket or the accepted stream */
	struct socket *lsock;           /* rx stream: the listener */
	bool stopping;

	struct task_struct *task;
	wait_queue_head_t wq;
	atomic_t kicked;

	/* sending end */
	struct mutex lock;              /* exp[] */
	struct { bool valid; int topic_id; int sub_id; } exp[ROSE_VINE_MAX_EXPORTS];
	u32 exp_n;
	bool announce_now;
	unsigned long next_announce;

	/* the peer */
	u32 state;
	bool peer_seen;
	u32 peer_boot;
	struct rose_vine_profile peer;
	struct sockaddr_in peer_addr;   /* rx datagrams: where HELLO came from */

	/* receiving end */
	s16 *tmap;                      /* peer's topic_ref -> local topic id + 1; 0 unknown, -1 refused */
	unsigned long *lreg;            /* local topics this link is registered on as publisher */
	struct rose_vine_asm *parts;
	u8 *buf;                        /* a datagram, or a stream's headers and skipped bytes */

	u64 tx_msgs, tx_bytes, tx_skipped;
	u64 rx_msgs, rx_bytes, rx_conflict, rx_incomplete, rx_refused, rx_bad;
};

static u32 g_vine_boot;

static void rose_vine_kick(struct rose_vine_link *l)
{
	atomic_set(&l->kicked, 1);
	wake_up(&l->wq);
}

static bool vine_stop(struct rose_vine_link *l)
{
	return kthread_should_stop() || READ_ONCE(l->stopping);
}

/* ── sockets ── */

static void vine_sock_drop(struct rose_vine_link *l)
{
	struct socket *s;

	mutex_lock(&l->sock_lock);
	s = l->sock;
	l->sock = NULL;
	mutex_unlock(&l->sock_lock);
	if (s)
		sock_release(s);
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
}

/* Write whole kvecs. A blocking stream send returns everything or an error;
 * a datagram is all or nothing. */
static int vine_send(struct rose_vine_link *l, struct socket *s, struct kvec *v, int n,
		     size_t len, int flags, struct sockaddr_in *to)
{
	struct msghdr msg = { .msg_flags = flags | MSG_NOSIGNAL };
	int r;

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

static void vine_asm_free(struct rose_vine_link *l, struct rose_vine_asm *a, bool unwind)
{
	if (!a->used)
		return;
	if (unwind && !a->dropped)
		rose_mirror_unwind(a->mm.n, a->mm.sids, a->mm.seg_count);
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

static void vine_rx_topic(struct rose_vine_link *l, const struct rose_vine_wtopic *w)
{
	struct rose_topic_info info;
	struct rose_topic *t;
	u32 ref = le32_to_cpu(w->topic_ref);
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

	/* Already this topic's publisher: the announcement is a repeat, or carries
	 * a type the sender did not know the first time. */
	mutex_lock(&g_topics_lock);
	t = rose_find_topic_locked(info.topic_name);
	if (t && test_bit(t->id, l->lreg)) {
		bool clash = rose_topic_type_clash(t, &info);

		l->tmap[ref] = clash ? -1 : (s16)(t->id + 1);
		mutex_unlock(&g_topics_lock);
		return;
	}
	mutex_unlock(&g_topics_lock);

	/* The receiving end stands in as the topic's publisher on this host. The
	 * type and layout check is the one every local endpoint goes through. */
	ret = rose_do_create_topic(l->f, &info);
	if (ret) {
		l->tmap[ref] = -1;
		pr_warn("ROSE: vine topic %s from host %u refused (%d)\n",
			info.topic_name, l->peer.host_id, ret);
		return;
	}
	set_bit(info.topic_id, l->lreg);
	l->tmap[ref] = (s16)(info.topic_id + 1);
	pr_info("ROSE: vine topic %s from host %u is local topic %d\n",
		info.topic_name, l->peer.host_id, info.topic_id);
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
		rose_mirror_unwind(n, a->mm.sids, segc);
		l->rx_bad++;
		return a;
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
	if (READ_ONCE(l->state) != ROSE_VINE_ST_UP || ref >= MAX_TOPICS || l->tmap[ref] <= 0 ||
	    node >= MAX_NODES || node / host_nodes != l->peer.host_id) {
		l->rx_refused++;
		return vine_src_skip(src);
	}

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
		page = rose_mirror_page(&a->mm, si, off);
		if (!page)
			goto bad_msg;
		/* The one copy of the receive path: from the socket (or the
		 * datagram) to where the message lives. */
		ret = vine_src_read(src, page_address(page) + (off & ~PAGE_MASK), chunk);
		if (ret) {
			vine_asm_free(l, a, true);
			return ret;
		}
		flush_dcache_page(page);
		left -= chunk;
		a->bytes += chunk;
		off += chunk;
		if (off == a->mm.size[si]) {
			si++;
			off = 0;
		}
	}

	if (++a->got == a->frag_cnt) {
		/* Every fragment is here; the bytes have to add up too, or part of
		 * the message would be whatever the pages held before. */
		if (a->bytes != a->total)
			goto bad_msg;
		ret = rose_mirror_commit(l->f, &a->mm, (u32)a->topic_id, a->msg_size, NULL);
		if (ret) {
			l->rx_bad++;
			vine_asm_free(l, a, true);
		} else {
			l->rx_msgs++;
			l->rx_bytes += a->total;
			vine_asm_free(l, a, false);
		}
	}
	return 0;

bad_msg:
	l->rx_bad++;
	rose_mirror_unwind(a->mm.n, a->mm.sids, a->mm.seg_count);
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
			vine_rx_topic(l, (const void *)th);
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

/* The next datagram: one whole wire message. */
static int vine_rx_dgram_one(struct rose_vine_link *l, struct socket *s)
{
	struct msghdr msg = { .msg_flags = MSG_NOSIGNAL };
	struct kvec v = { .iov_base = l->buf, .iov_len = 2048 };
	struct sockaddr_in from;
	struct rose_vine_whdr *h = (void *)l->buf;
	struct vine_src src = { .l = l };
	u32 hdr_len;
	int r;

	msg.msg_name = &from;
	msg.msg_namelen = sizeof(from);
	r = kernel_recvmsg(s, &msg, &v, 1, 2048, l->role == ROSE_VINE_ROLE_TX ? MSG_DONTWAIT : 0);
	/* 0 is the socket being shut down under us, not a datagram. */
	if (r == 0 || r == -EAGAIN || r == -EINTR || r == -ERESTARTSYS)
		return -EAGAIN;
	if (r < 0)
		return r;
	if (r < (int)sizeof(*h) || !vine_whdr_ok(h)) {
		l->rx_bad++;
		return 0;
	}
	hdr_len = le16_to_cpu(h->hdr_len);
	if ((u32)r != sizeof(*h) + hdr_len + le32_to_cpu(h->body_len)) {
		l->rx_bad++;
		return 0;
	}
	if (l->role == ROSE_VINE_ROLE_RX && h->type == ROSE_VINE_W_HELLO)
		l->peer_addr = from;
	src.buf = l->buf + sizeof(*h) + hdr_len;
	src.left = le32_to_cpu(h->body_len);
	(void)vine_rx_dispatch(l, s, h, l->buf + sizeof(*h), &src);
	return 0;
}

static int vine_rx_thread(void *arg)
{
	struct rose_vine_link *l = arg;
	int ret;

	while (!vine_stop(l)) {
		struct socket *s = l->sock;

		if (!l->x->stream) {
			ret = vine_rx_dgram_one(l, s);
			if (ret && ret != -EAGAIN)
				msleep(100);
			continue;
		}
		if (!s) {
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
			(void)vine_sock_set(l, ns);
			continue;
		}
		ret = vine_rx_stream_one(l, s);
		if (ret) {
			/* The connection ended or lost its framing. What was half
			 * received is gone with it. */
			vine_sock_drop(l);
			l->peer_seen = false;
			vine_rx_reset(l);
			WRITE_ONCE(l->state, ROSE_VINE_ST_IDLE);
		}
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

/* The message's segments: the master slot and the slots it points into. The
 * subscription's take holds them all, so the description stays true until the
 * return. */
static int vine_tx_collect(struct rose_node *sn, u32 slot_id, struct vine_seg *segs, u32 *cnt)
{
	struct rose_slot *ms;
	u32 i;
	int ret = 0;

	mutex_lock(&sn->lock);
	ms = &sn->slots[slot_id];
	if (!sn->pages || ms->ref_cnt > ROSE_P2_MAX_REFS) {
		ret = -EINVAL;
		goto out;
	}
	for (i = 0; i <= ms->ref_cnt; i++) {
		struct rose_slot *s = i ? &sn->slots[ms->ref_slots[i - 1]] : ms;

		/* An imported device buffer is not arena pages; sending those is
		 * the device-to-device path, not this one. */
		if (s->is_import || !s->size) {
			ret = -EOPNOTSUPP;
			goto out;
		}
		segs[i].virt_off = s->virt_off;
		segs[i].size     = s->size;
		segs[i].pg0      = (unsigned long)((s->payload_off - sn->payload_off) >> PAGE_SHIFT);
	}
	*cnt = ms->ref_cnt + 1;
out:
	mutex_unlock(&sn->lock);
	return ret;
}

/* Fragments a datagram transport needs for these segments. A fragment stays
 * within one page of one segment, so either end handles it with one copy. */
static u32 vine_frag_max(u32 segc)
{
	return ROSE_VINE_DGRAM_MAX - sizeof(struct rose_vine_whdr) -
	       sizeof(struct rose_vine_wdata) - segc * sizeof(struct rose_vine_wseg);
}

static u32 vine_frag_count(const struct vine_seg *segs, u32 segc)
{
	u32 max = vine_frag_max(segc), i, n = 0;

	for (i = 0; i < segc; i++) {
		u64 full = segs[i].size >> PAGE_SHIFT;
		u32 tail = (u32)(segs[i].size & ~PAGE_MASK);

		n += (u32)(full * DIV_ROUND_UP(PAGE_SIZE, max)) + DIV_ROUND_UP(tail, max);
	}
	return n;
}

static int vine_tx_msg(struct rose_vine_link *l, struct socket *s, int topic_id,
		       struct rose_node *sn, const struct rose_p2_take *tk)
{
	struct {
		struct rose_vine_whdr h;
		struct rose_vine_wdata w;
		struct rose_vine_wseg seg[ROSE_MIRROR_MAX_SEGS];
	} __packed hd;
	struct vine_seg segs[ROSE_MIRROR_MAX_SEGS];
	struct kvec v[ROSE_VINE_BATCH_PAGES + 1];
	u32 segc = 0, i, th_len, frag = 0, frag_cnt, max;
	u64 total = 0;
	int ret;

	ret = vine_tx_collect(sn, tk->slot_id, segs, &segc);
	if (ret) {
		l->tx_skipped++;
		return 0;
	}
	th_len = sizeof(hd.w) + segc * sizeof(hd.seg[0]);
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
		/* One wire message: the header, then every segment in order, a
		 * batch of pages at a time. */
		if (total > U32_MAX) {
			l->tx_skipped++;
			return 0;
		}
		hd.w.frag_cnt = cpu_to_le32(1);
		vine_whdr(&hd.h, ROSE_VINE_W_DATA, th_len, (u32)total);
		v[0].iov_base = &hd;
		v[0].iov_len = sizeof(hd.h) + th_len;
		ret = vine_send(l, s, v, 1, v[0].iov_len, MSG_MORE, NULL);
		for (i = 0; i < segc && !ret; i++) {
			u64 off = 0;

			while (off < segs[i].size && !ret) {
				size_t len = 0;
				int k = 0;

				while (k < ROSE_VINE_BATCH_PAGES && off < segs[i].size) {
					struct page *page = rose_payload_page(sn, segs[i].pg0 + (off >> PAGE_SHIFT));
					size_t c = min_t(u64, segs[i].size - off, PAGE_SIZE);

					if (!page)
						return -ENOMEM;
					v[k].iov_base = page_address(page);
					v[k].iov_len = c;
					k++;
					len += c;
					off += c;
				}
				ret = vine_send(l, s, v, k, len,
						(i + 1 < segc || off < segs[i].size) ? MSG_MORE : 0, NULL);
			}
		}
	} else {
		/* One datagram per fragment, each carrying the segment table so
		 * that it can be placed whichever arrives first. */
		max = vine_frag_max(segc);
		frag_cnt = vine_frag_count(segs, segc);
		if (!frag_cnt || frag_cnt > ROSE_VINE_FRAG_MAX) {
			l->tx_skipped++;
			return 0;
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
				v[0].iov_base = &hd;
				v[0].iov_len = sizeof(hd.h) + th_len;
				v[1].iov_base = page_address(page) + (off & ~PAGE_MASK);
				v[1].iov_len = c;
				/* Nothing is resent, so a datagram the stack would not
				 * take is a message the receiver will drop: the rest
				 * of it is not worth sending. */
				ret = vine_send(l, s, v, 2, v[0].iov_len + c, 0, NULL);
				if (ret) {
					l->tx_skipped++;
					return READ_ONCE(l->stopping) ? ret : 0;
				}
				off += c;
			}
		}
		ret = 0;
	}
	if (ret)
		return ret;
	l->tx_msgs++;
	l->tx_bytes += total;
	return 0;
}

/* Take the next message of one exported topic and send it. 1: handled one,
 * 0: nothing waiting, <0: the link failed. */
static int vine_tx_one(struct rose_vine_link *l, struct socket *s, int topic_id, int sub_id)
{
	struct rose_topic *t = &g_topics[topic_id];
	struct rose_sub *sub;
	struct rose_p2_take tk;
	struct rose_node *sn;
	int ret = 0;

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
	if (sn->valid && tk.slot_id < sn->slot_cap && !sn->mirror)
		ret = vine_tx_msg(l, s, topic_id, sn, &tk);
	(void)rose_do_return(l->f, tk.src_node_id, tk.slot_id);
	return ret ? ret : 1;
}

static int vine_tx_announce(struct rose_vine_link *l, struct socket *s)
{
	int i, ret = 0;

	/* Datagrams repeat HELLO as well: it is how a receiver that started
	 * later, or lost the first one, gets to know us. */
	if (!l->x->stream)
		(void)vine_send_hello(l, s, NULL);
	for (i = 0; i < ROSE_VINE_MAX_EXPORTS && !ret; i++) {
		struct rose_vine_wtopic w;
		struct rose_topic *t;
		int id;

		mutex_lock(&l->lock);
		id = l->exp[i].valid ? l->exp[i].topic_id : -1;
		mutex_unlock(&l->lock);
		if (id < 0)
			continue;
		t = &g_topics[id];
		memset(&w, 0, sizeof(w));
		mutex_lock(&g_topics_lock);
		w.topic_ref       = cpu_to_le32((u32)id);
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
	l->announce_now = false;
	l->next_announce = jiffies + ROSE_VINE_ANNOUNCE;
	return ret;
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
	s->sk->sk_sndtimeo = 2 * HZ;         /* bounds the connect */
	ret = kernel_connect(s, (struct sockaddr *)&l->addr, sizeof(l->addr), 0);
	s->sk->sk_sndtimeo = MAX_SCHEDULE_TIMEOUT;
	if (ret) {
		sock_release(s);
		return ret;
	}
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
		struct socket *s = l->sock;
		int handled = 0;

		if (!s) {
			if (vine_tx_open(l))
				wait_event_timeout(l->wq, vine_stop(l), HZ / 2);
			continue;
		}
		/* Answers to our HELLOs on a datagram link: a receiver that
		 * restarted shows up here as a new peer. */
		if (!l->x->stream)
			while (vine_rx_dgram_one(l, s) == 0)
				;
		ret = 0;
		if (l->announce_now || time_after(jiffies, l->next_announce))
			ret = vine_tx_announce(l, s);

		if (!ret && READ_ONCE(l->state) == ROSE_VINE_ST_UP) {
			/* One message per topic per round, so a busy topic does not
			 * hold the others back. */
			for (i = 0; i < ROSE_VINE_MAX_EXPORTS && !ret; i++) {
				int id, sub;

				mutex_lock(&l->lock);
				id  = l->exp[i].valid ? l->exp[i].topic_id : -1;
				sub = l->exp[i].sub_id;
				mutex_unlock(&l->lock);
				if (id < 0)
					continue;
				ret = vine_tx_one(l, s, id, sub);
				if (ret > 0) {
					handled++;
					ret = 0;
				}
			}
		}
		if (ret) {
			/* The connection failed. The ring keeps what was published
			 * meanwhile, up to its depth; we continue from there. */
			vine_sock_drop(l);
			WRITE_ONCE(l->state, ROSE_VINE_ST_IDLE);
			continue;
		}
		if (!handled)
			wait_event_timeout(l->wq, atomic_xchg(&l->kicked, 0) || vine_stop(l) ||
					   l->announce_now, HZ / 4);
	}
	while (!kthread_should_stop())
		msleep(20);
	return 0;
}

/* ── the ioctls ── */

static void vine_link_free(struct rose_vine_link *l)
{
	int i;

	if (l->sock)
		sock_release(l->sock);
	if (l->lsock)
		sock_release(l->lsock);
	if (l->parts)
		for (i = 0; i < ROSE_VINE_ASM_MAX; i++)
			bitmap_free(l->parts[i].bits);
	kvfree(l->parts);
	kvfree(l->tmap);
	bitmap_free(l->lreg);
	kfree(l->buf);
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
	    ep._pad[0] || ep._pad[1] || ep._pad[2] || (role == ROSE_VINE_ROLE_TX && !ep.addr))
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
	l->x = ep.proto == ROSE_VINE_TCP ? &rose_vine_tcp : &rose_vine_udp;
	l->net = get_net(current->nsproxy->net_ns);
	l->addr.sin_family = AF_INET;
	l->addr.sin_addr.s_addr = ep.addr;
	l->addr.sin_port = htons(ep.port);
	mutex_init(&l->sock_lock);
	mutex_init(&l->lock);
	init_waitqueue_head(&l->wq);
	l->buf = kmalloc(2048, GFP_KERNEL);
	ret = -ENOMEM;
	if (!l->buf)
		goto err;
	if (!g_vine_boot)
		g_vine_boot = get_random_u32() | 1;

	if (role == ROSE_VINE_ROLE_RX) {
		l->parts  = kvcalloc(ROSE_VINE_ASM_MAX, sizeof(*l->parts), GFP_KERNEL);
		l->tmap = kvcalloc(MAX_TOPICS, sizeof(*l->tmap), GFP_KERNEL);
		l->lreg = bitmap_zalloc(MAX_TOPICS, GFP_KERNEL);
		if (!l->parts || !l->tmap || !l->lreg)
			goto err;
		ret = sock_create_kern(l->net, AF_INET, l->x->sock_type, l->x->sock_proto, &s);
		if (ret)
			goto err;
		sock_set_reuseaddr(s->sk);
		ret = kernel_bind(s, (struct sockaddr *)&l->addr, sizeof(l->addr));
		if (!ret && l->x->stream)
			ret = kernel_listen(s, 4);
		if (ret) {
			sock_release(s);
			goto err;
		}
		vine_sock_tune(l, s);
		if (l->x->stream)
			l->lsock = s;
		else
			l->sock = s;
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
	pr_info("ROSE: vine %s link opened [%s %pI4:%u]\n",
		role == ROSE_VINE_ROLE_TX ? "sending" : "receiving", l->x->name,
		&l->addr.sin_addr, ep.port);
	return 0;
err:
	vine_link_free(l);
	return ret;
}

static int rose_vine_export(struct file *f, struct rose_vine_export __user *uarg)
{
	struct rose_vine_link *l = f->private_data;
	struct rose_vine_export e;
	struct rose_topic_info info;
	struct rose_topic *t;
	int i, slot = -1, ret;

	if (!l || l->role != ROSE_VINE_ROLE_TX)
		return -ENOTCONN;
	if (copy_from_user(&e, uarg, sizeof(e)))
		return -EFAULT;
	e.topic_name[ROSE_TOPIC_NAME_MAX - 1] = '\0';
	e.type_name[ROSE_MAX_TYPE_NAME - 1] = '\0';
	if (!e.topic_name[0])
		return -EINVAL;

	mutex_lock(&g_topics_lock);
	t = rose_find_topic_locked(e.topic_name);
	mutex_unlock(&g_topics_lock);
	mutex_lock(&l->lock);
	for (i = 0; i < ROSE_VINE_MAX_EXPORTS; i++) {
		if (l->exp[i].valid && t && l->exp[i].topic_id == t->id) {
			mutex_unlock(&l->lock);
			return -EEXIST;
		}
		if (!l->exp[i].valid && slot < 0)
			slot = i;
	}
	mutex_unlock(&l->lock);
	if (slot < 0)
		return -ENOSPC;

	/* The link reads the topic as a subscriber does: a subscription owned by
	 * this fd, with the link's thread in place of an eventfd. */
	memset(&info, 0, sizeof(info));
	strscpy(info.topic_name, e.topic_name, sizeof(info.topic_name));
	strscpy(info.type_name, e.type_name, sizeof(info.type_name));
	info.layout_hash = e.layout_hash;
	info.qos = e.qos;
	info.node_id = -1;
	info.eventfd = -1;
	ret = rose_do_subscribe(f, &info);
	if (ret)
		return ret;
	t = &g_topics[info.topic_id];
	mutex_lock(&t->lock);
	t->subs[info.sub_id].klink = l;
	mutex_unlock(&t->lock);

	mutex_lock(&l->lock);
	l->exp[slot].topic_id = info.topic_id;
	l->exp[slot].sub_id = info.sub_id;
	l->exp[slot].valid = true;
	l->exp_n++;
	mutex_unlock(&l->lock);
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

		if (!l->exp[i].valid)
			continue;
		t = &g_topics[l->exp[i].topic_id];
		mutex_lock(&t->lock);
		if (t->subs[l->exp[i].sub_id].klink == l)
			t->subs[l->exp[i].sub_id].klink = NULL;
		mutex_unlock(&t->lock);
	}
	f->private_data = NULL;
	pr_info("ROSE: vine %s link closed [tx=%llu rx=%llu conflict=%llu incomplete=%llu refused=%llu bad=%llu]\n",
		l->role == ROSE_VINE_ROLE_TX ? "sending" : "receiving", l->tx_msgs, l->rx_msgs,
		l->rx_conflict, l->rx_incomplete, l->rx_refused, l->rx_bad);
	vine_link_free(l);
}
