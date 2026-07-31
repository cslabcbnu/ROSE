// SPDX-License-Identifier: GPL-2.0
/*
 * rose_core.c — ROSE Phase 2 kernel module: node-owned arenas, zero-copy publish.
 *
 * Ownership model (design: docs/ROSE_v2_Phase2_Design.md):
 *   - A NODE owns one kernel-backed arena, mapped in every participating process
 *     at the same fixed virtual address ROSE_NODE_BASE_VADDR(node_id). Absolute
 *     pointers inside messages (std::vector/std::string internals) therefore stay
 *     valid across processes — the zero-copy invariant.
 *   - The hooked allocator materializes a message in the node arena at malloc
 *     time (topic unknown then): one malloc == one slot (stage 1, no TLS chunk).
 *   - publish assigns a topic to a slot and registers {node, slot, vaddr, seq}
 *     in the topic-global table. No payload copy.
 *   - A subscriber reads the topic-global table, lazily maps the source node's
 *     arena, and (stage 1) copies out an owned message, then returns the slot.
 *     Publisher-side is zero-copy; subscriber-side is single-copy (design 1.3).
 *   - The kernel owns arena, slot lifetime (ref_count/ZOMBIE), and discovery.
 *
 * A page->slot LUT (u16 per payload page) lives in each arena so the userspace
 * free hook can turn a pointer back into a slot id in O(1) (design 5.7).
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/eventfd.h>
#include <linux/file.h>
#include <linux/mm.h>
#include <linux/vmalloc.h>
#include <linux/sched.h>
#include <linux/bitmap.h>

#include "rose_ioctl.h"

MODULE_LICENSE("GPL");
MODULE_AUTHOR("ROSE");
MODULE_DESCRIPTION("ROSE Phase 2: node-owned arenas, zero-copy publish");
MODULE_VERSION("2.1");

#define DEVICE_NAME   "rose"
#define MAX_NODES     ROSE_MAX_NODES          /* 256; sized by the vaddr region */
#define MAX_TOPICS    ROSE_MAX_GRAPH_TOPICS   /* 1024 */

/* Per-node arena size (stage 1). The size filter (design 5.3) keeps only large
 * allocations in the arena, so this is generous; well under the 4GB vaddr band. */
#define ROSE_ARENA_SIZE   (256UL << 20)       /* 256 MB */

/* mmap offset convention: userspace mmaps /dev/rose with vm_pgoff = node_id to
 * map that node's arena. (Phase 2 has a single arena kind, so pgoff == node id.) */

/* ─────────────────────────────────────────────────────────────
 * Slot lifecycle (design 5.2)
 *   FREE -> BORROWED (alloc) -> COMMITTED (publish) -> ZOMBIE (freed while
 *   still referenced) -> FREE. ZOMBIE defers physical reclaim until both
 *   ref_count and unrecv_subs reach zero.
 * ───────────────────────────────────────────────────────────── */
enum rose_p2_state {
	ROSE_S_FREE = 0,
	ROSE_S_BORROWED,
	ROSE_S_COMMITTED,
	ROSE_S_ZOMBIE,
};

struct rose_slot {
	u32   state;
	u32   seq;
	int   topic_id;
	u64   payload_off;      /* arena-relative: page bitmap and LUT use this */
	u64   virt_off;         /* band-relative, generation-encoded: what readers see */
	u64   size;
	atomic_t ref_count;
	u32   unrecv_subs;
	struct file *owner;
	/* data slots this (master) slot pins; mirrored on take/return */
	u32   ref_slots[ROSE_P2_MAX_REFS];
	u32   ref_cnt;
};

/* ── Node: the arena owner ── */
struct rose_node {
	bool   valid;
	int    id;
	char   name[ROSE_NODE_NAME_MAX];
	pid_t  pid;
	struct file *owner;

	void  *shm_base;        /* vmalloc_user region */
	u64    shm_size;
	u64    payload_off;
	u64    payload_size;
	unsigned long *pmap;
	unsigned long alloc_hint;

	struct rose_slot *slots;
	u32    slot_cap;

	u16   *lut;             /* page->slot, inside shm_base at ROSE_P2_LUT_OFF */
	u32    lut_pages;

	/* ── Virtual-address generations ──
	 * Physical arena pages are recycled, but the address a reader is handed
	 * advances instead of repeating:
	 *
	 *   virt_off = payload_off_base + gen * payload_size + arena_relative_off
	 *
	 * A stale pointer therefore names an address whose generation no longer
	 * matches the one recorded for that page, and the fault handler refuses it
	 * with SIGBUS rather than quietly mapping whatever message occupies the
	 * page now. That is the difference between "wrong data" and "a fault at a
	 * known address", and it is only reachable because the kernel owns the page
	 * tables.
	 *
	 * Revoking the mapping instead does NOT work: the range is legitimately in
	 * use by a new message, so the fault handler would have to re-insert the
	 * page and the late reader would silently get the new bytes.
	 *
	 * pgen[] holds the current generation per payload page. The band is 4 GB and
	 * the payload area ~250 MB, so ~16 generations fit before an address is
	 * reused — about 1300 messages at 3 MB, ~130 s at 10 Hz. Beyond that a
	 * pointer can alias again; the window is bounded and reported, not infinite.
	 */
	u32   *pgen;            /* current generation per payload page */
	u32    gen;             /* generation being handed out now */
	u32    gen_max;         /* generations that fit in the band */

	/* Quarantine FIFO of freed-but-not-yet-reusable payload ranges. Pages in
	 * here stay marked in pmap, so the allocator cannot hand them out. */
	struct rose_qentry {
		u64 payload_off;
		u64 bytes;      /* page-aligned */
	} *qring;
	u32    q_head;          /* next write */
	u32    q_tail;          /* oldest */
	u32    q_count;
	u64    q_bytes;         /* currently held */

	struct mutex lock;
};

/* ── Topic: a label + subscriber set + global publish ring ── */
struct rose_pubentry {
	bool   valid;
	int    node_id;
	u32    slot_id;
	u64    vaddr;           /* absolute (node band + payload_off) */
	u64    msg_size;
	u32    seq;
};

struct rose_sub {
	bool   valid;
	int    sub_node_id;
	u32    tail;            /* next seq to read */
	struct eventfd_ctx *efd;
	struct file *owner;
};

struct rose_topic {
	bool   valid;
	int    id;
	char   name[ROSE_TOPIC_NAME_MAX];
	char   type_name[ROSE_MAX_TYPE_NAME];
	struct rose_qos qos;

	struct rose_pubentry *entries;   /* global publish ring */
	u32    entry_cap;
	u32    head;                     /* next write index (monotonic seq source) */

	struct rose_sub subs[ROSE_MAX_SUBS];
	int    sub_count;

	/* Publishers are counted per owning fd so the fd-release path can undo
	 * them exactly like subscriptions. Reported through ROSE_TOPIC_COUNTS. */
	struct rose_pub {
		bool   valid;
		struct file *owner;
		u32    refs;      /* publishers this fd holds on the topic */
	} pubs[ROSE_MAX_SUBS];
	int    pub_count;

	struct mutex lock;
};

/* ── Global state ── */
static struct rose_node  g_nodes[MAX_NODES];
static struct rose_topic g_topics[MAX_TOPICS];
static DEFINE_MUTEX(g_nodes_lock);
static DEFINE_MUTEX(g_topics_lock);

static dev_t          g_devno;
static struct cdev    g_cdev;
static struct class  *g_class;
static struct device *g_device;

/* Ring capacity for a topic's global publish list. Depth from QoS, bounded. */
#define ROSE_DEFAULT_RING   16
#define ROSE_MAX_RING       1024

/* ── Payload quarantine ──
 * A freed payload range is not returned to the page bitmap immediately; it is
 * held for a bounded window first, so a reader that still holds a pointer to it
 * keeps seeing consistent bytes instead of the next message's.
 *
 * This replaces an accident. The allocator is next-fit with a forward-moving
 * hint, so freed pages already went unreused until the hint wrapped the arena —
 * about 85 allocations for 3 MB payloads, roughly 8.5 s at 10 Hz. That is what
 * has been masking the loaned-take retention hazard (rclcpp returns the loan
 * when the callback returns, but Autoware's concatenate node keeps its input
 * clouds until all three arrive). Relying on it is wrong three ways: it is a
 * side effect of the search order rather than a policy, it is unmeasurable, and
 * it collapses to zero exactly when the arena is full — under load, when it
 * matters most.
 *
 * The quarantine makes the window explicit, bounded and reportable. It is the
 * copy-on-write idea applied to reuse rather than to writes: defer releasing the
 * old bytes until the memory is actually needed, and bound the deferral by a
 * budget. Literal page-fault COW cannot work here — giving the writer a fresh
 * page would leave readers on a different physical page and they would stop
 * seeing subsequent messages at that address.
 */
/* Generation-encoded addresses (stale-read detection). OFF by default.
 *
 * The mechanism works — a stale read is refused with SIGBUS and logged instead
 * of silently returning the message that now occupies the page. But it also
 * refuses reads that are still legitimate: pc_listener takes SIGBUS during an
 * ordinary run, and raising quarantine_mb to 200 (nearly the whole ~250 MB
 * payload area) does not stop it. That rules out a too-short grace window and
 * points at the generation bookkeeping itself, most likely the wrap detection
 * re-stamping pages whose addresses are still in use.
 *
 * Ruled out so far:
 *   - too-short grace: raising quarantine_mb to 200 (nearly the whole ~250 MB
 *     payload area) changes nothing;
 *   - a stale free() reclaiming a live slot: validating the generation in
 *     rose_virt_to_arena_off (rather than only stripping it) is correct and is
 *     kept, but the failure is unchanged.
 *
 * The signature is deterministic — the same page (65365 of 65503, i.e. near the
 * end of the arena), the same generations (want 0, current 1), exactly once per
 * run. A race would move around. That points at a boundary condition around the
 * first wrap: a page close to the end being stamped into generation 1 earlier
 * than a full second pass would explain, or a reader that is legitimately more
 * than one arena pass behind, which for a 3 MB payload at 10 Hz it can be.
 * Distinguishing those two needs the faulting side identified, which the current
 * log does not say.
 *
 * Left in, defaulted off, so the address model can be debugged without carrying
 * a broken default. With this at 0 the virtual offset equals the arena offset
 * and behaviour is exactly what it was before generations existed. */
static bool stale_detect;
module_param(stale_detect, bool, 0644);
MODULE_PARM_DESC(stale_detect,
	"encode a generation in payload addresses so stale reads fault (experimental)");

static unsigned int quarantine_mb = 64;
module_param(quarantine_mb, uint, 0644);
MODULE_PARM_DESC(quarantine_mb,
	"bytes (MB) of freed payload held before reuse, per node (0 disables)");

/* Entries tracked per node. A drain is forced if this fills, independently of
 * the byte budget, so the ring can never overflow. */
#define ROSE_QUARANTINE_ENTRIES  4096

/* ═════════════════════════════════════════════════════════════
 * Node arena
 * ═════════════════════════════════════════════════════════════ */

static void rose_free_node_arena(struct rose_node *n)
{
	if (!n)
		return;
	if (n->slots) {
		kvfree(n->slots);
		n->slots = NULL;
	}
	if (n->pmap) {
		bitmap_free(n->pmap);
		n->pmap = NULL;
	}
	if (n->pgen) {
		kvfree(n->pgen);
		n->pgen = NULL;
	}
	if (n->qring) {
		/* Reported at teardown rather than on the hot path: this is the only
		 * place the quarantine's occupancy can be observed without adding
		 * per-message logging, and it is what shows the grace window was
		 * actually in force rather than merely configured. */
		if (n->q_count)
			pr_info("ROSE: quarantine at release [id=%d held=%u ranges %llu B budget=%uMB]\n",
				n->id, n->q_count, n->q_bytes, quarantine_mb);
		kvfree(n->qring);
		n->qring = NULL;
	}
	n->q_head = n->q_tail = n->q_count = 0;
	n->q_bytes = 0;
	if (n->shm_base) {
		vfree(n->shm_base);
		n->shm_base = NULL;
	}
	n->lut = NULL;
	n->valid = false;
}

/* Allocate + initialize a node's arena, slot table, and page->slot LUT. */
static int rose_init_node_arena(struct rose_node *n)
{
	u64 lut_bytes, payload_start, max_pages;
	u32 i;

	n->shm_size = ROSE_ARENA_SIZE;
	n->shm_base = vmalloc_user(n->shm_size);
	if (!n->shm_base)
		return -ENOMEM;

	/* LUT: one u16 per payload page. Size for the whole region (slight
	 * over-estimate) to keep offset math simple. */
	max_pages = n->shm_size >> PAGE_SHIFT;
	lut_bytes = ALIGN(max_pages * sizeof(u16), PAGE_SIZE);
	payload_start = ALIGN(ROSE_P2_LUT_OFF + lut_bytes, PAGE_SIZE);
	if (payload_start >= n->shm_size) {
		vfree(n->shm_base);
		n->shm_base = NULL;
		return -ENOMEM;
	}

	n->payload_off  = payload_start;
	n->payload_size = n->shm_size - payload_start;

	n->lut       = (u16 *)((u8 *)n->shm_base + ROSE_P2_LUT_OFF);
	n->lut_pages = n->payload_size >> PAGE_SHIFT;
	for (i = 0; i < n->lut_pages; i++)
		n->lut[i] = ROSE_P2_SLOT_NONE;

	n->slot_cap = n->lut_pages;   /* worst case: one slot per page */
	n->slots = kvcalloc(n->slot_cap, sizeof(struct rose_slot), GFP_KERNEL);

	if (!n->slots) {
		vfree(n->shm_base);
		n->shm_base = NULL;
		return -ENOMEM;
	}

	n->pmap = bitmap_zalloc(n->lut_pages, GFP_KERNEL);
	if (!n->pmap) {
		kvfree(n->slots);
		n->slots = NULL;
		vfree(n->shm_base);
		n->shm_base = NULL;
		return -ENOMEM;
	}
	/* One generation counter per payload page. ~256 KB for a 256 MB arena;
	 * cheap next to the arena itself, and the lookup is O(1) on the fault
	 * path. */
	n->pgen = kvcalloc(n->lut_pages, sizeof(*n->pgen), GFP_KERNEL);
	if (!n->pgen) {
		bitmap_free(n->pmap);
		n->pmap = NULL;
		kvfree(n->slots);
		n->slots = NULL;
		vfree(n->shm_base);
		n->shm_base = NULL;
		return -ENOMEM;
	}
	n->gen = 0;
	/* How many times the payload area fits in what remains of the band after
	 * the metadata/LUT prefix. At least 1 so the arithmetic degenerates safely. */
	n->gen_max = (u32)((ROSE_NODE_STRIDE - n->payload_off) / n->payload_size);
	if (!n->gen_max)
		n->gen_max = 1;

	n->qring = kvcalloc(ROSE_QUARANTINE_ENTRIES, sizeof(*n->qring), GFP_KERNEL);
	if (!n->qring) {
		kvfree(n->pgen);
		n->pgen = NULL;
		bitmap_free(n->pmap);
		n->pmap = NULL;
		kvfree(n->slots);
		n->slots = NULL;
		vfree(n->shm_base);
		n->shm_base = NULL;
		return -ENOMEM;
	}
	n->q_head = n->q_tail = n->q_count = 0;
	n->q_bytes = 0;

	n->alloc_hint = 0;
	for (i = 0; i < n->slot_cap; i++)
		n->slots[i].state = ROSE_S_FREE;

	return 0;
}

/* ── quarantine helpers; all callers hold n->lock ── */

/* Give the oldest held range back to the page bitmap. */
static void rose_quarantine_pop(struct rose_node *n)
{
	struct rose_qentry *e;
	unsigned long idx, nr;

	if (!n->q_count)
		return;
	e = &n->qring[n->q_tail];
	idx = (e->payload_off - n->payload_off) >> PAGE_SHIFT;
	nr  = e->bytes >> PAGE_SHIFT;
	if (!WARN_ON(idx + nr > n->lut_pages))
		bitmap_clear(n->pmap, idx, nr);

	n->q_bytes -= e->bytes;
	n->q_tail = (n->q_tail + 1) % ROSE_QUARANTINE_ENTRIES;
	n->q_count--;
}

/* Release held ranges until within budget, and until at least `want` bytes have
 * been returned when the caller is short of memory (want == 0 for the ordinary
 * over-budget trim). */
static void rose_quarantine_trim(struct rose_node *n, u64 want)
{
	const u64 budget = (u64)quarantine_mb << 20;
	u64 freed = 0;

	while (n->q_count &&
	       (n->q_bytes > budget ||
	        n->q_count == ROSE_QUARANTINE_ENTRIES ||
	        freed < want)) {
		freed += n->qring[n->q_tail].bytes;
		rose_quarantine_pop(n);
	}
}

/* Hold a freed range instead of releasing it. Falls back to releasing
 * immediately if the ring could not be allocated. */
static void rose_quarantine_push(struct rose_node *n, u64 payload_off, u64 bytes)
{
	if (!n->qring || !quarantine_mb) {
		unsigned long idx = (payload_off - n->payload_off) >> PAGE_SHIFT;
		unsigned long nr  = bytes >> PAGE_SHIFT;

		if (!WARN_ON(idx + nr > n->lut_pages))
			bitmap_clear(n->pmap, idx, nr);
		return;
	}

	if (n->q_count == ROSE_QUARANTINE_ENTRIES)
		rose_quarantine_pop(n);          /* make room; oldest loses its grace */

	n->qring[n->q_head].payload_off = payload_off;
	n->qring[n->q_head].bytes = bytes;
	n->q_head = (n->q_head + 1) % ROSE_QUARANTINE_ENTRIES;
	n->q_count++;
	n->q_bytes += bytes;

	rose_quarantine_trim(n, 0);
}

/* ═════════════════════════════════════════════════════════════
 * Node create / destroy
 * ═════════════════════════════════════════════════════════════ */

static int rose_create_node(struct file *f, struct rose_node_info __user *uinfo)
{
	struct rose_node_info info;
	struct rose_node *n;
	int i, id = -1;

	if (copy_from_user(&info, uinfo, sizeof(info)))
		return -EFAULT;

	mutex_lock(&g_nodes_lock);
	for (i = 0; i < MAX_NODES; i++) {
		if (!g_nodes[i].valid) {
			id = i;
			break;
		}
	}
	if (id < 0) {
		mutex_unlock(&g_nodes_lock);
		return -ENOMEM;
	}

	n = &g_nodes[id];
	memset(n, 0, sizeof(*n));
	mutex_init(&n->lock);
	n->valid = true;
	n->id    = id;
	n->pid   = current->pid;
	n->owner = f;
	info.name[ROSE_NODE_NAME_MAX - 1] = '\0';
	strscpy(n->name, info.name, ROSE_NODE_NAME_MAX);

	/* The arena is NOT allocated here. ROSE_ARENA_SIZE is committed for real
	 * by vmalloc, and every rmw node reaches this ioctl whether or not any of
	 * its topics is routed to ROSE — an rclcpp component container creates
	 * ~10 nodes, and a logging_simulator run reached node id 113, so eager
	 * allocation committed ~29 GB. Most of it was never touched: the heap hook
	 * pins one arena band per process, so the other nodes' arenas could not be
	 * used even in principle.
	 *
	 * Allocation moves to first use instead (rose_ensure_node_arena), which is
	 * the band-mapping request or the first slot allocation. Only processes
	 * that actually carry ROSE-native endpoints pay. */
	mutex_unlock(&g_nodes_lock);

	info.node_id = id;
	if (copy_to_user(uinfo, &info, sizeof(info))) {
		mutex_lock(&g_nodes_lock);
		rose_free_node_arena(n);
		mutex_unlock(&g_nodes_lock);
		return -EFAULT;
	}

	pr_info("ROSE: node created [id=%d name=%s pid=%d base=0x%llx arena=deferred]\n",
		id, n->name, current->pid,
		(unsigned long long)ROSE_NODE_BASE_VADDR(id));
	return 0;
}

static int rose_destroy_node(int node_id)
{
	struct rose_node *n;

	if (node_id < 0 || node_id >= MAX_NODES)
		return -EINVAL;
	mutex_lock(&g_nodes_lock);
	n = &g_nodes[node_id];
	if (n->valid)
		rose_free_node_arena(n);
	mutex_unlock(&g_nodes_lock);
	return 0;
}

/* Allocate a node's arena if it has none yet.
 *
 * Idempotent and safe to call from any ioctl path that is about to touch
 * n->pmap / n->slots / n->shm_base. Takes g_nodes_lock because
 * rose_init_node_arena vmallocs, which sleeps; callers must therefore not hold
 * n->lock. */
static int rose_ensure_node_arena(struct rose_node *n)
{
	int ret = 0;

	if (!n)
		return -ENODEV;
	if (n->shm_base)          /* fast path: already there */
		return 0;

	mutex_lock(&g_nodes_lock);
	if (!n->valid) {
		mutex_unlock(&g_nodes_lock);
		return -ENODEV;
	}
	if (!n->shm_base) {
		ret = rose_init_node_arena(n);
		if (ret)
			pr_err("ROSE: node arena alloc failed [id=%d ret=%d]\n",
			       n->id, ret);
		else
			pr_info("ROSE: arena allocated on first use [id=%d name=%s payload=%llu]\n",
				n->id, n->name, n->payload_size);
	}
	mutex_unlock(&g_nodes_lock);
	return ret;
}

/* ═════════════════════════════════════════════════════════════
 * Topic label management
 * ═════════════════════════════════════════════════════════════ */

static struct rose_topic *rose_find_topic_locked(const char *name)
{
	int i;

	for (i = 0; i < MAX_TOPICS; i++) {
		if (g_topics[i].valid && strcmp(g_topics[i].name, name) == 0)
			return &g_topics[i];
	}
	return NULL;
}

static struct rose_topic *rose_alloc_topic_locked(const char *name,
						  const char *type_name,
						  const struct rose_qos *qos)
{
	int i;
	u32 depth;
	struct rose_topic *t;

	for (i = 0; i < MAX_TOPICS; i++) {
		if (g_topics[i].valid)
			continue;
		t = &g_topics[i];
		memset(t, 0, sizeof(*t));
		t->valid = true;
		t->id = i;
		mutex_init(&t->lock);
		strscpy(t->name, name, ROSE_TOPIC_NAME_MAX);
		if (type_name)
			strscpy(t->type_name, type_name, ROSE_MAX_TYPE_NAME);
		if (qos)
			t->qos = *qos;

		depth = qos ? qos->depth : ROSE_DEFAULT_RING;
		if (depth == 0)
			depth = ROSE_DEFAULT_RING;
		if (depth > ROSE_MAX_RING)
			depth = ROSE_MAX_RING;
		t->entry_cap = depth;
		t->entries = kvcalloc(depth, sizeof(struct rose_pubentry),
				      GFP_KERNEL);
		if (!t->entries) {
			t->valid = false;
			return NULL;
		}
		t->head = 0;
		return t;
	}
	return NULL;
}

/* CREATE_TOPIC: find-or-create a topic label. In Phase 2 there is no per-topic
 * arena/layout to fix; the topic just needs to exist with a QoS-sized ring. */
static int rose_create_topic(struct file *f, struct rose_topic_info __user *uinfo)
{
	struct rose_topic_info info;
	struct rose_topic *t;
	int i;

	if (copy_from_user(&info, uinfo, sizeof(info)))
		return -EFAULT;
	info.topic_name[ROSE_TOPIC_NAME_MAX - 1] = '\0';
	info.type_name[ROSE_MAX_TYPE_NAME - 1] = '\0';

	mutex_lock(&g_topics_lock);
	t = rose_find_topic_locked(info.topic_name);
	if (!t) {
		t = rose_alloc_topic_locked(info.topic_name, info.type_name, &info.qos);
		if (!t) {
			mutex_unlock(&g_topics_lock);
			return -ENOMEM;
		}
		pr_info("ROSE: topic created [id=%d name=%s ring=%u]\n",
			t->id, t->name, t->entry_cap);
	} else {
		pr_info("ROSE: topic found [id=%d name=%s]\n", t->id, t->name);
	}
	info.topic_id = t->id;
	/* Report the ring size actually in force. On the find path this is the
	 * first creator's clamped depth, not this caller's request — that is
	 * what "actual QoS" means, and rmw reports it to rclcpp verbatim.
	 * Leaving it 0 makes rclcpp reject KEEP_LAST(0) endpoints. */
	info.ring_depth = t->entry_cap;
	mutex_unlock(&g_topics_lock);

	/* Register this publisher against its fd (see struct rose_pub). */
	mutex_lock(&t->lock);
	{
		int slot = -1, first_free = -1;

		for (i = 0; i < ROSE_MAX_SUBS; i++) {
			if (t->pubs[i].valid && t->pubs[i].owner == f) {
				slot = i;
				break;
			}
			if (!t->pubs[i].valid && first_free < 0)
				first_free = i;
		}
		if (slot < 0 && first_free >= 0) {
			slot = first_free;
			t->pubs[slot].valid = true;
			t->pubs[slot].owner = f;
			t->pubs[slot].refs  = 0;
		}
		if (slot >= 0) {
			t->pubs[slot].refs++;
			t->pub_count++;
		}
	}
	mutex_unlock(&t->lock);

	if (copy_to_user(uinfo, &info, sizeof(info)))
		return -EFAULT;
	return 0;
}

/* SUBSCRIBE: register a subscriber (with its eventfd) on a topic. Creates the
 * topic label if it does not exist yet (subscriber-first). */
static int rose_subscribe(struct file *f, struct rose_topic_info __user *uinfo)
{
	struct rose_topic_info info;
	struct rose_topic *t;
	struct eventfd_ctx *efd = NULL;
	int i, sub_slot = -1;

	if (copy_from_user(&info, uinfo, sizeof(info)))
		return -EFAULT;
	info.topic_name[ROSE_TOPIC_NAME_MAX - 1] = '\0';

	mutex_lock(&g_topics_lock);
	t = rose_find_topic_locked(info.topic_name);
	if (!t) {
		t = rose_alloc_topic_locked(info.topic_name, info.type_name, &info.qos);
		if (!t) {
			mutex_unlock(&g_topics_lock);
			return -ENOMEM;
		}
	}
	mutex_unlock(&g_topics_lock);

	if (info.eventfd >= 0) {
		efd = eventfd_ctx_fdget(info.eventfd);
		if (IS_ERR(efd))
			return PTR_ERR(efd);
	}

	mutex_lock(&t->lock);
	for (i = 0; i < ROSE_MAX_SUBS; i++) {
		if (!t->subs[i].valid) {
			sub_slot = i;
			break;
		}
	}
	if (sub_slot < 0) {
		mutex_unlock(&t->lock);
		if (efd)
			eventfd_ctx_put(efd);
		return -ENOMEM;
	}
	t->subs[sub_slot].valid       = true;
	t->subs[sub_slot].sub_node_id = info.node_id;
	t->subs[sub_slot].tail        = t->head;   /* start at current head */
	t->subs[sub_slot].efd         = efd;
	t->subs[sub_slot].owner       = f;
	t->sub_count++;
	mutex_unlock(&t->lock);

	info.topic_id   = t->id;
	info.sub_id     = sub_slot;
	info.ring_depth = t->entry_cap;   /* see rose_create_topic */
	if (copy_to_user(uinfo, &info, sizeof(info)))
		return -EFAULT;

	pr_info("ROSE: subscribed [topic=%d name=%s sub_id=%d]\n",
		t->id, t->name, sub_slot);
	return 0;
}

static int rose_unsubscribe(struct file *f, struct rose_topic_info __user *uinfo)
{
	struct rose_topic_info info;
	struct rose_topic *t;

	if (copy_from_user(&info, uinfo, sizeof(info)))
		return -EFAULT;
	if (info.topic_id < 0 || info.topic_id >= MAX_TOPICS)
		return -EINVAL;

	t = &g_topics[info.topic_id];
	mutex_lock(&t->lock);
	if (info.sub_id >= 0 && info.sub_id < ROSE_MAX_SUBS &&
	    t->subs[info.sub_id].valid) {
		if (t->subs[info.sub_id].efd)
			eventfd_ctx_put(t->subs[info.sub_id].efd);
		t->subs[info.sub_id].valid = false;
		t->subs[info.sub_id].efd = NULL;
		t->sub_count--;
	}
	mutex_unlock(&t->lock);
	return 0;
}

/* ═════════════════════════════════════════════════════════════
 * Data plane: alloc / publish / take / return / free
 * ═════════════════════════════════════════════════════════════ */

static void rose_try_reclaim(struct rose_node *n, u32 slot_id);

/* Stamp the page->slot LUT for [payload_off, payload_off+size) with slot_id. */
static void rose_lut_stamp(struct rose_node *n, u64 payload_off, u64 size,
			   u16 slot_id)
{
	u64 first = (payload_off - n->payload_off) >> PAGE_SHIFT;
	u64 last  = (payload_off - n->payload_off + size - 1) >> PAGE_SHIFT;
	u64 p;

	for (p = first; p <= last && p < n->lut_pages; p++)
		n->lut[p] = slot_id;
}

static void rose_lut_clear(struct rose_node *n, u64 payload_off, u64 size)
{
	u64 first = (payload_off - n->payload_off) >> PAGE_SHIFT;
	u64 last  = (payload_off - n->payload_off + size - 1) >> PAGE_SHIFT;
	u64 p;

	for (p = first; p <= last && p < n->lut_pages; p++)
		n->lut[p] = ROSE_P2_SLOT_NONE;
}

/* Resolve an explicitly addressed node, enforcing fd ownership. A single fd
 * may own several nodes (component container), so identity comes from
 * node_id; the fd check prevents cross-process spoofing. */
static struct rose_node *rose_get_owned_node(struct file *f, u32 node_id)
{
	struct rose_node *n;

	if (node_id >= MAX_NODES)
		return NULL;
	n = &g_nodes[node_id];
	if (!n->valid || n->owner != f)
		return NULL;
	return n;
}

/* payload_off -> slot id via the page LUT, or ROSE_P2_SLOT_NONE.
 * Caller holds n->lock. */
/* Resolve a band-relative offset handed in by userspace to an arena offset.
 *
 * The generation is validated, not merely stripped. Stripping alone is a
 * correctness hole: a free() carrying a stale address would resolve to whatever
 * slot occupies that page NOW and release it, so a late free from one process
 * could reclaim a live message belonging to another. The pages then get handed
 * out again in a new generation and the legitimate reader of that message takes
 * SIGBUS — which is exactly the symptom that showed up (want_gen=0 cur_gen=1 on
 * an ordinary run, unaffected by raising quarantine_mb).
 *
 * Returns false for anything that is not a live payload address, which callers
 * treat as "nothing of ours here".
 */
static bool rose_virt_to_arena_off(struct rose_node *n, u64 virt_off, u64 *arena_off)
{
	u64 rel, arena_rel;
	u32 gen;
	unsigned long pg;

	if (virt_off < n->payload_off)
		return false;
	rel = virt_off - n->payload_off;
	gen = (u32)(rel / n->payload_size);
	if (gen >= n->gen_max)
		return false;
	arena_rel = rel % n->payload_size;
	pg = (unsigned long)(arena_rel >> PAGE_SHIFT);
	if (pg >= n->lut_pages)
		return false;

	if (stale_detect && n->pgen && n->pgen[pg] != gen)
		return false;   /* address names a generation that is gone */

	*arena_off = n->payload_off + arena_rel;
	return true;
}

static u32 rose_lut_lookup(struct rose_node *n, u64 payload_off)
{
	u64 page;

	if (payload_off < n->payload_off ||
	    payload_off >= n->payload_off + n->payload_size)
		return ROSE_P2_SLOT_NONE;
	page = (payload_off - n->payload_off) >> PAGE_SHIFT;
	if (page >= n->lut_pages)
		return ROSE_P2_SLOT_NONE;
	return n->lut[page];
}

static int rose_alloc_slot(struct file *f, struct rose_p2_alloc __user *uarg)
{
	struct rose_p2_alloc a;
	struct rose_node *n = NULL;
	unsigned long idx, nr;
	u32 sid;
	int i;

	if (copy_from_user(&a, uarg, sizeof(a)))
		return -EFAULT;
	if (a.size == 0)
		return -EINVAL;

	n = rose_get_owned_node(f, a.node_id);   /* fr.node_id / p.node_id */
	if (!n)
		return -ENODEV;

	/* Second first-use trigger: reaching here without a mapped band would
	 * dereference a NULL pmap. Must run before taking n->lock — arena
	 * allocation sleeps. */
	if (rose_ensure_node_arena(n))
		return -ENOMEM;

	mutex_lock(&n->lock);

	/* Page-bitmap allocation, next-fit: scan forward from alloc_hint,
	 * wrap once. The forward-moving hint delays reuse of freshly freed
	 * pages so use-after-reclaim bugs stay visible in stress tests
	 * instead of being masked by immediate rewrites. */
	nr  = ALIGN(a.size, PAGE_SIZE) >> PAGE_SHIFT;
	idx = bitmap_find_next_zero_area(n->pmap, n->lut_pages,
					 n->alloc_hint, nr, 0);
	if (idx >= n->lut_pages && n->alloc_hint)
		idx = bitmap_find_next_zero_area(n->pmap, n->lut_pages,
						 0, nr, 0);
	if (idx >= n->lut_pages && n->q_count) {
		/* Out of free pages but some are only being held for grace. The
		 * quarantine is a best-effort window, never a reason to fail an
		 * allocation: give back what is needed and retry. Readers past the
		 * shortened window lose their grace, which is the documented
		 * degradation under pressure. */
		rose_quarantine_trim(n, (u64)nr << PAGE_SHIFT);
		idx = bitmap_find_next_zero_area(n->pmap, n->lut_pages, 0, nr, 0);
		pr_warn_ratelimited(
			"ROSE: quarantine cut short by arena pressure [node=%d need=%lu pages held=%llu B]\n",
			n->id, nr, n->q_bytes);
	}
	if (idx >= n->lut_pages) {
		mutex_unlock(&n->lock);
		pr_warn("ROSE: arena OOM [node=%d need=%lu pages inuse=%lu/%u held=%llu B]\n",
			n->id, nr,
			(unsigned long)bitmap_weight(n->pmap, n->lut_pages),
			n->lut_pages, n->q_bytes);
		return -ENOMEM;
	}

	/* find a free slot descriptor */
	sid = ROSE_P2_SLOT_NONE;
	for (i = 0; i < (int)n->slot_cap; i++) {
		if (n->slots[i].state == ROSE_S_FREE) {
			sid = i;
			break;
		}
	}
	if (sid == ROSE_P2_SLOT_NONE) {
		mutex_unlock(&n->lock);
		return -ENOMEM;
	}

	/* A wrap means these pages are being handed out again, so the address they
	 * are reached through has to move on. Everything stamped with the previous
	 * generation becomes detectably stale from here. */
	if (stale_detect && idx + nr <= n->alloc_hint)
		n->gen = (n->gen + 1) % n->gen_max;

	bitmap_set(n->pmap, idx, nr);
	n->alloc_hint = idx + nr;

	{
		unsigned long pg;

		for (pg = idx; pg < idx + nr; pg++)
			n->pgen[pg] = n->gen;
	}

	n->slots[sid].state       = ROSE_S_BORROWED;
	n->slots[sid].topic_id    = -1;
	n->slots[sid].payload_off = n->payload_off + ((u64)idx << PAGE_SHIFT);
	n->slots[sid].virt_off = n->payload_off +
		(stale_detect ? (u64)n->gen * n->payload_size : 0) +
		((u64)idx << PAGE_SHIFT);
	n->slots[sid].size        = a.size;
	n->slots[sid].seq         = 0;
	n->slots[sid].unrecv_subs = 0;
	n->slots[sid].owner       = f;
	atomic_set(&n->slots[sid].ref_count, 0);
	n->slots[sid].ref_cnt     = 0;

	rose_lut_stamp(n, n->slots[sid].payload_off, a.size, (u16)sid);

	a.slot_id     = sid;
	/* Userspace works in band-relative addresses (node_base + payload_off), so
	 * it gets the generation-encoded offset and needs no change. */
	a.payload_off = n->slots[sid].virt_off;
	mutex_unlock(&n->lock);

	if (copy_to_user(uarg, &a, sizeof(a)))
		return -EFAULT;
	return 0;
}

/*
 * rose_core.c fixes — drop-in replacement functions.
 *
 * Root cause of the deadlock: the uncommitted pin-loop edit replaced the tail
 * of rose_publish and dropped both the subscriber signal loop and the
 * mutex_unlock(&t->lock); rose_take's taken path was likewise returning with
 * t->lock held. Every publish/take then leaked a topic lock, and the second
 * publish on the same topic self-deadlocked its own thread.
 *
 * This file contains:
 *   1. rose_publish   — validate-then-commit (no ring side effects on EINVAL),
 *                       lapped-entry settlement at overwrite time, subscriber
 *                       eventfd signaling restored, correct unlock on every path
 *   2. rose_take      — unlock restored on the taken path (lap jump unchanged:
 *                       settlement now happens in publish, where the entry's
 *                       slot identity is still known)
 *   3. rose_free_slot — unused var removed; ref_cnt cleared on immediate free
 *   plus one line for rose_alloc_slot (ref_cnt reset on reuse).
 *
 * NOTE eventfd_signal(): kernel 6.8 takes a single argument. If this tree's
 * previously committed code compiled with eventfd_signal(efd, 1), keep that
 * two-argument form instead.
 *
 * rose_take requires rose_try_reclaim to be defined before it (move the
 * function up, or add a forward declaration).
 */
 
/* PUBLISH_P2: assign a topic to a BORROWED slot and register it in the topic
 * global ring. No payload copy. Wakes all subscribers.
 *
 * Structure: everything that can fail is checked before anything is mutated,
 * so a failed publish leaves no trace (no ring entry, no pins). If the ring
 * is about to overwrite a still-live entry, its unreceived-subscriber pins
 * are settled first — this is the only moment the lapped entry's slot
 * identity is still known. */
static int rose_publish(struct file *f, struct rose_p2_publish __user *uarg)
{
	struct rose_p2_publish p;
	u64 arena_off;
	struct rose_node *n = NULL;
	struct rose_topic *t;
	struct rose_slot *slot;
	struct rose_pubentry *e;
	u32 ref_sids[ROSE_P2_MAX_REFS];
	u32 seq;
	int i, live_subs = 0, ret = 0;
 
	if (copy_from_user(&p, uarg, sizeof(p)))
		return -EFAULT;
	if (p.topic_id >= MAX_TOPICS)
		return -EINVAL;
	if (p.ref_count > ROSE_P2_MAX_REFS)
		return -EINVAL;
 
	n = rose_get_owned_node(f, p.node_id);   /* fr.node_id / p.node_id */
	if (!n)
		return -ENODEV;

	if (p.slot_id >= n->slot_cap)
		return -EINVAL;
 
	t = &g_topics[p.topic_id];
	if (!t->valid)
		return -EINVAL;
 
	mutex_lock(&t->lock);
 
	/* count subscribers so we can defer reclamation until all have taken */
	for (i = 0; i < ROSE_MAX_SUBS; i++)
		if (t->subs[i].valid)
			live_subs++;
 
	seq = t->head;
	e = &t->entries[seq % t->entry_cap];
 
	/* Settle the entry we are about to overwrite: subscribers that have not
	 * consumed it never will (take skips lapped entries), so release their
	 * pending pins on its master and referenced slots now. Node locks are
	 * taken one at a time (t -> node), never nested with each other. */
	if (e->valid) {
		struct rose_node *en = &g_nodes[e->node_id];
		int lapped = 0;
 
		for (i = 0; i < ROSE_MAX_SUBS; i++)
			if (t->subs[i].valid && t->subs[i].tail <= e->seq)
				lapped++;
 
		if (lapped && en->valid && e->slot_id < en->slot_cap) {
			struct rose_slot *ms;
			u32 j;
 
			mutex_lock(&en->lock);
			ms = &en->slots[e->slot_id];
			ms->unrecv_subs -= min_t(u32, ms->unrecv_subs, lapped);
			for (j = 0; j < ms->ref_cnt; j++) {
				struct rose_slot *rs =
					&en->slots[ms->ref_slots[j]];
 
				rs->unrecv_subs -=
					min_t(u32, rs->unrecv_subs, lapped);
				rose_try_reclaim(en, ms->ref_slots[j]);
			}
			rose_try_reclaim(en, e->slot_id);
			mutex_unlock(&en->lock);
		}
		e->valid = false;
	}
 
	mutex_lock(&n->lock);
 
	/* 1) validate every reference first — no side effects on failure */
	for (i = 0; i < (int)p.ref_count; i++) {
		u64 base = ROSE_NODE_BASE_VADDR(n->id);
		u32 sid;
 
		if (p.ref_vaddrs[i] < base ||
		    p.ref_vaddrs[i] >= base + ROSE_NODE_STRIDE) {
			ret = -EINVAL;
			goto out_locked;
		}
		if (!rose_virt_to_arena_off(n, p.ref_vaddrs[i] - base, &arena_off)) {
			ret = -EINVAL;
			goto out_locked;
		}
		sid = rose_lut_lookup(n, arena_off);
		if (sid == ROSE_P2_SLOT_NONE || sid >= n->slot_cap) {
			ret = -EINVAL;
			goto out_locked;
		}
		ref_sids[i] = sid;
	}
 
	/* 2) commit — cannot fail from here on. The master's payload holds
	 * absolute-vaddr references the kernel cannot parse, so the publisher
	 * lists them explicitly; stamp each with the same pending-subscriber
	 * count and link it so take/return mirror onto it. */
	slot = &n->slots[p.slot_id];
	slot->state       = ROSE_S_COMMITTED;
	slot->topic_id    = p.topic_id;
	slot->seq         = seq;
	slot->unrecv_subs = live_subs;
	slot->ref_cnt     = 0;
	for (i = 0; i < (int)p.ref_count; i++) {
		/* '+=' so a payload referenced by several in-flight messages
		 * accumulates one pin per message */
		n->slots[ref_sids[i]].unrecv_subs += live_subs;
		slot->ref_slots[slot->ref_cnt++] = ref_sids[i];
		pr_debug("ROSE: pin [master=%u ref=%u unrecv=%u]\n",
			 p.slot_id, ref_sids[i],
			 n->slots[ref_sids[i]].unrecv_subs);
	}
 
	e->valid    = true;
	e->node_id  = n->id;
	e->slot_id  = p.slot_id;
	e->vaddr    = ROSE_NODE_BASE_VADDR(n->id) + slot->payload_off;
	e->msg_size = p.msg_size;
	e->seq      = seq;
	t->head++;
 
	mutex_unlock(&n->lock);
 
	/* wake every subscriber */
	for (i = 0; i < ROSE_MAX_SUBS; i++) {
		if (t->subs[i].valid && t->subs[i].efd)
			eventfd_signal(t->subs[i].efd);
	}
 
	mutex_unlock(&t->lock);
 
	p.seq = seq;
	if (copy_to_user(uarg, &p, sizeof(p)))
		return -EFAULT;
	return 0;
 
out_locked:
	mutex_unlock(&n->lock);
	mutex_unlock(&t->lock);
	return ret;
}
 
/* TAKE_P2: pull the next unread entry for a subscriber. Returns node/slot/vaddr
 * so userspace can map (if needed) and read. Bumps ref_count, drops unrecv_subs
 * on the master and every slot it pins. */
static int rose_take(struct file *f, struct rose_p2_take __user *uarg)
{
	struct rose_p2_take tk;
	struct rose_topic *t;
	struct rose_sub *sub = NULL;
	struct rose_pubentry *e;
	struct rose_node *sn;
 
	if (copy_from_user(&tk, uarg, sizeof(tk)))
		return -EFAULT;
	if (tk.topic_id >= MAX_TOPICS)
		return -EINVAL;
	t = &g_topics[tk.topic_id];
	if (!t->valid)
		return -EINVAL;
 
	mutex_lock(&t->lock);
 
	if (tk.sub_id >= ROSE_MAX_SUBS ||
	    !t->subs[tk.sub_id].valid || t->subs[tk.sub_id].owner != f) {
		mutex_unlock(&t->lock);
		return -ENODEV;
	}
	sub = &t->subs[tk.sub_id];
 
	/* nothing new? */
	if (sub->tail >= t->head) {
		mutex_unlock(&t->lock);
		tk.taken = 0;
		if (copy_to_user(uarg, &tk, sizeof(tk)))
			return -EFAULT;
		return 0;
	}
 
	/* If the ring has lapped past tail, jump to the oldest still-live
	 * entry. The skipped entries' pins were already settled by publish at
	 * overwrite time, so this is a pure cursor move. */
	if (t->head - sub->tail > t->entry_cap)
		sub->tail = t->head - t->entry_cap;
 
	e = &t->entries[sub->tail % t->entry_cap];
	sub->tail++;
 
	tk.src_node_id = e->node_id;
	tk.slot_id     = e->slot_id;
	tk.vaddr       = e->vaddr;
	tk.msg_size    = e->msg_size;
	tk.seq         = e->seq;
	tk.taken       = 1;
 
	sn = &g_nodes[e->node_id];
	if (sn->valid && e->slot_id < sn->slot_cap) {
		struct rose_slot *ms;
		u32 j;
 
		mutex_lock(&sn->lock);
		ms = &sn->slots[e->slot_id];
		atomic_inc(&ms->ref_count);
		if (ms->unrecv_subs > 0)
			ms->unrecv_subs--;
		for (j = 0; j < ms->ref_cnt; j++) {
			struct rose_slot *rs = &sn->slots[ms->ref_slots[j]];
 
			atomic_inc(&rs->ref_count);
			if (rs->unrecv_subs > 0)
				rs->unrecv_subs--;
		}
		mutex_unlock(&sn->lock);
	}
 
	mutex_unlock(&t->lock);
 
	if (copy_to_user(uarg, &tk, sizeof(tk)))
		return -EFAULT;
	return 0;
}

/* Return a slot's payload pages to the arena bitmap. Caller holds n->lock.
 * Payload regions are always page-aligned: alloc rounds both start and
 * size up to PAGE_SIZE, so (payload_off, size) fully determines the pages. */
static void rose_payload_free(struct rose_node *n, struct rose_slot *s)
{
	unsigned long idx = (s->payload_off - n->payload_off) >> PAGE_SHIFT;
	unsigned long nr  = ALIGN(s->size, PAGE_SIZE) >> PAGE_SHIFT;

	if (WARN_ON(idx + nr > n->lut_pages))
		return;
#ifdef ROSE_DEBUG_POISON
	/* Deterministic garbage: a stale reader sees 0x5A immediately
	 * instead of passing by luck on not-yet-rewritten pages. */
	memset((u8 *)n->shm_base + s->payload_off, 0x5A, nr << PAGE_SHIFT);
#endif
	/* Hold rather than release: the pages stay marked in pmap for a bounded
	 * window so a reader still holding a pointer keeps seeing this message
	 * instead of the next one written here. */
	rose_quarantine_push(n, s->payload_off, (u64)nr << PAGE_SHIFT);
}

/* Try to reclaim a slot if it is ZOMBIE and no longer referenced. Caller holds
 * the node lock. */
static void rose_try_reclaim(struct rose_node *n, u32 slot_id)
{
	struct rose_slot *s = &n->slots[slot_id];

	if (s->state == ROSE_S_ZOMBIE &&
	    atomic_read(&s->ref_count) == 0 && s->unrecv_subs == 0) {
		rose_lut_clear(n, s->payload_off, s->size);
		rose_payload_free(n, s);
		s->state = ROSE_S_FREE;
		s->topic_id = -1;
		s->owner = NULL;
		s->ref_cnt = 0;
	}
}

/* RETURN_SLOT_P2: subscriber done with a taken slot. Drop ref_count; reclaim if
 * the slot was ZOMBIE and counts hit zero. */
static int rose_return_slot(struct file *f, struct rose_p2_return __user *uarg)
{
	struct rose_p2_return r;
	struct rose_node *sn;

	if (copy_from_user(&r, uarg, sizeof(r)))
		return -EFAULT;
	if (r.src_node_id >= MAX_NODES)
		return -EINVAL;
	sn = &g_nodes[r.src_node_id];
	if (!sn->valid || r.slot_id >= sn->slot_cap)
		return -EINVAL;

	mutex_lock(&sn->lock);
	{
		struct rose_slot *ms = &sn->slots[r.slot_id];
		u32 j;

		for (j = 0; j < ms->ref_cnt; j++) {
			u32 rid = ms->ref_slots[j];

			if (atomic_read(&sn->slots[rid].ref_count) > 0)
				atomic_dec(&sn->slots[rid].ref_count);
			rose_try_reclaim(sn, rid);
		}
		if (atomic_read(&ms->ref_count) > 0)
			atomic_dec(&ms->ref_count);
		rose_try_reclaim(sn, r.slot_id);
	}
	mutex_unlock(&sn->lock);
	return 0;
}

/* FREE_SLOT: hooked free hands back a publisher slot. Userspace passes the
 * payload offset; we reverse-look-up the slot via the page->slot LUT (design
 * 5.7). If still referenced, go ZOMBIE (defer); else free immediately (5.2). */
static int rose_free_slot(struct file *f, struct rose_p2_free __user *uarg)
{
	struct rose_p2_free fr;
	u64 arena_off;
	struct rose_node *n = NULL;
	struct rose_slot *s;
	u32 sid;
 
	if (copy_from_user(&fr, uarg, sizeof(fr)))
		return -EFAULT;
 
	n = rose_get_owned_node(f, fr.node_id);   /* fr.node_id / p.node_id */
	if (!n)
		return -ENODEV;
 
	/* offset must land inside the payload area */
	if (fr.payload_off < n->payload_off ||
	    fr.payload_off >= n->payload_off + n->payload_size)
		return -EINVAL;
 
	mutex_lock(&n->lock);
 
	if (!rose_virt_to_arena_off(n, fr.payload_off, &arena_off)) {
		mutex_unlock(&n->lock);
		return 0;      /* not a payload address: nothing of ours to free */
	}
	sid = rose_lut_lookup(n, arena_off);
	if (sid == ROSE_P2_SLOT_NONE || sid >= n->slot_cap) {
		/* not an arena-owned pointer (already freed or never a slot) */
		mutex_unlock(&n->lock);
		return 0;
	}
 
	s = &n->slots[sid];
	if (atomic_read(&s->ref_count) > 0 || s->unrecv_subs > 0) {
		s->state = ROSE_S_ZOMBIE;   /* defer physical reclaim */
	} else {
		rose_lut_clear(n, s->payload_off, s->size);
		rose_payload_free(n, s);
		s->state = ROSE_S_FREE;
		s->topic_id = -1;
		s->owner = NULL;
		s->ref_cnt = 0;
	}
 
	fr.slot_id = sid;
	mutex_unlock(&n->lock);
 
	if (copy_to_user(uarg, &fr, sizeof(fr)))
		return -EFAULT;
	return 0;
}
 

/* TOPIC_COUNTS: cheap per-topic endpoint counts. Called from the publish path
 * (rclcpp asks every publish), so it touches one topic and copies 16 bytes. */
static int rose_topic_counts(struct file *f, struct rose_topic_counts __user *uarg)
{
	struct rose_topic_counts c;
	struct rose_topic *t;

	(void)f;
	if (copy_from_user(&c, uarg, sizeof(c)))
		return -EFAULT;
	if (c.topic_id >= MAX_TOPICS)
		return -EINVAL;

	t = &g_topics[c.topic_id];
	if (!t->valid)
		return -ENODEV;

	mutex_lock(&t->lock);
	c.publisher_count  = (__u32)max(t->pub_count, 0);
	c.subscriber_count = (__u32)max(t->sub_count, 0);
	mutex_unlock(&t->lock);

	if (copy_to_user(uarg, &c, sizeof(c)))
		return -EFAULT;
	return 0;
}

/* MAP_NODE: tell userspace where a node's arena will map (its fixed band) and
 * how big it is. Userspace then mmaps /dev/rose with vm_pgoff = node_id. */
static int rose_map_node(struct file *f, struct rose_p2_map_node __user *uarg)
{
	struct rose_p2_map_node m;
	struct rose_node *n;

	if (copy_from_user(&m, uarg, sizeof(m)))
		return -EFAULT;
	if (m.node_id >= MAX_NODES)
		return -EINVAL;
	n = &g_nodes[m.node_id];
	if (!n->valid)
		return -ENODEV;

	/* First-use trigger: a process asking to map the band is the earliest
	 * point at which the arena is definitely needed, and node creation no
	 * longer allocates one. */
	if (rose_ensure_node_arena(n))
		return -ENOMEM;

	m.vaddr = ROSE_NODE_BASE_VADDR(m.node_id);
	/* The whole band, not just the arena. Generation-encoded offsets reach up
	 * to ROSE_NODE_STRIDE, so the VMA has to span it. This costs virtual
	 * address space only — pages arrive through the fault handler, which is
	 * what made the generation scheme affordable in the first place. */
	m.size  = ROSE_NODE_STRIDE;
	if (copy_to_user(uarg, &m, sizeof(m)))
		return -EFAULT;
	return 0;
}

/* ═════════════════════════════════════════════════════════════
 * mmap: map a node's arena. vm_pgoff carries the node id. Userspace requests
 * MAP_FIXED at ROSE_NODE_BASE_VADDR(node_id) so the arena lands at the same
 * address in every process (zero-copy invariant).
 * ═════════════════════════════════════════════════════════════ */
/* Insert the arena page backing this address on first touch.
 *
 * The arena is vmalloc'd, so the physical pages are scattered; vmalloc_to_page
 * resolves each one. Returning it through vmf->page (rather than
 * vmf_insert_pfn) keeps the VMA page-backed, which is what lets the mapping be
 * torn down later per range. */
static vm_fault_t rose_vm_fault(struct vm_fault *vmf)
{
	struct vm_area_struct *vma = vmf->vma;
	struct rose_node *n = vma->vm_private_data;
	unsigned long off;
	struct page *page;

	if (!n || !n->shm_base || !n->pgen)
		return VM_FAULT_SIGBUS;

	off = vmf->address - vma->vm_start;
	if (off >= ROSE_NODE_STRIDE)
		return VM_FAULT_SIGBUS;

	if (off < n->payload_off) {
		/* Metadata + page->slot LUT prefix: one fixed location, no
		 * generations involved. */
		page = vmalloc_to_page((u8 *)n->shm_base + off);
	} else {
		u64 rel = off - n->payload_off;
		u32 gen = (u32)(rel / n->payload_size);
		u64 arena_rel = rel % n->payload_size;
		unsigned long pg = (unsigned long)(arena_rel >> PAGE_SHIFT);

		if (gen >= n->gen_max || pg >= n->lut_pages)
			return VM_FAULT_SIGBUS;

		if (!stale_detect)
			goto map_page;

		/* The whole point: this address encodes which generation of the
		 * page the reader believes it is looking at. If the page has since
		 * been recycled into a later generation, the reader is past its
		 * grace window — fault instead of quietly serving the message that
		 * occupies the page now. */
		if (READ_ONCE(n->pgen[pg]) != gen) {
			pr_warn_ratelimited(
				"ROSE: stale arena read refused [node=%d page=%lu want_gen=%u cur_gen=%u]\n",
				n->id, pg, gen, READ_ONCE(n->pgen[pg]));
			return VM_FAULT_SIGBUS;
		}

map_page:
		page = vmalloc_to_page((u8 *)n->shm_base + n->payload_off + arena_rel);
	}
	if (!page)
		return VM_FAULT_SIGBUS;

	get_page(page);
	vmf->page = page;
	return 0;
}

static const struct vm_operations_struct rose_vm_ops = {
	.fault = rose_vm_fault,
};

static int rose_mmap(struct file *f, struct vm_area_struct *vma)
{
	int node_id = (int)vma->vm_pgoff;
	size_t vsize = vma->vm_end - vma->vm_start;
	struct rose_node *n;

	if (node_id < 0 || node_id >= MAX_NODES)
		return -EINVAL;
	n = &g_nodes[node_id];
	if (!n->valid || !n->shm_base)
		return -EINVAL;
	if (vsize > ROSE_NODE_STRIDE)
		return -EINVAL;

	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);

	/* Fault-managed rather than remap_vmalloc_range().
	 *
	 * remap_vmalloc_range installs every PTE for the whole arena up front,
	 * which leaves the kernel no say in the mapping afterwards. Three things
	 * ROSE wants need exactly that say:
	 *
	 *   - revoking a range when the quarantine finally recycles it, so a reader
	 *     that is past its grace window takes a fault at a known address
	 *     instead of silently reading the next message's bytes;
	 *   - copy-on-write retention for TRANSIENT_LOCAL, where a snapshot has to
	 *     survive the publisher reusing the memory;
	 *   - handing arena pages to a device via dma-buf.
	 *
	 * Owning the page tables is the thing a library mapping a publisher's heap
	 * cannot do, so this is where that ownership starts paying. Behaviour is
	 * unchanged for now: the handler inserts the same vmalloc page the eager
	 * path would have installed, just on first touch. */
	vma->vm_ops = &rose_vm_ops;
	vma->vm_private_data = n;

	pr_info("ROSE: mmap [node=%d vaddr=0x%lx size=%zu fault-managed]\n",
		node_id, vma->vm_start, vsize);
	return 0;
}

/* ═════════════════════════════════════════════════════════════
 * fd-based cleanup: drop everything owned by a dying process.
 * ═════════════════════════════════════════════════════════════ */
static void rose_release_owner(struct file *f)
{
	int i, s;

	/* drop this fd's subscriptions */
	for (i = 0; i < MAX_TOPICS; i++) {
		struct rose_topic *t = &g_topics[i];

		if (!t->valid)
			continue;
		mutex_lock(&t->lock);
		for (s = 0; s < ROSE_MAX_SUBS; s++) {
			if (t->subs[s].valid && t->subs[s].owner == f) {
				if (t->subs[s].efd)
					eventfd_ctx_put(t->subs[s].efd);
				t->subs[s].valid = false;
				t->subs[s].efd = NULL;
				t->sub_count--;
			}
		}
		/* and this fd's publishers */
		for (s = 0; s < ROSE_MAX_SUBS; s++) {
			if (t->pubs[s].valid && t->pubs[s].owner == f) {
				t->pub_count -= (int)t->pubs[s].refs;
				if (t->pub_count < 0)
					t->pub_count = 0;
				t->pubs[s].valid = false;
				t->pubs[s].owner = NULL;
				t->pubs[s].refs  = 0;
			}
		}
		mutex_unlock(&t->lock);
	}

	/* free this fd's node arena (kernel-owned, publisher-independent: only
	 * torn down when the owning fd closes) */
	mutex_lock(&g_nodes_lock);
	for (i = 0; i < MAX_NODES; i++) {
		if (g_nodes[i].valid && g_nodes[i].owner == f) {
			pr_info("ROSE: releasing node [id=%d name=%s]\n",
				i, g_nodes[i].name);
			rose_free_node_arena(&g_nodes[i]);
		}
	}
	mutex_unlock(&g_nodes_lock);
}

/* ═════════════════════════════════════════════════════════════
 * ioctl dispatch / fops / init / exit
 * ═════════════════════════════════════════════════════════════ */
static long rose_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	void __user *uarg = (void __user *)arg;

	switch (cmd) {
	case ROSE_CREATE_NODE:    return rose_create_node(f, uarg);
	case ROSE_DESTROY_NODE:   return rose_destroy_node((int)arg);
	case ROSE_CREATE_TOPIC:   return rose_create_topic(f, uarg);
	case ROSE_SUBSCRIBE:      return rose_subscribe(f, uarg);
	case ROSE_UNSUBSCRIBE:    return rose_unsubscribe(f, uarg);
	case ROSE_ALLOC_SLOT_P2:  return rose_alloc_slot(f, uarg);
	case ROSE_FREE_SLOT:      return rose_free_slot(f, uarg);
	case ROSE_TOPIC_COUNTS:   return rose_topic_counts(f, uarg);
	case ROSE_PUBLISH_P2:     return rose_publish(f, uarg);
	case ROSE_TAKE_P2:        return rose_take(f, uarg);
	case ROSE_RETURN_SLOT_P2: return rose_return_slot(f, uarg);
	case ROSE_MAP_NODE:       return rose_map_node(f, uarg);
	default:
		break;
	}
	return -ENOTTY;
}

static int rose_open(struct inode *ino, struct file *f)
{
	return 0;
}

static int rose_release(struct inode *ino, struct file *f)
{
	rose_release_owner(f);
	return 0;
}

static const struct file_operations rose_fops = {
	.owner          = THIS_MODULE,
	.open           = rose_open,
	.release        = rose_release,
	.unlocked_ioctl = rose_ioctl,
	.mmap           = rose_mmap,
};

static int __init rose_init(void)
{
	int ret;

	memset(g_nodes, 0, sizeof(g_nodes));
	memset(g_topics, 0, sizeof(g_topics));

	ret = alloc_chrdev_region(&g_devno, 0, 1, DEVICE_NAME);
	if (ret < 0)
		return ret;

	cdev_init(&g_cdev, &rose_fops);
	g_cdev.owner = THIS_MODULE;
	ret = cdev_add(&g_cdev, g_devno, 1);
	if (ret < 0)
		goto err_cdev;

	g_class = class_create(DEVICE_NAME);
	if (IS_ERR(g_class)) {
		ret = PTR_ERR(g_class);
		goto err_class;
	}

	g_device = device_create(g_class, NULL, g_devno, NULL, DEVICE_NAME);
	if (IS_ERR(g_device)) {
		ret = PTR_ERR(g_device);
		goto err_device;
	}

	pr_info("ROSE: loaded [/dev/%s] max_nodes=%d max_topics=%d base=0x%llx stride=0x%llx arena=%luMB\n",
		DEVICE_NAME, MAX_NODES, MAX_TOPICS,
		(u64)ROSE_SYSTEM_BASE, (u64)ROSE_NODE_STRIDE,
		ROSE_ARENA_SIZE >> 20);
	return 0;

err_device:
	class_destroy(g_class);
err_class:
	cdev_del(&g_cdev);
err_cdev:
	unregister_chrdev_region(g_devno, 1);
	return ret;
}

static void __exit rose_exit(void)
{
	int i, s;

	for (i = 0; i < MAX_TOPICS; i++) {
		struct rose_topic *t = &g_topics[i];

		if (!t->valid)
			continue;
		for (s = 0; s < ROSE_MAX_SUBS; s++) {
			if (t->subs[s].valid && t->subs[s].efd)
				eventfd_ctx_put(t->subs[s].efd);
		}
		if (t->entries)
			kvfree(t->entries);
	}

	for (i = 0; i < MAX_NODES; i++) {
		if (g_nodes[i].valid)
			rose_free_node_arena(&g_nodes[i]);
	}

	device_destroy(g_class, g_devno);
	class_destroy(g_class);
	cdev_del(&g_cdev);
	unregister_chrdev_region(g_devno, 1);
	pr_info("ROSE: unloaded\n");
}

module_init(rose_init);
module_exit(rose_exit);