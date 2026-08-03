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
#include <linux/version.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/scatterlist.h>
#include <linux/iosys-map.h>

#include "rose_ioctl.h"

/* ── Kernel API surface ───────────────────────────────────────────────────
 * This module is built out-of-tree, so every kernel symbol it uses is a version
 * dependency. The list is kept short and deliberately restricted to
 * driver-facing API; where a choice existed, the stable one was taken even at
 * some cost. Verified against 6.8; the constraints are:
 *
 *   eventfd_signal(ctx)        1-arg since 6.8; ≤6.7 takes (ctx, n).
 *                              Handled by the compat wrapper below.
 *   class_create(name)         1-arg since 6.4.
 *   vm_flags_set()             since 6.3 (before: vma->vm_flags |= ...).
 *   vmf_insert_pfn{,_prot}()   plain unsigned long pfn, stable for many years.
 *   zap_vma_ptes()             driver-facing, requires VM_PFNMAP.
 *   vm_ops.pfn_mkwrite         unchanged since 4.x.
 *   vm_get_page_prot()         exported; takes the vm_flags word.
 *
 * Two APIs were deliberately NOT used, because both are moving targets:
 *   - vmf_insert_mixed() and pfn_t / <linux/pfn_t.h>: pfn_t has been removed
 *     upstream, so this would stop compiling on newer kernels outright.
 *   - zap_page_range_single(): internal mm API, not exposed for drivers, and
 *     its signature changes without notice.
 * Avoiding them is why the arena VMA is VM_PFNMAP rather than VM_MIXEDMAP —
 * see rose_mmap().
 * ───────────────────────────────────────────────────────────────────────── */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 8, 0)
#define rose_eventfd_signal(ctx)  eventfd_signal((ctx), 1)
#else
#define rose_eventfd_signal(ctx)  eventfd_signal(ctx)
#endif

/* dma-buf's exports live in their own symbol namespace, which a module has to
 * opt into explicitly or modpost refuses to link it. The macro took a bare
 * token until 6.13 and a string literal after. */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 13, 0)
MODULE_IMPORT_NS(DMA_BUF);
#else
MODULE_IMPORT_NS("DMA_BUF");
#endif

MODULE_LICENSE("GPL");
MODULE_AUTHOR("ROSE");
MODULE_DESCRIPTION("ROSE Phase 2: node-owned arenas, zero-copy publish");
MODULE_VERSION("2.1");

#define DEVICE_NAME   "rose"
#define MAX_NODES     ROSE_MAX_NODES          /* 256; sized by the vaddr region */
#define MAX_TOPICS    ROSE_MAX_GRAPH_TOPICS   /* 1024 */

/* Per-node arena size. vmalloc_user() commits the whole thing up front, so this
 * is the dominant term in ROSE's memory footprint and it is charged per
 * publishing node whether or not the arena is ever filled.
 *
 * It was a hard-coded 256 MB, which the benchmark showed to be the reason ROSE
 * lost the memory axis by an order of magnitude — for a 1 MB payload at QoS
 * depth 10 it over-provisions by ~25x. A module parameter makes the capacity /
 * footprint trade-off measurable instead of baked in. */
/* Allocator search policy. See rose_alloc_slot for why the default flipped:
 * next-fit's forward-only hint made every publish touch new arena pages, and the
 * resulting first-touch faults dominated tail latency for large payloads. Set to
 * Y to restore the old behaviour (also useful for exposing use-after-reclaim in
 * stress tests, which is what it was originally for). */
static bool alloc_nextfit;
module_param(alloc_nextfit, bool, 0644);
MODULE_PARM_DESC(alloc_nextfit,
	"allocate with a forward-only next-fit hint instead of first-fit (N default)");

static unsigned int arena_mb = 256;
module_param(arena_mb, uint, 0444);
MODULE_PARM_DESC(arena_mb,
	"per-node arena size in MB (committed up front; must exceed quarantine_mb)");

#define ROSE_ARENA_SIZE   ((unsigned long)arena_mb << 20)

/* mmap offset convention: userspace mmaps /dev/rose with vm_pgoff = node_id to
 * map that node's arena. (Phase 2 has a single arena kind, so pgoff == node id.) */

/* ── Imported device buffers (design item 5) ──
 * The top of each node's 4 GB band is reserved for dma-bufs owned by someone
 * else — a camera driver, a GPU heap, a CMA carve-out. Their pages are attached
 * there, so a buffer the device allocated appears at a ROSE virtual address and
 * can be published like any other payload, with no copy into the arena.
 *
 * Taken out of the band's generation space rather than out of the arena:
 * address space is what a band has in surplus (4 GB against a 256 MB arena), so
 * this costs 2 of the ~16 generations and no payload capacity at all.
 */
#define ROSE_DMA_IMPORT_SIZE   (512UL << 20)
#define ROSE_DMA_IMPORT_OFF    (ROSE_NODE_STRIDE - ROSE_DMA_IMPORT_SIZE)
#define ROSE_MAX_IMPORTS       16

/* How many published messages may retain the same payload slot at once. Beyond
 * this the retention is refused rather than mistracked (see
 * rose_retain_slot_pin); the message still publishes, it just is not held for
 * late joiners, and retain_refused_total says so. */
#define ROSE_RETAIN_MAX_MASTERS  8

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

	/* ── TRANSIENT_LOCAL retention (design item 4) ──
	 * retain_pins counts topic ring entries that still owe this message to a
	 * late joiner. A pinned slot cannot be reclaimed, so retention costs no
	 * copy at all: the published bytes simply stay where the publisher wrote
	 * them. DDS pays a serialize-into-history-cache copy for the same
	 * guarantee, and Agnocast cannot offer it once the publisher exits.
	 *
	 * retain_broken records that the publisher wrote into the range while it
	 * was retained, so the bytes are no longer the ones that were published.
	 * See rose_page_mkwrite() for why breaking is the honest outcome. */
	u32   retain_pins;
	bool  retain_broken;
	/* Masters of the snapshots this slot belongs to, valid while pinned.
	 *
	 * A message is a master plus the slots it references, and retention is
	 * all-or-nothing across that set: a rewrite of any one of them destroys the
	 * snapshot, so the break has to be recorded where the ring entry can see
	 * it — on the master.
	 *
	 * A list rather than one master, because the same payload can legitimately
	 * back several published messages: `pub_a->publish(msg); pub_b->publish(msg)`
	 * produces two masters referencing one arena buffer. With a single field the
	 * second pin overwrote the first, so a later rewrite was reported against
	 * the wrong master and the other snapshot silently kept its pin. */
	u32   retain_masters[ROSE_RETAIN_MAX_MASTERS];
	u32   retain_master_cnt;

	/* Outstanding dma-buf exports of this slot. A device may be writing into
	 * these pages, so reclaim waits for it exactly as it waits for a
	 * subscriber — same barrier, different consumer. */
	u32   dmabuf_pins;

	/* Set when the payload is an imported dma-buf rather than arena pages.
	 * Such a slot is addressed in the band's import window, so it takes no
	 * part in the page bitmap, the page->slot LUT or the quarantine — its
	 * memory belongs to the exporter and goes back by detaching. */
	bool  is_import;
	u32   import_idx;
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

	/* Slots currently holding at least one retention pin. Read without the
	 * lock on the fault path to decide whether write-notify is needed at all:
	 * zero means no snapshot can be damaged, so a write fault installs a
	 * writable PTE straight away and costs exactly what it did before
	 * retention existed. */
	u32    retain_live;

	/* Imported dma-bufs living in this band's import window. Small fixed
	 * table: a device buffer pool is allocated once and reused, so this is
	 * not a hot or growing structure. */
	struct rose_import {
		bool   valid;
		struct dma_buf *dmabuf;
		struct dma_buf_attachment *attach;
		struct sg_table *sgt;
		struct page **pages;
		u32    npages;
		u64    off;          /* band-relative, inside the import window */
		u64    size;         /* page-aligned */
		u32    slot_id;
	} imports[ROSE_MAX_IMPORTS];
	unsigned long *imap;         /* page bitmap over the import window */
	u32    import_pages;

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
	bool   retained;        /* holds a retention pin on its slot (item 4) */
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

	/* Retained history for TRANSIENT_LOCAL. The publish ring already holds the
	 * last entry_cap messages, so the retention set is exactly its valid
	 * entries that carry a pin — no second data structure, and the QoS depth
	 * bounds it for free. retain_bytes bounds the arena cost independently. */
	u32    retain_count;
	u64    retain_bytes;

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

/* ── TRANSIENT_LOCAL retention (item 4) ──
 * Per-topic budget for messages held for late joiners. 0 disables retention
 * entirely and restores exactly the volatile behaviour. The budget is what
 * keeps a large QoS depth on a 3 MB topic from pinning the whole arena: depth
 * bounds the count, this bounds the bytes, and the oldest retained message is
 * evicted when either is exceeded.
 */
/* Arena page-table mode, selectable so the cost of the change can be attributed
 * in the same session rather than across sessions (machine state drifts).
 *
 *   Y (default) — pfn insertion into a VM_PFNMAP vma, with .pfn_mkwrite. This is
 *                 what makes retention enforcement possible at all (item 4).
 *   N           — the pre-1.0 path: page-backed insertion via vmf->page, no
 *                 write-notify hook. TRANSIENT_LOCAL retention still pins, but
 *                 an in-place rewrite by the publisher CANNOT be detected, so
 *                 the QoS guarantee is unenforced. Diagnostic use only.
 *
 * Read at mmap time, hence 0444: flipping it while bands are mapped would leave
 * a process with two mappings of different kinds.
 */
static bool pfn_map = true;
module_param(pfn_map, bool, 0444);
MODULE_PARM_DESC(pfn_map,
	"map arena pages as pfns with write-notify (Y, default) or page-backed as before 1.0 (N)");

static unsigned int retain_mb = 32;
module_param(retain_mb, uint, 0644);
MODULE_PARM_DESC(retain_mb,
	"bytes (MB) of published payload retained per TRANSIENT_LOCAL topic (0 disables)");

/* Counters, readable at /sys/module/rose_core/parameters/. retain_broken_total
 * is the one that matters: it is how often a TRANSIENT_LOCAL guarantee was
 * dropped because the publisher rewrote a retained range in place. A nonzero
 * value is a real QoS violation and is meant to be visible rather than
 * inferred. */
static unsigned int retain_broken_total;
module_param(retain_broken_total, uint, 0444);
MODULE_PARM_DESC(retain_broken_total,
	"times retention was dropped because the publisher rewrote a retained range");

/* Total kernel memory committed to node arenas, in KiB. Read-only, and it
 * exists because the obvious userspace measure does not see it: the arena is a
 * VM_PFNMAP mapping of vmalloc pages, so its PTEs are special and
 * /proc/<pid>/smaps does not account them in RSS or PSS at all. A benchmark
 * that compares backends by PSS alone would therefore score ROSE's arena as
 * free, which it is not — vmalloc_user() commits the whole arena up front, so
 * an active node costs ROSE_ARENA_SIZE whether or not it is full.
 *
 * Report this alongside participant PSS to get a comparable total. */
static unsigned long arena_kb_total;
module_param(arena_kb_total, ulong, 0444);
MODULE_PARM_DESC(arena_kb_total,
	"kernel memory committed to node arenas (KiB) — not visible in process PSS");

static unsigned int retain_refused_total;
module_param(retain_refused_total, uint, 0444);
MODULE_PARM_DESC(retain_refused_total,
	"retentions refused because a payload is already retained by too many messages");

static unsigned int retain_evicted_total;
module_param(retain_evicted_total, uint, 0444);
MODULE_PARM_DESC(retain_evicted_total,
	"retained messages released to stay within retain_mb");

/* Retention applies to a topic whose publisher declared TRANSIENT_LOCAL. */
static bool rose_topic_retains(const struct rose_topic *t)
{
	return retain_mb && t->qos.durability == ROSE_DURABILITY_TRANSIENT_LOCAL;
}

/* ═════════════════════════════════════════════════════════════
 * Node arena
 * ═════════════════════════════════════════════════════════════ */

/* Give an imported dma-buf back to its exporter and free the window range it
 * occupied. Caller holds n->lock (or owns the node exclusively at teardown). */
static void rose_import_release(struct rose_node *n, u32 idx)
{
	struct rose_import *im;

	if (idx >= ROSE_MAX_IMPORTS)
		return;
	im = &n->imports[idx];
	if (!im->valid)
		return;

	if (im->sgt && im->attach)
		dma_buf_unmap_attachment_unlocked(im->attach, im->sgt,
						  DMA_BIDIRECTIONAL);
	if (im->attach && im->dmabuf)
		dma_buf_detach(im->dmabuf, im->attach);
	if (im->dmabuf)
		dma_buf_put(im->dmabuf);
	kvfree(im->pages);

	if (n->imap && im->size) {
		unsigned long first =
			(unsigned long)((im->off - ROSE_DMA_IMPORT_OFF) >> PAGE_SHIFT);

		bitmap_clear(n->imap, first,
			     (unsigned long)(im->size >> PAGE_SHIFT));
	}
	memset(im, 0, sizeof(*im));
}

/* Which import, if any, backs this band-relative offset? Caller must keep the
 * node alive; the fault path reads this without n->lock, which is safe because
 * an import is only torn down after its slot is unreferenced. Returns
 * ROSE_MAX_IMPORTS for "none". */
static u32 rose_import_find(struct rose_node *n, u64 band_off)
{
	u32 i;

	if (band_off < ROSE_DMA_IMPORT_OFF)
		return ROSE_MAX_IMPORTS;
	for (i = 0; i < ROSE_MAX_IMPORTS; i++) {
		struct rose_import *im = &n->imports[i];

		if (READ_ONCE(im->valid) && band_off >= im->off &&
		    band_off < im->off + im->size)
			return i;
	}
	return ROSE_MAX_IMPORTS;
}

static void rose_free_node_arena(struct rose_node *n)
{
	u32 im;

	if (!n)
		return;
	for (im = 0; im < ROSE_MAX_IMPORTS; im++)
		rose_import_release(n, im);
	if (n->imap) {
		bitmap_free(n->imap);
		n->imap = NULL;
	}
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
	n->retain_live = 0;
	if (n->shm_base) {
		arena_kb_total -= min(arena_kb_total,
				      (unsigned long)(n->shm_size >> 10));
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
	arena_kb_total += n->shm_size >> 10;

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
	 * the metadata/LUT prefix and before the import window. At least 1 so the
	 * arithmetic degenerates safely. */
	n->gen_max = (u32)((ROSE_DMA_IMPORT_OFF - n->payload_off) / n->payload_size);
	if (!n->gen_max)
		n->gen_max = 1;

	/* Page bitmap for the import window. Allocated with the arena so the
	 * import path never has to allocate under n->lock. */
	n->import_pages = (u32)(ROSE_DMA_IMPORT_SIZE >> PAGE_SHIFT);
	n->imap = bitmap_zalloc(n->import_pages, GFP_KERNEL);
	if (!n->imap) {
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

	n->qring = kvcalloc(ROSE_QUARANTINE_ENTRIES, sizeof(*n->qring), GFP_KERNEL);
	if (!n->qring) {
		bitmap_free(n->imap);
		n->imap = NULL;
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
		pr_info("ROSE: topic created [id=%d name=%s ring=%u durability=%u]\n",
			t->id, t->name, t->entry_cap, t->qos.durability);
	} else {
		/* Retention is a publisher-side promise, so a publisher declaring
		 * TRANSIENT_LOCAL upgrades a topic label that was created volatile
		 * (subscriber-first, or by an earlier volatile publisher). Never
		 * downgrades: an existing promise is not one caller's to withdraw. */
		if (info.qos.durability == ROSE_DURABILITY_TRANSIENT_LOCAL)
			t->qos.durability = ROSE_DURABILITY_TRANSIENT_LOCAL;
		pr_info("ROSE: topic found [id=%d name=%s]\n", t->id, t->name);
	}
	info.topic_id = t->id;
	/* Actual durability in force, which rmw reports to rclcpp verbatim. */
	info.qos.durability = t->qos.durability;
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
	/* TRANSIENT_LOCAL reader on a TRANSIENT_LOCAL topic: a late joiner is
	 * entitled to the retained history, so start behind head instead of at it.
	 * Nothing else is needed — the retained entries are ordinary ring entries
	 * whose slots are pinned, so the existing take path delivers them, and it
	 * delivers them zero-copy. */
	if (info.qos.durability == ROSE_DURABILITY_TRANSIENT_LOCAL &&
	    rose_topic_retains(t) && t->retain_count)
		t->subs[sub_slot].tail =
			t->head - min_t(u32, t->head, t->retain_count);
	t->subs[sub_slot].efd         = efd;
	t->subs[sub_slot].owner       = f;
	t->sub_count++;
	mutex_unlock(&t->lock);

	info.topic_id   = t->id;
	info.sub_id     = sub_slot;
	info.ring_depth = t->entry_cap;   /* see rose_create_topic */
	info.qos.durability = t->qos.durability;
	if (copy_to_user(uinfo, &info, sizeof(info)))
		return -EFAULT;

	/* A late joiner starts with messages already pending, and the only thing
	 * that ever wakes a subscriber is a publish. Nudge its own eventfd so the
	 * executor comes to collect the retained history instead of waiting for
	 * traffic that may never come — a TRANSIENT_LOCAL publisher that has gone
	 * quiet is exactly the case retention exists for. */
	if (efd && t->subs[sub_slot].tail < t->head)
		rose_eventfd_signal(efd);

	pr_info("ROSE: subscribed [topic=%d name=%s sub_id=%d req_dur=%u topic_dur=%u retained=%u tail=%u head=%u]\n",
		t->id, t->name, sub_slot, info.qos.durability,
		t->qos.durability, t->retain_count, t->subs[sub_slot].tail,
		t->head);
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
/* Defined with FREE_SLOT; publish calls it for ROSE_P2_PUB_RELEASE. */
static void rose_slot_release_owner(struct rose_node *n, struct rose_slot *s);

/* Stamp the page->slot LUT for [payload_off, payload_off+size) with slot_id. */
static void rose_lut_stamp(struct rose_node *n, u64 payload_off, u64 size,
			   u16 slot_id)
{
	u64 first;

	if (payload_off >= ROSE_DMA_IMPORT_OFF)
		return;         /* imports resolve via the import table */
	first = (payload_off - n->payload_off) >> PAGE_SHIFT;
	u64 last  = (payload_off - n->payload_off + size - 1) >> PAGE_SHIFT;
	u64 p;

	for (p = first; p <= last && p < n->lut_pages; p++)
		n->lut[p] = slot_id;
}

static void rose_lut_clear(struct rose_node *n, u64 payload_off, u64 size)
{
	u64 first;

	if (payload_off >= ROSE_DMA_IMPORT_OFF)
		return;
	first = (payload_off - n->payload_off) >> PAGE_SHIFT;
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

	/* Imported device buffers are addressed directly: they are not arena pages,
	 * so there is no generation encoded in their offsets and nothing to strip. */
	if (virt_off >= ROSE_DMA_IMPORT_OFF) {
		if (rose_import_find(n, virt_off) == ROSE_MAX_IMPORTS)
			return false;
		*arena_off = virt_off;
		return true;
	}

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

	if (payload_off >= ROSE_DMA_IMPORT_OFF) {
		u32 idx = rose_import_find(n, payload_off);

		return (idx == ROSE_MAX_IMPORTS) ? ROSE_P2_SLOT_NONE
						 : n->imports[idx].slot_id;
	}

	if (payload_off < n->payload_off ||
	    payload_off >= n->payload_off + n->payload_size)
		return ROSE_P2_SLOT_NONE;
	page = (payload_off - n->payload_off) >> PAGE_SHIFT;
	if (page >= n->lut_pages)
		return ROSE_P2_SLOT_NONE;
	return n->lut[page];
}

/* ═════════════════════════════════════════════════════════════
 * TRANSIENT_LOCAL retention (design item 4)
 *
 * Retention here is deliberately NOT a copy. A published message already sits
 * in kernel-owned arena pages at a fixed virtual address, so keeping it
 * available to a late joiner only requires refusing to reclaim those pages —
 * a pin. That is the whole mechanism, and it is only available because the
 * kernel owns the memory: DDS has to serialize a second copy into its history
 * cache, and a library that maps the publisher's heap loses the history when
 * the publisher exits.
 *
 * What a pin cannot do is stop the publisher from writing into the range
 * again. Page-granular copy-on-write cannot fix that either, and the reason is
 * worth stating because it is a property of the data, not of the
 * implementation: an arena payload is self-referential — the std::vector and
 * std::string internals inside it hold absolute virtual addresses pointing
 * back into their own range. A vaddr therefore carries exactly one valid
 * content per address space. Handing the writer a fresh physical page leaves
 * readers of that vaddr unable to see later messages; moving the snapshot to a
 * different vaddr invalidates every internal pointer it contains. Generation
 * aliasing does not escape this — page tables are per-process, so the same
 * vaddr cannot resolve two ways for one reader.
 *
 * So retention is preserved by never reusing the virtual range while it is
 * retained, and an in-place rewrite is *detected and reported* rather than
 * silently tolerated: the range is write-protected in the publisher's own
 * mapping when it becomes retained, and rose_page_mkwrite() drops the
 * retention and counts it. A late joiner then never receives bytes that are
 * not the ones that were published — it receives fewer messages, and
 * retain_broken_total says so.
 * ═════════════════════════════════════════════════════════════ */

static const struct vm_operations_struct rose_vm_ops;

/* Pin one slot against reclaim and record which master's snapshot it belongs to.
 * Returns false if the slot already serves as many snapshots as it can track —
 * the caller then abandons retention for this message rather than pinning
 * memory it cannot correctly invalidate later. Caller holds n->lock. */
static bool rose_retain_slot_pin(struct rose_node *n, u32 sid, u32 master_sid)
{
	struct rose_slot *s;
	u32 i;

	if (sid >= n->slot_cap)
		return false;
	s = &n->slots[sid];

	for (i = 0; i < s->retain_master_cnt; i++)
		if (s->retain_masters[i] == master_sid)
			goto pin;           /* already tracked for this master */

	if (s->retain_master_cnt >= ROSE_RETAIN_MAX_MASTERS)
		return false;
	s->retain_masters[s->retain_master_cnt++] = master_sid;

pin:
	if (!s->retain_pins++)
		WRITE_ONCE(n->retain_live, n->retain_live + 1);
	return true;
}

/* Release one slot's pin and reclaim it if that was the last hold on it.
 * Caller holds n->lock. */
static void rose_retain_slot_unpin(struct rose_node *n, u32 sid, u32 master_sid)
{
	struct rose_slot *s;
	u32 i;

	if (sid >= n->slot_cap || !n->slots[sid].retain_pins)
		return;
	s = &n->slots[sid];

	for (i = 0; i < s->retain_master_cnt; i++) {
		if (s->retain_masters[i] != master_sid)
			continue;
		s->retain_masters[i] = s->retain_masters[--s->retain_master_cnt];
		break;
	}
	if (!--s->retain_pins && n->retain_live)
		WRITE_ONCE(n->retain_live, n->retain_live - 1);
	rose_try_reclaim(n, sid);
}

/* Drop the retention pin a ring entry holds and let its slot become
 * reclaimable. Caller holds t->lock and must NOT hold any node lock. */
static void rose_retain_unpin(struct rose_topic *t, struct rose_pubentry *e)
{
	struct rose_node *n;

	if (!e->retained)
		return;
	e->retained = false;
	if (t->retain_count)
		t->retain_count--;
	t->retain_bytes -= min(t->retain_bytes, e->msg_size);

	if (e->node_id < 0 || e->node_id >= MAX_NODES)
		return;
	n = &g_nodes[e->node_id];
	if (!n->valid || !n->slots || e->slot_id >= n->slot_cap)
		return;

	mutex_lock(&n->lock);
	{
		struct rose_slot *ms = &n->slots[e->slot_id];
		u32 j;

		/* Mirror onto the referenced slots, exactly as unrecv_subs is. A
		 * PointCloud2's 3 MB data vector is its own arena allocation, so
		 * pinning only the master would retain a message whose payload had
		 * already been reclaimed. */
		for (j = 0; j < ms->ref_cnt; j++)
			rose_retain_slot_unpin(n, ms->ref_slots[j], e->slot_id);
		rose_retain_slot_unpin(n, e->slot_id, e->slot_id);
	}
	mutex_unlock(&n->lock);
}

/* Release retained messages, oldest first, until the byte budget is met. The
 * newest is never evicted: a TRANSIENT_LOCAL topic that cannot hold even one
 * message would be indistinguishable from a volatile one, and silently so.
 * Caller holds t->lock. */
static void rose_retain_trim(struct rose_topic *t)
{
	const u64 budget = (u64)retain_mb << 20;
	u32 seq;

	seq = (t->head > t->entry_cap) ? t->head - t->entry_cap : 0;
	for (; seq < t->head && t->retain_bytes > budget && t->retain_count > 1;
	     seq++) {
		struct rose_pubentry *e = &t->entries[seq % t->entry_cap];

		if (!e->valid || !e->retained || e->seq != seq)
			continue;
		rose_retain_unpin(t, e);
		/* The bytes are gone from the retention set, but the entry is
		 * still a legitimate volatile entry for subscribers that have
		 * not lapped past it; only the late-joiner guarantee is lost. */
		retain_evicted_total++;
	}
}

/* Revoke write access to a retained range in the publisher's own mapping, so a
 * later in-place rewrite traps into rose_page_mkwrite() instead of quietly
 * corrupting a snapshot.
 *
 * Runs in the publisher's syscall context on the publish path, so current->mm
 * is exactly the mapping to protect — no VMA tracking is needed. Zapping the
 * PTEs is enough rather than a protection change: rose_vm_ops publishes
 * .page_mkwrite, which makes vma_wants_writenotify() true, so the re-fault
 * installs a read-only PTE and the first write notifies us.
 *
 * Must be called with no node or topic lock held: this takes mmap_lock, and
 * rose_pfn_mkwrite() takes the node lock underneath mmap_lock. Keeping that one
 * direction (mmap_lock -> node lock) is what stops the two from deadlocking.
 *
 * zap_vma_ptes() rather than zap_page_range_single(): the former is the
 * driver-facing wrapper and needs VM_PFNMAP, which the arena now sets.
 */
static void rose_retain_wrprotect(struct rose_node *n, u64 virt_off, u64 size)
{
	struct mm_struct *mm = current->mm;
	unsigned long addr = (unsigned long)(ROSE_NODE_BASE_VADDR(n->id) + virt_off);
	unsigned long len = (unsigned long)ALIGN(size, PAGE_SIZE);
	struct vm_area_struct *vma;

	if (!mm || !len)
		return;

	if (!pfn_map) {
		pr_warn_once("ROSE: pfn_map=N — TRANSIENT_LOCAL retention pins but an in-place rewrite cannot be detected\n");
		return;
	}

	mmap_read_lock(mm);
	vma = find_vma(mm, addr);
	if (vma && vma->vm_ops == &rose_vm_ops && vma->vm_private_data == n &&
	    addr >= vma->vm_start && addr + len <= vma->vm_end)
		zap_vma_ptes(vma, addr, len);
	mmap_read_unlock(mm);
}

/* Does this ring entry still carry the bytes it was published with?
 *
 * Asked positively rather than by looking for damage, because damage is not
 * always still visible: once retention breaks, the pins are gone, so the
 * publisher's free() can recycle the slot and reset the flag while the ring
 * entry still names it. The question that survives that is whether the slot
 * holds exactly this message.
 *
 * Only consulted for retained entries, so a volatile topic pays nothing.
 */
static bool rose_entry_stale(const struct rose_pubentry *e, int topic_id)
{
	const struct rose_node *n;
	const struct rose_slot *s;

	if (e->node_id < 0 || e->node_id >= MAX_NODES)
		return true;
	n = &g_nodes[e->node_id];
	if (!n->valid || !n->slots || e->slot_id >= n->slot_cap)
		return true;

	s = &n->slots[e->slot_id];
	if (READ_ONCE(s->retain_broken))
		return true;                    /* publisher rewrote the snapshot */
	/* COMMITTED: publisher still holds it. ZOMBIE: publisher let go but the
	 * retention pin keeps it alive. Anything else means recycled or unborn. */
	if (s->state != ROSE_S_COMMITTED && s->state != ROSE_S_ZOMBIE)
		return true;
	if (s->seq != e->seq || s->topic_id != topic_id)
		return true;
	return false;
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

	/* Page-bitmap allocation. First-fit by default; next-fit behind
	 * alloc_nextfit.
	 *
	 * Next-fit — scan forward from a hint that only moves forward — was the
	 * original policy, chosen so freshly freed pages went unreused for a while
	 * and use-after-reclaim bugs stayed visible instead of being masked by
	 * immediate rewrites. That reasoning has since been superseded: the
	 * quarantine (quarantine_mb) makes the grace window explicit, bounded and
	 * measurable, which is exactly the job the hint was doing by accident.
	 *
	 * Keeping it cost real tail latency. Because the hint never looks back, a
	 * publisher that allocates a fresh slot per message walks the whole arena
	 * and first-touches every page in it, and those faults land on whichever
	 * messages happen to hit new pages. Profiled on a 1 MB fixed-size payload:
	 * 130,556 faults over 400 messages, 112 ms of fault time, and a
	 * p99-p50 spread of 691 us against 100 us for CycloneDDS over iceoryx.
	 *
	 * First-fit reuses the lowest free range, so a steady publisher cycles
	 * through the same working set — depth x message size — and stops faulting
	 * once it is mapped. The quarantine still holds freed pages for their
	 * window, so reuse is not immediate; it is bounded by policy rather than by
	 * where a cursor happened to stop. */
	nr  = ALIGN(a.size, PAGE_SIZE) >> PAGE_SHIFT;
	idx = bitmap_find_next_zero_area(n->pmap, n->lut_pages,
					 alloc_nextfit ? n->alloc_hint : 0,
					 nr, 0);
	if (idx >= n->lut_pages && alloc_nextfit && n->alloc_hint)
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
	if (stale_detect && alloc_nextfit && idx + nr <= n->alloc_hint)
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
	n->slots[sid].retain_pins = 0;
	n->slots[sid].retain_broken = false;
	n->slots[sid].retain_master_cnt = 0;
	n->slots[sid].dmabuf_pins = 0;
	n->slots[sid].is_import = false;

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
 * NOTE eventfd_signal(): the argument count changed in 6.8; all call sites go
 * through the rose_eventfd_signal() compat wrapper at the top of this file.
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
	/* Ranges to write-protect once the locks are down: the master plus every
	 * slot it references. */
	struct { u64 off, size; } retain_r[ROSE_P2_MAX_REFS + 1];
	int retain_n = 0;
	int i, live_subs = 0, ret = 0;
 
	if (copy_from_user(&p, uarg, sizeof(p)))
		return -EFAULT;
	if (p.topic_id >= MAX_TOPICS)
		return -EINVAL;
	if (p.ref_count > ROSE_P2_MAX_REFS)
		return -EINVAL;
	if (p.flags & ~(u32)ROSE_P2_PUB_RELEASE)
		return -EINVAL;      /* unknown flag: fail rather than ignore */
 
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

		/* The ring is this entry's only retention record, so its pin has to
		 * go before the entry is reused. Done here rather than inside the
		 * lapped block below because rose_retain_unpin takes the node lock
		 * itself, and the two must not nest. */
		rose_retain_unpin(t, e);
 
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
	e->retained = false;

	/* TRANSIENT_LOCAL: pin the message so a subscriber that has not joined yet
	 * can still be handed these exact bytes. No copy is made — the pin only
	 * withholds the pages from reclaim, which is the whole cost of the
	 * guarantee when the kernel owns the memory. */
	if (rose_topic_retains(t)) {
		bool pinned_all = rose_retain_slot_pin(n, p.slot_id, p.slot_id);

		retain_r[retain_n].off  = slot->virt_off;
		retain_r[retain_n].size = slot->size;
		retain_n++;
		/* Every slot the message points into is part of the snapshot and
		 * needs the same pin and the same write protection — the payload a
		 * late joiner reads lives in those, not in the master. */
		for (i = 0; pinned_all && i < (int)slot->ref_cnt; i++) {
			struct rose_slot *rs = &n->slots[slot->ref_slots[i]];

			if (!rose_retain_slot_pin(n, slot->ref_slots[i], p.slot_id)) {
				pinned_all = false;
				break;
			}
			retain_r[retain_n].off  = rs->virt_off;
			retain_r[retain_n].size = rs->size;
			retain_n++;
		}

		if (pinned_all) {
			e->retained = true;
			t->retain_count++;
			t->retain_bytes += p.msg_size;
		} else {
			/* All-or-nothing: a half-pinned snapshot would keep memory
			 * alive that cannot be correctly invalidated later, which is
			 * worse than not retaining. Undo and publish as volatile. */
			for (i = 0; i < (int)slot->ref_cnt; i++)
				rose_retain_slot_unpin(n, slot->ref_slots[i],
						       p.slot_id);
			rose_retain_slot_unpin(n, p.slot_id, p.slot_id);
			retain_n = 0;
			retain_refused_total++;
			pr_warn_ratelimited(
				"ROSE: retention refused, payload retained by too many messages [node=%d slot=%u]\n",
				n->id, p.slot_id);
		}
	}

	t->head++;

	/* Fold the FREE_SLOT that always followed a publish into this call. Done
	 * here, after the entry is committed and the pins are taken, so the
	 * accounting sees exactly what a separate FREE_SLOT would have seen. */
	if (p.flags & ROSE_P2_PUB_RELEASE)
		rose_slot_release_owner(n, slot);

	mutex_unlock(&n->lock);

	/* Budget enforcement needs head already advanced, so the entry just
	 * committed counts as the newest and is never the one evicted. */
	if (retain_n)
		rose_retain_trim(t);

	/* wake every subscriber */
	for (i = 0; i < ROSE_MAX_SUBS; i++) {
		if (t->subs[i].valid && t->subs[i].efd)
			rose_eventfd_signal(t->subs[i].efd);
	}
 
	mutex_unlock(&t->lock);

	/* Both locks are down, so it is safe to take mmap_lock. Revoking write
	 * access here is what turns retention from a hope into a checkable
	 * property: from now on the publisher cannot touch these bytes without
	 * the kernel finding out. */
	for (i = 0; i < retain_n; i++)
		rose_retain_wrprotect(n, retain_r[i].off, retain_r[i].size);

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

	/* Skip entries that no longer carry the bytes they were published with.
	 * Only the retained path can produce them: a snapshot evicted to stay
	 * within retain_mb (valid cleared) or one the publisher rewrote in place
	 * (retain_broken). Delivering those would be worse than delivering fewer
	 * messages — it would be delivering wrong ones under a QoS guarantee.
	 * A volatile topic never enters the loop body more than once. */
	while (sub->tail < t->head) {
		e = &t->entries[sub->tail % t->entry_cap];
		if (e->valid && !(e->retained && rose_entry_stale(e, t->id)))
			break;
		sub->tail++;
	}
	if (sub->tail >= t->head) {
		mutex_unlock(&t->lock);
		tk.taken = 0;
		if (copy_to_user(uarg, &tk, sizeof(tk)))
			return -EFAULT;
		return 0;
	}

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
 
	/* Re-arm, but only where it is needed: rmw drains the eventfd completely on
	 * take, so a backlog is otherwise drained one message per publish. A late
	 * joiner replaying retained history has no incoming traffic to ride on, so
	 * without this it would collect one message per publish forever.
	 *
	 * Gated on retain_count rather than applied to every take, because a plain
	 * backlog does NOT need it and paying it there is expensive: a subscriber
	 * that is behind gets an extra wakeup per take, and the executor does a
	 * full wait-set pass for each one. Measured on Autoware's owned-take path,
	 * where the subscriber copies 3 MB per message and is therefore behind most
	 * of the time, the ungated version cost 1.3-1.8x p50 across all payload
	 * sizes. Volatile topics keep exactly the behaviour they had. */
	if (t->retain_count && sub->tail < t->head && sub->efd)
		rose_eventfd_signal(sub->efd);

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
	unsigned long idx, nr;

	/* An imported buffer is not ours to recycle: hand it back to the exporter
	 * and release the window range. No quarantine either — the grace window
	 * protects readers from arena reuse, and this range will not be reused by
	 * anything but a future import. */
	if (s->is_import) {
		rose_import_release(n, s->import_idx);
		return;
	}

	idx = (s->payload_off - n->payload_off) >> PAGE_SHIFT;
	nr  = ALIGN(s->size, PAGE_SIZE) >> PAGE_SHIFT;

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

	/* retain_pins is a reclaim barrier exactly like ref_count: a message a
	 * TRANSIENT_LOCAL late joiner is still entitled to has not finished being
	 * delivered, even though nobody holds it right now. */
	if (s->state == ROSE_S_ZOMBIE &&
	    atomic_read(&s->ref_count) == 0 && s->unrecv_subs == 0 &&
	    s->retain_pins == 0 && s->dmabuf_pins == 0) {
		rose_lut_clear(n, s->payload_off, s->size);
		rose_payload_free(n, s);
		s->state = ROSE_S_FREE;
		s->topic_id = -1;
		s->owner = NULL;
		s->ref_cnt = 0;
		s->retain_broken = false;
		s->retain_master_cnt = 0;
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

/* Drop the publisher's ownership of a slot. Caller holds n->lock.
 *
 * Split out so ROSE_PUBLISH_P2 can do this in the same syscall
 * (ROSE_P2_PUB_RELEASE) instead of the publisher issuing a separate FREE_SLOT
 * after every publish. Lifetime rules are unchanged: a slot anyone still holds
 * becomes ZOMBIE and is reclaimed when the last hold goes away. */
static void rose_slot_release_owner(struct rose_node *n, struct rose_slot *s)
{
	if (atomic_read(&s->ref_count) > 0 || s->unrecv_subs > 0 ||
	    s->retain_pins > 0 || s->dmabuf_pins > 0) {
		/* A retained message outlives the publisher's free(): that is the
		 * point of TRANSIENT_LOCAL, and the kernel owning the arena is what
		 * makes it survivable at all. */
		s->state = ROSE_S_ZOMBIE;   /* defer physical reclaim */
	} else {
		rose_lut_clear(n, s->payload_off, s->size);
		rose_payload_free(n, s);
		s->state = ROSE_S_FREE;
		s->topic_id = -1;
		s->owner = NULL;
		s->ref_cnt = 0;
		s->retain_broken = false;
		s->retain_master_cnt = 0;
	}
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
 
	/* The offset must name something the arena can own: a payload address (any
	 * generation of one) or an imported buffer in the band's import window.
	 * The precise resolution happens under the lock below; this only rejects
	 * addresses that cannot belong to us at all. */
	if (fr.payload_off < n->payload_off ||
	    (fr.payload_off >= n->payload_off + n->payload_size &&
	     fr.payload_off < ROSE_DMA_IMPORT_OFF) ||
	    fr.payload_off >= ROSE_NODE_STRIDE)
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
	rose_slot_release_owner(n, s);
 
	fr.slot_id = sid;
	mutex_unlock(&n->lock);
 
	if (copy_to_user(uarg, &fr, sizeof(fr)))
		return -EFAULT;
	return 0;
}
 

/* ═════════════════════════════════════════════════════════════
 * dma-buf export (design item 5)
 *
 * An arena slot is wrapped in a dma-buf and its fd handed to userspace, which
 * passes it to a device. The device then DMAs directly into topic memory: no
 * copy from a driver buffer into a message, and no copy from the message to any
 * subscriber. The whole path from sensor to every consumer is one set of pages.
 *
 * Three properties make this work, and all three come from the kernel owning
 * the arena:
 *   - the pages have a stable physical identity, so they can be mapped for a
 *     device (vmalloc pages, resolved one at a time — scattered is fine, the
 *     importer gets an sg_table);
 *   - their lifetime is the kernel's to extend, so the exported fd can pin the
 *     slot and the reclaim path will not pull memory out from under a device
 *     that is mid-transfer;
 *   - they already live at a fixed virtual address in every participating
 *     process, so what the device wrote is publishable as-is.
 *
 * A library that maps a publisher's heap has none of them: the memory belongs
 * to a userspace allocator that can move or free it at will.
 *
 * The sg_table is mapped for the *importer's* device (attach->dev), not for
 * this module's, so no DMA mask has to be invented for /dev/rose.
 * ═════════════════════════════════════════════════════════════ */

struct rose_dmabuf_priv {
	struct rose_node *n;
	u32    slot_id;
	u64    payload_off;     /* arena-relative */
	u64    size;            /* page-aligned */
	u32    npages;
	struct page **pages;
};

static struct sg_table *rose_dmabuf_map(struct dma_buf_attachment *attach,
					enum dma_data_direction dir)
{
	struct rose_dmabuf_priv *p = attach->dmabuf->priv;
	struct sg_table *sgt;
	int ret;

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);

	ret = sg_alloc_table_from_pages(sgt, p->pages, p->npages, 0,
					(unsigned long)p->size, GFP_KERNEL);
	if (ret) {
		kfree(sgt);
		return ERR_PTR(ret);
	}

	ret = dma_map_sgtable(attach->dev, sgt, dir, 0);
	if (ret) {
		sg_free_table(sgt);
		kfree(sgt);
		return ERR_PTR(ret);
	}
	return sgt;
}

static void rose_dmabuf_unmap(struct dma_buf_attachment *attach,
			      struct sg_table *sgt, enum dma_data_direction dir)
{
	dma_unmap_sgtable(attach->dev, sgt, dir, 0);
	sg_free_table(sgt);
	kfree(sgt);
}

/* Userspace mapping of the exported buffer. Distinct from the arena mapping —
 * same pages, different VMA — which is what lets a test (or a userspace device
 * library) verify that the dma-buf really aliases topic memory. */
static int rose_dmabuf_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	struct rose_dmabuf_priv *p = dmabuf->priv;
	unsigned long len = vma->vm_end - vma->vm_start;
	unsigned long addr = vma->vm_start;
	u64 off = (u64)vma->vm_pgoff << PAGE_SHIFT;
	u32 i;

	if (off > p->size || len > p->size - off)
		return -EINVAL;

	for (i = (u32)(off >> PAGE_SHIFT); addr < vma->vm_end;
	     i++, addr += PAGE_SIZE) {
		int ret = vm_insert_page(vma, addr, p->pages[i]);

		if (ret)
			return ret;
	}
	return 0;
}

/* The arena is one contiguous kernel mapping already, so a kernel-side vmap of
 * a slot is just a pointer into it — no second mapping to build or tear down. */
static int rose_dmabuf_vmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct rose_dmabuf_priv *p = dmabuf->priv;

	if (!p->n || !p->n->shm_base)
		return -ENODEV;
	iosys_map_set_vaddr(map, (u8 *)p->n->shm_base + p->payload_off);
	return 0;
}

static void rose_dmabuf_vunmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	(void)dmabuf;
	(void)map;
}

static void rose_dmabuf_release(struct dma_buf *dmabuf)
{
	struct rose_dmabuf_priv *p = dmabuf->priv;
	struct rose_node *n;

	if (!p)
		return;
	n = p->n;
	if (n && n->valid && n->slots && p->slot_id < n->slot_cap) {
		mutex_lock(&n->lock);
		if (n->slots[p->slot_id].dmabuf_pins)
			n->slots[p->slot_id].dmabuf_pins--;
		/* The device is done, so a slot the publisher already released can
		 * finally go back to the arena. */
		rose_try_reclaim(n, p->slot_id);
		mutex_unlock(&n->lock);
	}
	kvfree(p->pages);
	kfree(p);
}

static const struct dma_buf_ops rose_dmabuf_ops = {
	.map_dma_buf   = rose_dmabuf_map,
	.unmap_dma_buf = rose_dmabuf_unmap,
	.release       = rose_dmabuf_release,
	.mmap          = rose_dmabuf_mmap,
	.vmap          = rose_dmabuf_vmap,
	.vunmap        = rose_dmabuf_vunmap,
};

/* EXPORT_DMABUF: wrap a slot's payload pages in a dma-buf and return its fd. */
static int rose_export_dmabuf(struct file *f, struct rose_p2_dmabuf __user *uarg)
{
	DEFINE_DMA_BUF_EXPORT_INFO(exp);
	struct rose_p2_dmabuf a;
	struct rose_dmabuf_priv *p;
	struct rose_node *n;
	struct dma_buf *dmabuf;
	u64 payload_off, size;
	u32 i, npages;
	int fd, ret;

	if (copy_from_user(&a, uarg, sizeof(a)))
		return -EFAULT;
	if (a.flags)
		return -EINVAL;

	n = rose_get_owned_node(f, a.node_id);
	if (!n)
		return -ENODEV;
	if (rose_ensure_node_arena(n))
		return -ENOMEM;
	if (a.slot_id >= n->slot_cap)
		return -EINVAL;

	mutex_lock(&n->lock);
	{
		struct rose_slot *s = &n->slots[a.slot_id];

		/* BORROWED is the interesting state: the slot has been allocated
		 * and the device has not filled it yet. COMMITTED is allowed too,
		 * so a device can be pointed at a message that is already live. */
		if (s->state != ROSE_S_BORROWED && s->state != ROSE_S_COMMITTED) {
			mutex_unlock(&n->lock);
			return -EINVAL;
		}
		payload_off = s->payload_off;
		size = ALIGN(s->size, PAGE_SIZE);
		a.payload_off = s->virt_off;
	}
	mutex_unlock(&n->lock);

	npages = (u32)(size >> PAGE_SHIFT);
	if (!npages)
		return -EINVAL;

	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->pages = kvcalloc(npages, sizeof(*p->pages), GFP_KERNEL);
	if (!p->pages) {
		kfree(p);
		return -ENOMEM;
	}
	for (i = 0; i < npages; i++) {
		p->pages[i] = vmalloc_to_page((u8 *)n->shm_base + payload_off +
					      ((u64)i << PAGE_SHIFT));
		if (!p->pages[i]) {
			kvfree(p->pages);
			kfree(p);
			return -EFAULT;
		}
	}
	p->n = n;
	p->slot_id = a.slot_id;
	p->payload_off = payload_off;
	p->size = size;
	p->npages = npages;

	exp.ops   = &rose_dmabuf_ops;
	exp.size  = (size_t)size;
	exp.flags = O_RDWR;
	exp.priv  = p;

	dmabuf = dma_buf_export(&exp);
	if (IS_ERR(dmabuf)) {
		ret = PTR_ERR(dmabuf);
		kvfree(p->pages);
		kfree(p);
		return ret;
	}

	/* Pin before publishing the fd: from here on the slot must survive until
	 * the last device reference goes away, whatever the publisher does. */
	mutex_lock(&n->lock);
	n->slots[a.slot_id].dmabuf_pins++;
	mutex_unlock(&n->lock);

	fd = dma_buf_fd(dmabuf, O_CLOEXEC);
	if (fd < 0) {
		dma_buf_put(dmabuf);       /* drops the pin via .release */
		return fd;
	}

	a.fd = fd;
	a.size = size;
	if (copy_to_user(uarg, &a, sizeof(a))) {
		/* The fd is already installed in the caller's table; it owns it
		 * now and closing it releases everything. */
		return -EFAULT;
	}

	pr_info("ROSE: dma-buf exported [node=%d slot=%u off=%llu size=%llu pages=%u fd=%d]\n",
		n->id, a.slot_id, payload_off, size, npages, fd);
	return 0;
}

/* IMPORT_DMABUF: attach someone else's dma-buf into this node's import window
 * and give it a slot, so a buffer the device allocated becomes publishable
 * topic memory without a copy.
 *
 * This is the mirror of export, for when the allocation belongs to the device:
 * a camera with its own buffer pool, a GPU heap, a CMA carve-out. Export covers
 * the case where ROSE allocates and the device fills; import covers the case
 * where the device allocated and ROSE has to publish what is already there.
 *
 * Scope: exporters whose scatterlist carries struct pages — udmabuf, the
 * dma-heap system heap, shmem-backed GEM objects, most V4L2 videobuf2 planes.
 * Device memory with no struct page (discrete VRAM) is refused with
 * -EOPNOTSUPP rather than mapped wrongly, because the arena mapping hands pages
 * to the fault handler and a pfn-only buffer would need a different path.
 */
static int rose_import_dmabuf(struct file *f, struct rose_p2_dmabuf __user *uarg)
{
	struct rose_p2_dmabuf a;
	struct rose_node *n;
	struct dma_buf *dmabuf = NULL;
	struct dma_buf_attachment *attach = NULL;
	struct sg_table *sgt = NULL;
	struct page **pages = NULL;
	struct sg_page_iter piter;
	unsigned long first;
	u64 size;
	u32 npages, idx = ROSE_MAX_IMPORTS, i, sid = ROSE_P2_SLOT_NONE, filled = 0;
	int ret;

	if (copy_from_user(&a, uarg, sizeof(a)))
		return -EFAULT;
	if (a.flags || a.fd < 0)
		return -EINVAL;

	n = rose_get_owned_node(f, a.node_id);
	if (!n)
		return -ENODEV;
	if (rose_ensure_node_arena(n))
		return -ENOMEM;

	dmabuf = dma_buf_get(a.fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	size = a.size ? ALIGN(a.size, PAGE_SIZE) : ALIGN(dmabuf->size, PAGE_SIZE);
	if (!size || size > dmabuf->size || size > ROSE_DMA_IMPORT_SIZE) {
		ret = -EINVAL;
		goto err;
	}
	npages = (u32)(size >> PAGE_SHIFT);

	/* g_device carries a 64-bit DMA mask (set in rose_init) purely so it can
	 * stand in as the importing device here. */
	attach = dma_buf_attach(dmabuf, g_device);
	if (IS_ERR(attach)) {
		ret = PTR_ERR(attach);
		attach = NULL;
		goto err;
	}
	sgt = dma_buf_map_attachment_unlocked(attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		sgt = NULL;
		goto err;
	}

	pages = kvcalloc(npages, sizeof(*pages), GFP_KERNEL);
	if (!pages) {
		ret = -ENOMEM;
		goto err;
	}
	for_each_sgtable_page(sgt, &piter, 0) {
		struct page *pg = sg_page_iter_page(&piter);

		if (filled >= npages)
			break;
		if (!pg) {
			/* No struct page: a pfn-only exporter. Refuse rather than
			 * guess — see the scope note above. */
			ret = -EOPNOTSUPP;
			goto err;
		}
		pages[filled++] = pg;
	}
	if (filled < npages) {
		ret = -EINVAL;
		goto err;
	}

	mutex_lock(&n->lock);

	for (i = 0; i < ROSE_MAX_IMPORTS; i++) {
		if (!n->imports[i].valid) {
			idx = i;
			break;
		}
	}
	if (idx == ROSE_MAX_IMPORTS) {
		mutex_unlock(&n->lock);
		ret = -ENOSPC;
		goto err;
	}

	first = bitmap_find_next_zero_area(n->imap, n->import_pages, 0, npages, 0);
	if (first >= n->import_pages) {
		mutex_unlock(&n->lock);
		ret = -ENOMEM;
		goto err;
	}

	for (i = 0; i < (u32)n->slot_cap; i++) {
		if (n->slots[i].state == ROSE_S_FREE) {
			sid = i;
			break;
		}
	}
	if (sid == ROSE_P2_SLOT_NONE) {
		mutex_unlock(&n->lock);
		ret = -ENOMEM;
		goto err;
	}

	bitmap_set(n->imap, first, npages);

	n->imports[idx].dmabuf  = dmabuf;
	n->imports[idx].attach  = attach;
	n->imports[idx].sgt     = sgt;
	n->imports[idx].pages   = pages;
	n->imports[idx].npages  = npages;
	n->imports[idx].off     = ROSE_DMA_IMPORT_OFF + ((u64)first << PAGE_SHIFT);
	n->imports[idx].size    = size;
	n->imports[idx].slot_id = sid;
	/* Publish last: the fault path reads imports[] without the lock, so the
	 * entry must be fully built before it becomes findable. */
	smp_store_release(&n->imports[idx].valid, true);

	/* An import gets an ordinary slot descriptor, which is what lets
	 * PUBLISH_P2 / TAKE_P2 / RETURN / FREE work on it unchanged. Its address
	 * is in the import window, so it never participates in the page bitmap,
	 * the LUT or the generation scheme. */
	n->slots[sid].state       = ROSE_S_BORROWED;
	n->slots[sid].topic_id    = -1;
	n->slots[sid].payload_off = n->imports[idx].off;
	n->slots[sid].virt_off    = n->imports[idx].off;
	n->slots[sid].size        = size;
	n->slots[sid].seq         = 0;
	n->slots[sid].unrecv_subs = 0;
	n->slots[sid].owner       = f;
	atomic_set(&n->slots[sid].ref_count, 0);
	n->slots[sid].ref_cnt     = 0;
	n->slots[sid].retain_pins = 0;
	n->slots[sid].retain_broken = false;
	n->slots[sid].retain_master_cnt = 0;
	n->slots[sid].dmabuf_pins = 0;
	n->slots[sid].is_import   = true;
	n->slots[sid].import_idx  = idx;

	a.slot_id     = sid;
	a.payload_off = n->imports[idx].off;
	a.size        = size;
	mutex_unlock(&n->lock);

	if (copy_to_user(uarg, &a, sizeof(a)))
		return -EFAULT;

	pr_info("ROSE: dma-buf imported [node=%d slot=%u off=%llu size=%llu pages=%u fd=%d exp=%s]\n",
		n->id, sid, a.payload_off, size, npages, a.fd,
		dmabuf->exp_name ? dmabuf->exp_name : "?");
	return 0;

err:
	kvfree(pages);
	if (sgt && attach)
		dma_buf_unmap_attachment_unlocked(attach, sgt, DMA_BIDIRECTIONAL);
	if (attach)
		dma_buf_detach(dmabuf, attach);
	dma_buf_put(dmabuf);
	return ret;
}

/* SLOT_INFO: payload address -> {slot_id, size, state}. Read-only lookup so the
 * heap hook can implement realloc() without guessing how much to copy. */
static int rose_slot_info(struct file *f, struct rose_p2_slot_info __user *uarg)
{
	struct rose_p2_slot_info a;
	struct rose_node *n;
	u64 arena_off;
	u32 sid;

	if (copy_from_user(&a, uarg, sizeof(a)))
		return -EFAULT;

	n = rose_get_owned_node(f, a.node_id);
	if (!n)
		return -ENODEV;
	if (!n->shm_base || !n->slots)
		return -ENODEV;

	mutex_lock(&n->lock);
	if (!rose_virt_to_arena_off(n, a.payload_off, &arena_off)) {
		mutex_unlock(&n->lock);
		return -ENOENT;
	}
	sid = rose_lut_lookup(n, arena_off);
	if (sid == ROSE_P2_SLOT_NONE || sid >= n->slot_cap) {
		mutex_unlock(&n->lock);
		return -ENOENT;
	}
	a.slot_id = sid;
	a.size    = n->slots[sid].size;
	a.state   = n->slots[sid].state;
	mutex_unlock(&n->lock);

	if (copy_to_user(uarg, &a, sizeof(a)))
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
 * resolves each one. The page is installed as a pfn into a VM_MIXEDMAP VMA
 * rather than returned through vmf->page, and that choice is forced by
 * retention (item 4): write-notify is the only way to see a publisher rewrite a
 * retained range, and .page_mkwrite cannot be used here because it requires the
 * page to have an address_space. vmalloc pages have folio->mapping == NULL, so
 * do_page_mkwrite() takes its "!folio->mapping -> retry" branch and the fault
 * repeats forever. .pfn_mkwrite is the same hook for VM_MIXEDMAP and has no
 * such requirement, hence pfn insertion.
 *
 * The PTEs are special, so the kernel does not refcount these pages — correct
 * here, because the arena outlives every mapping of it: the VMA holds a
 * reference on /dev/rose, and the arena is only freed when that fd is released.
 */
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

	if (off >= ROSE_DMA_IMPORT_OFF) {
		/* Imported device buffer: the pages belong to another driver, and
		 * this is the whole of what makes them reachable at a ROSE address.
		 * No copy happens here or anywhere else — the mapping is the
		 * transfer. */
		u32 idx = rose_import_find(n, off);
		struct rose_import *im;
		u64 rel;

		if (idx == ROSE_MAX_IMPORTS)
			return VM_FAULT_SIGBUS;
		im = &n->imports[idx];
		rel = off - im->off;
		page = im->pages[rel >> PAGE_SHIFT];
	} else if (off < n->payload_off) {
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

	/* Fast path: with no retention pins live in this arena there is no
	 * snapshot to protect, so a write fault gets a writable PTE in this one
	 * trap — exactly the cost before retention existed. vm_page_prot has lost
	 * its write bit to writenotify, so the prot has to be recomputed from the
	 * flags to override it.
	 *
	 * Otherwise install read-only and let rose_pfn_mkwrite() adjudicate the
	 * first write. */
	if (!(vma->vm_flags & VM_PFNMAP)) {
		/* pfn_map=N: the pre-1.0 path, for attributing the change. */
		get_page(page);
		vmf->page = page;
		return 0;
	}

	if ((vmf->flags & FAULT_FLAG_WRITE) && !READ_ONCE(n->retain_live))
		return vmf_insert_pfn_prot(vma, vmf->address, page_to_pfn(page),
					   vm_get_page_prot(vma->vm_flags));

	return vmf_insert_pfn(vma, vmf->address, page_to_pfn(page));
}

/* Write-notify: the first write to an arena page after it was mapped read-only,
 * or after rose_retain_wrprotect() revoked it, lands here.
 *
 * Publishing .pfn_mkwrite at all is what makes vma_wants_writenotify() true for
 * the arena, so vm_page_prot loses the write bit and writes to a not-yet-
 * writable page trap. rose_vm_fault() cancels that cost when no retention is
 * live by inserting a writable PTE itself, so the extra trap is only paid by
 * arenas that actually have a snapshot to protect, and only once per page.
 *
 * The interesting case is a page belonging to a retained message. The publisher
 * is about to overwrite bytes a TRANSIENT_LOCAL late joiner is still entitled
 * to, and (see the retention section above) neither redirecting the writer nor
 * relocating the snapshot can preserve a self-referential payload. So the write
 * is allowed and the *guarantee* is dropped, loudly: the entry stops being
 * deliverable and retain_broken_total records it. A late joiner then gets fewer
 * messages rather than corrupt ones, and the violation is a number rather than
 * an inference.
 */
static vm_fault_t rose_pfn_mkwrite(struct vm_fault *vmf)
{
	struct vm_area_struct *vma = vmf->vma;
	struct rose_node *n = vma->vm_private_data;
	unsigned long off, pg;
	u64 arena_rel;
	u32 sid;

	if (!n || !n->shm_base || !n->lut || !n->slots)
		return VM_FAULT_SIGBUS;

	off = vmf->address - vma->vm_start;
	if (off >= ROSE_NODE_STRIDE)
		return VM_FAULT_SIGBUS;
	if (off < n->payload_off || off >= ROSE_DMA_IMPORT_OFF)
		return 0;   /* metadata/LUT prefix or an import: nothing retained */

	arena_rel = (off - n->payload_off) % n->payload_size;
	pg = (unsigned long)(arena_rel >> PAGE_SHIFT);
	if (pg >= n->lut_pages)
		return 0;

	mutex_lock(&n->lock);
	sid = n->lut[pg];
	if (sid != ROSE_P2_SLOT_NONE && sid < n->slot_cap &&
	    n->slots[sid].retain_pins) {
		/* Every snapshot this slot belongs to is destroyed by the write, not
		 * just one: the same payload can back several published messages.
		 * Walk a copy of the master list, because unpinning mutates it. */
		u32 masters[ROSE_RETAIN_MAX_MASTERS];
		u32 nm = n->slots[sid].retain_master_cnt;
		u32 k, j;

		if (nm > ROSE_RETAIN_MAX_MASTERS)
			nm = ROSE_RETAIN_MAX_MASTERS;
		memcpy(masters, n->slots[sid].retain_masters,
		       nm * sizeof(masters[0]));

		for (k = 0; k < nm; k++) {
			u32 m = masters[k];
			struct rose_slot *ms;

			if (m >= n->slot_cap)
				continue;
			ms = &n->slots[m];
			if (ms->retain_broken)
				continue;

			/* Record on the master: that is the slot the topic ring
			 * entry names, so it is where rose_entry_stale() looks. */
			WRITE_ONCE(ms->retain_broken, true);
			retain_broken_total++;
			pr_warn_ratelimited(
				"ROSE: retention broken by in-place rewrite [node=%d slot=%u master=%u page=%lu seq=%u comm=%s pid=%d]\n",
				n->id, sid, m, pg, ms->seq,
				current->comm, task_pid_nr(current));

			/* Drop that snapshot's pins in one go, so the remaining
			 * pages of the same message do not each trap again.
			 * rose_try_reclaim declines while the publisher still owns
			 * the slots, which it does — it is mid-write. */
			for (j = 0; j < ms->ref_cnt; j++)
				rose_retain_slot_unpin(n, ms->ref_slots[j], m);
			rose_retain_slot_unpin(n, m, m);
		}
	}
	mutex_unlock(&n->lock);

	return 0;                      /* let the write proceed */
}

static const struct vm_operations_struct rose_vm_ops = {
	.fault       = rose_vm_fault,
	.pfn_mkwrite = rose_pfn_mkwrite,
};

/* pfn_map=N. No mkwrite hook at all: .page_mkwrite cannot be used on vmalloc
 * pages (see rose_vm_fault) and .pfn_mkwrite never fires without VM_PFNMAP, so
 * this mode simply has no write-notify — and therefore no retention
 * enforcement. Its only purpose is A/B attribution. */
static const struct vm_operations_struct rose_vm_ops_pagebacked = {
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

	/* VM_PFNMAP: the fault handler installs scattered vmalloc pfns rather than
	 * page-backed entries, which is what makes .pfn_mkwrite (and so retention
	 * enforcement) usable at all. See rose_vm_fault().
	 *
	 * PFNMAP rather than MIXEDMAP even though these pfns do have struct pages,
	 * because it is the combination that keeps the module off unstable kernel
	 * API: MIXEDMAP would force vmf_insert_mixed() (vmf_insert_pfn BUG_ONs on a
	 * valid pfn in a MIXEDMAP vma), which needs pfn_t, and it would rule out
	 * zap_vma_ptes(), which requires VM_PFNMAP. Both replacements are
	 * driver-facing and long-stable; see the API surface note at the top. */
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	if (pfn_map)
		vm_flags_set(vma, VM_PFNMAP);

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
	vma->vm_ops = pfn_map ? &rose_vm_ops : &rose_vm_ops_pagebacked;
	vma->vm_private_data = n;

	pr_info("ROSE: mmap [node=%d vaddr=0x%lx size=%zu fault-managed %s]\n",
		node_id, vma->vm_start, vsize,
		pfn_map ? "pfn" : "page-backed");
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
		/* Release retention pins held on arenas that are about to be freed
		 * with this fd, so the topic's retained accounting does not keep
		 * charging for memory that no longer exists. Runs before the node
		 * loop below for exactly that reason. */
		for (s = 0; t->entries && s < (int)t->entry_cap; s++) {
			struct rose_pubentry *e = &t->entries[s];

			if (e->valid && e->retained &&
			    e->node_id >= 0 && e->node_id < MAX_NODES &&
			    g_nodes[e->node_id].owner == f)
				rose_retain_unpin(t, e);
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
	case ROSE_EXPORT_DMABUF:  return rose_export_dmabuf(f, uarg);
	case ROSE_IMPORT_DMABUF:  return rose_import_dmabuf(f, uarg);
	case ROSE_SLOT_INFO:      return rose_slot_info(f, uarg);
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

	/* /dev/rose is a virtual device with no bus and therefore no DMA mask, but
	 * importing a dma-buf means standing in as the importing device
	 * (dma_buf_attach). Give it a 64-bit mask so the exporter's
	 * dma_map_sgtable() has something valid to work with. Only the import path
	 * uses this; export maps for the real importer's device. */
	ret = dma_coerce_mask_and_coherent(g_device, DMA_BIT_MASK(64));
	if (ret) {
		pr_warn("ROSE: could not set DMA mask (%d); dma-buf import disabled\n",
			ret);
		/* Not fatal: everything except IMPORT_DMABUF works without it. */
	}

	/* A quarantine budget at or above the arena means freed pages are never
	 * returned and the first wrap deadlocks the allocator against its own
	 * grace window. Clamp rather than fail: the module is still usable, and
	 * the log says what was done. */
	if (quarantine_mb && quarantine_mb >= arena_mb / 2) {
		pr_warn("ROSE: quarantine_mb=%u too large for arena_mb=%u; clamping to %u\n",
			quarantine_mb, arena_mb, arena_mb / 4);
		quarantine_mb = arena_mb / 4;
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