// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/*
 * rose_core.c - ROSE kernel transport: node-owned arenas, zero-copy publish.
 *
 * A node owns one arena, mapped into every participating process at the same
 * fixed address ROSE_NODE_BASE_VADDR(node_id). Absolute pointers inside a
 * message therefore mean the same thing in every process, which is what makes
 * the payload shareable without serializing it.
 *
 * The hooked userspace allocator places payloads in the arena as the
 * application builds the message, so publish only registers {node, slot, vaddr,
 * seq} in the topic table and never copies. A subscriber maps the source arena
 * on first contact and either copies out an owned message (rmw_take) or borrows
 * the slot (rmw_take_loaned_message).
 *
 * The kernel owns the arena, slot lifetime and discovery. Each arena carries a
 * page->slot LUT so the free hook can resolve a pointer to a slot in O(1).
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
#include <linux/highmem.h>      /* {invalidate,flush}_kernel_vmap_range */
#include <linux/list.h>
#include <linux/sync_file.h>
#include <linux/dma-fence.h>
#include <linux/workqueue.h>
#include <linux/sched/mm.h>
#include <linux/pfn_t.h>
#include <linux/huge_mm.h>
#include <linux/iommu.h>        /* device_iommu_mapped(): does the importer scatter? */
#include <linux/io_uring/cmd.h>  /* uring_cmd: the asynchronous take */
#include <linux/highmem.h>
#include <linux/uio.h>           /* WRITE_SLOT: a bvec iterator over slot pages */
#include <linux/bvec.h>
#include <linux/ioprio.h>

/* The command's 32 inline bytes, typed. (Later kernels name this
 * io_uring_cmd_to_pdu; 6.8 only has the field.) */
#define rose_cmd_pdu(cmd, type) \
	({ BUILD_BUG_ON(sizeof(type) > sizeof((cmd)->pdu)); (type *)(cmd)->pdu; })

#include "rose_ioctl.h"

/*
 * Out-of-tree, so every kernel symbol used here is a version dependency.
 * Verified against 6.8. Versions introducing the symbols used:
 *   eventfd_signal() 1-arg                         6.8 (wrapper below)
 *   class_create() 1-arg                           6.4
 *   vm_flags_set()                                 6.3
 *   dma_buf_{map,unmap}_attachment_unlocked()      6.2
 *   iosys_map_set_vaddr()                          5.18
 *   sysfs_emit()                                   5.10
 *   for_each_sgtable_page()                        5.8
 *   vmf_insert_pfn_prot(), vm_get_page_prot(), zap_vma_ptes(): older
 * Minimum is therefore 6.4 (class_create() is not wrapped). MODULE_IMPORT_NS
 * changes form at 6.13, handled below.
 *
 * vmf_insert_mixed()/pfn_t and zap_page_range_single() are avoided on purpose:
 * pfn_t is gone upstream and the latter is internal mm API. That is why the
 * arena VMA is VM_PFNMAP rather than VM_MIXEDMAP - see rose_mmap().
 */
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
MODULE_DESCRIPTION("ROSE: node-owned arenas, zero-copy publish");
MODULE_VERSION("1.1");

#define DEVICE_NAME   "rose"
#define MAX_NODES     ROSE_MAX_NODES          /* 256; sized by the vaddr region */
#define MAX_TOPICS    ROSE_MAX_TOPICS         /* 1024 */

/* Slot search policy. First-fit by default: next-fit's forward-only hint made
 * every publish touch fresh arena pages, and the first-touch faults dominated
 * tail latency. See rose_alloc_slot(). */
static bool alloc_nextfit;
module_param(alloc_nextfit, bool, 0644);
MODULE_PARM_DESC(alloc_nextfit,
	"allocate with a forward-only next-fit hint instead of first-fit (N default)");

/* Per-node arena size. This reserves address space, not memory: payload pages
 * are allocated on first touch, so the footprint tracks the working set. */
static unsigned int arena_mb = 256;
module_param(arena_mb, uint, 0444);
MODULE_PARM_DESC(arena_mb,
	"per-node arena size in MB (address space; pages are faulted in on use)");

#define ROSE_ARENA_SIZE   ((unsigned long)arena_mb << 20)

/* ROSE Vine: which bands this host owns. Every host of a deployment divides the
 * band region the same way: host h owns ids [h*host_nodes, (h+1)*host_nodes).
 * Local nodes are created inside the range; a band outside it can only be the
 * mirror of a node on the host that owns it (ROSE_MIRROR_CREATE). The defaults
 * give one host every band, i.e. no mirrors and the behaviour before Vine. */
static unsigned int host_id;
module_param(host_id, uint, 0444);
MODULE_PARM_DESC(host_id,
	"this host's number in a multi-host deployment (0 default)");
static unsigned int host_nodes = MAX_NODES;
module_param(host_nodes, uint, 0444);
MODULE_PARM_DESC(host_nodes,
	"node bands per host; the same on every host (default: all of them, single host)");

#define ROSE_LOCAL_LO   ((int)(host_id * host_nodes))
#define ROSE_LOCAL_HI   ((int)(host_id * host_nodes + host_nodes))   /* exclusive */

static unsigned int mirror_put_total;
module_param(mirror_put_total, uint, 0444);
MODULE_PARM_DESC(mirror_put_total,
	"messages placed in mirror arenas");
static unsigned int mirror_conflict_total;
module_param(mirror_conflict_total, uint, 0444);
MODULE_PARM_DESC(mirror_conflict_total,
	"incoming messages dropped because a local reader still held the address");

/* mmap offset convention: userspace mmaps /dev/rose with vm_pgoff = node_id to
 * map that node's arena. There is a single arena kind, so pgoff == node id. */

/* Import window: the top of each node's 4 GB band, reserved for dma-bufs owned
 * by someone else (camera driver, GPU heap, CMA carve-out). A device buffer
 * attached here gets a ROSE address and publishes like any other payload, with
 * no copy into the arena. Costs address space, not payload capacity. */
#define ROSE_DMA_IMPORT_SIZE   (512UL << 20)
#define ROSE_DMA_IMPORT_OFF    (ROSE_NODE_STRIDE - ROSE_DMA_IMPORT_SIZE)
#define ROSE_MAX_IMPORTS       16

/* Published messages that may retain one payload slot at once. Past this,
 * retention is refused rather than mistracked: the message still publishes but
 * is not held for late joiners. See rose_retain_slot_pin(). */
#define ROSE_RETAIN_MAX_MASTERS  8

/* Slot lifecycle (enum rose_p2_state, rose_ioctl.h):
 *   FREE -> BORROWED (alloc) -> COMMITTED (publish) -> ZOMBIE (freed while
 *   still referenced) -> FREE.
 * ZOMBIE defers reclaim until ref_count and unrecv_subs both reach zero. */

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

	/* TRANSIENT_LOCAL retention. retain_pins counts ring entries that still
	 * owe this message to a late joiner; a pinned slot is not reclaimed, so
	 * retention costs no copy. retain_broken means the publisher rewrote the
	 * range while pinned, so the published bytes are gone - see
	 * rose_pfn_mkwrite(). */
	u32   retain_pins;
	bool  retain_broken;
	/* Masters of the snapshots this slot belongs to, valid while pinned. A
	 * message is a master plus the slots it references, and a rewrite of any
	 * one of them breaks the whole snapshot, so the break is recorded on the
	 * master where the ring entry can see it. A list because one payload can
	 * back several published messages. */
	u32   retain_masters[ROSE_RETAIN_MAX_MASTERS];
	u32   retain_master_cnt;

	/* Outstanding dma-buf exports. A device may be writing into these pages,
	 * so reclaim waits on this exactly as it waits on a subscriber. */
	u32   dmabuf_pins;

	/* Payload is an imported dma-buf, not arena pages: addressed in the band's
	 * import window, so it takes no part in the page bitmap, the LUT or the
	 * quarantine. Its memory belongs to the exporter and goes back on detach. */
	bool  is_import;
	u32   import_idx;

	/* SLOT_WATCH: signalled once and dropped when the slot goes FREE. */
	struct eventfd_ctx *watch_efd;
};

/* ── Node: the arena owner ── */
struct rose_node {
	bool   valid;
	int    id;
	char   name[ROSE_NODE_NAME_MAX];
	pid_t  pid;
	struct file *owner;

	/* Metadata + page->slot LUT prefix. A couple of hundred KB, dereferenced
	 * directly by the kernel, so it stays eagerly allocated and contiguous. */
	void  *meta_base;
	/* Payload pages, allocated in the fault handler on first touch and kept
	 * once allocated. Returning them on free would track instantaneous use but
	 * refault on every reuse, so the footprint is the working set's high-water
	 * mark - depth x message size, not the arena size. */
	struct page **pages;
	u32    page_cap;        /* entries in pages[] */
	atomic_t pages_live;    /* allocated so far; drives arena_kb_total */
	/* Writes (WRITE_SLOT, URING_WRITE) reading this node's pages right now.
	 * The arena free waits for zero: the device still reads the pages. */
	atomic_t io_inflight;
	wait_queue_head_t io_wq;
	u64    shm_size;
	u64    payload_off;
	u64    payload_size;
	unsigned long *pmap;
	unsigned long alloc_hint;

	/* Huge zone: payload pages [huge_zone_start, lut_pages) are handed out
	 * only in 2 MB chunks, each backed by one physically contiguous run and
	 * mapped with a single PMD. hmap marks the populated chunks; the worker
	 * fills them once large_allocs reaches huge_after. Never mixed with the
	 * 4 KB zone below, so a chunk is either huge-backed or empty. */
	unsigned long *hmap;
	u32    huge_zone_start;  /* page index; == lut_pages when there is no zone */
	u32    huge_chunks;
	u32    large_allocs;     /* allocations of at least huge_min_kb so far */
	int    huge_nid;         /* NUMA node the publisher allocated from */
	struct work_struct huge_work;
	bool   huge_work_queued;

	/* Contiguous runs taken from the DMA API (contig_cma=1, or a bound device).
	 * Their pages sit in pages[] like any other, but they must be returned as
	 * one unit with dma_free_pages() on the device they were allocated for, so
	 * the teardown frees them from this list first and skips their indices in
	 * the per-page loop. */
	struct list_head cma_runs;

	/* The DMA device this node's slots are exported to, learned the first time
	 * one of its dma-bufs is attached by a device without an IOMMU. From then on
	 * every slot of at least dma_min_kb is allocated through the DMA API for
	 * that device, so it lies inside the device's reach and is one physical run.
	 * Referenced while set (and by each run allocated for it). */
	struct device *dma_dev;
	u32    dma_min_kb;

	/* The owning fd closed while slots were still referenced (a subscriber's
	 * take, a retained snapshot, a device's dma-buf). The arena is kernel
	 * memory, so it outlives its process: ownership of every slot is dropped
	 * (ZOMBIE where referenced), nothing new can be allocated, and the last
	 * reclaim schedules the teardown. */
	bool   orphan;
	struct work_struct teardown_work;

	/* ROSE Vine: this node is the local copy of a band owned by another host.
	 * Nothing is allocated in it: messages are placed at the addresses the
	 * sender chose (rose_mirror_put), and freed ranges are reusable at once,
	 * because address reuse is the sender's decision and the sender's own
	 * quarantine already gave its readers their grace. */
	bool   mirror;

	struct rose_slot *slots;
	u32    slot_cap;

	u32   *lut;             /* page->slot, inside meta_base at ROSE_P2_LUT_OFF */
	u32    lut_pages;

	/* Virtual-address generations. Physical pages are recycled but the address
	 * handed to a reader advances instead of repeating:
	 *
	 *   virt_off = payload_off_base + gen * payload_size + arena_relative_off
	 *
	 * A stale pointer thus names an address whose generation no longer matches
	 * the page's, and the fault handler answers SIGBUS instead of mapping
	 * whatever message occupies it now. About 14 generations of a 256 MB
	 * payload area fit between the metadata prefix and the 512 MB import
	 * window of a 4 GB band, after which addresses can alias again. */
	u32   *pgen;            /* current generation per payload page */
	u32    gen;             /* generation being handed out now */
	u32    gen_max;         /* generations that fit in the band */

	/* Slots holding at least one retention pin. Read lockless on the fault path:
	 * zero means no snapshot can be damaged, so a write fault installs a
	 * writable PTE straight away. */
	u32    retain_live;

	/* Imported dma-bufs in this band's import window. Fixed table; a device
	 * buffer pool is allocated once and reused. */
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
	bool   retained;        /* holds a retention pin on its slot */
};

/* Messages a subscription has taken and not yet returned, so the kernel can
 * drop their in-take references if the subscriber dies holding them. A loaned
 * take is held across the callback, an owned take until the next TAKE folds the
 * return in; a reader holding more than this many at once is not tracked (the
 * extra refs then outlive it, as every ref did before this list existed). */
#define ROSE_SUB_HELD_MAX 32

struct rose_vine_link;
static void rose_vine_kick(struct rose_vine_link *l);
static void rose_vine_local_change(bool pub);
static bool rose_vine_tx_grab(struct rose_vine_link *l, u64 msg_size);
static void rose_vine_tx_inline(struct rose_vine_link *l, int topic_id, int sub_id);
static void rose_vine_efd_gone(struct eventfd_ctx *e);
static void rose_vine_pump(void);
static atomic_t g_vine_rx_hint;         /* a receiving link has something a take could place */
#define ROSE_VINE_INLINE_LINKS 4

struct rose_sub {
	bool   valid;
	int    sub_node_id;
	u32    tail;            /* next seq to read */
	u32    since;           /* head when subscribed: publishes from here count it in unrecv_subs */
	struct eventfd_ctx *efd;
	int    efd_fd;          /* the eventfd's descriptor in the owner, for TAKE_DRAIN */
	struct file *owner;
	struct io_uring_cmd *ucmd;   /* an asynchronous take waiting for a message */
	struct rose_vine_link *klink; /* a Vine link reads this subscription: kick it on publish */
	struct { int node_id; u32 slot_id; } held[ROSE_SUB_HELD_MAX];
	u32    held_n;
};

/* What an outstanding ROSE_URING_TAKE remembers, in the command's pdu: where to
 * write the result (a pinned user page, so it can be filled from the publisher's
 * context) and which subscription it belongs to. */
struct rose_uring_take {
	struct page *page;
	u32 off;        /* of the struct rose_p2_take within the page */
	u32 topic_id;
	u32 sub_id;
};

struct rose_topic {
	bool   valid;
	int    id;
	char   name[ROSE_TOPIC_NAME_MAX];
	char   type_name[ROSE_MAX_TYPE_NAME];
	u64    layout_hash;              /* type identity, see rose_topic_type_clash */
	struct rose_qos qos;

	struct rose_pubentry *entries;   /* global publish ring */
	u32    entry_cap;
	u32    head;                     /* next write index (monotonic seq source) */

	/* Retained history for TRANSIENT_LOCAL: the ring entries that carry a pin.
	 * No second structure - QoS depth bounds the count, retain_bytes bounds the
	 * arena cost. */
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
#define ROSE_MAX_RING       ROSE_MAX_RING_DEPTH   /* rose_ioctl.h */

/* Generation-encoded addresses, so a stale read faults instead of returning
 * whatever message now occupies the page. At 0 the virtual offset equals the
 * arena offset and nothing below changes.
 *
 * OFF by default, and only useful together with alloc_nextfit=Y: the generation
 * advances on a next-fit wrap, and first-fit never produces one (see
 * rose_alloc_slot). A run with the default allocator therefore stays in
 * generation 0 and detects nothing. */
static bool stale_detect;
module_param(stale_detect, bool, 0644);
MODULE_PARM_DESC(stale_detect,
	"encode a generation in payload addresses so stale reads fault (experimental)");

/* Physically contiguous backing for slots at least this large: alloc_pages(order)
 * for contiguity, then split_page() so per-page teardown is unchanged. For
 * importers that cannot scatter (videobuf2 dma-contig); behind an IOMMU it is
 * unnecessary, since that coalesces a scattered list into one IOVA range.
 *
 * DEFAULT OFF. High-order allocation lands in the ALLOC a capture loop performs
 * once per frame, where it costs several times the lazy path and scales with
 * frame size like the copy paths it is meant to beat. Enable only for a device
 * that genuinely needs contiguous backing. */
static unsigned int contig_kb;   /* 0 = off; read the note above before raising */
module_param(contig_kb, uint, 0644);
MODULE_PARM_DESC(contig_kb,
	"slots at least this large (KB) get physically contiguous backing "
	"(0 = off, the default; costs ~4x on the dma path when enabled)");

/* Capped at 6 (256 KB) because a device not behind an IOMMU maps through
 * swiotlb, whose single-mapping limit is 256 KB: order 9 fails there where
 * order 6 maps. This never reaches what dma-contig actually wants (one chunk
 * for the whole buffer: order 10 at 1080p); that needs CMA. */
static unsigned int contig_max_order = 6;   /* 256 KB with 4 KB pages */
module_param(contig_max_order, uint, 0644);
MODULE_PARM_DESC(contig_max_order,
	"largest page order used for contiguous slot backing");

/* A device that cannot scatter is usually also one without an IOMMU and with a
 * narrow DMA mask: unicam on BCM2711 reaches the first 1 GB only, and a
 * contiguous run above that line is bounced through swiotlb, whose 256 KB
 * mapping limit then refuses the very chunk contig_kb produced. Taking the run
 * from ZONE_DMA keeps it inside the device's reach. Only meaningful on platforms
 * where ZONE_DMA is the device window (arm64 boards); on x86 ZONE_DMA is 16 MB
 * and this would exhaust it, so it stays off unless asked. */
static bool contig_dma;
module_param(contig_dma, bool, 0644);
MODULE_PARM_DESC(contig_dma,
	"allocate contiguous slot backing from ZONE_DMA (for devices with a narrow DMA mask and no IOMMU)");

/* The buddy allocator stops at MAX_PAGE_ORDER (4 MB with 4 KB pages), and an
 * 8 MP raw frame is 10 MB. Past that line the only source of one physical run
 * is the DMA allocator, which on boards like the Raspberry Pi draws from a CMA
 * area the firmware placed inside every peripheral's reach. dma_alloc_pages()
 * on /dev/rose's own device returns ordinary struct pages of any size that
 * fits the area, zeroed; they are installed in pages[] like the buddy runs and
 * given back as one unit at teardown. Replaces the buddy path for every
 * contiguous slot when set, so contig_max_order and contig_dma stop
 * mattering. */
static bool contig_cma;
module_param(contig_cma, bool, 0644);
MODULE_PARM_DESC(contig_cma,
	"take contiguous slot backing from the DMA/CMA allocator instead of the buddy allocator (any size)");

struct rose_cma_run {
	struct list_head list;
	struct device *dev;      /* allocated for and freed on this device (referenced) */
	struct page *page;
	dma_addr_t handle;
	size_t size;
	unsigned long idx, nr;
};

/* Huge-page backing for hot, large slots.
 *
 * A 3 MB frame is 768 PTEs, 768 TLB entries and 768 first-touch faults in the
 * publisher and again in every subscriber, because a zero-copy reader maps the
 * publisher's pages into its own address space: what zero-copy saves in bytes
 * copied it spends in translations, once per reader. Backing such slots with
 * 2 MB runs and mapping each with one PMD turns 768 into 1 for everyone.
 *
 * The runs live in a "huge zone" at the top of the payload area, never mixed
 * with 4 KB-backed pages, and are populated by a worker once the node has
 * shown it repeats large allocations (huge_after of at least huge_min_kb) - so
 * the high-order allocation never happens on the publish path, which is what
 * cost contig_kb 4x. Until populated the zone is address space only; huge_mb
 * bounds the memory it may take, and an allocation the zone cannot serve falls
 * back to 4 KB pages and is counted. */
#define ROSE_HUGE_ORDER  (PMD_SHIFT - PAGE_SHIFT)
#define ROSE_HUGE_PAGES  (1UL << ROSE_HUGE_ORDER)
static unsigned int huge_mb = 64;
module_param(huge_mb, uint, 0444);
MODULE_PARM_DESC(huge_mb,
	"huge-page zone per node (MB, 0 = off): repeated slots of at least huge_min_kb are backed by 2 MB pages there");
static unsigned int huge_min_kb = 2048;
module_param(huge_min_kb, uint, 0644);
MODULE_PARM_DESC(huge_min_kb,
	"slots at least this large (KB) are candidates for huge-page backing");
static unsigned int huge_after = 4;
module_param(huge_after, uint, 0644);
MODULE_PARM_DESC(huge_after,
	"large allocations a node must make before its huge zone is populated");
static unsigned int huge_slots_total;
module_param(huge_slots_total, uint, 0444);
MODULE_PARM_DESC(huge_slots_total, "slots handed out from a huge zone");
static unsigned int huge_fallback_total;
module_param(huge_fallback_total, uint, 0444);
MODULE_PARM_DESC(huge_fallback_total,
	"large allocations served with 4 KB pages because the zone was unpopulated or full");
static unsigned int huge_faults_total;
module_param(huge_faults_total, uint, 0444);
MODULE_PARM_DESC(huge_faults_total, "arena faults answered with one 2 MB PMD mapping");
static unsigned int huge_kb_total;
module_param(huge_kb_total, uint, 0444);
MODULE_PARM_DESC(huge_kb_total, "memory populated into huge zones (KiB)");

/* Payload quarantine: a freed range is held for a bounded window before it goes
 * back to the page bitmap, so a reader still holding a pointer keeps seeing
 * consistent bytes. Reuse safety is already carried by the four reclaim barriers
 * (ref_count, unrecv_subs, retain_pins, dmabuf_pins); this only covers the gap
 * between a reader's last barrier drop and its actual read.
 *
 * 1 MB by measurement. The window delays reuse, so the allocator must walk that
 * many bytes before coming back round, and for a fixed-size payload (where the
 * payload IS the slot) a large window makes every publish land on cold pages.
 * Not 0: fully off is no faster and leaves no margin for a reader descheduled
 * between dropping its barrier and reading. */
static unsigned int quarantine_mb = 1;
module_param(quarantine_mb, uint, 0644);
MODULE_PARM_DESC(quarantine_mb,
	"bytes (MB) of freed payload held before reuse, per node (0 disables)");

/* Entries tracked per node. A drain is forced if this fills, independently of
 * the byte budget, so the ring can never overflow. */
#define ROSE_QUARANTINE_ENTRIES  4096

/* Arena page-table mode.
 *   Y (default) - pfn insertion into a VM_PFNMAP vma with .pfn_mkwrite, which
 *                 is what makes retention enforcement possible.
 *   N           - page-backed insertion via vmf->page, no write-notify.
 *                 Retention still pins, but an in-place rewrite by the publisher
 *                 cannot be detected, so the QoS guarantee is unenforced.
 *                 Diagnostic use only.
 * Read at mmap time, hence 0444: flipping it while bands are mapped would leave
 * a process holding two mappings of different kinds. */
static bool pfn_map = true;
module_param(pfn_map, bool, 0444);
MODULE_PARM_DESC(pfn_map,
	"map arena pages as pfns with write-notify (Y, default) or page-backed, a diagnostic A/B mode with retention unenforced (N)");

/* Per-topic byte budget for messages held for late joiners; 0 restores volatile
 * behaviour. QoS depth bounds the count, this bounds the bytes, and the oldest
 * retained message is evicted when either is exceeded - otherwise a large depth
 * on a 3 MB topic would pin the whole arena. */
static unsigned int retain_mb = 32;
module_param(retain_mb, uint, 0644);
MODULE_PARM_DESC(retain_mb,
	"bytes (MB) of published payload retained per TRANSIENT_LOCAL topic (0 disables)");

/* How often a TRANSIENT_LOCAL guarantee was dropped because the publisher
 * rewrote a retained range in place. Nonzero is a real QoS violation. */
static unsigned int retain_broken_total;
module_param(retain_broken_total, uint, 0444);
MODULE_PARM_DESC(retain_broken_total,
	"times retention was dropped because the publisher rewrote a retained range");

/* Live arena pages, exported as arena_kb_total. Needed because the arena is a
 * VM_PFNMAP mapping: its PTEs are special and /proc/<pid>/smaps accounts them in
 * neither RSS nor PSS, so a benchmark comparing backends by PSS alone would
 * score the arena as free. Report this alongside participant PSS. */
static atomic_long_t g_arena_pages;   /* payload pages + metadata pages, live */

static int rose_arena_kb_get(char *buf, const struct kernel_param *kp)
{
	(void)kp;
	return sysfs_emit(buf, "%ld\n",
			  atomic_long_read(&g_arena_pages) << (PAGE_SHIFT - 10));
}

static const struct kernel_param_ops rose_arena_kb_ops = {
	.get = rose_arena_kb_get,
};

/* Derived from an atomic rather than being a plain counter: pages are allocated
 * from the fault path, which runs concurrently in every mapping process, and an
 * unsynchronised `unsigned long +=` there both loses updates and drifts. */
module_param_cb(arena_kb_total, &rose_arena_kb_ops, NULL, 0444);
MODULE_PARM_DESC(arena_kb_total,
	"kernel memory actually allocated to node arenas (KiB) - not visible in process PSS");

static unsigned int retain_refused_total;
module_param(retain_refused_total, uint, 0444);
MODULE_PARM_DESC(retain_refused_total,
	"retentions refused because a payload is already retained by too many messages");

static unsigned int retain_evicted_total;
module_param(retain_evicted_total, uint, 0444);
MODULE_PARM_DESC(retain_evicted_total,
	"retained messages released to stay within retain_mb");

/* Best-effort loss, counted. A subscriber that lags more than the ring depth
 * behind the head never sees the entries the ring overwrote; each such entry,
 * per lagging subscriber, is one message it will not receive. This is what
 * "RELIABLE is delivered best-effort" costs, made visible. */
static unsigned int lapped_total;
module_param(lapped_total, uint, 0444);
MODULE_PARM_DESC(lapped_total,
	"messages a lagging subscriber missed because the topic ring wrapped");

/* Lifetime accounting that used to leak when a process died (v1.4 and before):
 * a subscription that ended (unsubscribe or fd close) still counted in
 * unrecv_subs of every message it had not taken, and in ref_count of the ones
 * it held, so those slots stayed ZOMBIE for good; and an owner's fd close tore
 * the arena down regardless of who still referenced it. Both are settled now;
 * these say how often. */
static unsigned int settled_unrecv_total;
module_param(settled_unrecv_total, uint, 0444);
MODULE_PARM_DESC(settled_unrecv_total,
	"not-yet-taken references dropped because their subscription ended");
static unsigned int settled_ref_total;
module_param(settled_ref_total, uint, 0444);
MODULE_PARM_DESC(settled_ref_total,
	"in-take references dropped because their subscription ended");
static unsigned int orphan_nodes;
module_param(orphan_nodes, uint, 0444);
MODULE_PARM_DESC(orphan_nodes,
	"arenas whose owner closed while slots were still referenced, not yet torn down");
static unsigned int orphan_teardowns_total;
module_param(orphan_teardowns_total, uint, 0444);
MODULE_PARM_DESC(orphan_teardowns_total,
	"orphaned arenas torn down after their last reference went away");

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
		(void)dma_buf_end_cpu_access(im->dmabuf, DMA_FROM_DEVICE);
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

static void rose_slot_notify_free(struct rose_slot *s);
static void rose_huge_populate_work(struct work_struct *w);
static void rose_node_teardown_work(struct work_struct *w);
static void rose_sub_settle(struct rose_topic *t, struct rose_sub *sub);
static int rose_do_return(struct file *f, u32 src_node_id, u32 slot_id);
static struct io_uring_cmd *rose_uring_detach(struct rose_topic *t, struct rose_sub *sub);
static int rose_uring_deliver(struct rose_topic *t, struct io_uring_cmd **done, int max);
static void rose_uring_cancel_cmd(struct io_uring_cmd *cmd, unsigned int issue_flags);
static int rose_publish_frees(struct file *f, struct rose_p2_publish *p);

static void rose_free_node_arena(struct rose_node *n)
{
	u32 im, i;

	if (!n)
		return;
	/* A writer may still be reading these pages (a recorder's in-flight
	 * write of a slot this node published): wait for it to finish. */
	if (atomic_read(&n->io_inflight) &&
	    !wait_event_timeout(n->io_wq, atomic_read(&n->io_inflight) == 0, 30 * HZ))
		pr_warn("ROSE: node %d freed with %d writes still in flight\n",
			n->id, atomic_read(&n->io_inflight));
	/* Wake every SLOT_WATCH waiter first: the memory they were waiting on is
	 * about to be nobody's, which is what they asked to hear. */
	if (n->slots)
		for (i = 0; i < n->slot_cap; i++)
			rose_slot_notify_free(&n->slots[i]);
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
	if (n->hmap) {
		/* The worker takes only n->lock, so waiting for it here is safe. */
		cancel_work_sync(&n->huge_work);
		bitmap_free(n->hmap);
		n->hmap = NULL;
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
	if (n->pages) {
		struct rose_cma_run *run, *tmp;
		u32 pi;

		/* CMA runs go back whole; clear their indices so the per-page loop
		 * below does not __free_page() into the CMA bitmap's back. */
		list_for_each_entry_safe(run, tmp, &n->cma_runs, list) {
			unsigned long k;

			for (k = 0; k < run->nr && run->idx + k < n->page_cap; k++)
				n->pages[run->idx + k] = NULL;
			dma_free_pages(run->dev, run->size, run->page, run->handle,
				       DMA_BIDIRECTIONAL);
			put_device(run->dev);
			list_del(&run->list);
			kfree(run);
		}
		if (n->dma_dev) {
			put_device(n->dma_dev);
			n->dma_dev = NULL;
		}
		atomic_long_sub(atomic_read(&n->pages_live), &g_arena_pages);
		for (pi = 0; pi < n->page_cap; pi++) {
			if (n->pages[pi])
				__free_page(n->pages[pi]);
		}
		kvfree(n->pages);
		n->pages = NULL;
		n->page_cap = 0;
		atomic_set(&n->pages_live, 0);
	}
	if (n->meta_base) {
		atomic_long_sub(n->payload_off >> PAGE_SHIFT, &g_arena_pages);
		vfree(n->meta_base);
		n->meta_base = NULL;
	}
	n->lut = NULL;
	n->valid = false;
}

/* Allocate + initialize a node's arena, slot table, and page->slot LUT. */
/* Where the payload area of an arena starts. A function of the arena size, the
 * page size and the PMD size only, so two hosts that agree on those lay their
 * arenas out identically; the Vine profile carries the result so that they can
 * check instead of assume. */
static u64 rose_arena_payload_start(void)
{
	u64 max_pages, lut_bytes;

	/* LUT: one u32 per payload page (a u16 capped the arena at 256 MB, since
	 * a 257 MB arena has more pages than 16 bits of slot id). Sized for the
	 * whole region (slight over-estimate) to keep offset math simple. */
	max_pages = ROSE_ARENA_SIZE >> PAGE_SHIFT;
	lut_bytes = ALIGN(max_pages * sizeof(u32), PAGE_SIZE);
	/* PMD-aligned so a huge-zone chunk is PMD-aligned in every process: the
	 * band base is 4 GB-aligned and payload_size stays a whole number of
	 * chunks for an even arena_mb. Address space only. */
	return ALIGN(ROSE_P2_LUT_OFF + lut_bytes, PMD_SIZE);
}

static int rose_init_node_arena(struct rose_node *n)
{
	u64 payload_start;
	u32 i;

	n->shm_size = ROSE_ARENA_SIZE;

	payload_start = rose_arena_payload_start();
	if (payload_start >= n->shm_size)
		return -ENOMEM;

	/* Only the metadata prefix is allocated up front — the kernel dereferences
	 * the LUT directly, and it is a couple of hundred KB. */
	n->meta_base = vmalloc_user(payload_start);
	if (!n->meta_base)
		return -ENOMEM;
	atomic_long_add(payload_start >> PAGE_SHIFT, &g_arena_pages);

	n->payload_off  = payload_start;
	n->payload_size = n->shm_size - payload_start;

	n->lut       = (u32 *)((u8 *)n->meta_base + ROSE_P2_LUT_OFF);
	n->lut_pages = n->payload_size >> PAGE_SHIFT;
	for (i = 0; i < n->lut_pages; i++)
		n->lut[i] = ROSE_P2_SLOT_NONE;

	n->slot_cap = n->lut_pages;   /* worst case: one slot per page */
	n->slots = kvcalloc(n->slot_cap, sizeof(struct rose_slot), GFP_KERNEL);

	if (!n->slots) {
		vfree(n->meta_base);
		n->meta_base = NULL;
		atomic_long_sub(n->payload_off >> PAGE_SHIFT, &g_arena_pages);
		return -ENOMEM;
	}

	n->pmap = bitmap_zalloc(n->lut_pages, GFP_KERNEL);
	if (!n->pmap) {
		kvfree(n->slots);
		n->slots = NULL;
		vfree(n->meta_base);
		n->meta_base = NULL;
		atomic_long_sub(n->payload_off >> PAGE_SHIFT, &g_arena_pages);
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
		vfree(n->meta_base);
		n->meta_base = NULL;
		atomic_long_sub(n->payload_off >> PAGE_SHIFT, &g_arena_pages);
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
		vfree(n->meta_base);
		n->meta_base = NULL;
		atomic_long_sub(n->payload_off >> PAGE_SHIFT, &g_arena_pages);
		return -ENOMEM;
	}

	/* One page pointer per payload page, filled in on first touch. 512 KB of
	 * pointers for a 256 MB arena. */
	n->page_cap = n->lut_pages;
	/* The node struct is cleared on creation, so the run list is (re)initialised
	 * here, with the page table it describes, not once at module load. */
	INIT_LIST_HEAD(&n->cma_runs);
	n->pages = kvcalloc(n->page_cap, sizeof(*n->pages), GFP_KERNEL);
	if (!n->pages) {
		bitmap_free(n->imap);
		n->imap = NULL;
		kvfree(n->pgen);
		n->pgen = NULL;
		bitmap_free(n->pmap);
		n->pmap = NULL;
		kvfree(n->slots);
		n->slots = NULL;
		vfree(n->meta_base);
		n->meta_base = NULL;
		return -ENOMEM;
	}
	atomic_set(&n->pages_live, 0);

	n->qring = kvcalloc(ROSE_QUARANTINE_ENTRIES, sizeof(*n->qring), GFP_KERNEL);
	if (!n->qring) {
		kvfree(n->pages);
		n->pages = NULL;
		bitmap_free(n->imap);
		n->imap = NULL;
		kvfree(n->pgen);
		n->pgen = NULL;
		bitmap_free(n->pmap);
		n->pmap = NULL;
		kvfree(n->slots);
		n->slots = NULL;
		vfree(n->meta_base);
		n->meta_base = NULL;
		atomic_long_sub(n->payload_off >> PAGE_SHIFT, &g_arena_pages);
		return -ENOMEM;
	}
	n->q_head = n->q_tail = n->q_count = 0;
	n->q_bytes = 0;

	/* Huge zone at the top of the payload area (address space until the
	 * worker populates it). Needs payload_size to be whole chunks, i.e. an
	 * even arena_mb; otherwise there is no zone and everything is 4 KB. */
	n->huge_zone_start = n->lut_pages;
	n->huge_chunks = 0;
	n->hmap = NULL;
	n->large_allocs = 0;
	n->huge_nid = NUMA_NO_NODE;
	n->huge_work_queued = false;
	INIT_WORK(&n->huge_work, rose_huge_populate_work);
	if (huge_mb && !(n->payload_size % PMD_SIZE)) {
		u32 chunks = (u32)(((u64)huge_mb << 20) / PMD_SIZE);
		u32 max_chunks = (u32)(n->payload_size / PMD_SIZE) / 2;

		if (chunks > max_chunks)
			chunks = max_chunks;
		n->hmap = bitmap_zalloc(chunks, GFP_KERNEL);
		if (n->hmap) {
			n->huge_chunks = chunks;
			n->huge_zone_start = n->lut_pages - chunks * ROSE_HUGE_PAGES;
		}
	}

	n->alloc_hint = 0;
	for (i = 0; i < n->slot_cap; i++)
		n->slots[i].state = ROSE_S_FREE;

	return 0;
}

/* Payload page for an arena-relative page index, allocated on first touch.
 *
 * __GFP_ZERO is required: these pages go straight into a user mapping, so
 * handing out uninitialised kernel memory would leak whatever was there.
 * Lockless - two processes can fault the same page at once, so cmpxchg picks
 * the winner and the loser frees its spare. */
static struct page *rose_payload_page(struct rose_node *n, unsigned long pg)
{
	struct page *p, *old;

	if (!n->pages || pg >= n->page_cap)
		return NULL;

	p = READ_ONCE(n->pages[pg]);
	if (p)
		return p;

	p = alloc_page(GFP_KERNEL | __GFP_ZERO);
	if (!p)
		return NULL;

	old = cmpxchg(&n->pages[pg], NULL, p);
	if (old) {
		__free_page(p);        /* lost the race; the winner's page is fine */
		return old;
	}
	atomic_inc(&n->pages_live);
	atomic_long_inc(&g_arena_pages);
	return p;
}

/* Back [idx, idx+nr) with the largest contiguous runs available.
 *
 * split_page() makes this safe to mix with the lazy path: afterwards the 2^order
 * pages are independent order-0 pages, so the cmpxchg install and the teardown's
 * __free_page() keep working unchanged. Best-effort - a failed high-order
 * allocation drops to a smaller order, so pressure costs contiguity, never the
 * message. */
/* One run for the whole slot from the DMA allocator. Installed only if none of
 * the range is backed yet (the lazy path may have got there first, and a run
 * cannot be installed around its pages); on any failure the slot is left to the
 * lazy path, which costs contiguity, never the message. */
static void rose_populate_cma(struct rose_node *n, unsigned long idx,
			      unsigned long nr, struct device *dev)
{
	size_t size = (size_t)nr << PAGE_SHIFT;
	struct rose_cma_run *run;
	dma_addr_t handle;
	struct page *page;
	unsigned long k;

	if (!dev || idx + nr > n->page_cap)
		return;
	/* A recycled range is still the run it was given, and a range the lazy path
	 * has partly backed cannot take a run either: the install below cannot go
	 * around existing pages, so it would only allocate the run and free it
	 * again - a cma_alloc (page migration, RCU grace periods, milliseconds)
	 * paid on every allocation of that range, under the node lock, for
	 * nothing. That was the 2-9 ms stall a reader's take sat behind every
	 * ring cycle on the Pi (2026-10-02). Any backed page: leave the range as
	 * it is; the export path re-backs the exported sub-range when a device
	 * needs it contiguous. */
	for (k = 0; k < nr; k++)
		if (READ_ONCE(n->pages[idx + k]))
			return;
	run = kzalloc(sizeof(*run), GFP_KERNEL);
	if (!run)
		return;
	/* The DMA API picks pages the device can reach - below its mask, from the
	 * platform's CMA area when there is no IOMMU - and returns them as one run,
	 * zeroed. The mapping it also sets up is not used (the importer maps the
	 * dma-buf itself) and is torn down with the run. */
	page = dma_alloc_pages(dev, size, &handle, DMA_BIDIRECTIONAL,
			       GFP_KERNEL | __GFP_NOWARN);
	if (!page) {
		pr_warn_once("ROSE: dma_alloc_pages(%zu) for %s failed; is a CMA area configured?\n",
			     size, dev_name(dev));
		kfree(run);
		return;
	}
	for (k = 0; k < nr; k++) {
		if (cmpxchg(&n->pages[idx + k], NULL, page + k)) {
			while (k--) {
				WRITE_ONCE(n->pages[idx + k], NULL);
				atomic_dec(&n->pages_live);
				atomic_long_dec(&g_arena_pages);
			}
			dma_free_pages(dev, size, page, handle, DMA_BIDIRECTIONAL);
			kfree(run);
			return;
		}
		atomic_inc(&n->pages_live);
		atomic_long_inc(&g_arena_pages);
	}
	run->dev = get_device(dev);
	run->page = page;
	run->handle = handle;
	run->size = size;
	run->idx = idx;
	run->nr = nr;
	list_add(&run->list, &n->cma_runs);
}

static void rose_populate_contig(struct rose_node *n, unsigned long idx,
				 unsigned long nr)
{
	unsigned long pg = idx;

	if (!n->pages)
		return;

	/* A recycled slot. Arena pages stay installed for the node's lifetime, so a
	 * range this populated once is still one run and there is nothing to do.
	 * Without this every ALLOC of a capture loop paid a fresh high-order
	 * allocation plus a 4 MB zeroing, about a millisecond on a Raspberry Pi 4,
	 * for pages it then threw away because the range was already backed. */
	for (pg = idx; pg < idx + nr && pg < n->page_cap; pg++)
		if (!READ_ONCE(n->pages[pg]))
			break;
	if (pg >= idx + nr || pg >= n->page_cap)
		return;
	pg = idx;

	if (contig_cma) {
		rose_populate_cma(n, idx, nr, g_device);
		return;
	}

	while (pg < idx + nr) {
		unsigned long left = idx + nr - pg;
		unsigned int order = 0;
		struct page *run = NULL;
		unsigned long k;

		/* Smallest order that covers what is left, so a slot that is not a
		 * power of two (633 pages at 1080p raw10) still comes out as ONE run
		 * when contig_max_order allows: dma-contig wants a single chunk for
		 * the whole buffer, and two runs of 512 + 121 are as useless to it as
		 * 633 scattered pages. The pages past the slot are freed below. */
		while ((1UL << order) < left && order < contig_max_order)
			order++;

		for (;;) {
			/* NORETRY/NOWARN: this is an optimisation, and a noisy warning on
			 * a 2 MB allocation under fragmentation would read as an error. */
			gfp_t gfp = GFP_KERNEL | __GFP_ZERO | __GFP_NORETRY | __GFP_NOWARN;

			if (contig_dma)
				gfp |= GFP_DMA;
			run = alloc_pages(gfp, order);
			if (run || order == 0)
				break;
			order--;
		}
		if (!run)
			return;              /* leave the rest to the lazy path */
		if (order)
			split_page(run, order);

		for (k = 0; k < (1UL << order); k++) {
			struct page *old;

			if (pg + k >= n->page_cap || pg + k >= idx + nr) {
				/* Past the arena, or the rounded-up surplus past this
				 * slot: give it straight back. */
				__free_page(run + k);
				continue;
			}
			old = cmpxchg(&n->pages[pg + k], NULL, run + k);
			if (old) {
				/* Already backed: the lazy path won this index. Give the
				 * spare page back rather than leaking it. */
				__free_page(run + k);
				continue;
			}
			atomic_inc(&n->pages_live);
			atomic_long_inc(&g_arena_pages);
		}
		pg += (1UL << order);
	}
}

/* Populate the huge zone: one order-9 run per chunk, split into independent
 * pages so the existing install and teardown paths apply unchanged, installed
 * at the chunk's page indices and marked in hmap. Stops at the first failed
 * allocation; the next large allocation that has to fall back queues it again,
 * so fragmentation costs huge backing, never a message. */
static void rose_huge_populate_work(struct work_struct *w)
{
	struct rose_node *n = container_of(w, struct rose_node, huge_work);
	u32 c;

	for (c = 0; c < n->huge_chunks && n->pages; c++) {
		unsigned long base = n->huge_zone_start + (unsigned long)c * ROSE_HUGE_PAGES;
		struct page *run;
		unsigned long k;

		if (test_bit(c, n->hmap))
			continue;
		/* On the publisher's node: the lazy 4 KB path allocates in the
		 * faulting context and so lands local to the publisher, and the
		 * unbound worker must not quietly do worse. */
		run = alloc_pages_node(n->huge_nid,
				       GFP_KERNEL | __GFP_ZERO | __GFP_NORETRY | __GFP_NOWARN,
				       ROSE_HUGE_ORDER);
		if (!run)
			break;
		split_page(run, ROSE_HUGE_ORDER);
		for (k = 0; k < ROSE_HUGE_PAGES; k++) {
			struct page *old = cmpxchg(&n->pages[base + k], NULL, run + k);

			if (WARN_ON_ONCE(old)) {
				__free_page(run + k);
				continue;
			}
			atomic_inc(&n->pages_live);
			atomic_long_inc(&g_arena_pages);
		}
		mutex_lock(&n->lock);
		set_bit(c, n->hmap);
		huge_kb_total += PMD_SIZE >> 10;
		mutex_unlock(&n->lock);
	}
	mutex_lock(&n->lock);
	n->huge_work_queued = false;
	mutex_unlock(&n->lock);
}

/* Every chunk under [idx, idx+nr) populated? Caller holds n->lock. */
static bool rose_huge_populated(struct rose_node *n, unsigned long idx, unsigned long nr)
{
	unsigned long c = (idx - n->huge_zone_start) / ROSE_HUGE_PAGES;
	unsigned long end = c + nr / ROSE_HUGE_PAGES;

	for (; c < end; c++)
		if (c >= n->huge_chunks || !test_bit(c, n->hmap))
			return false;
	return true;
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
	if (!n->qring || !quarantine_mb || n->mirror) {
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
	for (i = ROSE_LOCAL_LO; i < ROSE_LOCAL_HI; i++) {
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
	atomic_set(&n->io_inflight, 0);
	init_waitqueue_head(&n->io_wq);
	n->valid = true;
	n->id    = id;
	n->pid   = current->pid;
	n->owner = f;
	INIT_WORK(&n->teardown_work, rose_node_teardown_work);
	info.name[ROSE_NODE_NAME_MAX - 1] = '\0';
	strscpy(n->name, info.name, ROSE_NODE_NAME_MAX);

	/* No arena here: every rmw node reaches this ioctl whether or not any of
	 * its topics is routed to ROSE, and the heap hook pins one band per
	 * process, so most of those arenas could never be used. Allocation happens
	 * on first use instead - see rose_ensure_node_arena(). */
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

/* Only the fd that created the node may destroy it: the node's arena is what
 * every reader of its messages maps, so an unrelated fd tearing it down would
 * pull pages out from under them. */
static int rose_destroy_node(struct file *f, int node_id)
{
	struct rose_node *n;
	int ret = 0;

	if (node_id < 0 || node_id >= MAX_NODES)
		return -EINVAL;
	mutex_lock(&g_nodes_lock);
	n = &g_nodes[node_id];
	if (!n->valid)
		ret = -ENODEV;
	else if (n->owner != f)
		ret = -EPERM;
	else
		rose_free_node_arena(n);
	mutex_unlock(&g_nodes_lock);
	return ret;
}

/* Allocate a node's arena if it has none yet. Idempotent; call before touching
 * n->pmap / n->slots / n->meta_base. Takes g_nodes_lock and may sleep, so the
 * caller must not hold n->lock. */
static int rose_ensure_node_arena(struct rose_node *n)
{
	int ret = 0;

	if (!n)
		return -ENODEV;
	if (n->meta_base)         /* fast path: already there */
		return 0;

	mutex_lock(&g_nodes_lock);
	if (!n->valid) {
		mutex_unlock(&g_nodes_lock);
		return -ENODEV;
	}
	if (!n->meta_base) {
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
						  u64 layout_hash,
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
		t->layout_hash = layout_hash;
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

/* Type identity of a topic label. The first endpoint that names a type or a
 * layout hash fixes it; a later endpoint must match or is refused, so two
 * message types never share a ring. Empty / zero means unknown (raw ioctl
 * tools) and is accepted, and a known value fills an unknown one in. Caller
 * holds g_topics_lock. On a clash the topic's identity is written into *info
 * so the caller can report what it collided with. */
static bool rose_topic_type_clash(struct rose_topic *t, struct rose_topic_info *info)
{
	if (info->type_name[0] && t->type_name[0] &&
	    strcmp(info->type_name, t->type_name) != 0)
		goto clash;
	if (info->layout_hash && t->layout_hash &&
	    info->layout_hash != t->layout_hash)
		goto clash;
	if (info->type_name[0] && !t->type_name[0])
		strscpy(t->type_name, info->type_name, ROSE_MAX_TYPE_NAME);
	if (info->layout_hash && !t->layout_hash)
		t->layout_hash = info->layout_hash;
	return false;
clash:
	pr_warn("ROSE: type clash on topic %s: has %s/%016llx, endpoint offers %s/%016llx\n",
		t->name, t->type_name, (unsigned long long)t->layout_hash,
		info->type_name, (unsigned long long)info->layout_hash);
	strscpy(info->type_name, t->type_name, ROSE_MAX_TYPE_NAME);
	info->layout_hash = t->layout_hash;
	return true;
}

/* CREATE_TOPIC: find-or-create a topic label. There is no per-topic arena or
 * layout; the topic just needs to exist with a QoS-sized publish ring. */
static int rose_do_create_topic(struct file *f, struct rose_topic_info *ip)
{
	struct rose_topic *t;
	int i;

	ip->topic_name[ROSE_TOPIC_NAME_MAX - 1] = '\0';
	ip->type_name[ROSE_MAX_TYPE_NAME - 1] = '\0';

	mutex_lock(&g_topics_lock);
	t = rose_find_topic_locked(ip->topic_name);
	if (!t) {
		t = rose_alloc_topic_locked(ip->topic_name, ip->type_name,
					    ip->layout_hash, &ip->qos);
		if (!t) {
			mutex_unlock(&g_topics_lock);
			return -ENOMEM;
		}
		pr_info("ROSE: topic created [id=%d name=%s type=%s ring=%u durability=%u]\n",
			t->id, t->name, t->type_name, t->entry_cap, t->qos.durability);
	} else if (rose_topic_type_clash(t, ip)) {
		mutex_unlock(&g_topics_lock);
		return -EPROTO;
	} else {
		/* Retention is a publisher-side promise, so a publisher declaring
		 * TRANSIENT_LOCAL upgrades a topic label that was created volatile
		 * (subscriber-first, or by an earlier volatile publisher). Never
		 * downgrades: an existing promise is not one caller's to withdraw. */
		if (ip->qos.durability == ROSE_DURABILITY_TRANSIENT_LOCAL)
			t->qos.durability = ROSE_DURABILITY_TRANSIENT_LOCAL;
		pr_info("ROSE: topic found [id=%d name=%s]\n", t->id, t->name);
	}
	ip->topic_id = t->id;
	/* Actual durability in force, which rmw reports to rclcpp verbatim. */
	ip->qos.durability = t->qos.durability;
	/* Report the ring size actually in force. On the find path this is the
	 * first creator's clamped depth, not this caller's request — that is
	 * what "actual QoS" means, and rmw reports it to rclcpp verbatim.
	 * Leaving it 0 makes rclcpp reject KEEP_LAST(0) endpoints. */
	ip->ring_depth = t->entry_cap;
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

	return 0;
}

/* The ioctl: -EPROTO still hands the caller the type the topic has. */
static int rose_create_topic(struct file *f, struct rose_topic_info __user *uinfo)
{
	struct rose_topic_info info;
	int ret;

	if (copy_from_user(&info, uinfo, sizeof(info)))
		return -EFAULT;
	ret = rose_do_create_topic(f, &info);
	if (ret && ret != -EPROTO)
		return ret;
	if (!ret)
		rose_vine_local_change(true);
	if (copy_to_user(uinfo, &info, sizeof(info)))
		return -EFAULT;
	return ret;
}

/* SUBSCRIBE: register a subscriber (with its eventfd) on a topic. Creates the
 * topic label if it does not exist yet (subscriber-first). */
static int rose_do_subscribe(struct file *f, struct rose_topic_info *ip)
{
	struct rose_topic *t;
	struct eventfd_ctx *efd = NULL;
	int i, sub_slot = -1;

	ip->topic_name[ROSE_TOPIC_NAME_MAX - 1] = '\0';
	ip->type_name[ROSE_MAX_TYPE_NAME - 1] = '\0';

	mutex_lock(&g_topics_lock);
	t = rose_find_topic_locked(ip->topic_name);
	if (!t) {
		t = rose_alloc_topic_locked(ip->topic_name, ip->type_name,
					    ip->layout_hash, &ip->qos);
		if (!t) {
			mutex_unlock(&g_topics_lock);
			return -ENOMEM;
		}
	} else if (rose_topic_type_clash(t, ip)) {
		mutex_unlock(&g_topics_lock);
		return -EPROTO;
	}
	mutex_unlock(&g_topics_lock);

	if (ip->eventfd >= 0) {
		efd = eventfd_ctx_fdget(ip->eventfd);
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
	t->subs[sub_slot].sub_node_id = ip->node_id;
	t->subs[sub_slot].tail        = t->head;   /* start at current head */
	t->subs[sub_slot].since       = t->head;   /* unrecv_subs counts it from here */
	t->subs[sub_slot].held_n      = 0;
	t->subs[sub_slot].klink       = NULL;
	/* TRANSIENT_LOCAL reader on a TRANSIENT_LOCAL topic: a late joiner is
	 * entitled to the retained history, so start behind head instead of at it.
	 * Nothing else is needed — the retained entries are ordinary ring entries
	 * whose slots are pinned, so the existing take path delivers them, and it
	 * delivers them zero-copy. */
	if (ip->qos.durability == ROSE_DURABILITY_TRANSIENT_LOCAL &&
	    rose_topic_retains(t) && t->retain_count)
		t->subs[sub_slot].tail =
			t->head - min_t(u32, t->head, t->retain_count);
	t->subs[sub_slot].efd         = efd;
	t->subs[sub_slot].efd_fd      = efd ? ip->eventfd : -1;
	t->subs[sub_slot].owner       = f;
	t->sub_count++;
	mutex_unlock(&t->lock);

	ip->topic_id   = t->id;
	ip->sub_id     = sub_slot;
	ip->ring_depth = t->entry_cap;   /* see rose_create_topic */
	ip->qos.durability = t->qos.durability;

	/* A late joiner starts with messages already pending, and the only thing
	 * that ever wakes a subscriber is a publish. Nudge its own eventfd so the
	 * executor comes to collect the retained history instead of waiting for
	 * traffic that may never come — a TRANSIENT_LOCAL publisher that has gone
	 * quiet is exactly the case retention exists for. */
	if (efd && t->subs[sub_slot].tail < t->head)
		rose_eventfd_signal(efd);

	pr_info("ROSE: subscribed [topic=%d name=%s sub_id=%d req_dur=%u topic_dur=%u retained=%u tail=%u head=%u]\n",
		t->id, t->name, sub_slot, ip->qos.durability,
		t->qos.durability, t->retain_count, t->subs[sub_slot].tail,
		t->head);
	return 0;
}

/* The ioctl: -EPROTO still hands the caller the type the topic has. */
static int rose_subscribe(struct file *f, struct rose_topic_info __user *uinfo)
{
	struct rose_topic_info info;
	int ret;

	if (copy_from_user(&info, uinfo, sizeof(info)))
		return -EFAULT;
	ret = rose_do_subscribe(f, &info);
	if (ret && ret != -EPROTO)
		return ret;
	if (!ret)
		rose_vine_local_change(false);
	if (copy_to_user(uinfo, &info, sizeof(info)))
		return -EFAULT;
	return ret;
}

static int rose_do_unsubscribe(struct file *f, int topic_id, int sub_id)
{
	struct rose_topic *t;
	struct io_uring_cmd *ucmd = NULL;
	int ret = 0;

	if (topic_id < 0 || topic_id >= MAX_TOPICS)
		return -EINVAL;

	if (sub_id < 0 || sub_id >= ROSE_MAX_SUBS)
		return -EINVAL;

	t = &g_topics[topic_id];
	mutex_lock(&t->lock);
	if (!t->subs[sub_id].valid) {
		ret = -ENODEV;
	} else if (t->subs[sub_id].owner != f) {
		/* Same rule as TAKE: a subscription belongs to the fd that made it. */
		ret = -EPERM;
	} else {
		ucmd = rose_uring_detach(t, &t->subs[sub_id]);
		rose_sub_settle(t, &t->subs[sub_id]);
		if (t->subs[sub_id].efd) {
			rose_vine_efd_gone(t->subs[sub_id].efd);
			eventfd_ctx_put(t->subs[sub_id].efd);
		}
		t->subs[sub_id].valid = false;
		t->subs[sub_id].efd = NULL;
		t->subs[sub_id].klink = NULL;
		t->sub_count--;
	}
	mutex_unlock(&t->lock);
	/* Outside the topic lock: completing takes the ring's lock, which the
	 * issue path holds while it takes ours. */
	if (ucmd)
		rose_uring_cancel_cmd(ucmd, IO_URING_F_UNLOCKED);
	return ret;
}

static int rose_unsubscribe(struct file *f, struct rose_topic_info __user *uinfo)
{
	struct rose_topic_info info;

	if (copy_from_user(&info, uinfo, sizeof(info)))
		return -EFAULT;
	return rose_do_unsubscribe(f, info.topic_id, info.sub_id);
}

/* ═════════════════════════════════════════════════════════════
 * Data plane: alloc / publish / take / return / free
 * ═════════════════════════════════════════════════════════════ */

static void rose_try_reclaim(struct rose_node *n, u32 slot_id);
/* Defined with FREE_SLOT; publish calls it for ROSE_P2_PUB_RELEASE. */
static void rose_slot_release_owner(struct rose_node *n, struct rose_slot *s);

/* Stamp the page->slot LUT for [payload_off, payload_off+size) with slot_id. */
static void rose_lut_stamp(struct rose_node *n, u64 payload_off, u64 size,
			   u32 slot_id)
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

/* Resolve a band-relative offset from userspace to an arena offset.
 *
 * The generation is validated, not merely stripped: a free() carrying a stale
 * address would otherwise resolve to whatever slot occupies that page now and
 * release it, letting a late free in one process reclaim another's live message.
 * Returns false for anything that is not a live payload address, which callers
 * treat as "nothing of ours here". */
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

/* payload_off -> slot id via the page LUT, or ROSE_P2_SLOT_NONE. Imports
 * resolve through the import table instead. Caller holds n->lock. */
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
 * TRANSIENT_LOCAL retention
 *
 * Retention is a pin, not a copy: a published message already sits in
 * kernel-owned pages at a fixed address, so holding it for a late joiner only
 * means refusing to reclaim those pages.
 *
 * A pin cannot stop the publisher from rewriting the range, and copy-on-write
 * cannot help: an arena payload is self-referential (the vector and string
 * internals hold absolute addresses into their own range), so a vaddr carries
 * exactly one valid content per address space. A fresh physical page would cut
 * readers off from later messages; a different vaddr would invalidate every
 * internal pointer.
 *
 * So the virtual range is never reused while retained, and an in-place rewrite
 * is detected rather than tolerated: the range is write-protected in the
 * publisher's mapping, and rose_pfn_mkwrite() drops the retention and counts
 * it in retain_broken_total. A late joiner gets fewer messages, never wrong ones.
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
 * later in-place rewrite traps into mkwrite instead of corrupting a snapshot.
 *
 * mm is the publisher's mapping: current->mm from the publish syscall, or the
 * mapping a fenced publish saved for its worker. Zapping PTEs suffices: rose_vm_ops sets .pfn_mkwrite, so
 * vma_wants_writenotify() is true and the re-fault installs a read-only PTE.
 *
 * Takes mmap_lock, so no node or topic lock may be held - rose_pfn_mkwrite()
 * takes the node lock under mmap_lock, and that one direction is what avoids
 * the deadlock. */
static void rose_retain_wrprotect(struct mm_struct *mm, struct rose_node *n,
				  u64 virt_off, u64 size)
{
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
 * Asked positively rather than by looking for damage: once retention breaks the
 * pins are gone, so the publisher's free() can recycle the slot and reset the
 * flag while the entry still names it. Only consulted for retained entries. */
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

static int rose_alloc_one(struct file *f, struct rose_p2_alloc *ap)
{
	struct rose_p2_alloc a = *ap;
	struct rose_node *n = NULL;
	unsigned long idx, nr, limit;
	u32 sid;
	int i;
	bool huge = false;

	if (a.size == 0)
		return -EINVAL;

	n = rose_get_owned_node(f, a.node_id);
	if (!n)
		return -ENODEV;
	if (n->mirror)
		return -EPERM;   /* addresses in a mirror are the sender's to choose */

	/* The arena is allocated on first use (rose_ensure_node_arena has four
	 * callers: ALLOC, EXPORT/IMPORT_DMABUF, MAP_NODE); without it pmap is
	 * NULL. Must run before taking n->lock - arena allocation sleeps. */
	if (rose_ensure_node_arena(n))
		return -ENOMEM;

	mutex_lock(&n->lock);

	/* Page-bitmap allocation, first-fit by default (next-fit behind
	 * alloc_nextfit). First-fit reuses the lowest free range, so a steady
	 * publisher cycles through one working set - depth x message size - and
	 * stops faulting once it is mapped. Next-fit's forward-only hint instead
	 * walks the whole arena and first-touches every page, which dominates tail
	 * latency. The grace window it provides as a side effect is the
	 * quarantine's job. */
	nr  = ALIGN(a.size, PAGE_SIZE) >> PAGE_SHIFT;
	idx = n->lut_pages;

	/* Large and repeated: the huge zone first. Chunk-granular and chunk-
	 * aligned, and only over chunks the worker has populated, so the publish
	 * path never does a high-order allocation itself. The first huge_after
	 * large allocations go to 4 KB pages and queue the population.
	 *
	 * Not for a node that exports to a device (n->dma_dev): the device decides
	 * the layout of its slots (rose_populate_cma below), and a zone chunk is
	 * ordinary GFP_KERNEL memory that neither that populate nor the attach-
	 * time re-backing will replace. On the Pi a unicam ring's fifth slot came
	 * from the zone, outside the device's 1 GB window, and the capture died
	 * in swiotlb. The zone only ever paid off where the CPU fills the slot,
	 * which a device-written slot is not. */
	if (n->huge_chunks && !n->dma_dev && a.size >= ((u64)huge_min_kb << 10)) {
		n->large_allocs++;
		if (n->large_allocs >= huge_after) {
			unsigned long hnr = ALIGN(a.size, PMD_SIZE) >> PAGE_SHIFT;
			unsigned long hidx = bitmap_find_next_zero_area(
				n->pmap, n->lut_pages, n->huge_zone_start, hnr,
				ROSE_HUGE_PAGES - 1);

			if (hidx < n->lut_pages && rose_huge_populated(n, hidx, hnr)) {
				idx = hidx;
				nr = hnr;
				a.size = ALIGN(a.size, PMD_SIZE);
				huge = true;
				huge_slots_total++;
			} else {
				huge_fallback_total++;
				if (!n->huge_work_queued) {
					n->huge_work_queued = true;
					n->huge_nid = numa_node_id();   /* the publisher's node */
					queue_work(system_unbound_wq, &n->huge_work);
				}
			}
		}
	}

	/* The 4 KB zone ends where the huge zone begins. */
	limit = huge ? n->lut_pages : n->huge_zone_start;
	if (!huge)
		idx = bitmap_find_next_zero_area(n->pmap, limit,
						 alloc_nextfit ? n->alloc_hint : 0,
						 nr, 0);
	if (!huge && idx >= limit && alloc_nextfit && n->alloc_hint)
		idx = bitmap_find_next_zero_area(n->pmap, limit, 0, nr, 0);
	if (!huge && idx >= limit && n->q_count) {
		/* Out of free pages but some are only being held for grace. The
		 * quarantine is a best-effort window, never a reason to fail an
		 * allocation: give back what is needed and retry. Readers past the
		 * shortened window lose their grace, which is the documented
		 * degradation under pressure. */
		rose_quarantine_trim(n, (u64)nr << PAGE_SHIFT);
		idx = bitmap_find_next_zero_area(n->pmap, limit, 0, nr, 0);
		pr_warn_ratelimited(
			"ROSE: quarantine cut short by arena pressure [node=%d need=%lu pages held=%llu B]\n",
			n->id, nr, n->q_bytes);
	}
	if (idx >= limit) {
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
	 * generation becomes detectably stale from here.
	 *
	 * "Wrap" is only meaningful for next-fit, where alloc_hint moves forward and
	 * coming in below it means the arena was circled. First-fit has no such
	 * point - it returns to low addresses on nearly every allocation - so this
	 * never fires under the default allocator and stale_detect is inert there.
	 * n->pgen[] is already per page but is stamped with the node-wide
	 * generation; detecting reuse under first-fit needs per-page stamping, a
	 * page's own generation advancing each time it is handed out. Not
	 * implemented. */
	if (stale_detect && alloc_nextfit && idx + nr <= n->alloc_hint)
		n->gen = (n->gen + 1) % n->gen_max;

	bitmap_set(n->pmap, idx, nr);
	if (!huge)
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
	n->slots[sid].watch_efd   = NULL;
	n->slots[sid].is_import = false;

	rose_lut_stamp(n, n->slots[sid].payload_off, a.size, sid);

	/* Contiguous backing for slots large enough to be handed to a device. Done here
	 * rather than on fault because the point is the physical layout, and the lazy path
	 * allocates one page at a time by construction. A device learned at attach
	 * (n->dma_dev) says exactly what that layout must be; the module parameters are
	 * the fallback for a node that has not exported to a device yet. */
	if (n->dma_dev && a.size >= ((u64)n->dma_min_kb << 10))
		rose_populate_cma(n, idx, nr, n->dma_dev);
	else if (contig_kb && a.size >= ((u64)contig_kb << 10))
		rose_populate_contig(n, idx, nr);

	a.slot_id     = sid;
	/* Userspace works in band-relative addresses (node_base + payload_off), so
	 * it gets the generation-encoded offset and needs no change. */
	a.payload_off = n->slots[sid].virt_off;
	mutex_unlock(&n->lock);

	*ap = a;
	return 0;
}

static int rose_alloc_slot(struct file *f, struct rose_p2_alloc __user *uarg)
{
	struct rose_p2_alloc a;
	int ret;

	if (copy_from_user(&a, uarg, sizeof(a)))
		return -EFAULT;
	ret = rose_alloc_one(f, &a);
	if (ret)
		return ret;
	if (copy_to_user(uarg, &a, sizeof(a)))
		return -EFAULT;
	return 0;
}

/* ALLOC_SLOTS_P2: the same allocation, count times. One syscall per batch is
 * the whole point; the per-slot work (bitmap, LUT, device populate) is what it
 * was, so a batch of eight costs eight allocations and one round trip. */
static int rose_alloc_slots(struct file *f, struct rose_p2_alloc_batch __user *uarg)
{
	struct rose_p2_alloc_batch b;
	struct rose_p2_alloc a;
	u32 want, got = 0;
	int ret = 0;

	if (copy_from_user(&b, uarg, sizeof(b)))
		return -EFAULT;
	want = b.count;
	if (!want || want > ROSE_P2_ALLOC_BATCH)
		return -EINVAL;
	while (got < want) {
		memset(&a, 0, sizeof(a));
		a.size = b.size;
		a.node_id = b.node_id;
		ret = rose_alloc_one(f, &a);
		if (ret)
			break;
		b.slot_id[got] = a.slot_id;
		b.payload_off[got] = a.payload_off;
		got++;
	}
	if (!got)
		return ret;
	b.count = got;
	if (copy_to_user(uarg, &b, sizeof(b)))
		return -EFAULT;
	return 0;
}

/* PUBLISH_P2: assign a topic to a BORROWED slot and register it in the topic's
 * global ring. No payload copy. Wakes all subscribers.
 *
 * Everything that can fail is checked before anything is mutated, so a failed
 * publish leaves no ring entry and no pins. If the ring is about to overwrite a
 * still-live entry, its unreceived-subscriber pins are settled first - this is
 * the last moment that entry's slot identity is known. */
static int rose_do_publish(struct file *f, struct rose_p2_publish *pp,
			   struct mm_struct *mm)
{
	struct rose_p2_publish p = *pp;
	u64 arena_off;
	struct rose_node *n = NULL;
	struct rose_topic *t;
	struct rose_slot *slot;
	struct rose_pubentry *e;
	u32 ref_sids[ROSE_P2_MAX_REFS];
	u32 seq;
	u64 vine_bytes = 0;     /* referenced slots, for the inline-send decision */
	/* Ranges to write-protect once the locks are down: the master plus every
	 * slot it references. */
	struct { u64 off, size; } retain_r[ROSE_P2_MAX_REFS + 1];
	int retain_n = 0;
	int i, live_subs = 0, ret = 0;
	struct rose_vine_link *vl[ROSE_VINE_INLINE_LINKS];
	int vsub[ROSE_VINE_INLINE_LINKS], vn = 0;
 
	if (p.topic_id >= MAX_TOPICS)
		return -EINVAL;
	if (p.ref_count > ROSE_P2_MAX_REFS)
		return -EINVAL;
	if (p.flags & ~(u32)(ROSE_P2_PUB_RELEASE | ROSE_P2_PUB_RELEASE_REFS))
		return -EINVAL;      /* unknown flag: fail rather than ignore */
 
	n = rose_get_owned_node(f, p.node_id);
	if (!n)
		return -ENODEV;
	struct io_uring_cmd *udone[ROSE_MAX_SUBS];
	int udone_n = 0;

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
		lapped_total += lapped;
 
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
		/* a referenced payload belongs to the topic too: WRITE_SLOT /
		 * URING_WRITE admit a subscriber of the slot's topic, and a
		 * message's data vector is such a referenced slot */
		n->slots[ref_sids[i]].topic_id = p.topic_id;
		slot->ref_slots[slot->ref_cnt++] = ref_sids[i];
		vine_bytes += n->slots[ref_sids[i]].size;
		pr_debug("ROSE: pin [master=%u ref=%u unrecv=%u]\n",
			 p.slot_id, ref_sids[i],
			 n->slots[ref_sids[i]].unrecv_subs);
	}
 
	e->valid    = true;
	e->node_id  = n->id;
	e->slot_id  = p.slot_id;
	/* virt_off, not payload_off: readers must be handed the same
	 * generation-encoded address alloc gave the publisher, or the fault handler
	 * sees a generation that does not match the page and refuses the read.
	 * Identical to payload_off while stale_detect is off. */
	e->vaddr    = ROSE_NODE_BASE_VADDR(n->id) + slot->virt_off;
	e->msg_size = p.msg_size;
	e->seq      = seq;
	e->retained = false;

	/* TRANSIENT_LOCAL: pin the message so a subscriber that has not joined yet
	 * can still be handed these exact bytes. No copy - the pin only withholds
	 * the pages from reclaim. */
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
	/* Same for the referenced slots: they carry this message's subscriber pins
	 * now, so releasing ownership makes them ZOMBIE until the last reader is
	 * done, exactly as a later FREE_SLOT would. */
	if (p.flags & ROSE_P2_PUB_RELEASE_REFS)
		for (i = 0; i < (int)slot->ref_cnt; i++)
			if (n->slots[slot->ref_slots[i]].state == ROSE_S_BORROWED)
				rose_slot_release_owner(n, &n->slots[slot->ref_slots[i]]);

	mutex_unlock(&n->lock);

	/* Budget enforcement needs head already advanced, so the entry just
	 * committed counts as the newest and is never the one evicted. */
	if (retain_n)
		rose_retain_trim(t);

	/* Readers waiting in the kernel (ROSE_URING_TAKE) get the message now;
	 * the rest are woken through their eventfds. */
	udone_n = rose_uring_deliver(t, udone, ROSE_MAX_SUBS);
	for (i = 0; i < ROSE_MAX_SUBS; i++) {
		if (t->subs[i].valid && t->subs[i].efd && !t->subs[i].ucmd)
			rose_eventfd_signal(t->subs[i].efd);
		if (t->subs[i].valid && t->subs[i].klink) {
			/* A small message leaves from here, in the publisher's
			 * context, when the link is free; otherwise its thread
			 * is woken. Small counts what will be sent: the message
			 * and the slots it points into (a point cloud is a few
			 * hundred bytes with megabytes behind a pointer). Grabbed under the topic lock, which is what
			 * keeps the link alive until it is let go below. */
			if (vn < ROSE_VINE_INLINE_LINKS &&
			    rose_vine_tx_grab(t->subs[i].klink, p.msg_size + vine_bytes)) {
				vl[vn] = t->subs[i].klink;
				vsub[vn++] = i;
			} else {
				rose_vine_kick(t->subs[i].klink);
			}
		}
	}

	mutex_unlock(&t->lock);
	for (i = 0; i < vn; i++)
		rose_vine_tx_inline(vl[i], t->id, vsub[i]);

	/* Completions take the ring's lock, so they wait for ours to be dropped. */
	for (i = 0; i < udone_n; i++)
		io_uring_cmd_done(udone[i], 0, 0, IO_URING_F_UNLOCKED);

	/* Both locks are down, so it is safe to take mmap_lock. Revoking write
	 * access here is what turns retention from a hope into a checkable
	 * property: from now on the publisher cannot touch these bytes without
	 * the kernel finding out. */
	for (i = 0; i < retain_n; i++)
		rose_retain_wrprotect(mm, n, retain_r[i].off, retain_r[i].size);

	pp->seq = seq;
	return 0;
 
out_locked:
	mutex_unlock(&n->lock);
	mutex_unlock(&t->lock);
	return ret;
}

static int rose_publish(struct file *f, struct rose_p2_publish __user *uarg)
{
	struct rose_p2_publish p;
	int ret;

	if (copy_from_user(&p, uarg, sizeof(p)))
		return -EFAULT;
	ret = rose_publish_frees(f, &p);
	if (ret)
		return ret;
	ret = rose_do_publish(f, &p, current->mm);
	if (ret)
		return ret;
	if (copy_to_user(uarg, &p, sizeof(p)))
		return -EFAULT;
	return 0;
}

/* ── PUBLISH_FENCED ──
 *
 * A publish that waits for a dma_fence. The request is validated in the
 * caller's context, then a worker waits on the fence and runs the ordinary
 * publish with the caller's fd (for the ownership checks and the PUB_RELEASE
 * accounting) and mm (for retention write-protect). The worker blocks on the
 * fence rather than using a fence callback: callbacks run in atomic context and
 * publish takes mutexes, and blocking gives the timeout for free. One unbound
 * workqueue, so a slow device stalls only its own publish. */
struct rose_fenced_pub {
	struct work_struct work;
	struct dma_fence *fence;
	struct file *f;          /* publisher's fd, held until the publish is done */
	struct mm_struct *mm;    /* publisher's mapping, held likewise */
	struct rose_p2_publish p;
	u32 timeout_ms;
};

static struct workqueue_struct *rose_fence_wq;

/* The fence failed or the publish did: drop the slot as the caller asked
 * (PUB_RELEASE), so a dropped frame is not also a leaked slot. */
static void rose_fenced_abort(struct file *f, struct rose_p2_publish *p)
{
	struct rose_node *n = rose_get_owned_node(f, p->node_id);

	if (!n || !(p->flags & ROSE_P2_PUB_RELEASE))
		return;
	mutex_lock(&n->lock);
	if (p->slot_id < n->slot_cap &&
	    n->slots[p->slot_id].state == ROSE_S_BORROWED)
		rose_slot_release_owner(n, &n->slots[p->slot_id]);
	mutex_unlock(&n->lock);
}

static void rose_fenced_work(struct work_struct *w)
{
	struct rose_fenced_pub *fp = container_of(w, struct rose_fenced_pub, work);
	long left;
	int ret;

	left = dma_fence_wait_timeout(fp->fence, false,
				      msecs_to_jiffies(fp->timeout_ms));
	if (left <= 0 || dma_fence_get_status(fp->fence) < 0) {
		pr_warn_ratelimited("ROSE: fenced publish dropped [topic=%u node=%u slot=%u: %s]\n",
				    fp->p.topic_id, fp->p.node_id, fp->p.slot_id,
				    left == 0 ? "fence timeout" :
				    left < 0 ? "fence wait failed" : "fence signalled an error");
		rose_fenced_abort(fp->f, &fp->p);
	} else {
		ret = rose_do_publish(fp->f, &fp->p, fp->mm);
		if (ret) {
			pr_warn_ratelimited("ROSE: fenced publish failed [topic=%u node=%u slot=%u err=%d]\n",
					    fp->p.topic_id, fp->p.node_id, fp->p.slot_id, ret);
			rose_fenced_abort(fp->f, &fp->p);
		}
	}
	dma_fence_put(fp->fence);
	mmput(fp->mm);
	fput(fp->f);
	kfree(fp);
}

static int rose_publish_fenced(struct file *f,
			       struct rose_p2_publish_fenced __user *uarg)
{
	struct rose_p2_publish_fenced pf;
	struct dma_fence *fence;
	struct rose_fenced_pub *fp;
	struct rose_node *n;
	int ret;

	if (copy_from_user(&pf, uarg, sizeof(pf)))
		return -EFAULT;
	if (pf._pad)
		return -EINVAL;
	if (pf.pub.topic_id >= MAX_TOPICS || !g_topics[pf.pub.topic_id].valid)
		return -EINVAL;
	if (pf.pub.ref_count > ROSE_P2_MAX_REFS)
		return -EINVAL;
	if (pf.pub.flags & ~(u32)(ROSE_P2_PUB_RELEASE | ROSE_P2_PUB_RELEASE_REFS))
		return -EINVAL;
	n = rose_get_owned_node(f, pf.pub.node_id);
	if (!n)
		return -ENODEV;
	if (pf.pub.slot_id >= n->slot_cap)
		return -EINVAL;
	/* The frees are due now, not when the fence signals. */
	ret = rose_publish_frees(f, &pf.pub);
	if (ret)
		return ret;
	pf.pub.free_count = 0;
	mutex_lock(&n->lock);
	ret = n->slots[pf.pub.slot_id].state == ROSE_S_BORROWED ? 0 : -EINVAL;
	mutex_unlock(&n->lock);
	if (ret)
		return ret;

	fence = sync_file_get_fence(pf.fence_fd);
	if (!fence)
		return -EBADF;
	if (!pf.timeout_ms)
		pf.timeout_ms = 1000;

	if (dma_fence_is_signaled(fence)) {
		/* Nothing to wait for: publish now, in the caller's context. */
		ret = dma_fence_get_status(fence) < 0 ? -EIO : 0;
		dma_fence_put(fence);
		if (ret)
			return ret;
		ret = rose_do_publish(f, &pf.pub, current->mm);
		if (ret)
			return ret;
		pf.deferred = 0;
		return copy_to_user(uarg, &pf, sizeof(pf)) ? -EFAULT : 0;
	}

	fp = kzalloc(sizeof(*fp), GFP_KERNEL);
	if (!fp) {
		dma_fence_put(fence);
		return -ENOMEM;
	}
	INIT_WORK(&fp->work, rose_fenced_work);
	fp->fence = fence;
	fp->f = get_file(f);
	fp->mm = current->mm;
	mmget(fp->mm);
	fp->p = pf.pub;
	fp->timeout_ms = pf.timeout_ms;
	queue_work(rose_fence_wq, &fp->work);

	pf.pub.seq = 0;
	pf.deferred = 1;
	return copy_to_user(uarg, &pf, sizeof(pf)) ? -EFAULT : 0;
}
 
/* TAKE_P2: pull the next unread entry for a subscriber. Returns node/slot/vaddr
 * so userspace can map (if needed) and read. Bumps ref_count, drops unrecv_subs
 * on the master and every slot it pins. */
/* TAKE_DRAIN: the read() rmw issued before every take, done here instead. The
 * eventfd is the subscriber's own descriptor (registered at SUBSCRIBE); it is
 * read through the file so the semantics are the read()'s, and it is done under
 * the topic lock, where publish signals, so a signal is never lost between the
 * drain and the ring check. */
static void rose_sub_drain(struct rose_sub *sub)
{
	struct fd fd;
	struct eventfd_ctx *ctx;
	u64 v;
	loff_t pos = 0;

	if (!sub->efd || sub->efd_fd < 0)
		return;
	fd = fdget(sub->efd_fd);
	if (!fd.file)
		return;
	ctx = eventfd_ctx_fileget(fd.file);
	if (!IS_ERR(ctx)) {
		if (ctx == sub->efd)
			(void)kernel_read(fd.file, &v, sizeof(v), &pos);
		eventfd_ctx_put(ctx);
	}
	fdput(fd);
}

/* The read itself, with the entry at sub->tail known to be live: hand it to the
 * reader, pin the slot and everything it references. Caller holds t->lock. */
static void rose_take_locked(struct rose_topic *t, struct rose_sub *sub,
			     struct rose_p2_take *tk)
{
	struct rose_pubentry *e = &t->entries[sub->tail % t->entry_cap];
	struct rose_node *sn;

	sub->tail++;

	tk->src_node_id = e->node_id;
	tk->slot_id     = e->slot_id;
	tk->vaddr       = e->vaddr;
	tk->msg_size    = e->msg_size;
	tk->seq         = e->seq;
	tk->taken       = 1;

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
		if (sub->held_n < ROSE_SUB_HELD_MAX) {
			sub->held[sub->held_n].node_id = e->node_id;
			sub->held[sub->held_n].slot_id = e->slot_id;
			sub->held_n++;
		} else {
			pr_warn_once("ROSE: subscription holds more than %d messages; the extra are not released if it dies\n",
				     ROSE_SUB_HELD_MAX);
		}
	}

	/* Re-arm while more is waiting. A reader takes one message per wake and
	 * rmw used to zero the eventfd on take, so a backlog that formed once (a
	 * slow first frame at 100 Hz) left the reader one message behind for good
	 * - every take returned the entry before the one just published. The
	 * extra signal costs a wakeup only while a backlog exists, which is when
	 * it is needed; the rmw's eventfd is now a semaphore as well. */
	if (sub->tail < t->head && sub->efd && !sub->ucmd)
		rose_eventfd_signal(sub->efd);
}

/* Skip entries that no longer carry the bytes they were published with (see
 * rose_take) and say whether one is left to read. Caller holds t->lock. */
static bool rose_take_available(struct rose_topic *t, struct rose_sub *sub)
{
	struct rose_pubentry *e;

	if (t->head - sub->tail > t->entry_cap)
		sub->tail = t->head - t->entry_cap;
	while (sub->tail < t->head) {
		e = &t->entries[sub->tail % t->entry_cap];
		if (e->valid && !(e->retained && rose_entry_stale(e, t->id)))
			return true;
		sub->tail++;
	}
	return false;
}

/* ── io_uring: the asynchronous take ──
 *
 * ROSE_URING_TAKE is TAKE_P2 that waits in the kernel: if nothing is there the
 * command is parked on the subscription and the publish that delivers the next
 * message performs the take, writes the result into the caller's buffer (a page
 * pinned at issue, so this works from the publisher's context) and completes
 * the CQE. The reader's wait is then one io_uring_enter, and the wake is the
 * CQE's task work, not an eventfd signal and a poll return.
 *
 * Lock order: the issue path holds the ring's uring_lock and takes t->lock;
 * so nothing that holds t->lock may complete a command (which takes
 * uring_lock) - commands are detached under t->lock and completed after. */
static void rose_uring_finish(struct io_uring_cmd *cmd, const struct rose_p2_take *tk,
			      int res, unsigned int issue_flags)
{
	struct rose_uring_take *u = rose_cmd_pdu(cmd, struct rose_uring_take);
	void *k;

	if (tk) {
		k = kmap_local_page(u->page);
		memcpy(k + u->off, tk, sizeof(*tk));
		kunmap_local(k);
	}
	unpin_user_pages_dirty_lock(&u->page, 1, true);
	io_uring_cmd_done(cmd, res, 0, issue_flags);
}

/* Take the parked command off its subscription. Caller holds t->lock. */
static struct io_uring_cmd *rose_uring_detach(struct rose_topic *t, struct rose_sub *sub)
{
	struct io_uring_cmd *cmd = sub->ucmd;

	sub->ucmd = NULL;
	return cmd;
}

static void rose_uring_cancel_cmd(struct io_uring_cmd *cmd, unsigned int issue_flags)
{
	rose_uring_finish(cmd, NULL, -ECANCELED, issue_flags);
}

/* A message was just published on t (t->lock held, no node lock): perform the
 * takes parked on its subscriptions. Returns the commands to complete once the
 * caller has dropped t->lock. */
static int rose_uring_deliver(struct rose_topic *t, struct io_uring_cmd **done, int max)
{
	int i, n = 0;

	for (i = 0; i < ROSE_MAX_SUBS && n < max; i++) {
		struct rose_sub *sub = &t->subs[i];
		struct rose_uring_take *u;
		struct rose_p2_take tk;
		void *k;

		if (!sub->valid || !sub->ucmd)
			continue;
		if (!rose_take_available(t, sub))
			continue;
		u = rose_cmd_pdu(sub->ucmd, struct rose_uring_take);
		memset(&tk, 0, sizeof(tk));
		tk.topic_id = u->topic_id;
		tk.sub_id = u->sub_id;
		rose_take_locked(t, sub, &tk);
		k = kmap_local_page(u->page);
		memcpy(k + u->off, &tk, sizeof(tk));
		kunmap_local(k);
		done[n++] = rose_uring_detach(t, sub);
	}
	return n;
}

static int rose_uring_take(struct io_uring_cmd *cmd, unsigned int issue_flags)
{
	struct file *f = cmd->file;
	struct rose_uring_take *u = rose_cmd_pdu(cmd, struct rose_uring_take);
	struct rose_p2_take tk;
	struct rose_topic *t;
	struct rose_sub *sub;
	struct page *page;
	u64 uaddr;
	int ret;

	if (!(issue_flags & IO_URING_F_SQE128))
		return -EINVAL;
	memcpy(&tk, io_uring_sqe_cmd(cmd->sqe), sizeof(tk));
	uaddr = READ_ONCE(cmd->sqe->addr);
	if (!uaddr || (uaddr & ~PAGE_MASK) + sizeof(tk) > PAGE_SIZE)
		return -EINVAL;
	if (tk.flags & ~(u32)(ROSE_P2_TAKE_RETURN | ROSE_P2_TAKE_DRAIN))
		return -EINVAL;
	tk.ret_err = 0;
	if (tk.flags & ROSE_P2_TAKE_RETURN)
		tk.ret_err = rose_do_return(f, tk.ret_node_id, tk.ret_slot_id);
	if (tk.topic_id >= MAX_TOPICS)
		return -EINVAL;
	t = &g_topics[tk.topic_id];
	if (!t->valid)
		return -EINVAL;

	/* Pinned before the lock (it may sleep), released if not needed. */
	ret = pin_user_pages_fast(uaddr & PAGE_MASK, 1, FOLL_WRITE | FOLL_LONGTERM, &page);
	if (ret != 1)
		return ret < 0 ? ret : -EFAULT;

	mutex_lock(&t->lock);
	if (tk.sub_id >= ROSE_MAX_SUBS ||
	    !t->subs[tk.sub_id].valid || t->subs[tk.sub_id].owner != f) {
		ret = -ENODEV;
		goto out_unlock;
	}
	sub = &t->subs[tk.sub_id];
	if (sub->ucmd) {
		ret = -EBUSY;
		goto out_unlock;
	}
	if (tk.flags & ROSE_P2_TAKE_DRAIN)
		rose_sub_drain(sub);
	if (rose_take_available(t, sub)) {
		rose_take_locked(t, sub, &tk);
		mutex_unlock(&t->lock);
		unpin_user_pages(&page, 1);
		return copy_to_user((void __user *)(uintptr_t)uaddr, &tk, sizeof(tk)) ? -EFAULT : 0;
	}
	/* Nothing yet: park. */
	u->page = page;
	u->off = (u32)(uaddr & ~PAGE_MASK);
	u->topic_id = tk.topic_id;
	u->sub_id = tk.sub_id;
	sub->ucmd = cmd;
	io_uring_cmd_mark_cancelable(cmd, issue_flags);
	mutex_unlock(&t->lock);
	return -EIOCBQUEUED;

out_unlock:
	mutex_unlock(&t->lock);
	unpin_user_pages(&page, 1);
	return ret;
}

/* Ring or task exit: io_uring asks for the cancellation of what we parked. */
static void rose_uring_cancel(struct io_uring_cmd *cmd, unsigned int issue_flags)
{
	struct rose_uring_take *u = rose_cmd_pdu(cmd, struct rose_uring_take);
	struct rose_topic *t;
	struct io_uring_cmd *mine = NULL;

	if (u->topic_id < MAX_TOPICS) {
		t = &g_topics[u->topic_id];
		mutex_lock(&t->lock);
		if (u->sub_id < ROSE_MAX_SUBS && t->subs[u->sub_id].ucmd == cmd)
			mine = rose_uring_detach(t, &t->subs[u->sub_id]);
		mutex_unlock(&t->lock);
	}
	if (mine)
		rose_uring_cancel_cmd(mine, issue_flags);
}

/* ── io_uring: the asynchronous write ──
 *
 * WRITE_SLOT with the wait taken out: the bio vector is built as there, the
 * kiocb carries a completion instead of being synchronous, and the command is
 * completed from the kiocb's completion. The slot is pinned as a reader for the
 * duration (ref_count, as a take pins it), so the caller may return its loan
 * the moment the command is in flight; the pin is dropped when the device is
 * done with the pages. The private state hangs off the command's pdu. */
struct rose_uring_write {
	struct kiocb kiocb;
	struct work_struct work;
	struct io_uring_cmd *cmd;
	struct bio_vec *bv;
	struct rose_node *n;
	u32 sid;
	long ret;
};

/* The completion may run from the bio's end_io (interrupt context); the pin's
 * mutex and the command's completion need a thread, so finish in a work item. */
static void rose_uring_write_finish(struct work_struct *work)
{
	struct rose_uring_write *uw = container_of(work, struct rose_uring_write, work);
	struct rose_node *n = uw->n;

	fput(uw->kiocb.ki_filp);
	kvfree(uw->bv);
	mutex_lock(&n->lock);
	if (n->slots && uw->sid < n->slot_cap) {
		if (atomic_read(&n->slots[uw->sid].ref_count) > 0)
			atomic_dec(&n->slots[uw->sid].ref_count);
		rose_try_reclaim(n, uw->sid);
	}
	mutex_unlock(&n->lock);
	if (atomic_dec_and_test(&n->io_inflight))
		wake_up(&n->io_wq);
	io_uring_cmd_done(uw->cmd, uw->ret, 0, IO_URING_F_UNLOCKED);
	kfree(uw);
}

static void rose_uring_write_done(struct kiocb *kiocb, long ret)
{
	struct rose_uring_write *uw = container_of(kiocb, struct rose_uring_write, kiocb);

	uw->ret = ret;
	INIT_WORK(&uw->work, rose_uring_write_finish);
	queue_work(system_unbound_wq, &uw->work);
}

static int rose_uring_write(struct io_uring_cmd *cmd, unsigned int issue_flags)
{
	struct file *f = cmd->file;
	struct rose_p2_write w;
	struct rose_node *n;
	struct rose_slot *s;
	struct rose_uring_write *uw;
	struct iov_iter it;
	struct fd fd;
	u64 arena_off, off_in_payload;
	unsigned long first, nr, i;
	u32 node_id, sid, j;
	ssize_t ret;
	bool allowed = false;

	if (!(issue_flags & IO_URING_F_SQE128))
		return -EINVAL;
	memcpy(&w, io_uring_sqe_cmd(cmd->sqe), sizeof(w));
	if (w.flags || !w.len || w.len > (1ULL << 32) ||
	    w.vaddr < ROSE_SYSTEM_BASE || w.vaddr + w.len > ROSE_SYSTEM_END ||
	    w.vaddr + w.len < w.vaddr)
		return -EINVAL;
	node_id = ROSE_NODE_ID_OF_VADDR(w.vaddr);
	if (node_id >= MAX_NODES)
		return -EINVAL;
	n = &g_nodes[node_id];
	if (!n->valid || !n->pages)
		return -ENODEV;

	uw = kzalloc(sizeof(*uw), GFP_KERNEL);
	if (!uw)
		return -ENOMEM;

	mutex_lock(&n->lock);
	if (!rose_virt_to_arena_off(n, w.vaddr - ROSE_NODE_BASE_VADDR(node_id), &arena_off)) {
		ret = -EINVAL;
		goto out_unlock;
	}
	sid = rose_lut_lookup(n, arena_off);
	if (sid == ROSE_P2_SLOT_NONE || sid >= n->slot_cap) {
		ret = -EINVAL;
		goto out_unlock;
	}
	s = &n->slots[sid];
	off_in_payload = arena_off - s->payload_off;
	if (s->is_import || off_in_payload + w.len > s->size) {
		ret = s->is_import ? -EOPNOTSUPP : -EINVAL;
		goto out_unlock;
	}
	if (s->owner == f) {
		allowed = true;
	} else if (atomic_read(&s->ref_count) > 0 && s->topic_id >= 0 &&
		   s->topic_id < MAX_TOPICS) {
		struct rose_topic *t = &g_topics[s->topic_id];

		for (j = 0; j < ROSE_MAX_SUBS; j++)
			if (t->subs[j].valid && t->subs[j].owner == f) {
				allowed = true;
				break;
			}
	}
	if (!allowed) {
		ret = -EPERM;
		goto out_unlock;
	}
	first = (arena_off - n->payload_off) >> PAGE_SHIFT;
	nr = ((arena_off & ~PAGE_MASK) + w.len + PAGE_SIZE - 1) >> PAGE_SHIFT;
	uw->bv = kvmalloc_array(nr, sizeof(*uw->bv), GFP_KERNEL);
	if (!uw->bv) {
		ret = -ENOMEM;
		goto out_unlock;
	}
	{
		u64 left = w.len;
		unsigned int po = arena_off & ~PAGE_MASK;

		for (i = 0; i < nr; i++) {
			struct page *pg = READ_ONCE(n->pages[first + i]);
			unsigned int bytes = min_t(u64, left, PAGE_SIZE - po);

			if (!pg)
				pg = ZERO_PAGE(0);
			bvec_set_page(&uw->bv[i], pg, bytes, po);
			left -= bytes;
			po = 0;
		}
	}
	/* The pin for the I/O's duration. */
	atomic_inc(&s->ref_count);
	atomic_inc(&n->io_inflight);
	uw->n = n;
	uw->sid = sid;
	mutex_unlock(&n->lock);

	fd = fdget(w.fd);
	if (!fd.file || !(fd.file->f_mode & FMODE_WRITE)) {
		if (fd.file)
			fdput(fd);
		ret = -EBADF;
		goto out_unpin;
	}
	/* The kiocb outlives this call: it holds its own file reference. */
	uw->kiocb.ki_filp = get_file(fd.file);
	fdput(fd);
	uw->kiocb.ki_flags = iocb_flags(uw->kiocb.ki_filp);
	uw->kiocb.ki_pos = w.file_off;
	uw->kiocb.ki_ioprio = get_current_ioprio();
	uw->kiocb.ki_complete = rose_uring_write_done;
	uw->cmd = cmd;
	iov_iter_bvec(&it, ITER_SOURCE, uw->bv, nr, w.len);
	ret = vfs_iocb_iter_write(uw->kiocb.ki_filp, &uw->kiocb, &it);
	if (ret == -EIOCBQUEUED)
		return -EIOCBQUEUED;      /* rose_uring_write_done completes it */
	/* Completed (or failed) synchronously: finish it the same way. */
	rose_uring_write_done(&uw->kiocb, ret);
	return -EIOCBQUEUED;

out_unpin:
	mutex_lock(&n->lock);
	if (atomic_read(&s->ref_count) > 0)
		atomic_dec(&s->ref_count);
	rose_try_reclaim(n, sid);
	mutex_unlock(&n->lock);
	if (atomic_dec_and_test(&n->io_inflight))
		wake_up(&n->io_wq);
	kvfree(uw->bv);
	kfree(uw);
	return ret;
out_unlock:
	mutex_unlock(&n->lock);
	kfree(uw);
	return ret;
}

static int rose_uring_cmd(struct io_uring_cmd *cmd, unsigned int issue_flags)
{
	if (issue_flags & IO_URING_F_CANCEL) {
		rose_uring_cancel(cmd, issue_flags);
		return 0;
	}
	switch (cmd->cmd_op) {
	case ROSE_URING_TAKE:
		return rose_uring_take(cmd, issue_flags);
	case ROSE_URING_WRITE:
		return rose_uring_write(cmd, issue_flags);
	default:
		return -EOPNOTSUPP;
	}
}

static int rose_take(struct file *f, struct rose_p2_take __user *uarg)
{
	struct rose_p2_take tk;
	struct rose_topic *t;
	struct rose_sub *sub = NULL;

	if (copy_from_user(&tk, uarg, sizeof(tk)))
		return -EFAULT;
	if (tk.flags & ~(u32)(ROSE_P2_TAKE_RETURN | ROSE_P2_TAKE_DRAIN))
		return -EINVAL;
	/* The return of the previous message rides on this take. Done first and
	 * outside the topic lock, as RETURN_SLOT_P2 does it; its verdict is
	 * reported, not imposed on the take. */
	tk.ret_err = 0;
	if (tk.flags & ROSE_P2_TAKE_RETURN)
		tk.ret_err = rose_do_return(f, tk.ret_node_id, tk.ret_slot_id);
	if (tk.topic_id >= MAX_TOPICS)
		return -EINVAL;
	t = &g_topics[tk.topic_id];
	if (!t->valid)
		return -EINVAL;
	/* What another host sent and nobody has placed yet is placed here, by
	 * the reader the socket woke, instead of by a thread in between. */
	if (atomic_read(&g_vine_rx_hint))
		rose_vine_pump();
 
	mutex_lock(&t->lock);
 
	if (tk.sub_id >= ROSE_MAX_SUBS ||
	    !t->subs[tk.sub_id].valid || t->subs[tk.sub_id].owner != f) {
		mutex_unlock(&t->lock);
		return -ENODEV;
	}
	sub = &t->subs[tk.sub_id];

	if (tk.flags & ROSE_P2_TAKE_DRAIN)
		rose_sub_drain(sub);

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
	 * overwrite time, so this is a pure cursor move.
	 *
	 * Then skip entries that no longer carry the bytes they were published
	 * with. Only the retained path can produce them: a snapshot evicted to
	 * stay within retain_mb (valid cleared) or one the publisher rewrote in
	 * place (retain_broken). Delivering those would be worse than delivering
	 * fewer messages — it would be delivering wrong ones under a QoS
	 * guarantee. A volatile topic never enters the loop body more than once. */
	if (!rose_take_available(t, sub)) {
		mutex_unlock(&t->lock);
		tk.taken = 0;
		if (copy_to_user(uarg, &tk, sizeof(tk)))
			return -EFAULT;
		return 0;
	}

	rose_take_locked(t, sub, &tk);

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
	{
		/* Pages are allocated individually, so there is no contiguous kernel
		 * mapping of the payload area: poison per page. */
		unsigned long k;

		for (k = 0; k < nr; k++) {
			struct page *pp = n->pages ? n->pages[idx + k] : NULL;

			if (pp)
				memset(page_address(pp), 0x5A, PAGE_SIZE);
		}
	}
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
		rose_slot_notify_free(s);
		if (n->orphan)
			schedule_work(&n->teardown_work);
	}
}

/* RETURN_SLOT_P2: subscriber done with a taken slot. Drop ref_count; reclaim if
 * the slot was ZOMBIE and counts hit zero. */
static int rose_do_return(struct file *f, u32 src_node_id, u32 slot_id)
{
	struct rose_p2_return r = { .src_node_id = src_node_id, .slot_id = slot_id };
	struct rose_node *sn;
	struct rose_topic *t;
	int tid;
	u32 j;

	if (r.src_node_id >= MAX_NODES)
		return -EINVAL;
	sn = &g_nodes[r.src_node_id];
	if (!sn->valid || r.slot_id >= sn->slot_cap)
		return -EINVAL;

	/* A slot may be returned only by a subscriber of its topic. TAKE hands
	 * slots to subscriptions, so this is the fd check TAKE already makes,
	 * applied from the slot's side. Topic lock before node lock, and never
	 * both at once. */
	mutex_lock(&sn->lock);
	tid = sn->slots[r.slot_id].topic_id;
	mutex_unlock(&sn->lock);
	if (tid < 0 || tid >= MAX_TOPICS)
		return -EINVAL;
	t = &g_topics[tid];
	mutex_lock(&t->lock);
	for (j = 0; j < ROSE_MAX_SUBS; j++)
		if (t->subs[j].valid && t->subs[j].owner == f)
			break;
	if (j < ROSE_MAX_SUBS) {
		/* The fd may hold several subscriptions on the topic; the one that
		 * took this slot is whichever lists it. */
		u32 k, h;

		for (k = 0; k < ROSE_MAX_SUBS; k++) {
			struct rose_sub *sb = &t->subs[k];

			if (!sb->valid || sb->owner != f)
				continue;
			for (h = 0; h < sb->held_n; h++)
				if (sb->held[h].node_id == (int)r.src_node_id &&
				    sb->held[h].slot_id == r.slot_id)
					break;
			if (h < sb->held_n) {
				sb->held[h] = sb->held[sb->held_n - 1];
				sb->held_n--;
				break;
			}
		}
	}
	mutex_unlock(&t->lock);
	if (j == ROSE_MAX_SUBS)
		return -EPERM;

	mutex_lock(&sn->lock);
	{
		struct rose_slot *ms = &sn->slots[r.slot_id];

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

static int rose_return_slot(struct file *f, struct rose_p2_return __user *uarg)
{
	struct rose_p2_return r;

	if (copy_from_user(&r, uarg, sizeof(r)))
		return -EFAULT;
	return rose_do_return(f, r.src_node_id, r.slot_id);
}

/* The slot is FREE: tell whoever asked (SLOT_WATCH), once. Caller holds
 * n->lock; eventfd_signal is safe there. */
static void rose_slot_notify_free(struct rose_slot *s)
{
	if (s->watch_efd) {
		rose_eventfd_signal(s->watch_efd);
		eventfd_ctx_put(s->watch_efd);
		s->watch_efd = NULL;
	}
}

/* Drop the publisher's ownership of a slot. Caller holds n->lock.
 *
 * Shared by FREE_SLOT and by PUBLISH_P2 with ROSE_P2_PUB_RELEASE, which folds
 * the release into the publish syscall. Lifetime rules are the same either way:
 * a slot anyone still holds becomes ZOMBIE and is reclaimed when the last hold
 * goes away. */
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
		rose_slot_notify_free(s);
		if (n->orphan)
			schedule_work(&n->teardown_work);
	}
}

/* A subscription is ending (UNSUBSCRIBE, or its fd closed): drop what it still
 * counts for. Every message published since it subscribed that it has not taken
 * holds one unrecv_subs for it (on the master and each referenced slot), and
 * every message it took and did not return holds one ref_count. Without this
 * those slots stayed ZOMBIE forever once the publisher let go. Caller holds
 * t->lock; the node locks are taken inside it, the order TAKE uses. */
static void rose_sub_settle(struct rose_topic *t, struct rose_sub *sub)
{
	u32 from = max(sub->tail, sub->since);
	u32 i, j;

	for (i = 0; t->entries && i < t->entry_cap; i++) {
		struct rose_pubentry *e = &t->entries[i];
		struct rose_node *en;
		struct rose_slot *ms;

		if (!e->valid || (s32)(e->seq - from) < 0)
			continue;
		if (e->node_id < 0 || e->node_id >= MAX_NODES)
			continue;
		en = &g_nodes[e->node_id];
		if (!en->valid || !en->slots || e->slot_id >= en->slot_cap)
			continue;
		mutex_lock(&en->lock);
		ms = &en->slots[e->slot_id];
		for (j = 0; j < ms->ref_cnt; j++) {
			struct rose_slot *rs = &en->slots[ms->ref_slots[j]];

			if (rs->unrecv_subs > 0) {
				rs->unrecv_subs--;
				settled_unrecv_total++;
			}
			rose_try_reclaim(en, ms->ref_slots[j]);
		}
		if (ms->unrecv_subs > 0) {
			ms->unrecv_subs--;
			settled_unrecv_total++;
		}
		rose_try_reclaim(en, e->slot_id);
		mutex_unlock(&en->lock);
	}

	for (i = 0; i < sub->held_n; i++) {
		int nid = sub->held[i].node_id;
		u32 sid = sub->held[i].slot_id;
		struct rose_node *en;
		struct rose_slot *ms;

		if (nid < 0 || nid >= MAX_NODES)
			continue;
		en = &g_nodes[nid];
		if (!en->valid || !en->slots || sid >= en->slot_cap)
			continue;
		mutex_lock(&en->lock);
		ms = &en->slots[sid];
		for (j = 0; j < ms->ref_cnt; j++) {
			u32 rid = ms->ref_slots[j];

			if (atomic_read(&en->slots[rid].ref_count) > 0) {
				atomic_dec(&en->slots[rid].ref_count);
				settled_ref_total++;
			}
			rose_try_reclaim(en, rid);
		}
		if (atomic_read(&ms->ref_count) > 0) {
			atomic_dec(&ms->ref_count);
			settled_ref_total++;
		}
		rose_try_reclaim(en, sid);
		mutex_unlock(&en->lock);
	}
	sub->held_n = 0;
}

/* The owner's fd closed: give up every slot it still owned and, if any is still
 * referenced, keep the arena alive as an orphan until the last reference goes.
 * Caller holds g_nodes_lock (so the teardown below is serialised with every
 * other arena free) and not n->lock. */
static void rose_node_orphan(struct rose_node *n)
{
	u32 sid, live = 0;

	mutex_lock(&n->lock);
	if (n->slots) {
		for (sid = 0; sid < n->slot_cap; sid++) {
			struct rose_slot *s = &n->slots[sid];

			if (s->state == ROSE_S_BORROWED || s->state == ROSE_S_COMMITTED)
				rose_slot_release_owner(n, s);
			if (s->state != ROSE_S_FREE)
				live++;
		}
	}
	n->owner = NULL;
	n->orphan = live > 0;
	mutex_unlock(&n->lock);

	if (!live) {
		pr_info("ROSE: releasing node [id=%d name=%s]\n", n->id, n->name);
		rose_free_node_arena(n);
		return;
	}
	orphan_nodes++;
	pr_info("ROSE: node %d (%s) orphaned: owner closed with %u slots still referenced, arena kept until they are released\n",
		n->id, n->name, live);
}

/* Scheduled from the reclaim paths when an orphan's slot goes FREE. Checks the
 * whole table rather than trusting a counter: a false wake costs one scan. */
static void rose_node_teardown_work(struct work_struct *w)
{
	struct rose_node *n = container_of(w, struct rose_node, teardown_work);
	u32 sid, live = 0;
	int i;

	mutex_lock(&n->lock);
	if (!n->valid || !n->orphan) {
		mutex_unlock(&n->lock);
		return;
	}
	for (sid = 0; n->slots && sid < n->slot_cap; sid++)
		if (n->slots[sid].state != ROSE_S_FREE)
			live++;
	mutex_unlock(&n->lock);
	if (live)
		return;

	/* Nothing can be published from an orphan (it has no owner), so the ring
	 * entries that still name it are history: invalidate them before the
	 * memory they point at goes, so a late TAKE skips them instead of handing
	 * out an address into a freed arena. */
	for (i = 0; i < MAX_TOPICS; i++) {
		struct rose_topic *t = &g_topics[i];
		u32 k;

		if (!t->valid)
			continue;
		mutex_lock(&t->lock);
		for (k = 0; t->entries && k < t->entry_cap; k++)
			if (t->entries[k].valid && t->entries[k].node_id == n->id)
				t->entries[k].valid = false;
		mutex_unlock(&t->lock);
	}

	mutex_lock(&g_nodes_lock);
	if (n->valid && n->orphan) {
		pr_info("ROSE: releasing orphaned node [id=%d name=%s]\n", n->id, n->name);
		rose_free_node_arena(n);
		n->orphan = false;
		orphan_nodes--;
		orphan_teardowns_total++;
	}
	mutex_unlock(&g_nodes_lock);
}

/* FREE_SLOT: the hooked free() hands back a publisher slot. Userspace passes the
 * payload offset and the slot is looked up through the page->slot LUT. Still
 * referenced means ZOMBIE (deferred reclaim); otherwise it is freed here. */
static int rose_do_free(struct file *f, struct rose_p2_free *frp)
{
	struct rose_p2_free fr = *frp;
	u64 arena_off;
	struct rose_node *n = NULL;
	struct rose_slot *s;
	u32 sid;

	n = rose_get_owned_node(f, fr.node_id);
	if (!n)
		return -ENODEV;
 
	/* The offset must name something the arena can own: a payload address (any
	 * generation of one) or an imported buffer in the band's import window.
	 * The precise resolution happens under the lock below; this only rejects
	 * addresses that cannot belong to us at all.
	 *
	 * The gap between the payload area and the import window is rejected only
	 * when generations are off. With stale_detect on that range is where
	 * generations 1..gen_max-1 live, and rejecting it leaked every slot whose
	 * address had advanced past generation 0. rose_virt_to_arena_off() does the
	 * real validation either way. */
	if (fr.payload_off < n->payload_off ||
	    (!stale_detect &&
	     fr.payload_off >= n->payload_off + n->payload_size &&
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
	*frp = fr;
	return 0;
}

static int rose_free_slot(struct file *f, struct rose_p2_free __user *uarg)
{
	struct rose_p2_free fr;
	int ret;

	if (copy_from_user(&fr, uarg, sizeof(fr)))
		return -EFAULT;
	ret = rose_do_free(f, &fr);
	if (ret)
		return ret;
	if (copy_to_user(uarg, &fr, sizeof(fr)))
		return -EFAULT;
	return 0;
}

/* The frees a publish carries (free_offs): each is a FREE_SLOT the hook chose
 * to defer to the next publish. Done before the publish so the accounting is
 * the one a separate FREE_SLOT would have seen; a bad offset is skipped, as
 * FREE_SLOT ignores an address that is not a live slot. */
static int rose_publish_frees(struct file *f, struct rose_p2_publish *p)
{
	struct rose_p2_free fr;
	u32 i;

	if (p->free_count > ROSE_P2_MAX_FREES || p->_pad)
		return -EINVAL;
	for (i = 0; i < p->free_count; i++) {
		memset(&fr, 0, sizeof(fr));
		fr.node_id = p->node_id;
		fr.payload_off = p->free_offs[i];
		rose_do_free(f, &fr);
	}
	return 0;
}
 

/* ═════════════════════════════════════════════════════════════
 * dma-buf export
 *
 * An arena slot is wrapped in a dma-buf whose fd userspace hands to a device.
 * The device then DMAs straight into topic memory: no copy from a driver buffer
 * into a message, and none from the message to any subscriber.
 *
 * Three properties make this possible, all of them consequences of the kernel
 * owning the arena: the pages have a stable physical identity, so they can be
 * mapped for a device (scattered is fine, the importer gets an sg_table); their
 * lifetime is the kernel's to extend, so an exported fd pins the slot against
 * reclaim mid-transfer; and they already live at a fixed address in every
 * participating process, so what the device wrote is publishable as-is.
 *
 * The sg_table is mapped for the importer's device (attach->dev), so no DMA mask
 * has to be invented for /dev/rose.
 * ═════════════════════════════════════════════════════════════ */

struct rose_dmabuf_priv {
	struct rose_node *n;
	u32    slot_id;
	u64    payload_off;     /* arena-relative */
	u64    size;            /* page-aligned */
	u32    npages;
	struct page **pages;
	void  *kvaddr;          /* lazily built vmap for .vmap; see rose_dmabuf_vmap */
	u32    vmap_refs;

	/* For re-backing at attach (rose_dmabuf_fit_device): the pages are arena
	 * pages this exporter may replace (not an adopted import's), and owner_mm
	 * is the exporting process's address space, whose PTEs must be dropped
	 * when they are. Held with mmget until release. */
	bool   arena;
	struct mm_struct *owner_mm;
	/* Exported with ROSE_DMABUF_READER: the slot belongs to another node and
	 * the device is meant to read it only. The file is O_RDONLY; the device
	 * mapping direction is NOT refused (see rose_dmabuf_map), only noted. */
	bool   reader;

	/* Live attachments. begin/end_cpu_access must sync every device mapping of
	 * this buffer and the dma-buf core keeps no such list, so the exporter does.
	 *
	 * `lock` is ours, not the reservation lock: map/unmap run with resv held and
	 * begin/end_cpu_access run without it. Order is always resv -> lock. */
	struct list_head attachments;
	struct mutex     lock;
};

/* One per attached device. The sg_table is built once at attach and only
 * mapped/unmapped after that, because begin_cpu_access needs a stable table. */
struct rose_dmabuf_attach {
	struct dma_buf_attachment *attach;
	struct sg_table            sgt;
	struct list_head           node;
	bool                       mapped;
	enum dma_data_direction    dir;
};

/* Can this device take the exported pages as they are? Behind an IOMMU anything
 * goes: the IOMMU coalesces a scattered list into one IOVA range and reaches all
 * of memory. Without one the device sees physical addresses, so the range has to
 * be one run (videobuf2 dma-contig refuses anything else) and lie below the
 * device's DMA mask (or swiotlb bounces it, and refuses a chunk over 256 KB). */
static bool rose_range_fits_device(const struct rose_dmabuf_priv *p,
				   struct device *dev)
{
	u64 mask = dma_get_mask(dev);
	u32 i;

	if (device_iommu_mapped(dev))
		return true;
	for (i = 0; i < p->npages; i++) {
		if (i && p->pages[i] != p->pages[i - 1] + 1)
			return false;
		if (page_to_phys(p->pages[i]) + PAGE_SIZE - 1 > mask)
			return false;
	}
	return true;
}

/* Re-back an exported slot to suit the device that is attaching to it, and
 * remember the device so the node's later slots are allocated to suit it from
 * the start (see rose_populate_cma).
 *
 * The exporter only learns which device a slot is for at attach, which is after
 * the slot was allocated and, for a sized payload, after the CPU touched it. So
 * the first buffer of a capture ring is fixed up here: a run the device can
 * reach is taken from the DMA API, the current contents are copied over, the
 * arena's page table and this export are switched to it, the owner's PTEs are
 * dropped so its next access faults onto the new pages, and the old pages are
 * freed. Only an unpublished slot is treated this way - a published one is
 * mapped by subscribers whose PTEs this cannot reach - and only arena pages,
 * never an adopted import's or a huge-zone chunk's. Anything that stops the
 * re-backing leaves the export as it was; the importer then decides, as
 * before. */
static void rose_dmabuf_fit_device(struct rose_dmabuf_priv *p,
				   struct device *dev)
{
	struct rose_node *n = p->n;
	size_t size = (size_t)p->npages << PAGE_SHIFT;
	struct rose_cma_run *run, *r;
	unsigned long idx, virt_off;
	dma_addr_t handle;
	struct page *page;
	bool blocked = false;
	u32 i;

	if (!p->arena || !n || !n->valid || !n->pages || device_iommu_mapped(dev))
		return;

	if (!n->dma_dev) {
		mutex_lock(&n->lock);
		if (!n->dma_dev) {
			n->dma_dev = get_device(dev);
			n->dma_min_kb = ROSE_P2_SIZE_THRESHOLD >> 10;
			pr_info("ROSE: node %d exports to %s [dma mask %d bits, no iommu]: slots of %u KB and up will be allocated for it\n",
				n->id, dev_name(dev), fls64(dma_get_mask(dev)), n->dma_min_kb);
		}
		mutex_unlock(&n->lock);
	}
	if (rose_range_fits_device(p, dev))
		return;

	idx = (unsigned long)((p->payload_off - n->payload_off) >> PAGE_SHIFT);
	if (idx + p->npages > n->page_cap)
		return;
	if (n->hmap && idx >= n->huge_zone_start)
		return;
	mutex_lock(&n->lock);
	if (p->slot_id >= n->slot_cap || n->slots[p->slot_id].state != ROSE_S_BORROWED)
		blocked = true;
	list_for_each_entry(r, &n->cma_runs, list)
		if (idx < r->idx + r->nr && r->idx < idx + p->npages)
			blocked = true;              /* part of a run: cannot be freed page-wise */
	virt_off = n->slots[p->slot_id].virt_off +
		   (p->payload_off - n->slots[p->slot_id].payload_off);
	mutex_unlock(&n->lock);
	if (blocked)
		return;

	run = kzalloc(sizeof(*run), GFP_KERNEL);
	if (!run)
		return;
	page = dma_alloc_pages(dev, size, &handle, DMA_BIDIRECTIONAL,
			       GFP_KERNEL | __GFP_NOWARN);
	if (!page) {
		pr_warn_once("ROSE: cannot re-back a %zu-byte slot for %s: dma_alloc_pages failed (no CMA area?)\n",
			     size, dev_name(dev));
		kfree(run);
		return;
	}
	for (i = 0; i < p->npages; i++) {
		void *src = kmap_local_page(p->pages[i]);
		void *dst = kmap_local_page(page + i);

		memcpy(dst, src, PAGE_SIZE);
		kunmap_local(dst);
		kunmap_local(src);
	}
	mutex_lock(&n->lock);
	for (i = 0; i < p->npages; i++)
		WRITE_ONCE(n->pages[idx + i], page + i);
	run->dev = get_device(dev);
	run->page = page;
	run->handle = handle;
	run->size = size;
	run->idx = idx;
	run->nr = p->npages;
	list_add(&run->list, &n->cma_runs);
	mutex_unlock(&n->lock);

	/* The owner's PTEs still point at the old pages. Drop them (no node lock
	 * held: this takes mmap_lock), then the old pages can go. */
	if (p->owner_mm)
		rose_retain_wrprotect(p->owner_mm, n, virt_off, size);
	for (i = 0; i < p->npages; i++) {
		__free_page(p->pages[i]);
		p->pages[i] = page + i;
	}
	pr_info("ROSE: slot %u of node %d re-backed for %s (%zu KB, one run)\n",
		p->slot_id, n->id, dev_name(dev), size >> 10);
}

static int rose_dmabuf_attach(struct dma_buf *dmabuf,
			      struct dma_buf_attachment *attach)
{
	struct rose_dmabuf_priv *p = dmabuf->priv;
	struct rose_dmabuf_attach *a;
	int ret;

	rose_dmabuf_fit_device(p, attach->dev);

	a = kzalloc(sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;

	ret = sg_alloc_table_from_pages(&a->sgt, p->pages, p->npages, 0,
					(unsigned long)p->size, GFP_KERNEL);
	if (ret) {
		kfree(a);
		return ret;
	}
	a->attach = attach;
	a->mapped = false;
	attach->priv = a;

	mutex_lock(&p->lock);
	list_add(&a->node, &p->attachments);
	mutex_unlock(&p->lock);
	return 0;
}

static void rose_dmabuf_detach(struct dma_buf *dmabuf,
			       struct dma_buf_attachment *attach)
{
	struct rose_dmabuf_priv *p = dmabuf->priv;
	struct rose_dmabuf_attach *a = attach->priv;

	if (!a)
		return;
	mutex_lock(&p->lock);
	list_del(&a->node);
	mutex_unlock(&p->lock);

	sg_free_table(&a->sgt);
	kfree(a);
	attach->priv = NULL;
}

static struct sg_table *rose_dmabuf_map(struct dma_buf_attachment *attach,
					enum dma_data_direction dir)
{
	struct rose_dmabuf_priv *p = attach->dmabuf->priv;
	struct rose_dmabuf_attach *a = attach->priv;
	int ret;

	if (!a)
		return ERR_PTR(-EINVAL);
	/* A reader export is not direction-enforced here: on the Pi the ISP's
	 * importer (vc_sm_cma, for the firmware) maps every dma-buf BIDIRECTIONAL
	 * whatever the queue does with it, and refusing that killed the camera ->
	 * ISP chain (and the importer's error path then unmapped an ERR_PTR, see
	 * rose_dmabuf_unmap). The file stays O_RDONLY; the direction is recorded. */
	if (p->reader && dir == DMA_FROM_DEVICE)
		pr_warn_once("ROSE: reader dma-buf mapped FROM_DEVICE by %s\n", dev_name(attach->dev));

	ret = dma_map_sgtable(attach->dev, &a->sgt, dir, 0);
	if (ret)
		return ERR_PTR(ret);

	/* Recorded so begin/end_cpu_access knows which attachments are live and in
	 * which direction each was mapped -- syncing an unmapped table would touch a
	 * dma_addr that is no longer valid. */
	mutex_lock(&p->lock);
	a->mapped = true;
	a->dir = dir;
	mutex_unlock(&p->lock);
	return &a->sgt;
}

static void rose_dmabuf_unmap(struct dma_buf_attachment *attach,
			      struct sg_table *sgt, enum dma_data_direction dir)
{
	struct rose_dmabuf_priv *p = attach->dmabuf->priv;
	struct rose_dmabuf_attach *a = attach->priv;

	/* An importer's error path may hand back what map returned, even when
	 * that was an error (vc_sm_cma does); nothing to unmap then. */
	if (!a || IS_ERR_OR_NULL(sgt))
		return;
	mutex_lock(&p->lock);
	a->mapped = false;
	mutex_unlock(&p->lock);

	dma_unmap_sgtable(attach->dev, sgt, dir, 0);
	/* The table itself is freed at detach, not here: it is built once per
	 * attachment and reused across map/unmap cycles. */
}

/*
 * Cache maintenance around CPU access, reached via DMA_BUF_IOCTL_SYNC or from an
 * in-kernel importer:
 *   begin  invalidate, so the CPU sees what the device wrote (FROM_DEVICE)
 *   end    flush, so the device sees what the CPU wrote (TO_DEVICE)
 *
 * No-ops on x86, where DMA is coherent. They matter on a non-coherent device
 * (an Arm SoC CSI-2 capture block, an NPU), where skipping them yields a frame
 * torn between what the device wrote and what a dirty cache line holds.
 *
 * dma_sync_sgtable_* acts on the physical pages, so it covers the arena's own
 * userspace mapping as well as the exported one - a ROSE slot is mapped twice.
 */
static int rose_dmabuf_begin_cpu_access(struct dma_buf *dmabuf,
					enum dma_data_direction dir)
{
	struct rose_dmabuf_priv *p = dmabuf->priv;
	struct rose_dmabuf_attach *a;

	mutex_lock(&p->lock);
	if (p->kvaddr)
		invalidate_kernel_vmap_range(p->kvaddr, (int)p->size);
	list_for_each_entry(a, &p->attachments, node) {
		if (!a->mapped)
			continue;
		dma_sync_sgtable_for_cpu(a->attach->dev, &a->sgt, dir);
	}
	mutex_unlock(&p->lock);
	return 0;
}

static int rose_dmabuf_end_cpu_access(struct dma_buf *dmabuf,
				      enum dma_data_direction dir)
{
	struct rose_dmabuf_priv *p = dmabuf->priv;
	struct rose_dmabuf_attach *a;

	mutex_lock(&p->lock);
	if (p->kvaddr)
		flush_kernel_vmap_range(p->kvaddr, (int)p->size);
	list_for_each_entry(a, &p->attachments, node) {
		if (!a->mapped)
			continue;
		dma_sync_sgtable_for_device(a->attach->dev, &a->sgt, dir);
	}
	mutex_unlock(&p->lock);
	return 0;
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

/* Kernel-side mapping of a slot. Payload pages are allocated individually, so
 * there is no contiguous arena mapping to point into and one is built here.
 * Refcounted, as dma_buf_vmap() callers expect. */
static int rose_dmabuf_vmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct rose_dmabuf_priv *p = dmabuf->priv;

	if (!p->n || !p->pages || !p->npages)
		return -ENODEV;
	/* Under p->lock because begin/end_cpu_access reads kvaddr to decide whether
	 * a vmap range needs invalidating, and it runs without the reservation lock
	 * that serialises vmap against itself. */
	mutex_lock(&p->lock);
	if (!p->kvaddr) {
		p->kvaddr = vmap(p->pages, p->npages, VM_MAP, PAGE_KERNEL);
		if (!p->kvaddr) {
			mutex_unlock(&p->lock);
			return -ENOMEM;
		}
	}
	p->vmap_refs++;
	iosys_map_set_vaddr(map, p->kvaddr);
	mutex_unlock(&p->lock);
	return 0;
}

static void rose_dmabuf_vunmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct rose_dmabuf_priv *p = dmabuf->priv;
	void *dead = NULL;

	(void)map;
	if (!p)
		return;
	mutex_lock(&p->lock);
	if (p->kvaddr && --p->vmap_refs == 0) {
		dead = p->kvaddr;
		p->kvaddr = NULL;
	}
	mutex_unlock(&p->lock);
	/* vunmap outside the lock: it can sleep, and nothing else can reach this
	 * pointer now that kvaddr is cleared. */
	if (dead)
		vunmap(dead);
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
	if (p->kvaddr)
		vunmap(p->kvaddr);
	/* Every attachment must be gone: the dma-buf core drops the last reference only
	 * after all importers have detached, so a non-empty list here means a leak
	 * somewhere in attach/detach rather than something to clean up silently. */
	WARN_ON(!list_empty(&p->attachments));
	mutex_destroy(&p->lock);
	if (p->owner_mm)
		mmput(p->owner_mm);
	kvfree(p->pages);
	kfree(p);
}

static const struct dma_buf_ops rose_dmabuf_ops = {
	.attach           = rose_dmabuf_attach,
	.detach           = rose_dmabuf_detach,
	.map_dma_buf      = rose_dmabuf_map,
	.unmap_dma_buf    = rose_dmabuf_unmap,
	.release          = rose_dmabuf_release,
	.begin_cpu_access = rose_dmabuf_begin_cpu_access,
	.end_cpu_access   = rose_dmabuf_end_cpu_access,
	.mmap             = rose_dmabuf_mmap,
	.vmap             = rose_dmabuf_vmap,
	.vunmap           = rose_dmabuf_vunmap,
};

/* EXPORT_DMABUF: wrap a slot's payload pages in a dma-buf and return its fd. */
/* A reader may export a message it has taken if it subscribes to the topic the
 * master slot was published on: the TAKE check, applied from the slot's side
 * (as RETURN_SLOT does). Topic lock only, never nested with the node lock. */
static int rose_reader_may_export(struct file *f, struct rose_node *n, u32 slot_id)
{
	struct rose_topic *t;
	int tid;
	u32 j;

	mutex_lock(&n->lock);
	tid = n->slots[slot_id].topic_id;
	mutex_unlock(&n->lock);
	if (tid < 0 || tid >= MAX_TOPICS)
		return -EINVAL;
	t = &g_topics[tid];
	mutex_lock(&t->lock);
	for (j = 0; j < ROSE_MAX_SUBS; j++)
		if (t->subs[j].valid && t->subs[j].owner == f)
			break;
	mutex_unlock(&t->lock);
	return j == ROSE_MAX_SUBS ? -EPERM : 0;
}

static int rose_export_dmabuf(struct file *f, struct rose_p2_dmabuf __user *uarg)
{
	DEFINE_DMA_BUF_EXPORT_INFO(exp);
	struct rose_p2_dmabuf a;
	struct rose_dmabuf_priv *p;
	struct rose_node *n;
	struct dma_buf *dmabuf;
	u64 payload_off, size, arena_off;
	u32 i, npages, pin_sid, import_idx = 0;
	bool reader, is_import = false;
	int fd, ret;

	if (copy_from_user(&a, uarg, sizeof(a)))
		return -EFAULT;
	if (a.flags & ~(ROSE_DMABUF_SUBRANGE | ROSE_DMABUF_READER))
		return -EINVAL;
	reader = !!(a.flags & ROSE_DMABUF_READER);

	if (reader) {
		/* A subscriber exporting a message it has taken. The node is the
		 * publisher's, so ownership is not the test - subscription is. */
		if (!(a.flags & ROSE_DMABUF_SUBRANGE))
			return -EINVAL;
		if (a.node_id >= MAX_NODES || !g_nodes[a.node_id].valid)
			return -ENODEV;
		n = &g_nodes[a.node_id];
		if (!n->slots || a.slot_id >= n->slot_cap)
			return -EINVAL;
		ret = rose_reader_may_export(f, n, a.slot_id);
		if (ret)
			return ret;
	} else {
		n = rose_get_owned_node(f, a.node_id);
		if (!n)
			return -ENODEV;
		if (rose_ensure_node_arena(n))
			return -ENOMEM;
		if (a.slot_id >= n->slot_cap)
			return -EINVAL;
	}
	pin_sid = a.slot_id;

	mutex_lock(&n->lock);
	{
		struct rose_slot *s = &n->slots[a.slot_id];

		if (reader) {
			/* The master must be a published message, live or already
			 * released by its publisher; the payload it names may sit in
			 * the master itself, in a slot the master references, or in
			 * the import window. Whichever slot holds it is what gets
			 * pinned and exported. */
			struct rose_slot *ps;
			u32 sid, k;
			u64 rel, cap;
			bool referenced = false;

			if (s->state != ROSE_S_COMMITTED && s->state != ROSE_S_ZOMBIE) {
				mutex_unlock(&n->lock);
				return -EINVAL;
			}
			if (!rose_virt_to_arena_off(n, a.payload_off, &arena_off)) {
				mutex_unlock(&n->lock);
				return -EINVAL;
			}
			sid = rose_lut_lookup(n, arena_off);
			if (sid == ROSE_P2_SLOT_NONE || sid >= n->slot_cap) {
				mutex_unlock(&n->lock);
				return -EINVAL;
			}
			for (k = 0; k < s->ref_cnt; k++)
				referenced |= (s->ref_slots[k] == sid);
			if (sid != a.slot_id && !referenced) {
				mutex_unlock(&n->lock);
				return -EINVAL;
			}
			ps = &n->slots[sid];
			cap = ALIGN(ps->size, PAGE_SIZE);
			rel = arena_off - ps->payload_off;
			if (!IS_ALIGNED(arena_off, PAGE_SIZE) ||
			    !IS_ALIGNED(a.size, PAGE_SIZE) || !a.size ||
			    rel > cap || a.size > cap - rel) {
				mutex_unlock(&n->lock);
				return -EINVAL;
			}
			payload_off = arena_off;
			size = a.size;
			a.payload_off = ps->virt_off + rel;
			a.slot_id = pin_sid = sid;
			is_import = ps->is_import;
			import_idx = ps->import_idx;
		} else if (s->state != ROSE_S_BORROWED && s->state != ROSE_S_COMMITTED) {
			/* BORROWED is the interesting state: the slot has been allocated
			 * and the device has not filled it yet. COMMITTED is allowed too,
			 * so a device can be pointed at a message that is already live. */
			mutex_unlock(&n->lock);
			return -EINVAL;
		} else if (a.flags & ROSE_DMABUF_SUBRANGE) {
			is_import = s->is_import;
			import_idx = s->import_idx;
			/* Caller-chosen window. Page alignment is not a nicety: a
			 * dma-buf is a list of whole pages, so an unaligned start
			 * would silently hand the device the wrong bytes. */
			u64 sub_off = a.payload_off, sub_len = a.size;

			if (!IS_ALIGNED(sub_off, PAGE_SIZE) ||
			    !IS_ALIGNED(sub_len, PAGE_SIZE) || !sub_len ||
			    sub_off > s->size || sub_len > s->size - sub_off) {
				mutex_unlock(&n->lock);
				return -EINVAL;
			}
			payload_off = s->payload_off + sub_off;
			size = sub_len;
			a.payload_off = s->virt_off + sub_off;
		} else {
			is_import = s->is_import;
			import_idx = s->import_idx;
			payload_off = s->payload_off;
			size = ALIGN(s->size, PAGE_SIZE);
			a.payload_off = s->virt_off;
		}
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
		struct page *pg;

		if (is_import) {
			/* An adopted dma-buf: its pages belong to the exporter and sit
			 * in the import table, not the arena. */
			struct rose_import *im = &n->imports[import_idx];
			unsigned long k =
				(unsigned long)((payload_off - im->off) >> PAGE_SHIFT) + i;

			pg = (im->valid && k < im->npages) ? im->pages[k] : NULL;
		} else {
			/* A device may be pointed at a slot the CPU has never touched,
			 * so the pages have to exist by the time the fd is handed out. */
			pg = rose_payload_page(
				n, (unsigned long)(((payload_off - n->payload_off) >> PAGE_SHIFT) + i));
		}
		if (!pg) {
			kvfree(p->pages);
			kfree(p);
			return -EFAULT;
		}
		p->pages[i] = pg;
	}
	p->n = n;
	p->slot_id = pin_sid;
	p->payload_off = payload_off;
	p->size = size;
	p->npages = npages;
	p->arena = !is_import;
	p->reader = reader;
	p->owner_mm = current->mm;
	if (p->owner_mm)
		mmget(p->owner_mm);
	INIT_LIST_HEAD(&p->attachments);
	mutex_init(&p->lock);

	exp.ops   = &rose_dmabuf_ops;
	exp.size  = (size_t)size;
	exp.flags = reader ? O_RDONLY : O_RDWR;   /* a reader's device only reads */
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
	n->slots[pin_sid].dmabuf_pins++;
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
 * The mirror of export: export is for ROSE allocating and the device filling,
 * import for the device having allocated already (a camera's own buffer pool, a
 * GPU heap, a CMA carve-out).
 *
 * Only exporters whose scatterlist carries struct pages - udmabuf, the dma-heap
 * system heap, shmem-backed GEM, most videobuf2 planes. Buffers with no struct
 * page (discrete VRAM) are refused with -EOPNOTSUPP, because the arena mapping
 * hands pages to the fault handler and pfn-only memory needs a different path.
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
	/* import sync: the device has written these pages and the CPU is about to
	 * read them through a cacheable mapping of its own, in this process and in
	 * every subscriber. On a SoC without hardware coherence the frame is in RAM
	 * but lines from an earlier use of the same buffer can still sit in the
	 * caches (the capture ring reuses its buffers), so invalidate them here, by
	 * physical address, before the slot is handed out. The exporter's own
	 * begin_cpu_access is asked as well, for exporters that keep non-coherent
	 * memory; vb2 dma-contig's coherent buffers make it a no-op, which is why
	 * the sync on our own mapping is the one that matters. */
	dma_sync_sgtable_for_cpu(g_device, sgt, DMA_BIDIRECTIONAL);
	(void)dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE);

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
	n->slots[sid].watch_efd   = NULL;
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
	if (!n->meta_base || !n->slots)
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
/* QUERY: what this module was built and loaded with. abi_signature lets the
 * rmw refuse to start on a header mismatch; the rest replaces constants the
 * rmw would otherwise have to hard-code (arena size, import window). Feature
 * bits fold in the module parameters that switch behaviour off. */
static int rose_query(struct rose_query __user *uarg)
{
	struct rose_query q;

	memset(&q, 0, sizeof(q));
	q.abi_signature  = rose_abi_signature();
	q.abi_version    = ROSE_ABI_VERSION;
	q.features       = ROSE_FEAT_DMABUF_IMPORT | ROSE_FEAT_FENCED_PUBLISH |
			   ROSE_FEAT_GRAPH | ROSE_FEAT_SLOT_WATCH |
			   ROSE_FEAT_DEVICE_FIT;
	if (pfn_map) {
		/* The page-backed A/B mode can neither export dma-bufs nor detect
		 * an in-place rewrite of a retained message. */
		q.features |= ROSE_FEAT_DMABUF_EXPORT | ROSE_FEAT_PFN_MAP |
			      ROSE_FEAT_READER_EXPORT;
		if (retain_mb)
			q.features |= ROSE_FEAT_RETAIN;
	}
	if (quarantine_mb)
		q.features |= ROSE_FEAT_QUARANTINE;
	if (stale_detect)
		q.features |= ROSE_FEAT_STALE_DETECT;
	if (alloc_nextfit)
		q.features |= ROSE_FEAT_NEXTFIT;
	if (huge_mb)
		q.features |= ROSE_FEAT_HUGE;
#ifdef ROSE_DEBUG_POISON
	q.features |= ROSE_FEAT_POISON;
#endif
	q.max_nodes        = MAX_NODES;
	q.max_topics       = MAX_TOPICS;
	q.max_ring_depth   = ROSE_MAX_RING_DEPTH;
	q.page_size        = PAGE_SIZE;
	q.max_imports      = ROSE_MAX_IMPORTS;
	q.arena_bytes      = ROSE_ARENA_SIZE;
	q.import_off       = ROSE_DMA_IMPORT_OFF;
	q.import_size      = ROSE_DMA_IMPORT_SIZE;
	q.quarantine_bytes = (u64)quarantine_mb << 20;
	q.retain_bytes     = (u64)retain_mb << 20;

	if (copy_to_user(uarg, &q, sizeof(q)))
		return -EFAULT;
	return 0;
}

/* GET_TOPICS: the ROSE-native topic graph, for the rmw to merge into what its
 * delegate reports. Writes up to capacity entries; count is the live total so
 * the caller can grow and retry. Not a hot path. */
static int rose_get_topics(struct rose_get_topics __user *uarg)
{
	struct rose_get_topics gt;
	struct rose_graph_topic __user *out;
	struct rose_graph_topic *e;
	u32 count = 0, written = 0;
	int i, ret = 0;

	if (copy_from_user(&gt, uarg, sizeof(gt)))
		return -EFAULT;
	out = (struct rose_graph_topic __user *)(uintptr_t)gt.entries;
	if (gt.capacity && !out)
		return -EINVAL;
	e = kzalloc(sizeof(*e), GFP_KERNEL);
	if (!e)
		return -ENOMEM;

	mutex_lock(&g_topics_lock);
	for (i = 0; i < MAX_TOPICS; i++) {
		struct rose_topic *t = &g_topics[i];

		if (!t->valid)
			continue;
		count++;
		if (written >= gt.capacity)
			continue;
		memset(e, 0, sizeof(*e));
		e->topic_id = t->id;
		strscpy(e->name, t->name, ROSE_TOPIC_NAME_MAX);
		strscpy(e->type_name, t->type_name, ROSE_MAX_TYPE_NAME);
		mutex_lock(&t->lock);
		e->publisher_count  = (u32)max(t->pub_count, 0);
		e->subscriber_count = (u32)max(t->sub_count, 0);
		e->durability       = t->qos.durability;
		mutex_unlock(&t->lock);
		if (copy_to_user(&out[written], e, sizeof(*e))) {
			ret = -EFAULT;
			break;
		}
		written++;
	}
	mutex_unlock(&g_topics_lock);
	kfree(e);
	if (ret)
		return ret;

	gt.count = count;
	if (copy_to_user(uarg, &gt, sizeof(gt)))
		return -EFAULT;
	return 0;
}

/* SLOT_WATCH: arm the slot's eventfd. Owner only; one watcher per slot. */
static int rose_slot_watch(struct file *f, struct rose_slot_watch __user *uarg)
{
	struct rose_slot_watch w;
	struct rose_node *n;
	struct eventfd_ctx *efd;
	struct rose_slot *s;
	int ret = 0;

	if (copy_from_user(&w, uarg, sizeof(w)))
		return -EFAULT;
	if (w._pad)
		return -EINVAL;
	n = rose_get_owned_node(f, w.node_id);
	if (!n)
		return -ENODEV;
	if (!n->slots || w.slot_id >= n->slot_cap)
		return -EINVAL;
	efd = eventfd_ctx_fdget(w.eventfd);
	if (IS_ERR(efd))
		return PTR_ERR(efd);

	mutex_lock(&n->lock);
	s = &n->slots[w.slot_id];
	if (s->state == ROSE_S_FREE)
		ret = -ENOENT;        /* nothing left to wait for */
	else if (s->watch_efd)
		ret = -EBUSY;
	else
		s->watch_efd = efd;
	mutex_unlock(&n->lock);
	if (ret)
		eventfd_ctx_put(efd);
	return ret;
}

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
/* ═════════════════════════════════════════════════════════════
 * ROSE Vine, step 1: mirror arenas (see rose_ioctl.h).
 *
 * A mirror is a node whose id was chosen by the caller instead of by
 * rose_create_node(), outside this host's own range. Everything a reader does
 * with a node (TAKE, RETURN, MAP_NODE, mmap, the fault handler, reclaim, the
 * orphan teardown when the owning fd goes away) applies unchanged. The only
 * new operation is rose_mirror_put(): slots at addresses the sender chose.
 * ═════════════════════════════════════════════════════════════ */

static void rose_vine_fill_profile(struct rose_vine_profile *p)
{
	memset(p, 0, sizeof(*p));
	p->version      = ROSE_VINE_PROFILE_VERSION;
	p->byte_order   = ROSE_VINE_BYTE_ORDER;
	p->word_bits    = BITS_PER_LONG;
	p->page_size    = PAGE_SIZE;
	p->host_id      = host_id;
	p->host_nodes   = host_nodes;
	p->abi          = rose_abi_signature();
	p->system_base  = ROSE_SYSTEM_BASE;
	p->node_stride  = ROSE_NODE_STRIDE;
	p->arena_bytes  = ROSE_ARENA_SIZE;
	p->payload_off  = rose_arena_payload_start();
	p->payload_size = ROSE_ARENA_SIZE - p->payload_off;
}

static int rose_vine_profile(struct rose_vine_profile __user *uarg)
{
	struct rose_vine_profile p;

	rose_vine_fill_profile(&p);
	return copy_to_user(uarg, &p, sizeof(p)) ? -EFAULT : 0;
}

/* May a band of the host described by r be mirrored here? Every field has to
 * agree: nothing is converted on the way, so a difference in any of them means
 * the bytes or the addresses would mean something else on this host. Names the
 * first field that differs, since "incompatible" alone is no help in bringing
 * two machines together. */
static int rose_vine_profile_check(const struct rose_vine_profile *r)
{
	struct rose_vine_profile l;

	rose_vine_fill_profile(&l);
#define ROSE_VINE_SAME(field, fmt) do {						\
	if (r->field != l.field) {						\
		pr_warn("ROSE: remote host refused, hosts differ in " #field		\
			" [remote=" fmt " local=" fmt "]\n",			\
			r->field, l.field);					\
		return -EPROTO;							\
	} } while (0)
	ROSE_VINE_SAME(version,      "%u");
	ROSE_VINE_SAME(byte_order,   "0x%08x");
	ROSE_VINE_SAME(word_bits,    "%u");
	ROSE_VINE_SAME(page_size,    "%u");
	ROSE_VINE_SAME(host_nodes,   "%u");
	ROSE_VINE_SAME(abi,          "0x%08x");
	ROSE_VINE_SAME(system_base,  "0x%llx");
	ROSE_VINE_SAME(node_stride,  "0x%llx");
	ROSE_VINE_SAME(arena_bytes,  "%llu");
	ROSE_VINE_SAME(payload_off,  "%llu");
	ROSE_VINE_SAME(payload_size, "%llu");
#undef ROSE_VINE_SAME
	return 0;
}

static int rose_do_mirror_create(struct file *f, u32 node_id,
				 const struct rose_vine_profile *remote, const char *name)
{
	struct rose_node *n;
	int ret;

	if (node_id >= MAX_NODES)
		return -EINVAL;
	if ((int)node_id >= ROSE_LOCAL_LO && (int)node_id < ROSE_LOCAL_HI)
		return -EINVAL;      /* this host's own band: nothing to mirror */
	ret = rose_vine_profile_check(remote);
	if (ret)
		return ret;
	/* The band has to belong to the host the profile describes. */
	if (remote->host_id == host_id || node_id / host_nodes != remote->host_id)
		return -EINVAL;

	mutex_lock(&g_nodes_lock);
	n = &g_nodes[node_id];
	if (n->valid) {
		mutex_unlock(&g_nodes_lock);
		return -EEXIST;
	}
	memset(n, 0, sizeof(*n));
	mutex_init(&n->lock);
	atomic_set(&n->io_inflight, 0);
	init_waitqueue_head(&n->io_wq);
	n->valid  = true;
	n->mirror = true;
	n->id     = node_id;
	n->pid    = current->pid;
	n->owner  = f;
	INIT_WORK(&n->teardown_work, rose_node_teardown_work);
	strscpy(n->name, name && name[0] ? name : "mirror", ROSE_NODE_NAME_MAX);
	mutex_unlock(&g_nodes_lock);

	ret = rose_ensure_node_arena(n);
	if (ret) {
		mutex_lock(&g_nodes_lock);
		rose_free_node_arena(n);
		mutex_unlock(&g_nodes_lock);
		return ret;
	}
	/* No huge zone: its chunks are populated by the allocating side's worker,
	 * and a mirror never allocates. Every page arrives through
	 * rose_payload_page(), so the whole payload area is the 4 KB zone. */
	mutex_lock(&n->lock);
	bitmap_free(n->hmap);
	n->hmap = NULL;
	n->huge_chunks = 0;
	n->huge_zone_start = n->lut_pages;
	mutex_unlock(&n->lock);

	pr_info("ROSE: mirror created [id=%u name=%s host=%u base=0x%llx]\n",
		node_id, n->name, remote->host_id,
		(unsigned long long)ROSE_NODE_BASE_VADDR(node_id));
	return 0;
}

static int rose_mirror_create(struct file *f, struct rose_mirror_create __user *uarg)
{
	struct rose_mirror_create m;

	if (copy_from_user(&m, uarg, sizeof(m)))
		return -EFAULT;
	if (m._pad)
		return -EINVAL;
	m.name[ROSE_NODE_NAME_MAX - 1] = '\0';
	return rose_do_mirror_create(f, m.node_id, &m.remote, m.name);
}

/* A message being placed in a mirror: where its segments go and the slots
 * set up for them. Filled by rose_mirror_begin(). */
struct rose_mirror_msg {
	struct rose_node *n;
	u32 seg_count;
	u32 shared;            /* bit i: segment i is a slot an earlier message left here */
	u64 virt_off[ROSE_MIRROR_MAX_SEGS];
	u64 size[ROSE_MIRROR_MAX_SEGS];
	unsigned long idx[ROSE_MIRROR_MAX_SEGS];   /* first arena page of each segment */
	u32 sids[ROSE_MIRROR_MAX_SEGS];
};

/* Drop the hold rose_mirror_begin() put on the shared segments. */
static void rose_mirror_unshare(struct rose_mirror_msg *mm)
{
	struct rose_node *n = mm->n;
	u32 i;

	for (i = 0; i < mm->seg_count; i++) {
		struct rose_slot *s = &n->slots[mm->sids[i]];

		if (!(mm->shared & BIT(i)))
			continue;
		if (atomic_read(&s->ref_count) > 0)
			atomic_dec(&s->ref_count);
		rose_try_reclaim(n, mm->sids[i]);
	}
	mm->shared = 0;
}

/* Give back what rose_mirror_begin() set up for a message that will not be
 * published. Its own slots are BORROWED and nobody has seen them, so
 * releasing ownership frees them. */
static void rose_mirror_unwind(struct rose_mirror_msg *mm)
{
	struct rose_node *n = mm->n;
	u32 i;

	mutex_lock(&n->lock);
	for (i = 0; i < mm->seg_count; i++)
		if (!(mm->shared & BIT(i)) && n->slots[mm->sids[i]].state == ROSE_S_BORROWED)
			rose_slot_release_owner(n, &n->slots[mm->sids[i]]);
	rose_mirror_unshare(mm);
	mutex_unlock(&n->lock);
}

/* Admit a message to mirror n at the sender's addresses (mm->virt_off, size,
 * seg_count set by the caller) and set up its slots, BORROWED and owned by f.
 * Nothing is changed unless every segment is admitted. -EADDRINUSE: a local
 * reader still holds a page one of the segments needs. */
static int rose_mirror_begin(struct file *f, struct rose_node *n, struct rose_mirror_msg *mm)
{
	unsigned long nr[ROSE_MIRROR_MAX_SEGS];
	u32 gen[ROSE_MIRROR_MAX_SEGS];
	u32 i, j, found = 0;
	int ret;

	if (!mm->seg_count || mm->seg_count > ROSE_MIRROR_MAX_SEGS)
		return -EINVAL;
	if (rose_ensure_node_arena(n))
		return -ENOMEM;
	mm->n = n;
	mm->shared = 0;

	mutex_lock(&n->lock);

	/* 1) where each segment goes, and whether it may go there. */
	for (i = 0; i < mm->seg_count; i++) {
		u64 off = mm->virt_off[i], size = mm->size[i], rel;

		ret = -EINVAL;
		if (!size || (off & ~PAGE_MASK) || off < n->payload_off ||
		    off >= ROSE_DMA_IMPORT_OFF)
			goto out_unlock;
		rel = off - n->payload_off;
		gen[i] = (u32)(rel / n->payload_size);
		if (gen[i] >= n->gen_max)
			goto out_unlock;
		mm->idx[i] = (unsigned long)((rel % n->payload_size) >> PAGE_SHIFT);
		nr[i]  = (unsigned long)(ALIGN(size, PAGE_SIZE) >> PAGE_SHIFT);
		if (nr[i] > n->lut_pages || mm->idx[i] > n->lut_pages - nr[i])
			goto out_unlock;
		for (j = 0; j < i; j++)
			if (mm->idx[i] < mm->idx[j] + nr[j] && mm->idx[j] < mm->idx[i] + nr[i])
				goto out_unlock;   /* two segments of one message overlap */
		/* A publisher that keeps its message object publishes the same
		 * referenced buffer again and again (a point cloud's data vector):
		 * every message names that one slot, and on the sender each reader of
		 * an earlier message sees what the publisher has written since. The
		 * same here: a referenced segment that is exactly a slot an earlier
		 * message left is that slot, written again in place. */
		if (i) {
			u32 sid = rose_lut_lookup(n, n->payload_off + ((u64)mm->idx[i] << PAGE_SHIFT));

			if (sid < n->slot_cap && n->slots[sid].state != ROSE_S_FREE &&
			    n->slots[sid].state != ROSE_S_BORROWED &&
			    !n->slots[sid].is_import && n->slots[sid].virt_off == off &&
			    n->slots[sid].size == size) {
				mm->shared |= BIT(i);
				mm->sids[i] = sid;
				continue;
			}
		}
		/* The address is the sender's, the lifetime is ours: a page still
		 * marked here belongs to an earlier message some local reader has not
		 * returned. Its bytes cannot be replaced under that reader, and the
		 * new message cannot live anywhere else, so the new one is dropped. */
		if (find_next_bit(n->pmap, mm->idx[i] + nr[i], mm->idx[i]) < mm->idx[i] + nr[i]) {
			unsigned long pg = find_next_bit(n->pmap, mm->idx[i] + nr[i], mm->idx[i]);
			u32 sid = rose_lut_lookup(n, n->payload_off + ((u64)pg << PAGE_SHIFT));

			mirror_conflict_total++;
			if (sid < n->slot_cap)
				pr_info_ratelimited("ROSE: mirror %d: 0x%llx+%llu is in use [slot %u state %d topic %d seq %u size %llu, %u subscribers have not taken it, %d hold it, retained %u]\n",
					n->id, off, size, sid, n->slots[sid].state, n->slots[sid].topic_id,
					n->slots[sid].seq, n->slots[sid].size, n->slots[sid].unrecv_subs,
					atomic_read(&n->slots[sid].ref_count), n->slots[sid].retain_pins);
			else
				pr_info_ratelimited("ROSE: mirror %d: 0x%llx+%llu is in use [page %lu, no slot]\n",
					n->id, off, size, pg);
			ret = -EADDRINUSE;
			goto out_unlock;
		}
	}
	for (i = 0, j = 0; j < mm->seg_count; j++) {
		if (mm->shared & BIT(j)) {
			found++;
			continue;
		}
		while (i < n->slot_cap && n->slots[i].state != ROSE_S_FREE)
			i++;
		if (i == n->slot_cap)
			break;
		mm->sids[j] = i++;
		found++;
	}
	if (found < mm->seg_count) {
		mm->shared = 0;
		ret = -ENOMEM;
		goto out_unlock;
	}

	/* 2) the slots, exactly as rose_alloc_one() leaves them, but at the
	 * sender's addresses. */
	for (i = 0; i < mm->seg_count; i++) {
		struct rose_slot *s = &n->slots[mm->sids[i]];
		unsigned long pg;

		if (mm->shared & BIT(i)) {
			/* held until the message is published or given up, so the
			 * slot cannot go while its bytes are being replaced */
			atomic_inc(&s->ref_count);
			continue;
		}
		bitmap_set(n->pmap, mm->idx[i], nr[i]);
		for (pg = mm->idx[i]; pg < mm->idx[i] + nr[i]; pg++)
			n->pgen[pg] = gen[i];
		s->state       = ROSE_S_BORROWED;
		s->topic_id    = -1;
		s->payload_off = n->payload_off + ((u64)mm->idx[i] << PAGE_SHIFT);
		s->virt_off    = mm->virt_off[i];
		s->size        = mm->size[i];
		s->seq         = 0;
		s->unrecv_subs = 0;
		s->owner       = f;
		atomic_set(&s->ref_count, 0);
		s->ref_cnt     = 0;
		s->retain_pins = 0;
		s->retain_broken = false;
		s->retain_master_cnt = 0;
		s->dmabuf_pins = 0;
		s->watch_efd   = NULL;
		s->is_import   = false;
		rose_lut_stamp(n, s->payload_off, s->size, mm->sids[i]);
	}
	ret = 0;
out_unlock:
	if (ret)
		mm->shared = 0;
	mutex_unlock(&n->lock);
	if (ret && ret != -EADDRINUSE)
		pr_info_ratelimited("ROSE: mirror %d: message not admitted (%d) [%u segments: 0x%llx+%llu, 0x%llx+%llu, 0x%llx+%llu; payload from 0x%llx]\n",
			n->id, ret, mm->seg_count, mm->virt_off[0], mm->size[0],
			mm->seg_count > 1 ? mm->virt_off[1] : 0, mm->seg_count > 1 ? mm->size[1] : 0,
			mm->seg_count > 2 ? mm->virt_off[2] : 0, mm->seg_count > 2 ? mm->size[2] : 0,
			(u64)n->payload_off);
	return ret;
}

/* The page that holds byte `off` of segment `seg`. The slots are BORROWED and
 * owned by the caller, so nothing else can take or free them meanwhile. */
static struct page *rose_mirror_page(struct rose_mirror_msg *mm, u32 seg, u64 off)
{
	return rose_payload_page(mm->n, mm->idx[seg] + (unsigned long)(off >> PAGE_SHIFT));
}

/* Register a filled message in a local topic's ring, releasing it to its
 * readers in the same step. From here it is an ordinary published message. */
static int rose_mirror_commit(struct file *f, struct rose_mirror_msg *mm, u32 topic_id,
			      u64 msg_size, u32 *seq)
{
	struct rose_p2_publish p;
	struct rose_node *n = mm->n;
	u32 i;
	int ret;

	/* A page may have carried an earlier message: do not leave its tail
	 * readable behind this one. */
	for (i = 0; i < mm->seg_count; i++) {
		u32 tail = (u32)(mm->size[i] & ~PAGE_MASK);
		struct page *page;
		void *dst;

		if (!tail)
			continue;
		page = rose_mirror_page(mm, i, mm->size[i] - 1);
		if (!page)
			return -ENOMEM;
		dst = kmap_local_page(page);
		memset(dst + tail, 0, PAGE_SIZE - tail);
		kunmap_local(dst);
		flush_dcache_page(page);
	}

	memset(&p, 0, sizeof(p));
	p.slot_id   = mm->sids[0];
	p.topic_id  = topic_id;
	p.node_id   = n->id;
	p.flags     = ROSE_P2_PUB_RELEASE | ROSE_P2_PUB_RELEASE_REFS;
	p.msg_size  = msg_size;
	p.ref_count = mm->seg_count - 1;
	for (i = 1; i < mm->seg_count; i++)
		p.ref_vaddrs[i - 1] = ROSE_NODE_BASE_VADDR(n->id) + mm->virt_off[i];
	ret = rose_do_publish(f, &p, current->mm);
	if (ret)
		return ret;
	if (mm->shared) {
		mutex_lock(&n->lock);
		rose_mirror_unshare(mm);     /* the message's own pins hold them now */
		mutex_unlock(&n->lock);
	}
	mirror_put_total++;
	if (seq)
		*seq = p.seq;
	return 0;
}

static int rose_mirror_put(struct file *f, struct rose_mirror_put __user *uarg)
{
	struct rose_mirror_put m;
	struct rose_mirror_msg mm;
	struct rose_node *n;
	u32 i;
	int ret;

	if (copy_from_user(&m, uarg, sizeof(m)))
		return -EFAULT;
	if (!m.seg_count || m.seg_count > ROSE_MIRROR_MAX_SEGS)
		return -EINVAL;
	if (m.topic_id >= MAX_TOPICS || !g_topics[m.topic_id].valid)
		return -EINVAL;
	n = rose_get_owned_node(f, m.node_id);
	if (!n || !n->mirror)
		return -ENODEV;

	mm.seg_count = m.seg_count;
	for (i = 0; i < m.seg_count; i++) {
		mm.virt_off[i] = m.seg[i].virt_off;
		mm.size[i]     = m.seg[i].size;
	}
	ret = rose_mirror_begin(f, n, &mm);
	if (ret)
		return ret;

	/* The bytes: the one copy of the receive path, from where they arrived
	 * to where the message lives. */
	for (i = 0; i < m.seg_count; i++) {
		const void __user *src = u64_to_user_ptr(m.seg[i].data);
		u64 done = 0, size = m.seg[i].size;

		while (done < size) {
			size_t chunk = min_t(u64, size - done, PAGE_SIZE);
			struct page *page = rose_mirror_page(&mm, i, done);
			void *dst;

			ret = -ENOMEM;
			if (!page)
				goto out_unwind;
			dst = kmap_local_page(page);
			if (copy_from_user(dst, src + done, chunk)) {
				kunmap_local(dst);
				ret = -EFAULT;
				goto out_unwind;
			}
			kunmap_local(dst);
			flush_dcache_page(page);
			done += chunk;
		}
	}

	ret = rose_mirror_commit(f, &mm, m.topic_id, m.msg_size, &m.seq);
	if (ret)
		goto out_unwind;
	if (copy_to_user(uarg, &m, sizeof(m)))
		return -EFAULT;
	return 0;

out_unwind:
	rose_mirror_unwind(&mm);
	return ret;
}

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

	/* The arena is allocated on first use, not at node creation, and a
	 * process asking to map the band is the earliest point at which it is
	 * definitely needed. */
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
 * Arena mapping: rose_vm_fault() and rose_pfn_mkwrite() service the VMA that
 * rose_mmap() (below) sets up. vm_pgoff carries the node id; userspace requests
 * MAP_FIXED at ROSE_NODE_BASE_VADDR(node_id) so the arena lands at the same
 * address in every process (zero-copy invariant).
 * ═════════════════════════════════════════════════════════════ */
/* Insert the page backing this address on first touch. Three regions: the
 * metadata prefix (vmalloc'd), the payload area (individual pages, allocated
 * here) and the import window (another driver's pages).
 *
 * The page goes in as a pfn into a VM_PFNMAP VMA rather than through vmf->page,
 * and retention forces that: write-notify is the only way to catch a publisher
 * rewriting a retained range, and .page_mkwrite requires the page to have an
 * address_space. Anonymous kernel pages have folio->mapping == NULL, so
 * do_page_mkwrite() takes its "!folio->mapping -> retry" branch and the fault
 * repeats forever. .pfn_mkwrite has no such requirement.
 *
 * The PTEs are special, so the kernel does not refcount these pages. That is
 * correct here: the VMA holds a reference on /dev/rose and the arena is freed
 * only when that fd is released, so it outlives every mapping. */
static vm_fault_t rose_vm_fault(struct vm_fault *vmf)
{
	struct vm_area_struct *vma = vmf->vma;
	struct rose_node *n = vma->vm_private_data;
	unsigned long off;
	struct page *page;

	if (!n || !n->meta_base || !n->pgen)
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
		page = vmalloc_to_page((u8 *)n->meta_base + off);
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
		/* Huge zone: one PMD for the whole 2 MB chunk while nothing maps it.
		 * A chunk is populated as one contiguous run, so pages[chunk base]
		 * is the run's first page. A retention write-protect splits the PMD
		 * into a PTE table, after which faults here take the 4 KB path. */
		if (n->hmap && pg >= n->huge_zone_start && (vma->vm_flags & VM_PFNMAP) &&
		    vmf->pmd && pmd_none(*vmf->pmd)) {
			unsigned long cb = pg & ~(ROSE_HUGE_PAGES - 1);
			u32 chunk = (u32)((cb - n->huge_zone_start) / ROSE_HUGE_PAGES);

			if (chunk < n->huge_chunks && test_bit(chunk, n->hmap)) {
				struct page *head = READ_ONCE(n->pages[cb]);
				bool write = !!(vmf->flags & FAULT_FLAG_WRITE);
				bool guarded = false;

				/* There is no PMD-level write-notify, so a write into a
				 * slot that holds a retention pin must take the 4 KB path,
				 * where rose_pfn_mkwrite() adjudicates it. Mapping such a
				 * write read-only here would loop: the core splits the PMD
				 * on the write and comes straight back. A write into any
				 * other slot gets a writable PMD. */
				if (write && READ_ONCE(n->retain_live)) {
					u32 sid = READ_ONCE(n->lut[pg]);

					guarded = sid == ROSE_P2_SLOT_NONE || sid >= n->slot_cap ||
						  READ_ONCE(n->slots[sid].retain_pins) != 0;
				}
				if (head && !guarded) {
					vm_fault_t r = vmf_insert_pfn_pmd(
						vmf, pfn_to_pfn_t(page_to_pfn(head)), write);

					if (!(r & VM_FAULT_FALLBACK)) {
						huge_faults_total++;
						return r;
					}
				}
			}
		}
		/* Allocated here on first touch — see rose_payload_page(). */
		page = rose_payload_page(n, pg);
	}
	if (!page)
		return VM_FAULT_SIGBUS;

	/* Fast path: with no retention pins live in this arena there is no
	 * snapshot to protect, so a write fault gets a writable PTE in this one
	 * trap - the same cost as an arena holding no retention. vm_page_prot has
	 * lost its write bit to writenotify, so the prot has to be recomputed from
	 * the flags to override it.
	 *
	 * Otherwise install read-only and let rose_pfn_mkwrite() adjudicate the
	 * first write. */
	if (!(vma->vm_flags & VM_PFNMAP)) {
		/* pfn_map=N: page-backed diagnostic A/B mode, retention unenforced. */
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

	if (!n || !n->meta_base || !n->lut || !n->slots)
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

/* pfn_map=N. No mkwrite hook: .page_mkwrite cannot be used on these pages (see
 * rose_vm_fault) and .pfn_mkwrite never fires without VM_PFNMAP, so this mode
 * has no write-notify and no retention enforcement. A/B attribution only. */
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
	if (!n->valid || !n->meta_base)
		return -EINVAL;
	if (vsize > ROSE_NODE_STRIDE)
		return -EINVAL;

	/* VM_PFNMAP: the fault handler installs pfns rather than page-backed
	 * entries, which is what makes .pfn_mkwrite - and so retention enforcement
	 * - usable at all. See rose_vm_fault().
	 *
	 * PFNMAP rather than MIXEDMAP even though these pfns do have struct pages,
	 * because MIXEDMAP would force vmf_insert_mixed() (vmf_insert_pfn BUG_ONs on
	 * a valid pfn there), which needs the removed pfn_t, and would rule out
	 * zap_vma_ptes(), which requires VM_PFNMAP. */
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	if (pfn_map)
		vm_flags_set(vma, VM_PFNMAP);

	/* Fault-managed rather than eagerly mapped, because installing every PTE up
	 * front leaves the kernel no say in the mapping afterwards. Three things
	 * need that say: demand-paged payload allocation, so an arena costs its
	 * working set and not its size; write-notify on a retained range, so an
	 * in-place rewrite is detected; and refusing a stale generation with a
	 * fault at a known address instead of the next message's bytes. */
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
				/* A parked io_uring take was already cancelled by the
				 * ring's own teardown (IO_URING_F_CANCEL) before the
				 * file could be released. */
				rose_sub_settle(t, &t->subs[s]);
				if (t->subs[s].efd) {
					rose_vine_efd_gone(t->subs[s].efd);
					eventfd_ctx_put(t->subs[s].efd);
				}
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

	/* this fd's node arenas: kernel-owned, so they outlive the process while
	 * anyone still references a slot (rose_node_orphan); freed at once
	 * otherwise */
	mutex_lock(&g_nodes_lock);
	for (i = 0; i < MAX_NODES; i++) {
		if (g_nodes[i].valid && g_nodes[i].owner == f)
			rose_node_orphan(&g_nodes[i]);
	}
	mutex_unlock(&g_nodes_lock);
}

/* ═════════════════════════════════════════════════════════════
 * ioctl dispatch / fops / init / exit
 * ═════════════════════════════════════════════════════════════ */
/* ── WRITE_SLOT: slot pages -> file, by DMA ──
 *
 * The caller names a byte range inside a slot of a band it has mapped, and a
 * file it opened. The range's pages are collected into a bio vector and handed
 * to the file's write_iter as a synchronous kiocb: with O_DIRECT the block
 * layer builds bios on those pages and the device reads them in place. The
 * only bytes the CPU touches are the vector itself. The caller must be entitled
 * to read the slot (it took it, or it owns it), and the slot stays pinned by
 * that take or ownership for the duration, since the call does not return
 * until the write has completed. */
static int rose_write_slot(struct file *f, struct rose_p2_write __user *uarg)
{
	struct rose_p2_write w;
	struct rose_node *n;
	struct rose_slot *s;
	struct bio_vec *bv = NULL;
	struct iov_iter it;
	struct kiocb kiocb;
	struct fd fd;
	u64 arena_off, off_in_payload, pos;
	unsigned long first, nr, i;
	u32 node_id, sid, j;
	ssize_t ret;
	bool allowed = false;

	if (copy_from_user(&w, uarg, sizeof(w)))
		return -EFAULT;
	if (w.flags || !w.len || w.len > (1ULL << 32) ||
	    w.vaddr < ROSE_SYSTEM_BASE || w.vaddr + w.len > ROSE_SYSTEM_END ||
	    w.vaddr + w.len < w.vaddr)
		return -EINVAL;
	node_id = ROSE_NODE_ID_OF_VADDR(w.vaddr);
	if (node_id >= MAX_NODES)
		return -EINVAL;
	n = &g_nodes[node_id];
	if (!n->valid || !n->pages)
		return -ENODEV;

	mutex_lock(&n->lock);
	if (!rose_virt_to_arena_off(n, w.vaddr - ROSE_NODE_BASE_VADDR(node_id), &arena_off)) {
		mutex_unlock(&n->lock);
		return -EINVAL;        /* not a payload address */
	}
	sid = rose_lut_lookup(n, arena_off);
	if (sid == ROSE_P2_SLOT_NONE || sid >= n->slot_cap) {
		mutex_unlock(&n->lock);
		return -EINVAL;
	}
	s = &n->slots[sid];
	off_in_payload = arena_off - s->payload_off;   /* both band-relative */
	if (s->is_import || off_in_payload + w.len > s->size) {
		mutex_unlock(&n->lock);
		return s->is_import ? -EOPNOTSUPP : -EINVAL;
	}
	/* Entitled: the slot's owner, or a reader holding it (a take pinned it).
	 * The reader check is the one RETURN makes: a subscriber of its topic on
	 * this fd. */
	if (s->owner == f) {
		allowed = true;
	} else if (atomic_read(&s->ref_count) > 0 && s->topic_id >= 0 &&
		   s->topic_id < MAX_TOPICS) {
		struct rose_topic *t = &g_topics[s->topic_id];

		for (j = 0; j < ROSE_MAX_SUBS; j++)
			if (t->subs[j].valid && t->subs[j].owner == f) {
				allowed = true;
				break;
			}
	}
	if (!allowed) {
		mutex_unlock(&n->lock);
		return -EPERM;
	}
	first = (arena_off - n->payload_off) >> PAGE_SHIFT;   /* page index into n->pages[] */
	nr = ((arena_off & ~PAGE_MASK) + w.len + PAGE_SIZE - 1) >> PAGE_SHIFT;
	bv = kvmalloc_array(nr, sizeof(*bv), GFP_KERNEL);
	if (!bv) {
		mutex_unlock(&n->lock);
		return -ENOMEM;
	}
	{
		u64 left = w.len;
		unsigned int po = arena_off & ~PAGE_MASK;

		for (i = 0; i < nr; i++) {
			struct page *pg = READ_ONCE(n->pages[first + i]);
			unsigned int bytes = min_t(u64, left, PAGE_SIZE - po);

			if (!pg) {
				/* Never touched: the device would read zeros, so
				 * use the zero page rather than fault it in. */
				pg = ZERO_PAGE(0);
			}
			bvec_set_page(&bv[i], pg, bytes, po);
			left -= bytes;
			po = 0;
		}
	}
	mutex_unlock(&n->lock);

	fd = fdget(w.fd);
	if (!fd.file) {
		kvfree(bv);
		return -EBADF;
	}
	if (!(fd.file->f_mode & FMODE_WRITE)) {
		fdput(fd);
		kvfree(bv);
		return -EBADF;
	}
	iov_iter_bvec(&it, ITER_SOURCE, bv, nr, w.len);
	init_sync_kiocb(&kiocb, fd.file);
	pos = w.file_off;
	kiocb.ki_pos = pos;
	atomic_inc(&n->io_inflight);
	ret = vfs_iocb_iter_write(fd.file, &kiocb, &it);
	if (atomic_dec_and_test(&n->io_inflight))
		wake_up(&n->io_wq);
	fdput(fd);
	kvfree(bv);

	w.written = ret;
	if (copy_to_user(uarg, &w, sizeof(w)))
		return -EFAULT;
	return ret < 0 ? (int)ret : 0;
}

#include "rose_vine.c"

static long rose_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	void __user *uarg = (void __user *)arg;

	switch (cmd) {
	case ROSE_CREATE_NODE:    return rose_create_node(f, uarg);
	case ROSE_DESTROY_NODE:   return rose_destroy_node(f, (int)arg);
	case ROSE_CREATE_TOPIC:   return rose_create_topic(f, uarg);
	case ROSE_SUBSCRIBE:      return rose_subscribe(f, uarg);
	case ROSE_UNSUBSCRIBE:    return rose_unsubscribe(f, uarg);
	case ROSE_ALLOC_SLOT_P2:  return rose_alloc_slot(f, uarg);
	case ROSE_ALLOC_SLOTS_P2: return rose_alloc_slots(f, uarg);
	case ROSE_WRITE_SLOT:     return rose_write_slot(f, uarg);
	case ROSE_FREE_SLOT:      return rose_free_slot(f, uarg);
	case ROSE_TOPIC_COUNTS:   return rose_topic_counts(f, uarg);
	case ROSE_QUERY:          return rose_query(uarg);
	case ROSE_PUBLISH_FENCED: return rose_publish_fenced(f, uarg);
	case ROSE_GET_TOPICS:     return rose_get_topics(uarg);
	case ROSE_SLOT_WATCH:     return rose_slot_watch(f, uarg);
	case ROSE_PUBLISH_P2:     return rose_publish(f, uarg);
	case ROSE_TAKE_P2:        return rose_take(f, uarg);
	case ROSE_RETURN_SLOT_P2: return rose_return_slot(f, uarg);
	case ROSE_MAP_NODE:       return rose_map_node(f, uarg);
	case ROSE_EXPORT_DMABUF:  return rose_export_dmabuf(f, uarg);
	case ROSE_IMPORT_DMABUF:  return rose_import_dmabuf(f, uarg);
	case ROSE_SLOT_INFO:      return rose_slot_info(f, uarg);
	case ROSE_VINE_PROFILE:   return rose_vine_profile(uarg);
	case ROSE_VINE_LISTEN:    return rose_vine_open(f, uarg, ROSE_VINE_ROLE_RX);
	case ROSE_VINE_CONNECT:   return rose_vine_open(f, uarg, ROSE_VINE_ROLE_TX);
	case ROSE_VINE_EXPORT:    return rose_vine_export(f, uarg);
	case ROSE_VINE_STATUS:    return rose_vine_status(f, uarg);
	case ROSE_MIRROR_CREATE:  return rose_mirror_create(f, uarg);
	case ROSE_MIRROR_PUT:     return rose_mirror_put(f, uarg);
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
	rose_vine_close(f);
	rose_release_owner(f);
	return 0;
}

static const struct file_operations rose_fops = {
	.owner          = THIS_MODULE,
	.open           = rose_open,
	.release        = rose_release,
	.unlocked_ioctl = rose_ioctl,
	.uring_cmd      = rose_uring_cmd,
	.mmap           = rose_mmap,
};

static int __init rose_init(void)
{
	int ret;

	memset(g_nodes, 0, sizeof(g_nodes));
	memset(g_topics, 0, sizeof(g_topics));

	/* The arena must fit below the band's import window with room for at
	 * least one generation of addresses; 3 GB leaves that room. */
	if (!arena_mb || arena_mb > 3072) {
		pr_err("ROSE: arena_mb=%u out of range (1..3072)\n", arena_mb);
		return -EINVAL;
	}
	if (!host_nodes || host_nodes > MAX_NODES ||
	    host_id >= MAX_NODES / host_nodes) {
		pr_err("ROSE: host_id=%u host_nodes=%u do not fit %d bands\n",
		       host_id, host_nodes, MAX_NODES);
		return -EINVAL;
	}

	/* Unbound: a fenced publish blocks its worker on the device, and one slow
	 * device must not hold up another topic's. */
	rose_fence_wq = alloc_workqueue("rose_fence", WQ_UNBOUND, 0);
	if (!rose_fence_wq)
		return -ENOMEM;

	ret = alloc_chrdev_region(&g_devno, 0, 1, DEVICE_NAME);
	if (ret < 0)
		goto err_wq;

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

	{
		int i;

		for (i = 0; i < MAX_NODES; i++)
			INIT_LIST_HEAD(&g_nodes[i].cma_runs);
	}

	/* /dev/rose is a virtual device with no bus and therefore no DMA mask, but
	 * importing a dma-buf means standing in as the importing device
	 * (dma_buf_attach), and with contig_cma it is also the device the CMA runs
	 * are allocated for. Give it a 64-bit mask so the exporter's
	 * dma_map_sgtable() has something valid to work with; the CMA area itself
	 * sits wherever the platform put it for its peripherals. Export maps for
	 * the real importer's device. */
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
	if (host_nodes != MAX_NODES)
		pr_info("ROSE: host %u owns bands [%d, %d); the others are mirrors of other hosts\n",
			host_id, ROSE_LOCAL_LO, ROSE_LOCAL_HI);
	return 0;

err_device:
	class_destroy(g_class);
err_class:
	cdev_del(&g_cdev);
err_cdev:
	unregister_chrdev_region(g_devno, 1);
err_wq:
	destroy_workqueue(rose_fence_wq);
	return ret;
}

static void __exit rose_exit(void)
{
	int i, s;

	/* Pending fenced publishes hold their fd, so the module cannot be unloading
	 * with any outstanding; this only tears the queue down. */
	destroy_workqueue(rose_fence_wq);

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
		if (g_nodes[i].valid) {
			cancel_work_sync(&g_nodes[i].teardown_work);
			rose_free_node_arena(&g_nodes[i]);
		}
	}

	device_destroy(g_class, g_devno);
	class_destroy(g_class);
	cdev_del(&g_cdev);
	unregister_chrdev_region(g_devno, 1);
	pr_info("ROSE: unloaded\n");
}

module_init(rose_init);
module_exit(rose_exit);