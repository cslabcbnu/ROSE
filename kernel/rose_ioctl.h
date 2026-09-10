/* SPDX-License-Identifier: GPL-2.0 */
/*
 * rose_ioctl.h - the kernel/userspace contract for ROSE.
 *
 * Shared by the kernel module (rose_core.c) and the rmw implementation
 * (rmw_rose_cpp). Both trees MUST hold a byte-identical copy: a mismatch changes
 * the encoded command numbers and struct sizes, and shows up as EFAULT/ENOTTY.
 *
 * Ownership: the kernel tracks per-process state by the open file behind
 * /dev/rose, so when a process dies the VFS closes its fd and fops->release
 * drops every reference it held. That lifecycle is independent of the publisher,
 * which is what a userspace scheme cannot offer.
 *
 * The fd is the cleanup and security boundary, but one fd may own several nodes
 * and subscriptions, so data-plane structs carry explicit node_id/sub_id and the
 * kernel validates those against the fd rather than inferring identity from it:
 * DESTROY_NODE, ALLOC/FREE/PUBLISH, EXPORT/IMPORT_DMABUF and SLOT_INFO require
 * the node's owner; TAKE and UNSUBSCRIBE the subscription's owner; RETURN_SLOT a
 * subscriber of the slot's topic. Read-only calls (TOPIC_COUNTS, MAP_NODE) and
 * the shared topic label (CREATE_TOPIC, SUBSCRIBE) are open to any fd.
 *
 * Two generations live here: the legacy topic-arena calls (ioctls 1-12, mostly
 * unimplemented - see the notes below) and the node-arena data plane (20+),
 * which is the one in use.
 */
#ifndef ROSE_IOCTL_H
#define ROSE_IOCTL_H

#ifdef __KERNEL__
#  include <linux/ioctl.h>
#  include <linux/types.h>
#else
#  include <sys/ioctl.h>
#  include <stdint.h>
/* linux/types.h rather than hand-rolled typedefs: it is a UAPI header, usable
 * from userspace C and C++, and it gives byte-for-byte the same __u32/__u64/__s32
 * the kernel side compiles against. Local typedefs made __u64 an `unsigned long`
 * where the kernel's is `unsigned long long` — the same width on LP64, so the
 * ABI matched, but they collided with any other UAPI header in the same
 * translation unit (linux/udmabuf.h, linux/videodev2.h — exactly the headers a
 * dma-buf user needs). */
#  include <linux/types.h>
#endif

#define ROSE_MAGIC           'R'

/* ── name length limits ── */
#define ROSE_NODE_NAME_MAX   64
#define ROSE_TOPIC_NAME_MAX  128
#define ROSE_MAX_TYPE_NAME   128

/* ── capacity limits ── */
#define ROSE_MAX_SUBS        32     /* max subscribers per topic */
#define ROSE_MAX_RING_DEPTH  1024   /* upper bound on QoS depth (ring slots) */

/*
 * ── Legacy topic-VMA layout — SUPERSEDED, kept only for the address bound ──
 *
 * Arenas were once per TOPIC, each its own VMA at ROSE_TOPIC_BASE + id*STRIDE.
 * They are per NODE now (see the node band further down), and nothing maps a
 * topic band any more. ROSE_TOPIC_BASE survives as the upper bound of the node
 * band region: an address below it and at or above ROSE_SYSTEM_BASE is arena
 * memory. ROSE_TOPIC_BASE_ADDR and ROSE_MMAP_OFFSET have no callers.
 */
#define ROSE_TOPIC_BASE      0x550000000000ULL  /* high fixed band, avoids heap/stack */
#define ROSE_TOPIC_STRIDE    0x40000000ULL      /* 1 GiB VA reservation per topic */

#define ROSE_TOPIC_BASE_ADDR(id) \
	(ROSE_TOPIC_BASE + (__u64)(id) * ROSE_TOPIC_STRIDE)

#ifndef ROSE_PAGE_SIZE
#  define ROSE_PAGE_SIZE     4096ULL
#endif
#define ROSE_MMAP_OFFSET(topic_id) ((__u64)(topic_id) * ROSE_PAGE_SIZE)

/* ── QoS. History/Depth and Durability are honoured; Reliability is carried but
 * inert. ── */
enum rose_qos_history {
	ROSE_HISTORY_KEEP_LAST = 0,
	ROSE_HISTORY_KEEP_ALL  = 1,   /* unsupported; field only */
};
enum rose_qos_reliability {
	ROSE_RELIABILITY_BEST_EFFORT = 0,
	ROSE_RELIABILITY_RELIABLE    = 1,  /* downgraded to best-effort */
};
enum rose_qos_durability {
	ROSE_DURABILITY_VOLATILE        = 0,
	/* Supported: the kernel pins a publisher's last messages (bounded by the
	 * QoS depth and the retain_mb budget) so a late joiner receives them.
	 * Retention costs no copy — the pages simply are not reclaimed. Set 0 in
	 * retain_mb to disable and get volatile behaviour back exactly. */
	ROSE_DURABILITY_TRANSIENT_LOCAL = 1,
};

struct rose_qos {
	__u32 history;      /* enum rose_qos_history */
	__u32 depth;        /* ring slot count (KEEP_LAST N) */
	__u32 reliability;  /* enum rose_qos_reliability */
	__u32 durability;   /* enum rose_qos_durability */
};

/* Legacy slot state, unused. The live states are enum rose_p2_state in
 * rose_core.c (FREE / BORROWED / COMMITTED / ZOMBIE). */
enum rose_slot_state {
	ROSE_SLOT_FREE     = 0,
	ROSE_SLOT_BORROWED = 1,
	ROSE_SLOT_READY    = 2,
};

/* ─────────────────────────────────────────────────────────────
 * Node
 * ───────────────────────────────────────────────────────────── */
struct rose_node_info {
	char name[ROSE_NODE_NAME_MAX];
	int  node_id;   /* kernel-returned */
};

/* ─────────────────────────────────────────────────────────────
 * Topic create / subscribe. Used by both create_publisher and
 * create_subscription; a subscriber may create the topic first with only a
 * guess, and the publisher's values are authoritative.
 *
 *   fixed_size : message struct size (introspection size_of_)
 *   seg_size   : upper-bound hint for the variable part, derived by the rmw
 *                layer and overridable with ROSE_SEG_SIZE. Slots are sized
 *                per message, so the kernel only records this - but a loan
 *                reserves its carve window from it, so a topic carrying
 *                camera frames must raise it.
 * ───────────────────────────────────────────────────────────── */
struct rose_topic_info {
	char  topic_name[ROSE_TOPIC_NAME_MAX];
	char  type_name[ROSE_MAX_TYPE_NAME];  /* introspection type name (graph/debug) */
	int   node_id;

	/* publisher-provided (fix arena layout on first create) */
	__u64 fixed_size;   /* message struct size (slot fixed stride basis) */
	__u64 seg_size;     /* per-slot arena segment (variable-part upper bound) */
	struct rose_qos qos;

	/* subscriber-provided */
	int   eventfd;      /* subscriber wakeup fd (on subscribe) */

	/* kernel-returned */
	int   topic_id;
	int   sub_id;       /* on subscribe */
	__u32 ring_depth;   /* actual slot count (= clamped qos.depth) */
	__u64 shm_size;     /* VMA size to map */
	__u64 base_vaddr;   /* fixed address to map (= ROSE_TOPIC_BASE_ADDR(id)) */
	__u64 desc_off;     /* offset of slot descriptor array within the VMA */
	__u64 arena_off;    /* offset of the arena within the VMA */
};

/* ─────────────────────────────────────────────────────────────
 * Legacy topic-arena data plane: ALLOC/COMMIT, TAKE/RETURN, ARENA_EXPAND.
 *
 * UNIMPLEMENTED. rose_ioctl() dispatches none of these and nothing calls them;
 * they return -ENOTTY. Superseded by the node-arena calls in the 20+ range
 * below. Kept so the numbers are not reused.
 * ───────────────────────────────────────────────────────────── */
struct rose_publish_msg {
	int   topic_id;

	/* kernel-returned (ALLOC) */
	__u32 slot_idx;     /* reserved slot */
	__u32 seq;          /* sequence number */
	__u64 seg_off;      /* slot's arena segment start (VMA-relative) */
	__u64 seg_size;     /* segment size (write upper bound) */

	/* userspace-provided (COMMIT) */
	__u64 msg_off;      /* message start offset (VMA-relative; usually seg_off) */
	__u64 msg_size;     /* total bytes written (fixed + variable) */
};

struct rose_take_msg {
	int   topic_id;
	int   sub_id;

	/* kernel-returned */
	__u32 slot_idx;
	__u32 seq;
	__u64 msg_off;      /* message start offset (VMA-relative) */
	__u64 msg_size;     /* message size */
};

struct rose_arena_expand {
	int   topic_id;
	__u64 need_off;      /* VMA-relative; pages must exist up to here */
	__u64 committed_off; /* kernel-returned: populated up to this offset */
};

/* ─────────────────────────────────────────────────────────────
 * Graph queries.
 *
 * UNIMPLEMENTED IN THE KERNEL: rose_ioctl() has no case for ROSE_GET_NODES or
 * ROSE_GET_TOPICS, so both fail with -ENOTTY. rmw_graph.cpp calls them anyway,
 * which means rmw_get_node_names() reports an error and the topic-name queries
 * quietly return an empty list. Graph introspection of ROSE endpoints does not
 * work; add the dispatch cases before relying on it.
 * ───────────────────────────────────────────────────────────── */
#define ROSE_MAX_GRAPH_NODES   256
#define ROSE_MAX_GRAPH_TOPICS  1024

struct rose_node_info_entry {
	int  node_id;
	char name[ROSE_NODE_NAME_MAX];
	char ns[ROSE_NODE_NAME_MAX];
	__u8 valid;
};
struct rose_topic_info_entry {
	int  topic_id;
	char name[ROSE_TOPIC_NAME_MAX];
	char type_name[ROSE_MAX_TYPE_NAME];
	int  publisher_count;
	int  subscriber_count;
	__u8 valid;
};
struct rose_graph_nodes {
	struct rose_node_info_entry nodes[ROSE_MAX_GRAPH_NODES];
	int count;
};
struct rose_graph_topics {
	struct rose_topic_info_entry topics[ROSE_MAX_GRAPH_TOPICS];
	int count;
};

/* ─────────────────────────────────────────────────────────────
 * ioctl command set
 *
 * Large structs (graph) exceed the 14-bit size field of _IO*, so they pass a
 * userspace pointer (uintptr_t) and the kernel does copy_to_user itself.
 * ───────────────────────────────────────────────────────────── */
#define ROSE_CREATE_NODE     _IOWR(ROSE_MAGIC, 1,  struct rose_node_info)
#define ROSE_DESTROY_NODE    _IOW (ROSE_MAGIC, 2,  int)

#define ROSE_CREATE_TOPIC    _IOWR(ROSE_MAGIC, 3,  struct rose_topic_info)  /* publisher */
#define ROSE_SUBSCRIBE       _IOWR(ROSE_MAGIC, 4,  struct rose_topic_info)  /* subscriber */
#define ROSE_UNSUBSCRIBE     _IOW (ROSE_MAGIC, 5,  struct rose_topic_info)

#define ROSE_ALLOC_SLOT      _IOWR(ROSE_MAGIC, 6,  struct rose_publish_msg)
#define ROSE_COMMIT_SLOT     _IOW (ROSE_MAGIC, 7,  struct rose_publish_msg)

#define ROSE_TAKE            _IOWR(ROSE_MAGIC, 8,  struct rose_take_msg)
#define ROSE_RETURN_SLOT     _IOW (ROSE_MAGIC, 9,  struct rose_take_msg)

#define ROSE_ARENA_EXPAND    _IOWR(ROSE_MAGIC, 10, struct rose_arena_expand)

#define ROSE_GET_NODES       _IOW (ROSE_MAGIC, 11, uintptr_t)
#define ROSE_GET_TOPICS      _IOW (ROSE_MAGIC, 12, uintptr_t)

/* ═══════════════════════════════════════════════════════════════════════
 * Node-arena data plane — the live one. Ioctl range 20+.
 *
 * The arena belongs to the NODE, and the hooked allocator materializes messages
 * in it directly (the topic is unknown at malloc time), so publish only
 * registers a slot->topic mapping and copies nothing.
 * ═══════════════════════════════════════════════════════════════════════ */

/* ── Node vaddr band ──
 * Each node gets a fixed 4 GB virtual window so absolute pointers inside a
 * message stay valid in every process that maps the arena. 128 TB of user
 * space / 4 GB is ~30k nodes; ROSE_MAX_NODES caps it well below that.
 */
#define ROSE_SYSTEM_BASE     0x500000000000ULL
#define ROSE_NODE_STRIDE     0x100000000ULL          /* 4 GB per node */
#define ROSE_MAX_NODES       256                     /* bands the region covers */
#define ROSE_NODE_BASE_VADDR(id) \
	(ROSE_SYSTEM_BASE + (__u64)(id) * ROSE_NODE_STRIDE)

/* The whole reserved region. Part of the contract, not an implementation
 * detail: the heap hook uses it to decide whether a pointer is kernel-owned
 * arena memory (and therefore which node owns it) rather than libc's. A
 * process hosting several nodes — every rclcpp component container does —
 * holds live pointers in several bands at once, so "is this mine" can never
 * be a single-band test. */
#define ROSE_SYSTEM_END \
	(ROSE_SYSTEM_BASE + (__u64)ROSE_MAX_NODES * ROSE_NODE_STRIDE)
#define ROSE_NODE_ID_OF_VADDR(p) \
	((__u32)((((__u64)(p)) - ROSE_SYSTEM_BASE) / ROSE_NODE_STRIDE))

/* Node arena internal layout (VMA-relative offsets). */
#define ROSE_P2_META_OFF     0x0                      /* [0 .. 4KB) header */
#define ROSE_P2_META_SIZE    0x1000
#define ROSE_P2_LUT_OFF      ROSE_P2_META_SIZE        /* page->slot LUT (5.7) */
#define ROSE_P2_SLOT_NONE    0xFFFF                   /* LUT empty marker */

/* Allocations of at least this size are routed to the node arena; smaller ones
 * go to libc. Defined here so the kernel and the heap hook agree.
 *
 * Sized to admit sensor payloads and nothing else. Arena routing is a
 * process-global gate, so one ROSE publisher in a component container turns
 * EVERY allocation above the line into a syscall - TF buffers, diagnostics,
 * executor internals, the DDS receive path of delegated topics. Measured under
 * Autoware at 1 KB: 37k ALLOC + 37k FREE ioctls per 20 s for 199 ms of kernel
 * time, against 3.6 ms for the actual pointcloud work. Lidar payloads run 118 KB
 * to 3 MB, so 64 KB keeps all of them arena-resident while dropping ~98% of the
 * ioctl traffic. Smaller payloads are copied inline into the master slot, which
 * beats a round trip to the kernel. */
#define ROSE_P2_SIZE_THRESHOLD  (64 * 1024)

/* ── Request structs. Offsets are within the calling node's arena unless noted. */

/* ALLOC_SLOT_P2: the hooked malloc (or a loan) asks for one slot of `size`
 * bytes. The kernel allocates from the page bitmap, stamps the page->slot LUT
 * and returns the slot id plus the band-relative payload offset; userspace forms
 * the absolute pointer as node_base_vaddr + payload_off. One malloc is one slot,
 * which is what keeps the ptr->slot reverse lookup exact. */
struct rose_p2_alloc {
	__u64 size;          /* in:  requested bytes */
	__u32 slot_id;       /* out: assigned slot */
	__u32 node_id;       /* in:  target node (must be owned by this fd) */
	__u64 payload_off;   /* out: VMA-relative payload start */
};

/* FREE_SLOT: the hooked free hands back a slot by payload offset. The kernel
 * resolves it through the page->slot LUT and checks the reclaim barriers; if any
 * is nonzero the slot goes ZOMBIE and reclaim is deferred. Userspace therefore
 * keeps no ptr->slot table. */
struct rose_p2_free {
	__u64 payload_off;   /* in:  VMA-relative offset of the freed pointer */
	__u32 slot_id;       /* out: slot the kernel resolved (debug) */
	__u32 node_id;       /* in:  owning node */
};

/* PUBLISH_P2: assign a topic to an already-materialized slot and register it in
 * the topic-global table. No payload copy.
 *
 * ref_vaddrs / ref_count: absolute node-arena addresses of payloads the
 * message references (recorded as VAR_ARENA_REF in the flattened image). The
 * message slot itself carries these only as opaque bytes, so the kernel cannot
 * discover them; passing them here lets it pin each referenced slot with the
 * same unreceived-subscriber accounting as the message slot. Without this, a
 * publisher freeing its message right after publish (the normal rclcpp
 * pattern) would reclaim the payload before slow subscribers read it. The
 * kernel resolves each vaddr to a slot through the same page->slot LUT used
 * by FREE_SLOT and mirrors take/return accounting onto it, so a referenced
 * payload always outlives the message that points at it. */
#define ROSE_P2_MAX_REFS 8

/* ROSE_P2_PUB_RELEASE: the publisher is done with the master slot the moment it
 * is registered, so fold the FREE_SLOT that always followed into the publish
 * itself.
 *
 * Measured motivation: a 1 KB message costs 16.9 us of kernel time across ~5.2
 * ioctls, and the per-call cost does not come from the work inside — halving the
 * arena (and with it the slot table the allocator scans) left alloc at 3.68 vs
 * 4.01 us, i.e. unchanged. What is left is syscall round-trip, about 3.3 us a
 * call, and the only way to spend less of it is to make fewer calls.
 *
 * Semantics are exactly ALLOC -> write -> PUBLISH -> FREE, so a slot still held
 * by a subscriber goes to ZOMBIE rather than being reclaimed; the flag changes
 * when ownership is dropped, not whether the lifetime rules apply. */
#define ROSE_P2_PUB_RELEASE  (1u << 0)

struct rose_p2_publish {
	__u32 slot_id;
	__u32 topic_id;
	__u32 node_id;       /* in:  publishing node (must be owned by this fd) */
	__u32 flags;         /* in:  ROSE_P2_PUB_* (was padding, so zero means
			      *      the previous behaviour) */
	__u64 msg_size;
	__u64 ref_vaddrs[ROSE_P2_MAX_REFS];
	__u32 ref_count;
	__u32 seq;
};

/* TAKE_P2: subscriber pulls the next entry for a topic from the topic-global
 * table. The kernel returns which node/slot holds it and its absolute vaddr;
 * userspace lazily maps that node's arena (design 5.5) then reads directly. */
struct rose_p2_take {
	__u32 topic_id;      /* in:  topic to read */
	__u32 sub_id;        /* in:  this fd's subscription id (from SUBSCRIBE) */
	__u32 src_node_id;   /* out: node whose arena holds the message */
	__u32 slot_id;       /* out: slot within that node */
	__u64 vaddr;         /* out: absolute address to read from */
	__u64 msg_size;      /* out: logical size */
	__u32 seq;           /* out: sequence */
	__u32 taken;         /* out: 1 if a message was returned, else 0 */
};

/* RETURN_SLOT_P2: subscriber signals it is done with a taken slot. Drops
 * ref_count; if the slot was ZOMBIE and counts reach zero, it is reclaimed. */
struct rose_p2_return {
	__u32 src_node_id;   /* in: node whose slot was taken */
	__u32 slot_id;       /* in: slot to release */
};

/* MAP_NODE: subscriber asks to map another node's arena into its own address
 * space at that node's fixed band (design 5.5 lazy mapping). After this, the
 * subscriber mmaps /dev/rose with offset encoding the target node id. */
struct rose_p2_map_node {
	__u32 node_id;       /* in:  node whose arena to map */
	__u32 _pad;
	__u64 vaddr;         /* out: base vaddr it will be mapped at */
	__u64 size;          /* out: mappable size */
};

/* TOPIC_COUNTS: live endpoint counts for ONE topic.
 *
 * rmw_publisher_count_matched_subscriptions is not an introspection nicety —
 * rclcpp calls it on every publish and skips the inter-process publish entirely
 * when it does not exceed the intra-process subscriber count. A wrong answer
 * silently drops the topic off the ROSE data plane whenever publisher and
 * subscriber share a process (every rclcpp component container). So the count
 * has to be real, and cheap: ROSE_GET_TOPICS copies the whole ~280KB graph
 * table, which is not something a publish path can afford.
 */
struct rose_topic_counts {
	__u32 topic_id;          /* in  */
	__u32 publisher_count;   /* out */
	__u32 subscriber_count;  /* out */
	__u32 _pad;
};

/* ── Phase 2 ioctls (disjoint range, 20+) ── */
#define ROSE_ALLOC_SLOT_P2   _IOWR(ROSE_MAGIC, 20, struct rose_p2_alloc)
#define ROSE_FREE_SLOT       _IOW (ROSE_MAGIC, 21, struct rose_p2_free)
#define ROSE_PUBLISH_P2      _IOWR(ROSE_MAGIC, 22, struct rose_p2_publish)
#define ROSE_TAKE_P2         _IOWR(ROSE_MAGIC, 23, struct rose_p2_take)
#define ROSE_RETURN_SLOT_P2  _IOW (ROSE_MAGIC, 24, struct rose_p2_return)
#define ROSE_MAP_NODE        _IOWR(ROSE_MAGIC, 25, struct rose_p2_map_node)
#define ROSE_TOPIC_COUNTS    _IOWR(ROSE_MAGIC, 26, struct rose_topic_counts)

/* ─────────────────────────────────────────────────────────────
 * dma-buf: move device buffers and topic memory into each other with no copy
 * (design item 5)
 *
 * EXPORT wraps an already-allocated arena slot in a dma-buf and returns its fd.
 * Hand that fd to a device — a V4L2 capture node in V4L2_MEMORY_DMABUF mode, a
 * GPU, an FPGA — and the device DMAs its output straight into topic memory. The
 * publisher then PUBLISHes the slot as usual and every subscriber reads the
 * bytes the hardware wrote, without a copy anywhere in the path. Nothing in the
 * device driver has to know ROSE exists.
 *
 * Sequence:
 *   ALLOC_SLOT_P2(size)          -> slot_id, payload_off
 *   EXPORT_DMABUF(node, slot)    -> fd
 *   <device DMAs into fd>
 *   PUBLISH_P2(node, slot, ...)
 *
 * IMPORT is the mirror, for when the device owns the allocation (its own
 * allocator, a GPU heap, a carved-out CMA region): the exporter's pages are
 * attached into a reserved region of the node's address band, so they appear at
 * a ROSE virtual address and can be published like any other slot.
 *
 * The exported fd holds a reference on the slot, so the kernel will not reclaim
 * it while a device may still be writing — the arena's ownership model extends
 * to devices without a new mechanism. This is the part a library that maps a
 * publisher's heap cannot do: it does not own the pages, so it cannot lend them
 * to a device or promise they will stay put.
 * ───────────────────────────────────────────────────────────── */
/* EXPORT flag: describe a page-aligned SUB-RANGE of the slot instead of all of it.
 *
 * Exporting the whole slot is right for a raw buffer, and wrong for a slot holding
 * a ROS message: the message struct puts its scalar fields (and ROSE's own loanable
 * header) before the payload array, so a device told to fill the slot from offset 0
 * overwrites the header and lands the payload 32 bytes early. Measured exactly that
 * way -- a 1080p capture published 12 frames the subscriber rejected, because the
 * loanable header had been overwritten with pixel data.
 *
 * With this flag, payload_off and size are INPUTS: payload_off is a slot-relative
 * offset and size a length, both of which must be page-aligned (a dma-buf is made of
 * whole pages). The caller is responsible for having placed the payload on a page
 * boundary within the slot; rmw_rose_cpp does that when it hands out a loan.
 */
#define ROSE_DMABUF_SUBRANGE  0x1u

struct rose_p2_dmabuf {
	__u32 node_id;       /* in:  node owning the arena (owned by this fd) */
	__u32 slot_id;       /* export: in;  import: out */
	__u64 payload_off;   /* export: out (band-relative, = the publish vaddr
			      *   offset), or IN (slot-relative, page-aligned) with
			      *   ROSE_DMABUF_SUBRANGE;
			      *   import: out (same as export out) */
	__u64 size;          /* export: out, page-aligned slot size, or IN
			      *   (page-aligned length) with ROSE_DMABUF_SUBRANGE;
			      * import: in, bytes to take from the dma-buf */
	__s32 fd;            /* export: out, the new dma-buf fd;
			      * import: in, an existing dma-buf fd */
	__u32 flags;         /* ROSE_DMABUF_* ; 0 = whole slot */
};

/* SLOT_INFO: resolve a payload address back to its slot and, crucially, its
 * size. The page->slot LUT already makes the pointer->slot direction O(1); this
 * exposes the size the allocator recorded, which the userspace heap hook needs
 * to implement realloc() correctly. Without it the hook cannot know how many
 * bytes to carry across a resize, and its only honest options are to fail or to
 * lose data. */
struct rose_p2_slot_info {
	__u32 node_id;       /* in:  node owning the arena (owned by this fd) */
	__u32 slot_id;       /* out */
	__u64 payload_off;   /* in:  band-relative offset of the allocation */
	__u64 size;          /* out: bytes the allocation was made with */
	__u32 state;         /* out: enum rose_p2_state */
	__u32 _pad;
};

#define ROSE_SLOT_INFO       _IOWR(ROSE_MAGIC, 29, struct rose_p2_slot_info)

#define ROSE_EXPORT_DMABUF   _IOWR(ROSE_MAGIC, 27, struct rose_p2_dmabuf)
#define ROSE_IMPORT_DMABUF   _IOWR(ROSE_MAGIC, 28, struct rose_p2_dmabuf)

#endif /* ROSE_IOCTL_H */