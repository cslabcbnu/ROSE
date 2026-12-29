/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/* Copyright (c) 2026 Heeseung Jo, AngryOvO */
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
 * Numbering: 1-5 node, topic and subscription labels; 6 QUERY (ABI and
 * geometry); 7 PUBLISH_FENCED; 8 SLOT_WATCH; 9-11 free; 12 GET_TOPICS (the
 * ROSE-native topic graph); 20+ the node-arena data plane. ROSE_QUERY and rose_abi_signature() at the end of this
 * file let the rmw detect a header mismatch at startup.
 */
#ifndef ROSE_IOCTL_H
#define ROSE_IOCTL_H

#ifdef __KERNEL__
#  include <linux/ioctl.h>
#  include <linux/types.h>
#else
#  include <sys/ioctl.h>
#  include <stdint.h>
/* UAPI types rather than local typedefs: byte-identical to the kernel side and
 * free of collisions with other UAPI headers (linux/udmabuf.h, linux/videodev2.h). */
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

/* mmap offsets encode a node id in page units: mmap(/dev/rose, off =
 * node_id * ROSE_PAGE_SIZE) maps that node's band (see rose_node_map.hpp). */
#ifndef ROSE_PAGE_SIZE
#  define ROSE_PAGE_SIZE     4096ULL
#endif

/* ── QoS. Depth and Durability are honoured; History and Reliability are
 * carried but not read by the kernel. ── */
enum rose_qos_history {
	ROSE_HISTORY_KEEP_LAST = 0,
	ROSE_HISTORY_KEEP_ALL  = 1,   /* unsupported; field only */
};
enum rose_qos_reliability {
	ROSE_RELIABILITY_BEST_EFFORT = 0,
	ROSE_RELIABILITY_RELIABLE    = 1,  /* not read by the kernel; the rmw downgrades it */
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

/* ─────────────────────────────────────────────────────────────
 * Node
 * ───────────────────────────────────────────────────────────── */
struct rose_node_info {
	char name[ROSE_NODE_NAME_MAX];
	int  node_id;   /* kernel-returned */
};

/* ─────────────────────────────────────────────────────────────
 * Topic create / subscribe. Used by both create_publisher and
 * create_subscription. The first caller to name a topic fixes its QoS: the
 * ring depth is the first creator's (clamped to ROSE_MAX_RING_DEPTH), and a
 * later TRANSIENT_LOCAL publisher upgrades durability but nothing downgrades
 * it. The kernel reports the values in force in qos.durability and ring_depth.
 *
 *   fixed_size : message struct size (introspection size_of_)
 *   seg_size   : upper-bound hint for the variable part, derived by the rmw
 *                layer and overridable with ROSE_SEG_SIZE; a loan reserves
 *                its carve window from it.
 * Neither is read by the kernel; both are rmw-internal hints carried here.
 *
 * Type identity IS checked. The first endpoint that names a type_name or a
 * layout_hash fixes them for the topic; a later endpoint whose non-empty
 * type_name or non-zero layout_hash differs is refused with -EPROTO, with
 * type_name and layout_hash rewritten to the topic's so the caller can say what
 * it collided with. Empty / zero means unknown and is always accepted (raw
 * ioctl tools), and a known value fills an unknown one in. Two message types
 * can therefore never share a ring, which is what makes reading another
 * process's bytes through a pointer safe.
 * ───────────────────────────────────────────────────────────── */
struct rose_topic_info {
	char  topic_name[ROSE_TOPIC_NAME_MAX];
	char  type_name[ROSE_MAX_TYPE_NAME];  /* in: ROS type ("pkg/msg/Type"); out on -EPROTO */
	int   node_id;

	/* rmw-internal hints, not read by the kernel */
	__u64 fixed_size;   /* message struct size */
	__u64 seg_size;     /* variable-part upper bound (loan carve window) */
	struct rose_qos qos;

	/* subscriber-provided */
	int   eventfd;      /* subscriber wakeup fd (on subscribe) */

	/* kernel-returned */
	int   topic_id;
	int   sub_id;       /* on subscribe */
	__u32 ring_depth;   /* actual slot count (= clamped qos.depth) */

	/* type identity, see above */
	__u64 layout_hash;  /* in: fingerprint of the message layout, 0 = unknown;
	                     * out on -EPROTO: the topic's */
	__u64 reserved[3];  /* zero */
};

/* ─────────────────────────────────────────────────────────────
 * QUERY: what the loaded module was built and loaded with.
 *
 * abi_signature is rose_abi_signature() (end of this file) computed by the
 * module from its copy of this header; the rmw compares it with its own at
 * startup and refuses to run on a mismatch. features folds in the module
 * parameters that switch behaviour off (pfn_map=N, retain_mb=0, ...) and the
 * build options (POISON). The geometry fields replace constants the rmw would
 * otherwise hard-code.
 * ───────────────────────────────────────────────────────────── */
#define ROSE_ABI_VERSION        5   /* bump for a semantic change that leaves
                                     * sizes and ioctl numbers alone */

#define ROSE_FEAT_DMABUF_EXPORT (1u << 0)  /* ROSE_EXPORT_DMABUF works (pfn_map=Y) */
#define ROSE_FEAT_DMABUF_IMPORT (1u << 1)  /* ROSE_IMPORT_DMABUF works */
#define ROSE_FEAT_RETAIN        (1u << 2)  /* TRANSIENT_LOCAL retention enforced */
#define ROSE_FEAT_PFN_MAP       (1u << 3)  /* pfn-mapped arena with write-notify */
#define ROSE_FEAT_QUARANTINE    (1u << 4)  /* freed payload held before reuse */
#define ROSE_FEAT_STALE_DETECT  (1u << 5)  /* generation-encoded addresses */
#define ROSE_FEAT_NEXTFIT       (1u << 6)  /* next-fit slot allocation */
#define ROSE_FEAT_POISON        (1u << 7)  /* freed pages filled with 0x5A */
#define ROSE_FEAT_FENCED_PUBLISH (1u << 8) /* ROSE_PUBLISH_FENCED available */
#define ROSE_FEAT_GRAPH         (1u << 9)  /* ROSE_GET_TOPICS available */
#define ROSE_FEAT_READER_EXPORT (1u << 10) /* ROSE_DMABUF_READER export */
#define ROSE_FEAT_SLOT_WATCH    (1u << 11) /* ROSE_SLOT_WATCH available */
#define ROSE_FEAT_HUGE          (1u << 12) /* huge-page zone (huge_mb > 0) */
#define ROSE_FEAT_DEVICE_FIT    (1u << 13) /* exported slots are re-backed to suit the
                                            * importing device (learned at attach) */

struct rose_query {
	__u32 abi_signature;    /* out: rose_abi_signature() of the module's header */
	__u32 abi_version;      /* out: ROSE_ABI_VERSION */
	__u32 features;         /* out: ROSE_FEAT_* in effect */
	__u32 max_nodes;        /* out */
	__u32 max_topics;       /* out */
	__u32 max_ring_depth;   /* out */
	__u32 page_size;        /* out */
	__u32 max_imports;      /* out: dma-buf imports per node */
	__u64 arena_bytes;      /* out: payload area per node (arena_mb) */
	__u64 import_off;       /* out: band-relative offset of the import window */
	__u64 import_size;      /* out */
	__u64 quarantine_bytes; /* out */
	__u64 retain_bytes;     /* out: per TRANSIENT_LOCAL topic */
	__u64 reserved[3];      /* out: zero */
};

/* ─────────────────────────────────────────────────────────────
 * GET_TOPICS: the ROSE-native topic graph. Topics on the kernel data plane are
 * invisible to DDS discovery, so the rmw merges this list into the graph the
 * delegate reports (rmw_graph.cpp). Nodes need no counterpart: every node has
 * a delegate twin and is already discoverable.
 *
 * The caller provides the array; count comes back as the number of live topics
 * whatever the capacity, so a caller that finds count > capacity grows the
 * array and asks again. Counts are the kernel's own publisher and subscriber
 * registrations, and type_name is empty for a topic created by a raw ioctl
 * tool that never named one.
 * ───────────────────────────────────────────────────────────── */
#define ROSE_MAX_TOPICS        1024

struct rose_graph_topic {
	__u32 topic_id;
	__u32 publisher_count;
	__u32 subscriber_count;
	__u32 durability;       /* enum rose_qos_durability in force */
	char  name[ROSE_TOPIC_NAME_MAX];
	char  type_name[ROSE_MAX_TYPE_NAME];
};

struct rose_get_topics {
	__u64 entries;          /* in:  user pointer to struct rose_graph_topic[capacity] */
	__u32 capacity;         /* in:  entries the array holds */
	__u32 count;            /* out: live topics; min(count, capacity) were written */
};

/* ─────────────────────────────────────────────────────────────
 * ioctl command set
 *
 * ───────────────────────────────────────────────────────────── */
#define ROSE_CREATE_NODE     _IOWR(ROSE_MAGIC, 1,  struct rose_node_info)
#define ROSE_DESTROY_NODE    _IOW (ROSE_MAGIC, 2,  int)

#define ROSE_CREATE_TOPIC    _IOWR(ROSE_MAGIC, 3,  struct rose_topic_info)  /* publisher */
#define ROSE_SUBSCRIBE       _IOWR(ROSE_MAGIC, 4,  struct rose_topic_info)  /* subscriber */
#define ROSE_UNSUBSCRIBE     _IOW (ROSE_MAGIC, 5,  struct rose_topic_info)

#define ROSE_QUERY           _IOR (ROSE_MAGIC, 6,  struct rose_query)
/* 7 is ROSE_PUBLISH_FENCED, defined with the node-arena calls below; 8-10 free */

#define ROSE_GET_TOPICS      _IOWR(ROSE_MAGIC, 12, struct rose_get_topics)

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
#define ROSE_P2_LUT_OFF      ROSE_P2_META_SIZE        /* page->slot LUT */
#define ROSE_P2_SLOT_NONE    0xFFFFFFFFu               /* LUT empty marker */

/* Allocations of at least this size are routed to the node arena; smaller ones
 * go to libc. Defined here so the kernel and the heap hook agree.
 *
 * Sized to admit sensor payloads and nothing else: arena routing is a
 * process-global gate, so one ROSE publisher in a component container turns
 * EVERY allocation above the line into an ALLOC/FREE ioctl pair (TF buffers,
 * diagnostics, executor internals, the DDS receive path of delegated topics),
 * while 64 KB still keeps lidar and camera payloads arena-resident. Smaller
 * payloads are copied inline into the master slot, which beats a round trip to
 * the kernel. */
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

/* ALLOC_SLOTS_P2: several slots of one size in one call, so a publisher that
 * allocates the same size every message (a frame, a message master) pays the
 * round trip once per batch and hands the rest out from a userspace cache. Each
 * slot is exactly what ALLOC_SLOT_P2 would have returned; the call stops at the
 * first failure and reports how many it got (0 got = the failure's errno). */
#define ROSE_P2_ALLOC_BATCH 8
struct rose_p2_alloc_batch {
	__u64 size;                              /* in:  requested bytes, each */
	__u32 node_id;                           /* in:  target node */
	__u32 count;                             /* in:  wanted (1..8); out: got */
	__u32 slot_id[ROSE_P2_ALLOC_BATCH];      /* out */
	__u64 payload_off[ROSE_P2_ALLOC_BATCH];  /* out */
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
#define ROSE_P2_MAX_FREES 4   /* deferred frees a publish can carry */

/* ROSE_P2_PUB_RELEASE: the publisher is done with the master slot the moment it
 * is registered, so the FREE_SLOT that would follow is folded into the publish.
 *
 * Motivation: per-message kernel time is dominated by syscall round trips, not
 * by the work inside them, so the only way to spend less is to make fewer calls.
 *
 * Semantics are exactly ALLOC -> write -> PUBLISH -> FREE, so a slot still held
 * by a subscriber goes to ZOMBIE rather than being reclaimed; the flag changes
 * when ownership is dropped, not whether the lifetime rules apply. */
#define ROSE_P2_PUB_RELEASE  (1u << 0)
/* Also drop the publisher's ownership of every slot listed in ref_vaddrs, once
 * the publish has pinned them for its subscribers. For a payload the publisher
 * will never touch again (an adopted dma-buf, rose_adopt_dmabuf) this replaces
 * one FREE_SLOT per reference, and it is the only way to release a reference
 * of a fenced publish, which pins it only when the fence signals. */
#define ROSE_P2_PUB_RELEASE_REFS (1u << 1)

struct rose_p2_publish {
	__u32 slot_id;
	__u32 topic_id;
	__u32 node_id;       /* in:  publishing node (must be owned by this fd) */
	__u32 flags;         /* in:  ROSE_P2_PUB_*; 0 = plain publish */
	__u64 msg_size;
	__u64 ref_vaddrs[ROSE_P2_MAX_REFS];
	__u32 ref_count;
	__u32 seq;           /* out: assigned sequence */
	/* Frees that were due earlier and rode along: payload offsets (this node)
	 * of slots the publisher's free() gave up since its last publish. Each is
	 * handled exactly as FREE_SLOT would have, before the publish. */
	__u32 free_count;    /* in:  0..ROSE_P2_MAX_FREES */
	__u32 _pad;          /* zero */
	__u64 free_offs[ROSE_P2_MAX_FREES];
};

/* TAKE_P2: subscriber pulls the next entry for a topic from the topic-global
 * table. The kernel returns which node/slot holds it and its absolute vaddr;
 * userspace lazily maps that node's arena then reads directly. */
/* ROSE_P2_TAKE_RETURN: return (ret_node_id, ret_slot_id) first, exactly as
 * RETURN_SLOT_P2 would; its result lands in ret_err and does not fail the take.
 * A reader that is done with message k when it asks for k+1 saves a syscall.
 * ROSE_P2_TAKE_DRAIN: consume the subscription's eventfd count in the kernel,
 * under the topic lock, so the read() that preceded every take goes away. */
#define ROSE_P2_TAKE_RETURN  (1u << 0)
#define ROSE_P2_TAKE_DRAIN   (1u << 1)

struct rose_p2_take {
	__u32 topic_id;      /* in:  topic to read */
	__u32 sub_id;        /* in:  this fd's subscription id (from SUBSCRIBE) */
	__u32 src_node_id;   /* out: node whose arena holds the message */
	__u32 slot_id;       /* out: slot within that node */
	__u64 vaddr;         /* out: absolute address to read from */
	__u64 msg_size;      /* out: logical size */
	__u32 seq;           /* out: sequence */
	__u32 taken;         /* out: 1 if a message was returned, else 0 */
	__u32 flags;         /* in:  ROSE_P2_TAKE_*; 0 = plain take */
	__u32 ret_node_id;   /* in:  ROSE_P2_TAKE_RETURN: node of the slot to return */
	__u32 ret_slot_id;   /* in:  ROSE_P2_TAKE_RETURN: that slot */
	__s32 ret_err;       /* out: that return's result, 0 or -errno */
};

/* RETURN_SLOT_P2: subscriber signals it is done with a taken slot. Drops
 * ref_count; if the slot was ZOMBIE and counts reach zero, it is reclaimed. */
struct rose_p2_return {
	__u32 src_node_id;   /* in: node whose slot was taken */
	__u32 slot_id;       /* in: slot to release */
};

/* MAP_NODE: ask where a node's arena maps (its fixed band) and how big the
 * mapping is. Any node, the caller's own included; no ownership check. The
 * caller then mmaps /dev/rose with the offset encoding that node id (lazy
 * mapping on first contact). */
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
 * has to be real, and cheap: a whole-graph query (the legacy GET_TOPICS would
 * have copied a ~280KB table) is not something a publish path can afford.
 */
struct rose_topic_counts {
	__u32 topic_id;          /* in  */
	__u32 publisher_count;   /* out */
	__u32 subscriber_count;  /* out */
	__u32 _pad;
};

/* ── Node-arena ioctls (disjoint range, 20+) ── */
#define ROSE_ALLOC_SLOT_P2   _IOWR(ROSE_MAGIC, 20, struct rose_p2_alloc)
#define ROSE_FREE_SLOT       _IOW (ROSE_MAGIC, 21, struct rose_p2_free)
#define ROSE_PUBLISH_P2      _IOWR(ROSE_MAGIC, 22, struct rose_p2_publish)
#define ROSE_TAKE_P2         _IOWR(ROSE_MAGIC, 23, struct rose_p2_take)
#define ROSE_RETURN_SLOT_P2  _IOW (ROSE_MAGIC, 24, struct rose_p2_return)
#define ROSE_MAP_NODE        _IOWR(ROSE_MAGIC, 25, struct rose_p2_map_node)
#define ROSE_TOPIC_COUNTS    _IOWR(ROSE_MAGIC, 26, struct rose_topic_counts)

/* ─────────────────────────────────────────────────────────────
 * dma-buf: move device buffers and topic memory into each other with no copy.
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
 * overwrites the header and misplaces the payload, and the subscriber rejects
 * every frame.
 *
 * With this flag, payload_off and size are INPUTS: payload_off is a slot-relative
 * offset and size a length, both of which must be page-aligned (a dma-buf is made of
 * whole pages). The caller is responsible for having placed the payload on a page
 * boundary within the slot; rmw_rose_cpp does that when it hands out a loan.
 */
#define ROSE_DMABUF_SUBRANGE  0x1u
/*
 * A SUBSCRIBER exporting a message it has taken, so a device can read the
 * message where it lies (an accelerator's input, for instance). The caller need
 * not own the node: it must hold a subscription on the topic of the master slot
 * named by slot_id, which must be a published (COMMITTED or ZOMBIE) message.
 * Requires SUBRANGE, and payload_off is then the BAND offset of the payload as
 * the reader sees it (vaddr - ROSE_NODE_BASE_VADDR(node)), because the payload
 * may lie in the master slot, in a slot the master references, or in the import
 * window. The slot that actually holds the payload is pinned and reported back
 * in slot_id; the fd is read-only. The pin keeps the pages alive after the
 * reader returns the message, until the device closes the fd - so a slow device
 * holds the publisher's arena, exactly as a slow reader would.
 */
#define ROSE_DMABUF_READER    0x2u

struct rose_p2_dmabuf {
	__u32 node_id;       /* in:  node owning the arena (owned by this fd) */
	__u32 slot_id;       /* export: in;  import: out */
	__u64 payload_off;   /* export: out (band-relative, = the publish vaddr
			      *   offset), or IN (slot-relative, page-aligned) with
			      *   ROSE_DMABUF_SUBRANGE;
			      *   import: out (same as export out) */
	__u64 size;          /* export: out, page-aligned slot size, or IN
			      *   (page-aligned length) with ROSE_DMABUF_SUBRANGE;
			      * import: in, bytes to take from the dma-buf, 0 = the
			      *   whole dma-buf; capped at the band's import window
			      *   (ROSE_DMA_IMPORT_SIZE in rose_core.c, 512 MB) */
	__s32 fd;            /* export: out, the new dma-buf fd;
			      * import: in, an existing dma-buf fd */
	__u32 flags;         /* export: ROSE_DMABUF_*, 0 = whole slot;
			      * import: must be 0 */
};

/* SLOT_INFO: resolve a payload address back to its slot and, crucially, its
 * size. The page->slot LUT already makes the pointer->slot direction O(1); this
 * exposes the size the allocator recorded, which the userspace heap hook needs
 * to implement realloc() correctly. Without it the hook cannot know how many
 * bytes to carry across a resize, and its only honest options are to fail or to
 * lose data. */
/* Slot lifecycle, as SLOT_INFO reports it:
 *   FREE -> BORROWED (alloc) -> COMMITTED (publish) -> ZOMBIE (freed while
 *   still referenced) -> FREE. */
enum rose_p2_state {
	ROSE_S_FREE = 0,
	ROSE_S_BORROWED,
	ROSE_S_COMMITTED,
	ROSE_S_ZOMBIE,
};

struct rose_p2_slot_info {
	__u32 node_id;       /* in:  node owning the arena (owned by this fd) */
	__u32 slot_id;       /* out */
	__u64 payload_off;   /* in:  band-relative offset of the allocation */
	__u64 size;          /* out: bytes the allocation was made with */
	__u32 state;         /* out: enum rose_p2_state */
	__u32 _pad;
};

#define ROSE_SLOT_INFO       _IOWR(ROSE_MAGIC, 29, struct rose_p2_slot_info)
#define ROSE_ALLOC_SLOTS_P2  _IOWR(ROSE_MAGIC, 30, struct rose_p2_alloc_batch)

/* io_uring: IORING_OP_URING_CMD on /dev/rose. The ring needs IORING_SETUP_SQE128
 * (the request rides in the SQE's command area). cmd_op selects:
 *
 *   ROSE_URING_TAKE   an asynchronous TAKE_P2. The SQE's cmd area holds a
 *                     struct rose_p2_take (topic_id, sub_id, flags, ret_*);
 *                     sqe->addr points at a struct rose_p2_take the kernel
 *                     fills when a message is there - at once if one is
 *                     waiting, otherwise from the publish that delivers it.
 *                     That buffer must not cross a page. CQE res is 0, or
 *                     -ECANCELED when the subscription or the ring went away.
 *                     One outstanding take per subscription (-EBUSY otherwise).
 *                     A subscription with a take outstanding is not signalled
 *                     through its eventfd for that message. */
#define ROSE_URING_TAKE      _IOWR(ROSE_MAGIC, 40, struct rose_p2_take)

/* WRITE_SLOT: write [vaddr, vaddr+len) of a slot this fd may read (a slot it
 * has taken, or one it owns) to a file at file_off, from the slot's own pages.
 * The file is the caller's (opened with O_DIRECT for the intended use); the
 * write goes through the VFS with a page-vector iterator, so the device reads
 * the slot directly and no copy is made. The arena is a pfn mapping, which is
 * why a plain O_DIRECT write() from the slot's address would be refused by the
 * kernel - this is the way a recorder gets the bytes to disk without touching
 * them. Alignment is the file's: with O_DIRECT, vaddr, len and file_off must be
 * multiples of the device's logical block size (vaddr is page-aligned when it
 * is a message payload). Synchronous: returns when the write has completed.
 * Imported (adopted) buffers are refused. */
struct rose_p2_write {
	__u64 vaddr;         /* in:  absolute address inside a mapped band */
	__u64 len;           /* in:  bytes */
	__u64 file_off;      /* in:  offset in the file */
	__s32 fd;            /* in:  the file */
	__u32 flags;         /* in:  0 */
	__s64 written;       /* out: bytes written, or -errno */
};
#define ROSE_WRITE_SLOT      _IOWR(ROSE_MAGIC, 41, struct rose_p2_write)

/* ROSE_URING_WRITE: WRITE_SLOT as an io_uring command (SQE128; the struct
 * rose_p2_write rides in the command area, file_off/len/fd as for WRITE_SLOT).
 * Asynchronous: the slot is pinned with a reader reference while the write is
 * in flight, so the caller may return its loan right after submitting; the
 * CQE's res is the byte count or -errno, and the pin is dropped at completion.
 * Entitlement is checked at submission exactly as WRITE_SLOT checks it. */
#define ROSE_URING_WRITE     _IOWR(ROSE_MAGIC, 42, struct rose_p2_write)

#define ROSE_EXPORT_DMABUF   _IOWR(ROSE_MAGIC, 27, struct rose_p2_dmabuf)
#define ROSE_IMPORT_DMABUF   _IOWR(ROSE_MAGIC, 28, struct rose_p2_dmabuf)

/* ─────────────────────────────────────────────────────────────
 * PUBLISH_FENCED: publish when a dma_fence signals.
 *
 * The export path hands a slot to a device as a dma-buf; the device reports
 * completion as a sync_file. Passing that fd here lets the kernel publish the
 * slot the moment the fence signals, so no CPU thread has to wait for the
 * device and then issue PUBLISH_P2. Everything PUBLISH_P2 checks is checked
 * up front (owner, slot BORROWED, topic, flags) so a bad request fails in the
 * caller's context; the ring entry itself is made when the fence signals, with
 * the sequence number assigned then (pub.seq comes back 0 and deferred 1). A
 * fence that is already signalled publishes immediately (deferred 0, seq
 * valid). A fence that signals with an error, or does not signal within
 * timeout_ms (0 = 1000), drops the publish and releases the slot if
 * ROSE_P2_PUB_RELEASE was set - the message never reaches subscribers, and
 * the kernel logs one line. The slot stays BORROWED and owned by the caller
 * until then, so the caller must not free or reuse it after this call.
 * ───────────────────────────────────────────────────────────── */
struct rose_p2_publish_fenced {
	struct rose_p2_publish pub;  /* as PUBLISH_P2; pub.seq is 0 when deferred */
	__s32 fence_fd;      /* in:  sync_file fd; the kernel takes its own reference */
	__u32 timeout_ms;    /* in:  0 = 1000 */
	__u32 deferred;      /* out: 1 = queued behind the fence, 0 = published now */
	__u32 _pad;          /* zero */
};
#define ROSE_PUBLISH_FENCED  _IOWR(ROSE_MAGIC, 7,  struct rose_p2_publish_fenced)

/* ─────────────────────────────────────────────────────────────
 * SLOT_WATCH: an eventfd signalled once, when the slot is reclaimed.
 *
 * The moment a slot goes FREE is the moment its memory is nobody's: every
 * subscriber has returned it, every retention and dma-buf pin is gone. For an
 * adopted device buffer (rose_adopt_dmabuf) that is exactly when the device
 * may write into it again, so a driver's buffer ring can be requeued
 * deterministically instead of on a depth heuristic. One watcher per slot,
 * armed by the node's owner; the eventfd is written once and released. A slot
 * that is already FREE answers -ENOENT, a slot already watched -EBUSY. Tearing
 * the arena down signals every armed watcher so no waiter hangs.
 * ───────────────────────────────────────────────────────────── */
struct rose_slot_watch {
	__u32 node_id;       /* in: node owning the arena (owned by this fd) */
	__u32 slot_id;       /* in: slot to watch (alloc, import or adopt gave it) */
	__s32 eventfd;       /* in: signalled once with 1 when the slot is reclaimed */
	__u32 _pad;          /* zero */
};
#define ROSE_SLOT_WATCH      _IOW (ROSE_MAGIC, 8,  struct rose_slot_watch)

/* ═══════════════════════════════════════════════════════════════════════
 * ROSE Vine, step 1: mirror arenas.
 *
 * A mirror arena is the receiving host's copy of a band that belongs to a node
 * on another host. It sits at the same virtual address as on the sender, so a
 * message placed in it is read through the pointers it was published with: no
 * serialization and no pointer rewriting. It is a node like any other for the
 * reader (same TAKE, RETURN, MAP_NODE, mmap); what differs is who decides
 * where a message goes: the sender did, and the receiver only places it.
 *
 * Band ownership across hosts: the module parameters host_id and host_nodes
 * give each host the id range [host_id*host_nodes, (host_id+1)*host_nodes).
 * CREATE_NODE allocates inside that range only; mirrors live outside it. With
 * the defaults (host_id=0, host_nodes=ROSE_MAX_NODES) a host owns every band
 * and no mirror can be created, which is today's single-host behaviour.
 *
 * The Vine commands are not part of rose_abi_signature(): they are additive,
 * and an rmw built without them keeps matching the kernel.
 *
 * Step 1 has no network. MIRROR_PUT takes the bytes from the caller, which is
 * what a test program needs; the receive path will call the same kernel code.
 * ═══════════════════════════════════════════════════════════════════════ */

/* VINE_PROFILE: what a host has to have in common with another for a message
 * image to mean the same thing on both. Messages cross hosts unconverted, so
 * nothing here is negotiated or translated: two hosts either agree on all of it
 * or do not exchange ROSE messages. A host hands its profile to the other when
 * they connect, and MIRROR_CREATE checks the one it is given.
 *
 * This covers what the kernel decides (where bands and payload areas are, how
 * slots are sized) and the machine properties a memory image depends on. It
 * does not cover the layout of a message type, which the compiler and the C++
 * library decide; that is checked per topic through its layout hash. Hosts
 * that follow the same 64-bit C++ ABI (x86-64 and aarch64 Linux with the same
 * library do) agree on both. */
#define ROSE_VINE_PROFILE_VERSION  1
#define ROSE_VINE_BYTE_ORDER       0x01020304u   /* stored natively: reads back swapped on the other endianness */

struct rose_vine_profile {
	__u32 version;       /* ROSE_VINE_PROFILE_VERSION */
	__u32 byte_order;    /* ROSE_VINE_BYTE_ORDER as this host stores it */
	__u32 word_bits;     /* pointer width: 64 */
	__u32 page_size;     /* slots are whole pages, so offsets are multiples of it */
	__u32 host_id;       /* this host's number */
	__u32 host_nodes;    /* bands per host */
	__u32 abi;           /* rose_abi_signature() of the kernel */
	__u32 _pad;
	__u64 system_base;   /* ROSE_SYSTEM_BASE */
	__u64 node_stride;   /* ROSE_NODE_STRIDE */
	__u64 arena_bytes;   /* per-node arena size */
	__u64 payload_off;   /* where the payload area starts in a band */
	__u64 payload_size;  /* size of one generation of the payload area */
};

/* MIRROR_CREATE: create the mirror of remote band node_id, owned by this fd
 * (closing the fd drops it like any node). remote is the profile of the host
 * that owns the band.
 *   -EINVAL  node_id is in this host's own range, or not in remote's
 *   -EPROTO  the two hosts' profiles differ; the kernel log names the field
 *   -EEXIST  the band already has a mirror */
struct rose_mirror_create {
	__u32 node_id;       /* in:  band id on the publishing host */
	__u32 _pad;          /* zero */
	struct rose_vine_profile remote;   /* in: the publishing host's profile */
	char  name[ROSE_NODE_NAME_MAX];    /* in: label for logs */
};

/* MIRROR_PUT: place one message in a mirror arena at the addresses it had on
 * the sender and register it in a local topic's ring. seg[0] is the message
 * (master) slot; seg[1..] are the slots it points into, exactly the list the
 * sender gave PUBLISH_P2 as ref_vaddrs. Each segment occupies whole pages
 * starting at a page-aligned virt_off.
 *
 * The receiver owns the copy's lifetime: the message is released to its
 * subscribers at once (as PUBLISH_P2 with both RELEASE flags), so its pages
 * come back when the last local reader returns it, or immediately if the
 * topic has no subscriber.
 *
 * -EADDRINUSE: some page of the message still belongs to an earlier message
 * that a local reader has not returned (the sender reused the address first).
 * Nothing is placed and the incoming message is dropped; mirror_conflict_total
 * counts these. */
#define ROSE_MIRROR_MAX_SEGS  (ROSE_P2_MAX_REFS + 1)

struct rose_mirror_seg {
	__u64 virt_off;      /* in: band-relative offset of the slot on the sender */
	__u64 size;          /* in: bytes */
	__u64 data;          /* in: user pointer to the bytes */
};

struct rose_mirror_put {
	__u32 node_id;       /* in:  the mirror (must be owned by this fd) */
	__u32 topic_id;      /* in:  local topic to register in */
	__u32 seg_count;     /* in:  1..ROSE_MIRROR_MAX_SEGS */
	__u32 seq;           /* out: sequence assigned by the local ring */
	__u64 msg_size;      /* in:  logical message size, as PUBLISH_P2 */
	struct rose_mirror_seg seg[ROSE_MIRROR_MAX_SEGS];
};

/* ── Vine links: messages between two hosts ──
 *
 * A link carries the messages of some local topics to one other host, in one
 * direction. The fd that opens it owns it: closing the fd ends the link and
 * drops what it holds (its subscriptions on the sending side; its mirrors and
 * its place as the topics' publisher on the receiving side). An fd carries one
 * link. Publishers and subscribers are not involved: a publisher publishes as
 * always and the kernel reads the topic's ring like any subscriber; on the
 * other host the kernel places each message in the mirror of the band it came
 * from and registers it in the local topic's ring, where subscribers take it.
 *
 *   sending host:    VINE_CONNECT, then VINE_EXPORT per topic
 *   receiving host:  VINE_LISTEN
 *
 * The two ends exchange profiles first and carry nothing if they differ.
 * proto picks what the bytes travel on; the messages, their framing and what
 * each end does with them are the same for both:
 *   ROSE_VINE_TCP  a TCP connection. Every message arrives, in order; a slow
 *                  receiver slows the link, and the ring skips to the newest.
 *   ROSE_VINE_UDP  UDP datagrams, one per fragment, nothing resent: a message
 *                  with a lost fragment is dropped.
 * IPv4 only. A receiving end serves one sending host at a time.
 *
 * A UDP endpoint whose address is a multicast group is a group link. CONNECT:
 * every message is sent once, to the group, however many hosts ask for it.
 * LISTEN: the host joins the group and receives what the sending host sends
 * to it; what it sends back (its profile, its requests) goes to that host
 * alone. */
#define ROSE_VINE_TCP  1
#define ROSE_VINE_UDP  2

struct rose_vine_endpoint {
	__u32 proto;     /* ROSE_VINE_TCP or ROSE_VINE_UDP */
	__u32 addr;      /* IPv4 address in network byte order; LISTEN: local address, 0 = any; or a group */
	__u16 port;      /* host byte order */
	__u16 flags;     /* CONNECT: ROSE_VINE_F_* */
	__u32 local;     /* group links: this host's address on the interface to use, 0 = the
	                  * routing table's choice; otherwise zero */
};

/* CONNECT: advertise every topic that has a publisher on this host, without a
 * VINE_EXPORT per topic. */
#define ROSE_VINE_F_ALL   1

/* VINE_EXPORT: advertise a topic over this (connecting) link, by name. Nothing
 * is sent until the other host asks for the topic, which it does while it has a
 * subscriber on it; the topic need not exist yet. The other fields are unused
 * (the topic's own type and QoS are advertised). */
struct rose_vine_export {
	char  topic_name[ROSE_TOPIC_NAME_MAX];
	char  type_name[ROSE_MAX_TYPE_NAME];
	__u64 layout_hash;
	struct rose_qos qos;
};

#define ROSE_VINE_ST_IDLE       0   /* sending: not connected; receiving: no peer yet */
#define ROSE_VINE_ST_UP         1   /* profiles exchanged and equal */
#define ROSE_VINE_ST_REFUSED    2   /* the other host's profile differs (see the kernel log) */

struct rose_vine_status {
	__u32 role;          /* 0 none, 1 sending, 2 receiving */
	__u32 proto;
	__u32 state;         /* ROSE_VINE_ST_* */
	__u32 exports;       /* sending: topics advertised to the other host */
	__u32 requested;     /* sending: of those, asked for by it; receiving: topics asked of it */
	__u32 held;          /* sending: messages whose pages the network stack still refers to */
	struct rose_vine_profile peer;   /* valid once state is UP or REFUSED */
	__u64 tx_msgs;       /* messages sent */
	__u64 tx_bytes;      /* their payload bytes */
	__u64 tx_skipped;    /* not sent: device buffer, or the send failed */
	__u64 rx_msgs;       /* messages placed and registered */
	__u64 rx_bytes;
	__u64 rx_conflict;   /* dropped: a local reader still held the address */
	__u64 rx_incomplete; /* dropped: a fragment never arrived (UDP) */
	__u64 rx_refused;    /* dropped: unknown or refused topic, foreign band */
	__u64 rx_bad;        /* malformed wire messages */
	__u64 tx_sends;      /* send calls that carried messages (UDP: datagrams) */
	__u64 tx_records;    /* messages or fragments in them */
};

#define ROSE_MIRROR_CREATE   _IOWR(ROSE_MAGIC, 50, struct rose_mirror_create)
#define ROSE_VINE_LISTEN     _IOW (ROSE_MAGIC, 53, struct rose_vine_endpoint)
#define ROSE_VINE_CONNECT    _IOW (ROSE_MAGIC, 54, struct rose_vine_endpoint)
#define ROSE_VINE_EXPORT     _IOW (ROSE_MAGIC, 55, struct rose_vine_export)
#define ROSE_VINE_STATUS     _IOR (ROSE_MAGIC, 56, struct rose_vine_status)
#define ROSE_VINE_PROFILE    _IOR (ROSE_MAGIC, 52, struct rose_vine_profile)
#define ROSE_MIRROR_PUT      _IOWR(ROSE_MAGIC, 51, struct rose_mirror_put)

/* ─────────────────────────────────────────────────────────────
 * ABI signature: FNV-1a over every live ioctl command value (each encodes its
 * argument size), the address-band constants, and ROSE_ABI_VERSION. Kernel and
 * rmw each compute it from their own copy of this header; ROSE_QUERY carries
 * the kernel's, and a difference means the two were built from different
 * headers. Any struct-size or numbering change shows up here without anyone
 * having to remember a version bump.
 * ───────────────────────────────────────────────────────────── */
static inline __u32 rose_abi_mix(__u32 h, __u64 v)
{
	int i;

	for (i = 0; i < 8; i++) {
		h ^= (__u32)(v & 0xff);
		h *= 16777619u;
		v >>= 8;
	}
	return h;
}

static inline __u32 rose_abi_signature(void)
{
	__u32 h = 2166136261u;

	h = rose_abi_mix(h, ROSE_ABI_VERSION);
	h = rose_abi_mix(h, ROSE_SYSTEM_BASE);
	h = rose_abi_mix(h, ROSE_NODE_STRIDE);
	h = rose_abi_mix(h, ROSE_MAX_NODES);
	h = rose_abi_mix(h, ROSE_MAX_SUBS);
	h = rose_abi_mix(h, ROSE_MAX_RING_DEPTH);
	h = rose_abi_mix(h, ROSE_P2_META_SIZE);
	h = rose_abi_mix(h, ROSE_P2_SIZE_THRESHOLD);
	h = rose_abi_mix(h, ROSE_P2_MAX_REFS);
	h = rose_abi_mix(h, ROSE_CREATE_NODE);
	h = rose_abi_mix(h, ROSE_DESTROY_NODE);
	h = rose_abi_mix(h, ROSE_CREATE_TOPIC);
	h = rose_abi_mix(h, ROSE_SUBSCRIBE);
	h = rose_abi_mix(h, ROSE_UNSUBSCRIBE);
	h = rose_abi_mix(h, ROSE_QUERY);
	h = rose_abi_mix(h, ROSE_PUBLISH_FENCED);
	h = rose_abi_mix(h, ROSE_SLOT_WATCH);
	h = rose_abi_mix(h, ROSE_GET_TOPICS);
	h = rose_abi_mix(h, ROSE_ALLOC_SLOT_P2);
	h = rose_abi_mix(h, ROSE_ALLOC_SLOTS_P2);
	h = rose_abi_mix(h, ROSE_URING_TAKE);
	h = rose_abi_mix(h, ROSE_WRITE_SLOT);
	h = rose_abi_mix(h, ROSE_URING_WRITE);
	h = rose_abi_mix(h, ROSE_P2_MAX_FREES);
	h = rose_abi_mix(h, ROSE_FREE_SLOT);
	h = rose_abi_mix(h, ROSE_PUBLISH_P2);
	h = rose_abi_mix(h, ROSE_TAKE_P2);
	h = rose_abi_mix(h, ROSE_RETURN_SLOT_P2);
	h = rose_abi_mix(h, ROSE_MAP_NODE);
	h = rose_abi_mix(h, ROSE_TOPIC_COUNTS);
	h = rose_abi_mix(h, ROSE_EXPORT_DMABUF);
	h = rose_abi_mix(h, ROSE_IMPORT_DMABUF);
	h = rose_abi_mix(h, ROSE_SLOT_INFO);
	return h;
}

#endif /* ROSE_IOCTL_H */