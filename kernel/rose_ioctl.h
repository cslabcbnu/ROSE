/* SPDX-License-Identifier: GPL-2.0 */
/*
 * rose_ioctl.h — ROSE v2 kernel/userspace contract
 *
 * ROSE materializes each topic as a kernel-owned runtime object (Topic Runtime).
 * This header is the single contract shared by the kernel module (rose_core.c)
 * and the rmw implementation (rmw_rose_cpp). Both the kernel tree and the ROS 2
 * workspace MUST use a byte-identical copy of this file; a mismatch changes the
 * encoded ioctl command numbers / struct sizes and yields EFAULT/ENOTTY.
 *
 * Ownership model: the kernel tracks all per-process state by the open file
 * (struct file *) behind /dev/rose. When a process dies (SIGKILL, OOM, crash),
 * the VFS closes its fd and the kernel's fops->release drops every slot
 * reference held by that process. This is the authoritative, publisher-
 * independent lifecycle that distinguishes ROSE from user-space schemes.
 * Because ownership is keyed on the fd, publish/take structs carry no owner id.
 *
 * Maps to design doc: section 4 (layout), 5 (data plane), 7 (phase-1 scope).
 */
#ifndef ROSE_IOCTL_H
#define ROSE_IOCTL_H

#ifdef __KERNEL__
#  include <linux/ioctl.h>
#  include <linux/types.h>
#else
#  include <sys/ioctl.h>
#  include <stdint.h>
typedef uint8_t  __u8;
typedef uint32_t __u32;
typedef uint64_t __u64;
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
 * ── Topic virtual-address layout (design 4.2) ──
 *
 * Each topic is a single kernel-owned VMA. Every participating process maps it
 * at the SAME virtual address, so pointers inside the arena are valid across
 * all processes (the zero-copy invariant). Mapping uses MAP_FIXED_NOREPLACE so
 * an address clash returns an error instead of silently clobbering an existing
 * mapping (review item 4).
 *
 * The base sits in a high fixed band, far from heap/stack/loaded libraries, to
 * minimize ASLR collisions.
 *
 *   topic_base(id) = ROSE_TOPIC_BASE + id * ROSE_TOPIC_STRIDE
 *
 * ROSE_TOPIC_STRIDE is the virtual-address reservation per topic. Physical
 * pages are populated lazily via ROSE_ARENA_EXPAND, so a large stride costs
 * only address space, not memory.
 *
 * Layout inside a topic VMA:
 *   [0                 .. desc_off)   Metadata   (kernel-written only)
 *   [desc_off          .. arena_off)  Slot descriptors[ring_depth]
 *   [arena_off         .. STRIDE)     Message Arena
 *                                       split into per-slot segments
 *                                       (phase 1: in-segment bump)
 *
 * Phase-1 simplification (design 4.3, review item 3): the arena is divided into
 * ring_depth equal segments; each publish bumps only within its slot's segment.
 * The segment size is the type's variable-part upper-bound hint; if a message
 * exceeds it, publish returns -ENOSPC (backpressure). Unbounded growth without
 * fragmentation is a phase-2 concern (MMU paging).
 */
#define ROSE_TOPIC_BASE      0x550000000000ULL  /* high fixed band, avoids heap/stack */
#define ROSE_TOPIC_STRIDE    0x40000000ULL      /* 1 GiB VA reservation per topic */

#define ROSE_TOPIC_BASE_ADDR(id) \
	(ROSE_TOPIC_BASE + (__u64)(id) * ROSE_TOPIC_STRIDE)

/*
 * mmap() offset convention:
 *   userspace passes  offset = topic_id * PAGE_SIZE
 *   kernel recovers   topic_id = vma->vm_pgoff
 * ROSE_MMAP_OFFSET keeps both sides in agreement and prevents the topic-id
 * drift that a stale/implicit convention would cause.
 */
#ifndef ROSE_PAGE_SIZE
#  define ROSE_PAGE_SIZE     4096ULL
#endif
#define ROSE_MMAP_OFFSET(topic_id) ((__u64)(topic_id) * ROSE_PAGE_SIZE)

/* ── QoS (phase 1: History/Depth active; the rest carried but inert) ──
 * (design 4.5, review item 7)
 */
enum rose_qos_history {
	ROSE_HISTORY_KEEP_LAST = 0,
	ROSE_HISTORY_KEEP_ALL  = 1,   /* phase-1: unsupported, field only */
};
enum rose_qos_reliability {
	ROSE_RELIABILITY_BEST_EFFORT = 0,
	ROSE_RELIABILITY_RELIABLE    = 1,  /* phase-1: downgraded to best-effort */
};
enum rose_qos_durability {
	ROSE_DURABILITY_VOLATILE        = 0,
	ROSE_DURABILITY_TRANSIENT_LOCAL = 1,  /* phase-1: unsupported, field only */
};

struct rose_qos {
	__u32 history;      /* enum rose_qos_history */
	__u32 depth;        /* ring slot count (KEEP_LAST N) */
	__u32 reliability;  /* enum rose_qos_reliability */
	__u32 durability;   /* enum rose_qos_durability */
};

/* ── slot state (design 4.4) ── */
enum rose_slot_state {
	ROSE_SLOT_FREE     = 0,
	ROSE_SLOT_BORROWED = 1,  /* reserved by a publisher, being written */
	ROSE_SLOT_READY    = 2,  /* committed, visible to subscribers */
};

/* ─────────────────────────────────────────────────────────────
 * Node
 * ───────────────────────────────────────────────────────────── */
struct rose_node_info {
	char name[ROSE_NODE_NAME_MAX];
	int  node_id;   /* kernel-returned */
};

/* ─────────────────────────────────────────────────────────────
 * Topic create / subscribe
 *
 * Used by both create_publisher and create_subscription. On first creation the
 * publisher fixes the arena layout via (fixed_size, seg_size, qos):
 *
 *   fixed_size : size of the message struct (introspection size_of_); it sets
 *                the per-slot fixed stride.
 *   seg_size   : per-slot arena segment = upper-bound hint for the variable
 *                part. The rmw layer derives this from the type: bounded types
 *                sum their bounds; unbounded types (Image, PointCloud2) use a
 *                per-type default table, overridable by an environment variable.
 *                The kernel merely reserves/segments by this value.
 *
 * A subscriber joining before the publisher may create the topic with only a
 * best-effort guess; the publisher's layout is authoritative. Kernel policy for
 * reconciling this lives in rose_core.c, not in this contract.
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
 * Publish: ALLOC -> (userspace write) -> COMMIT (design 5.1)
 *
 * Splitting reservation from commit removes the predicted-slot race. ALLOC
 * reserves a slot (BORROWED) and returns its arena segment location. Userspace
 * builds the message there (phase 1: introspection flatten copy) and then
 * COMMITs. Only COMMIT sets READY and signals subscriber eventfds
 * (write-before-signal). Ownership is by fd, so no owner id travels here.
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

/* ─────────────────────────────────────────────────────────────
 * Take / Return (design 5.2)
 *
 * TAKE returns the next committed slot's location and increments ref_count.
 * RETURN decrements ref_count; at zero the kernel may recycle the slot.
 * (Phase-1 plain path may TAKE, restore an owned copy, and RETURN immediately.
 *  In the phase-2 loaned path, RETURN is the real lifetime boundary.)
 * ───────────────────────────────────────────────────────────── */
struct rose_take_msg {
	int   topic_id;
	int   sub_id;

	/* kernel-returned */
	__u32 slot_idx;
	__u32 seq;
	__u64 msg_off;      /* message start offset (VMA-relative) */
	__u64 msg_size;     /* message size */
};

/* ─────────────────────────────────────────────────────────────
 * Arena expansion (design 4.2, method b)
 *
 * Before the bump cursor reaches virtual pages that have no physical backing,
 * userspace (or, in phase 2, the hooked allocator) asks the kernel to populate
 * pages. The kernel maps physical pages within the reserved VA range; the
 * virtual address stays contiguous and identical across processes.
 * ───────────────────────────────────────────────────────────── */
struct rose_arena_expand {
	int   topic_id;
	__u64 need_off;      /* VMA-relative; pages must exist up to here */
	__u64 committed_off; /* kernel-returned: populated up to this offset */
};

/* ─────────────────────────────────────────────────────────────
 * Graph queries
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

#endif /* ROSE_IOCTL_H */
