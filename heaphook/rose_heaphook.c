// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/*
 * rose_heaphook.c - LD_PRELOAD malloc/free interception for ROSE.
 *
 * Allocations of size_threshold or more are routed to the calling node's arena
 * via ioctl(ROSE_ALLOC_SLOT_P2). The returned slot lives at a fixed node-band
 * address that is identical in every process, so pointers inside a message stay
 * valid across the pub/sub boundary - which is what lets publish share the
 * payload instead of copying it. Smaller allocations fall through to libc.
 *
 * One hooked malloc is one kernel slot, so a freed pointer maps back to exactly
 * one slot. Every large malloc/free is therefore a syscall.
 *
 * Routing is off until two things hold: the process has created a node (the rmw
 * layer opens /dev/rose, issues ROSE_CREATE_NODE and calls
 * rose_heaphook_attach()), and it holds at least one ROSE-native publisher
 * (rose_heaphook_publish_enable() raises arena_enabled). Until both hold, and
 * for any allocation the kernel refuses, the hook falls back to libc.
 *
 * A carve window (see rose_heaphook_carve_begin) overrides all of this: while
 * one is active, allocations of any size are served from inside a loaned slot.
 */

#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <pthread.h>

#include "rose_ioctl.h"

/* ── libc originals, resolved lazily via dlsym(RTLD_NEXT) ── */
static void *(*real_malloc)(size_t)          = NULL;
static void  (*real_free)(void *)            = NULL;
static void *(*real_calloc)(size_t, size_t)  = NULL;
static void *(*real_realloc)(void *, size_t) = NULL;

/* Recursion guard: dlsym() and our own ioctl path may allocate, and while inside
 * the hook those must go straight to libc. __thread rather than thread_local,
 * which can trigger a dynamic-init allocation. */
static __thread int in_hook __attribute__((tls_model("initial-exec"))) = 0;

/* Allocations of this size or more go to the arena; smaller ones go to libc.
 * Equality lands in the arena on purpose: a payload exactly at the threshold
 * that fell through to libc would be copied inline by publish. Overridable via
 * ROSE_SIZE_THRESHOLD (bytes), since where the arena starts paying off depends
 * on the workload. */
static size_t size_threshold = ROSE_P2_SIZE_THRESHOLD;
static int threshold_read;

/* ROSE device fd and this process's node id. Set up by rose_heaphook_attach(),
 * which the rmw layer calls right after ROSE_CREATE_NODE. Attaching alone does
 * not route anything: arena_enabled is raised by rose_heaphook_publish_enable()
 * once a native publisher exists in this process, and only if attached. Until
 * then everything falls through to libc.
 *
 * rose_node_id is the node NEW allocations are drawn from — the most recently
 * created one. It is deliberately NOT used to classify existing pointers: a
 * process routinely hosts many nodes (every rclcpp component container loads
 * ~10), so by the time a payload is freed the "current" node has usually moved
 * on. Classification goes through the band region instead, and the owning node
 * is recovered from the pointer itself. Getting this wrong hands arena memory
 * to libc free(), which aborts the process with "free(): invalid pointer". */
static int  rose_fd       = -1;
static int  rose_node_id  = -1;
static int  arena_enabled = 0;
static uint64_t node_base_vaddr = 0;
static int  ever_attached = 0;

/* Bands this process owns, i.e. nodes it created (as opposed to bands it merely
 * mapped to read another node's published payloads). Only our own slots may be
 * handed back with ROSE_FREE_SLOT. */
static unsigned char node_owned[ROSE_MAX_NODES];

/* calloc during dlsym bootstrap: glibc's dlsym may call calloc before we've
 * resolved real_calloc. Serve those from a tiny static buffer. */
static char boot_buf[65536];
static size_t boot_off = 0;

static void *boot_serve(size_t size, int zero)
{
        size_t a = (size + 15) & ~((size_t)15);
        size_t off = __sync_fetch_and_add(&boot_off, a);
        if (off + a > sizeof(boot_buf))
                return NULL;
        void *p = boot_buf + off;
        if (zero)
                memset(p, 0, size);
        return p;
}

static void resolve_libc(void)
{
	if (!real_malloc)
		real_malloc  = dlsym(RTLD_NEXT, "malloc");
	if (!real_free)
		real_free    = dlsym(RTLD_NEXT, "free");
	if (!real_calloc)
		real_calloc  = dlsym(RTLD_NEXT, "calloc");
	if (!real_realloc)
		real_realloc = dlsym(RTLD_NEXT, "realloc");
}

/* Is this pointer kernel-owned arena memory (any node's band, not just the
 * current one)? A true answer means libc must never see the pointer. */
static inline int in_arena(void *ptr)
{
	uintptr_t p = (uintptr_t)ptr;
	if (!ever_attached)          // arena never used in this process
		return 0;
	return p >= ROSE_SYSTEM_BASE && p < ROSE_SYSTEM_END;
}

/* ── Slot cache ──
 *
 * A publisher asks for the same sizes over and over: the frame, the message
 * master. ROSE_ALLOC_SLOTS_P2 fetches ROSE_ALLOC_BATCH (default 4) of a size at
 * once and the rest wait here, so the round trip is paid once per batch. Only
 * never-published slots live here; a published slot has readers the kernel
 * accounts for, and goes back through it. Exact size match, because the kernel
 * recorded the size at ALLOC and realloc() asks for it back. ROSE_ALLOC_BATCH=0
 * or 1 turns the cache off, which keeps the one-ioctl-per-slot shape measurable. */
#define CACHE_MAX 32
static struct { int node; uint64_t size; uint32_t slot; uint64_t off; } cache[CACHE_MAX];
static int cache_n;
static int alloc_batch = -1;
static pthread_mutex_t cache_lock = PTHREAD_MUTEX_INITIALIZER;

static int batch_size(void)
{
	if (alloc_batch < 0) {
		const char *e = getenv("ROSE_ALLOC_BATCH");
		long v = e ? strtol(e, NULL, 0) : 4;
		alloc_batch = (v < 0) ? 0 : (v > ROSE_P2_ALLOC_BATCH ? ROSE_P2_ALLOC_BATCH : (int)v);
	}
	return alloc_batch;
}

/* One slot of `size` in `node`: from the cache, else a batch is fetched and
 * the first of it returned. Nonzero means "serve it yourself with ALLOC_SLOT_P2"
 * (cache off, cache full, or the kernel refused). */
__attribute__((visibility("default")))
int rose_heaphook_alloc_slot(int node, size_t size, uint32_t *slot, unsigned long long *off)
{
	const int batch = batch_size();
	struct rose_p2_alloc_batch b;
	int i, ret = -1;

	if (batch < 2 || rose_fd < 0)
		return -1;
	pthread_mutex_lock(&cache_lock);
	for (i = cache_n - 1; i >= 0; i--) {
		if (cache[i].node == node && cache[i].size == size) {
			*slot = cache[i].slot;
			*off = cache[i].off;
			cache[i] = cache[--cache_n];
			ret = 0;
			goto out;
		}
	}
	if (cache_n + batch - 1 > CACHE_MAX)
		goto out;
	memset(&b, 0, sizeof(b));
	b.size = size;
	b.node_id = (uint32_t)node;
	b.count = (uint32_t)batch;
	if (ioctl(rose_fd, ROSE_ALLOC_SLOTS_P2, &b) != 0 || b.count == 0)
		goto out;
	*slot = b.slot_id[0];
	*off = b.payload_off[0];
	for (i = 1; i < (int)b.count; i++) {
		cache[cache_n].node = node;
		cache[cache_n].size = size;
		cache[cache_n].slot = b.slot_id[i];
		cache[cache_n].off = b.payload_off[i];
		cache_n++;
	}
	ret = 0;
out:
	pthread_mutex_unlock(&cache_lock);
	return ret;
}

/* Ask the kernel for a slot; returns the arena pointer or NULL on failure. */
static void *arena_alloc(size_t size)
{
	struct rose_p2_alloc a;
	uint32_t slot;
	unsigned long long off;

	memset(&a, 0, sizeof(a));
	a.size = size;
	a.node_id = rose_node_id;
	if (rose_heaphook_alloc_slot(rose_node_id, size, &slot, &off) == 0) {
		a.slot_id = slot;
		a.payload_off = off;
	} else if (ioctl(rose_fd, ROSE_ALLOC_SLOT_P2, &a) != 0) {
		return NULL;
	}

	/* absolute vaddr = node base + payload offset */
	return (void *)(uintptr_t)(node_base_vaddr + a.payload_off);
}

/* ── Deferred frees ──
 *
 * free() of a published payload used to be one FREE_SLOT each. With
 * ROSE_FREE_DEFER (default 1) it is parked here and rides on the node's next
 * publish (rose_p2_publish.free_offs), where the kernel does exactly what
 * FREE_SLOT did. Bounded: past PEND_MAX, or with no publisher to carry them,
 * frees go the old way. Slots parked when the process exits are freed with the
 * fd, as every slot is. */
#define PEND_MAX 16
static struct { int node; uint64_t off; } pend[PEND_MAX];
static int pend_n;
static int free_defer = -1;
static pthread_mutex_t pend_lock = PTHREAD_MUTEX_INITIALIZER;

static int defer_enabled(void)
{
	if (free_defer < 0) {
		const char *e = getenv("ROSE_FREE_DEFER");
		free_defer = !(e && e[0] == '0');
	}
	return free_defer;
}

__attribute__((visibility("default")))
unsigned rose_heaphook_take_frees(int node, unsigned long long *offs, unsigned max)
{
	unsigned got = 0;
	int i, w = 0;

	if (!pend_n)
		return 0;
	pthread_mutex_lock(&pend_lock);
	for (i = 0; i < pend_n; i++) {
		if (pend[i].node == node && got < max)
			offs[got++] = pend[i].off;
		else
			pend[w++] = pend[i];
	}
	pend_n = w;
	pthread_mutex_unlock(&pend_lock);
	return got;
}

/* How big is this arena allocation? The kernel recorded the size at alloc time
 * and resolves the pointer through the same page->slot LUT free() uses. Needed
 * by realloc(), which otherwise cannot know how many bytes to carry over.
 * Returns 0 if the pointer is not a live arena allocation of ours. */
static size_t arena_size(void *ptr)
{
	struct rose_p2_slot_info si;
	uint32_t id = ROSE_NODE_ID_OF_VADDR(ptr);

	if (id >= ROSE_MAX_NODES || !node_owned[id])
		return 0;

	memset(&si, 0, sizeof(si));
	si.node_id = id;
	si.payload_off = (uintptr_t)ptr - ROSE_NODE_BASE_VADDR(id);
	if (ioctl(rose_fd, ROSE_SLOT_INFO, &si) != 0)
		return 0;
	return (size_t)si.size;
}

/* Return a slot to the kernel by payload offset; the kernel resolves it through
 * its page->slot LUT and decides whether to free or defer. Userspace keeps no
 * ptr->slot table of its own. */
static void arena_free(void *ptr)
{
	struct rose_p2_free fr;
	uint32_t id = ROSE_NODE_ID_OF_VADDR(ptr);

	/* Recover the owner from the address, not from rose_node_id: the payload
	 * may well have been allocated under a different node of this process. */
	if (id >= ROSE_MAX_NODES || !node_owned[id])
		return;   /* another node's published payload — the kernel reclaims
			   * it by refcount; nothing for us to release here. */

	memset(&fr, 0, sizeof(fr));
	fr.payload_off = (uintptr_t)ptr - ROSE_NODE_BASE_VADDR(id);
	fr.node_id = id;
	if (defer_enabled() && arena_enabled) {
		pthread_mutex_lock(&pend_lock);
		if (pend_n < PEND_MAX) {
			pend[pend_n].node = (int)id;
			pend[pend_n].off = fr.payload_off;
			pend_n++;
			pthread_mutex_unlock(&pend_lock);
			return;
		}
		pthread_mutex_unlock(&pend_lock);
	}
	ioctl(rose_fd, ROSE_FREE_SLOT, &fr);
}

/* ── public attach/detach, called by the rmw layer ── */
__attribute__((visibility("default")))
void rose_heaphook_attach(int fd, int node_id)
{
	if (node_id < 0 || node_id >= ROSE_MAX_NODES)
		return;

	rose_fd = fd;
	node_owned[node_id] = 1;
	ever_attached = 1;

	if (!threshold_read) {
		const char *env = getenv("ROSE_SIZE_THRESHOLD");
		threshold_read = 1;
		if (env) {
			unsigned long v = strtoul(env, NULL, 0);
			if (v >= 64)          /* below this the hook thrashes on churn */
				size_threshold = (size_t)v;
		}
	}

	/* Pin the arena to the FIRST node this process creates. ROSE_PUBLISH_P2
	 * requires every referenced payload to lie in the publishing node's band,
	 * so all payloads in a process must come from one band - otherwise a
	 * container's second node publishes data the kernel rejects with -EINVAL.
	 * rmw_publish reads this back through rose_heaphook_arena_node(). */
	if (rose_node_id < 0) {
		rose_node_id    = node_id;
		node_base_vaddr = ROSE_NODE_BASE_VADDR(node_id);
	}
}

/* The band new allocations come from, or -1 if the arena is not attached.
 * rmw_publish uses this for its master slot so it lands beside the payloads. */
__attribute__((visibility("default")))
int rose_heaphook_arena_node(void)
{
	return rose_node_id;
}

__attribute__((visibility("default")))
void rose_heaphook_detach(void)
{
	rose_fd       = -1;
	rose_node_id  = -1;
	arena_enabled = 0;
	/* node_owned/ever_attached are deliberately sticky: payloads handed out
	 * earlier are still live and must keep being recognized as arena memory
	 * rather than being passed to libc free(). */
}

/* Publisher-presence gate: arena routing is on only while this process holds at
 * least one ROSE-native publisher. The rmw layer bumps this from
 * rmw_create_publisher and drops it from rmw_destroy_publisher; refcounted so
 * several native publishers in one process compose. The lock covers pub_refs;
 * arena_enabled itself stays a plain int, read on the malloc hot path. */
static int pub_refs = 0;
static pthread_mutex_t pub_refs_lock = PTHREAD_MUTEX_INITIALIZER;

/* Per-thread arena-routing suspend, used by rmw_take around the restore that
 * rebuilds an application-owned message. Those buffers are never published and
 * never need a shared address, so routing them into the arena only costs a
 * kernel round trip per message plus footprint the ring has to reclaim.
 *
 * Thread-local because other threads keep publishing; counted so nesting is
 * safe. free() is unaffected - it classifies by address, so buffers allocated
 * before a suspend still return to the arena. */
static __thread int route_suspend __attribute__((tls_model("initial-exec"))) = 0;

__attribute__((visibility("default")))
void rose_heaphook_route_suspend(void)
{
	route_suspend++;
}

__attribute__((visibility("default")))
void rose_heaphook_route_resume(void)
{
	if (route_suspend > 0)
		route_suspend--;
}

__attribute__((visibility("default")))
void rose_heaphook_publish_enable(void)
{
	pthread_mutex_lock(&pub_refs_lock);
	if (++pub_refs == 1 && rose_fd >= 0)
		arena_enabled = 1;
	pthread_mutex_unlock(&pub_refs_lock);
}

__attribute__((visibility("default")))
void rose_heaphook_publish_disable(void)
{
	pthread_mutex_lock(&pub_refs_lock);
	if (pub_refs > 0 && --pub_refs == 0)
		arena_enabled = 0;
	pthread_mutex_unlock(&pub_refs_lock);
}


/* ── loan carve window (per thread) ──
 *
 * Makes an unbounded payload loanable. Without it, borrow_loaned_message() hands
 * out a message object, the application resizes its vector into a SEPARATE arena
 * block, and publish transfers the object to the kernel without destroying it -
 * so nothing ever frees the vector. That leaked one payload per publish.
 *
 * Instead the rmw reserves a page-aligned tail inside the loaned slot and opens
 * a carve window over it, so the resize lands in the slot itself: freed with the
 * slot, page-aligned (which is what lets a device be pointed at it), and needing
 * no reference tracking.
 *
 * A bump allocator, not a heap - a loan is filled once and published. free() on
 * a carved pointer is a no-op because the slot owns those bytes; classifying by
 * address is what makes that safe.
 *
 * Several windows can be live on one thread. A V4L2 capture loop borrows one
 * slot per driver buffer and hands them all to the driver before the first frame
 * arrives, and they complete in the driver's order, not the borrow order. So the
 * two needs are separated: serving uses the one active window (the most recent
 * borrow, since fill follows borrow), while free() must recognise a pointer from
 * ANY live loan. Hence a registry with one entry marked active. */

/* (cameras) x (driver buffers per camera), e.g. 16 cameras x 4 driver buffers.
 * Fixed size and never allocated, because this code runs inside malloc; about
 * 1.5 KB per thread, paid only by threads that borrow. Registering past the end
 * would leave a loan with no window and send its resize outside the slot. */
#define CARVE_MAX 64

struct carve_region {
	unsigned char *base;
	size_t len;
	size_t used;
};
static __thread struct carve_region carve_reg[CARVE_MAX]
	__attribute__((tls_model("initial-exec")));
static __thread int carve_n __attribute__((tls_model("initial-exec")));
static __thread int carve_cur __attribute__((tls_model("initial-exec"))) = -1;
static size_t carve_page;

static int carve_find(const void *base)
{
	int i;

	for (i = 0; i < carve_n; i++)
		if (carve_reg[i].base == (const unsigned char *)base)
			return i;
	return -1;
}

/* Register a window and make it the one allocations are served from. Returns 0, or -1 if
 * this thread already holds CARVE_MAX loans -- reported rather than silently ignored,
 * because ignoring it would let the next resize land outside the slot. */
__attribute__((visibility("default")))
int rose_heaphook_carve_begin(void *base, size_t len)
{
	if (!carve_page)
		carve_page = (size_t)sysconf(_SC_PAGESIZE);
	if (carve_n >= CARVE_MAX)
		return -1;
	carve_reg[carve_n].base = (unsigned char *)base;
	carve_reg[carve_n].len  = len;
	carve_reg[carve_n].used = 0;
	carve_cur = carve_n++;
	return 0;
}

/* Point serving back at an already-registered window; what rose_activate_loan()
 * calls. Returns -1 if the window is not registered, i.e. the loan was already
 * published or returned.
 *
 * malloc sees a size, not a destination, so the hook otherwise has to assume the
 * newest loan. A capture loop breaks that: it borrows every slot up front and
 * then writes into whichever one the driver completes, so an allocation for an
 * old loan would land in the newest one's slot. */
__attribute__((visibility("default")))
int rose_heaphook_carve_activate(const void *base)
{
	int i;

	/* NULL means "nothing is being filled": stop serving without retiring a
	 * window. An open window swallows EVERY allocation on the thread, so a
	 * capture loop's ordinary work would otherwise land inside a loaned slot and
	 * be freed with it. Serving is opt-in between activate(msg) and
	 * activate(NULL). */
	if (!base) {
		carve_cur = -1;
		return 0;
	}
	i = carve_find(base);
	if (i < 0)
		return -1;
	carve_cur = i;
	return 0;
}

/* Bytes handed out of one window. The rmw reads this at publish to learn how much of the
 * reservation is live payload. Keyed by base rather than implicit, so a loan published
 * long after a later one was borrowed still gets its own number. */
__attribute__((visibility("default")))
size_t rose_heaphook_carve_used(const void *base)
{
	const int i = carve_find(base);

	return i < 0 ? 0 : carve_reg[i].used;
}

__attribute__((visibility("default")))
void rose_heaphook_carve_end(void *base)
{
	const int i = carve_find(base);

	if (i < 0)
		return;
	carve_reg[i] = carve_reg[--carve_n];
	/* Serve from the newest survivor. Any choice is defensible -- the application is
	 * between messages at this point -- but the newest is the one a borrow/fill loop is
	 * about to touch, and it keeps the common single-loan case exact. */
	carve_cur = carve_n ? carve_n - 1 : -1;
}

/* Serve from the active window if the request fits.
 *
 * Alignment is 64 for a small request and a whole page for anything page-sized
 * or larger. The page rule keeps the payload's alignment independent of fill
 * order: a message is not only its payload, so setting Image's frame_id string
 * before resizing `data` would otherwise push the frame off the page boundary
 * and make the dma-buf export refuse with EPROTO. */
static void *carve_serve(size_t size)
{
	struct carve_region *r;
	size_t off, align;

	if (carve_cur < 0 || !size)
		return NULL;
	r = &carve_reg[carve_cur];
	align = size >= carve_page ? carve_page : 64u;
	off = (r->used + align - 1u) & ~(align - 1u);
	if (off > r->len || size > r->len - off)
		return NULL;          /* does not fit: caller falls back, publish refuses */
	r->used = off + size;
	return r->base + off;
}

/* Is this pointer inside ANY live window? free() uses it to do nothing, because the slot
 * owns those bytes. Every live loan is checked, not just the active one: a loan returned
 * while a later one is being filled still has to have its destructor's free() ignored. */
static int in_carve(const void *p)
{
	int i;

	for (i = 0; i < carve_n; i++)
		if ((const unsigned char *)p >= carve_reg[i].base &&
		    (const unsigned char *)p < carve_reg[i].base + carve_reg[i].len)
			return 1;
	return 0;
}

/* Which window a pointer belongs to; realloc needs the region to bound its copy. */
static struct carve_region *carve_owner(const void *p)
{
	int i;

	for (i = 0; i < carve_n; i++)
		if ((const unsigned char *)p >= carve_reg[i].base &&
		    (const unsigned char *)p < carve_reg[i].base + carve_reg[i].len)
			return &carve_reg[i];
	return NULL;
}

/* ── intercepted entry points ── */

void *malloc(size_t size)
{
	if (!real_malloc) {
                /* dlsym itself allocates; guard against hook<->ld.so recursion */
                if (in_hook)
                        return boot_serve(size, 0);
                in_hook = 1;
                resolve_libc();
                in_hook = 0;
                if (!real_malloc)
                        return boot_serve(size, 0);
        }

	if (in_hook || route_suspend)
		return real_malloc(size);

	/* Inside a loan's window every allocation belongs to the message being
	 * filled and must land in the slot.
	 *
	 * Checked BEFORE the size threshold, and that ordering matters: a loanable
	 * slot carries no VarEntry table, so the subscriber follows the object's own
	 * pointers and every one of them has to be an arena address. With the
	 * threshold first, a small member fell through to libc and the object went
	 * out pointing into the publisher's heap - Image's frame_id is a std::string,
	 * and any name past SSO's 15 characters is a ~22-byte allocation. The
	 * threshold is an economics rule for ordinary traffic; inside a loan it is
	 * correctness, at any size. */
	{
		void *c = carve_serve(size);
		if (c)
			return c;
	}

	if (!arena_enabled || size < size_threshold)
		return real_malloc(size);

	in_hook = 1;
	void *p = arena_alloc(size);
	in_hook = 0;

	if (p)
		return p;
	return real_malloc(size);   /* fallback if kernel refused */
}

void free(void *ptr)
{
	if (!ptr)
		return;
	/* boot buffer pointers: never freed */
	if ((char *)ptr >= boot_buf && (char *)ptr < boot_buf + sizeof(boot_buf))
		return;

	/* Carved bytes are part of a slot the kernel owns; releasing them individually
	 * would hand back a fragment of a live slot. Checked before in_arena() because a
	 * carved pointer is also an arena address. */
	if (in_carve(ptr))
		return;

	if (in_arena(ptr)) {
		in_hook = 1;
		arena_free(ptr);
		in_hook = 0;
		return;
	}
	if (!real_free) {
                if (in_hook)
                        return;
                in_hook = 1;
                resolve_libc();
                in_hook = 0;
                if (!real_free)
                        return;
        }
        real_free(ptr);
}

void *calloc(size_t nmemb, size_t size)
{
	size_t total = nmemb * size;

	if (!real_calloc) {
                if (in_hook)
                        return boot_serve(total, 1);
                in_hook = 1;
                resolve_libc();
                in_hook = 0;
                if (!real_calloc)
                        return boot_serve(total, 1);
        }

	if (in_hook || route_suspend)
		return real_calloc(nmemb, size);

	/* Same rule as malloc: inside a loan window every size is served from the slot. */
	{
		void *c = carve_serve(total);
		if (c) {
			memset(c, 0, total);
			return c;
		}
	}

	/* Same routing rule as malloc(): at or above size_threshold goes to the
	 * arena, honouring the ROSE_SIZE_THRESHOLD override. */
	if (!arena_enabled || total < size_threshold)
		return real_calloc(nmemb, size);

	in_hook = 1;
	void *p = arena_alloc(total);
	in_hook = 0;
	if (p) {
		memset(p, 0, total);
		return p;
	}
	return real_calloc(nmemb, size);
}

void *realloc(void *ptr, size_t size)
{
	if (!real_realloc) {
                if (in_hook)
                        return ptr ? NULL : boot_serve(size, 0);
                in_hook = 1;
                resolve_libc();
                in_hook = 0;
                if (!real_realloc)
                        return ptr ? NULL : boot_serve(size, 0);
        }

	/* Carved bytes first, for the reason free() checks them first: a carved
	 * pointer is also an arena address, but arena_size() would report the whole
	 * SLOT and the copy would run off the end of the block being grown.
	 *
	 * A bump allocator cannot resize in place, so this allocates and copies
	 * within the window. Per-block sizes are not recorded; the bytes from ptr to
	 * the top of the window bound the old block, and copying min(that, size) is
	 * safe because everything between is in the same slot. */
	if (in_carve(ptr)) {
		struct carve_region *r = carve_owner(ptr);
		size_t old_size = (size_t)((r->base + r->used) - (const unsigned char *)ptr);
		void *np;

		if (size == 0)
			return NULL;       /* free() on a carved pointer is a no-op anyway */
		np = carve_serve(size);
		if (!np) {
			errno = ENOMEM;
			return NULL;       /* old block untouched, per realloc(3) */
		}
		memcpy(np, ptr, size < old_size ? size : old_size);
		return np;
	}

	/* An arena allocation cannot grow in place - the page bitmap may have handed
	 * the following pages to someone else - so allocate anew, copy and release
	 * the old slot. The old size comes from the kernel via ROSE_SLOT_INFO; if it
	 * cannot be established, fail rather than guess, since returning NULL
	 * without freeing leaves the caller's pointer valid. */
	if (in_arena(ptr)) {
		size_t old_size;
		void *np;

		if (size == 0) {           /* realloc(p, 0) == free(p) */
			free(ptr);
			return NULL;
		}

		in_hook = 1;
		old_size = arena_size(ptr);
		in_hook = 0;
		if (old_size == 0) {
			errno = ENOMEM;
			return NULL;       /* old block untouched, per realloc(3) */
		}

		np = malloc(size);
		if (!np)
			return NULL;       /* old block untouched */
		memcpy(np, ptr, old_size < size ? old_size : size);
		free(ptr);
		return np;
	}

	/* A non-arena pointer belongs to libc whatever the hook state. */
	return real_realloc(ptr, size);
}