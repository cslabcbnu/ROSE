// SPDX-License-Identifier: Apache-2.0
/*
 * rose_heaphook.c — LD_PRELOAD malloc/free interception for ROSE Phase 2.
 *
 * Large allocations (> ROSE_P2_SIZE_THRESHOLD) are routed to the calling node's
 * kernel arena via ioctl(ROSE_ALLOC_SLOT_P2); the returned slot lives at a
 * fixed node-band vaddr that is identical in every process, so pointers inside
 * the message stay valid across the pub/sub boundary (zero-copy invariant).
 * Small allocations fall through to libc, keeping the arena for big messages
 * only (design 5.3) and avoiding pollution/fragmentation.
 *
 * Design points enforced here:
 *   - recursion guard (design 4): the hook itself must never re-enter malloc
 *   - size filter (5.3): threshold split between arena and libc
 *   - 1:1 slot model (5.6/5.7 stage 1): one hooked malloc == one kernel slot,
 *     so a freed pointer maps back to exactly one slot
 *
 * Stage 1 is correctness-first: every large malloc/free is a syscall. The TLS
 * chunk cache (5.6) that amortizes syscalls is a later optimization.
 *
 * The arena is only usable once this process has created a node (the rmw layer
 * opens /dev/rose and issues ROSE_CREATE_NODE). Until then — and for any
 * allocation the kernel refuses — we fall back to libc so the process still runs.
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

/* Recursion guard (design 4). dlsym() and our own ioctl path may allocate;
 * while inside the hook we must serve allocations from libc directly, never
 * re-enter the arena path. __thread avoids the dynamic-init allocation that a
 * C++ thread_local can trigger. */
static __thread int in_hook __attribute__((tls_model("initial-exec"))) = 0;

/* Allocations at or above this go to the arena.
 *
 * Two changes from the original `size <= ROSE_P2_SIZE_THRESHOLD` test. The
 * comparison is now strict, because at exactly the threshold the payload fell
 * back to libc and the publish path copied it inline instead — measured as a
 * non-monotonic dip, 64 KB costing 282 us against 183 us at 256 KB. And the
 * value is overridable, because where the arena starts paying for itself is a
 * property of the workload, not a constant: ROSE_SIZE_THRESHOLD in bytes. */
static size_t size_threshold = ROSE_P2_SIZE_THRESHOLD;
static int threshold_read;

/* ROSE device fd and this process's node id. Set up by rose_heaphook_attach(),
 * which the rmw layer calls right after ROSE_CREATE_NODE. Until attached,
 * arena_enabled == 0 and everything falls through to libc.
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

/* Ask the kernel for a slot; returns the arena pointer or NULL on failure. */
static void *arena_alloc(size_t size)
{
	struct rose_p2_alloc a;

	memset(&a, 0, sizeof(a));
	a.size = size;
	a.node_id = rose_node_id;
	if (ioctl(rose_fd, ROSE_ALLOC_SLOT_P2, &a) != 0)
		return NULL;

	/* absolute vaddr = node base + payload offset */
	return (void *)(uintptr_t)(node_base_vaddr + a.payload_off);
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

/* Return a slot to the kernel. We pass the payload offset; the kernel reverse-
 * looks-up the slot via its LUT (design 5.7, method B) and handles defer/ZOMBIE.
 * Userspace keeps no ptr->slot table. */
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

	/* Pin the arena to the FIRST node this process creates and keep it there.
	 * ROSE_PUBLISH_P2 validates that every referenced payload vaddr lies in
	 * the publishing node's band, so all payloads in a process must come from
	 * one band — otherwise a container's second node publishes a message
	 * whose data the kernel rejects with -EINVAL. One arena per process is
	 * also what the design assumes ("the kernel resolves the calling fd's
	 * node"); it just was not enforced. rmw_publish reads this back through
	 * rose_heaphook_arena_node() so both sides pick the same band. */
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

/* ── publisher-presence gate ──
 * arena routing is ON only while this process holds >= 1 ROSE-native
 * publisher. The rmw layer bumps this from rmw_create_publisher (native path)
 * and drops it from rmw_destroy_publisher. Refcounted so multiple native
 * publishers in one process compose correctly. Guarded by arena_enabled's
 * companions; the flag itself stays a plain int read on the malloc hot path. */
static int pub_refs = 0;
static pthread_mutex_t pub_refs_lock = PTHREAD_MUTEX_INITIALIZER;

/* ── arena-routing suspend (per thread) ──
 * The subscriber-side restore rebuilds an application-owned message: rclcpp
 * destroys it, it is never published, and nothing needs its bytes at a shared
 * vaddr. Routing its buffers into the arena therefore buys nothing and costs a
 * kernel round trip per received message (3 MB per pointcloud under Autoware),
 * plus arena footprint that the ring must then reclaim. rmw_take brackets the
 * restore with these so those allocations go straight to libc.
 *
 * Thread-local, not global: other threads of the same process are publishing
 * concurrently and must keep their arena routing. Counted so nesting is safe.
 * free() is unaffected either way — it classifies by address, so buffers
 * allocated before a suspend still return to the arena correctly. */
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

	if (in_hook || route_suspend || !arena_enabled || size < size_threshold)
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

	if (in_hook || route_suspend || !arena_enabled || total <= ROSE_P2_SIZE_THRESHOLD)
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

	/* An arena allocation cannot be grown in place — the page bitmap may have
	 * handed the following pages to someone else — so allocate anew, copy, and
	 * release the old slot.
	 *
	 * The old size comes from the kernel (ROSE_SLOT_INFO). This used to copy
	 * nothing at all, on the reasoning that arena buffers are never realloc'd in
	 * practice because std::vector growth allocates fresh. That reasoning may
	 * hold for the workloads seen so far, but the failure mode if it does not is
	 * silent data loss — realloc returning a buffer of uninitialized bytes — and
	 * that is not an acceptable thing to leave in place.
	 *
	 * If the size cannot be established, fail the realloc instead of guessing:
	 * returning NULL without freeing is realloc's defined failure behaviour, so
	 * the caller's old pointer stays valid and nothing is corrupted. */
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

	if (in_hook || !arena_enabled)
		return real_realloc(ptr, size);
	return real_realloc(ptr, size);
}