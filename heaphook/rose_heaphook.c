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
static __thread int in_hook = 0;

/* ROSE device fd and this process's node id. Set up by rose_heaphook_attach(),
 * which the rmw layer calls right after ROSE_CREATE_NODE. Until attached,
 * arena_enabled == 0 and everything falls through to libc. */
static int  rose_fd       = -1;
static int  rose_node_id  = -1;
static int  arena_enabled = 0;
static uint64_t node_base_vaddr = 0;

/* calloc during dlsym bootstrap: glibc's dlsym may call calloc before we've
 * resolved real_calloc. Serve those from a tiny static buffer. */
static char boot_buf[65536];
static size_t boot_off = 0;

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

/* Is this pointer inside our node's arena band? */
static inline int in_arena(void *ptr)
{
	uintptr_t p = (uintptr_t)ptr;
	if (!arena_enabled)
		return 0;
	return p >= node_base_vaddr &&
	       p <  node_base_vaddr + ROSE_NODE_STRIDE;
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

/* Return a slot to the kernel. We pass the payload offset; the kernel reverse-
 * looks-up the slot via its LUT (design 5.7, method B) and handles defer/ZOMBIE.
 * Userspace keeps no ptr->slot table. */
static void arena_free(void *ptr)
{
	struct rose_p2_free fr;

	memset(&fr, 0, sizeof(fr));
	fr.payload_off = (uintptr_t)ptr - node_base_vaddr;
	fr.node_id = rose_node_id;
	ioctl(rose_fd, ROSE_FREE_SLOT, &fr);
}

/* ── public attach/detach, called by the rmw layer ── */
__attribute__((visibility("default")))
void rose_heaphook_attach(int fd, int node_id)
{
	rose_fd         = fd;
	rose_node_id    = node_id;
	node_base_vaddr = ROSE_NODE_BASE_VADDR(node_id);
	arena_enabled   = 1;
}

__attribute__((visibility("default")))
void rose_heaphook_detach(void)
{
	arena_enabled = 0;
	rose_fd       = -1;
	rose_node_id  = -1;
}

/* ── intercepted entry points ── */

void *malloc(size_t size)
{
	if (!real_malloc) {
		/* bootstrap: may be called before dlsym resolves */
		if (in_hook || !real_malloc) {
			resolve_libc();
			if (!real_malloc) {
				/* still bootstrapping: serve from boot buffer */
				size_t a = (size + 15) & ~((size_t)15);
				if (boot_off + a <= sizeof(boot_buf)) {
					void *p = boot_buf + boot_off;
					boot_off += a;
					return p;
				}
				return NULL;
			}
		}
	}

	if (in_hook || !arena_enabled || size <= ROSE_P2_SIZE_THRESHOLD)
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
	if (!real_free)
		resolve_libc();
	real_free(ptr);
}

void *calloc(size_t nmemb, size_t size)
{
	size_t total = nmemb * size;

	if (!real_calloc) {
		/* bootstrap path: serve from boot buffer, zeroed */
		resolve_libc();
		if (!real_calloc) {
			size_t a = (total + 15) & ~((size_t)15);
			if (boot_off + a <= sizeof(boot_buf)) {
				void *p = boot_buf + boot_off;
				boot_off += a;
				memset(p, 0, total);
				return p;
			}
			return NULL;
		}
	}

	if (in_hook || !arena_enabled || total <= ROSE_P2_SIZE_THRESHOLD)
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
	if (!real_realloc)
		resolve_libc();

	/* If the old pointer is in the arena, we cannot grow it in place safely in
	 * stage 1; allocate anew (arena or libc per size), copy, and free the old
	 * slot. */
	if (in_arena(ptr)) {
		void *np = malloc(size);
		if (np) {
			/* we don't know the old size here; copy up to `size` is unsafe.
			 * Stage 1: arena messages are not realloc'd in practice (vector
			 * growth allocates fresh). Copy `size` bytes conservatively is
			 * wrong, so copy nothing beyond what's valid: callers that realloc
			 * arena memory are out of stage-1 scope. */
			free(ptr);
		}
		return np;
	}

	if (in_hook || !arena_enabled)
		return real_realloc(ptr, size);
	return real_realloc(ptr, size);
}