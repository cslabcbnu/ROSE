// SPDX-License-Identifier: Apache-2.0
#ifndef RMW_ROSE_CPP__ROSE_NODE_MAP_HPP_
#define RMW_ROSE_CPP__ROSE_NODE_MAP_HPP_

#include <errno.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

#include <cstdint>
#include <cstring>
#include <mutex>

#include "rmw_rose_cpp/rose_context.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"

/*
 * Map `node_id`'s arena into this process at its fixed band.
 *
 * The canonical two-step sequence (mirrors heaphook/test_heaphook.c, the
 * reference user of the kernel contract):
 *
 *   1. ROSE_MAP_NODE ioctl — registers the request and returns the band
 *      vaddr and mappable size
 *   2. mmap(/dev/rose) at that vaddr with MAP_FIXED_NOREPLACE, offset
 *      encoding the node id as node_id * PAGE_SIZE
 *
 * The kernel does NOT install the VMA from ioctl context; without step 2 the
 * band stays unmapped and any arena dereference faults.
 *
 * MAP_FIXED_NOREPLACE turns "band already mapped in this process" into
 * EEXIST, which is success for our purposes (another thread, or another node
 * owned by this process, got there first).
 */
inline bool
rose_map_node_band(int fd, uint32_t node_id, uint64_t * base_out, uint64_t * size_out)
{
  struct rose_p2_map_node mn;
  memset(&mn, 0, sizeof(mn));
  mn.node_id = node_id;

  if (ioctl(fd, ROSE_MAP_NODE, &mn) < 0) {
    if (errno != EEXIST) {
      return false;
    }
    // Already registered for this fd; treat the band as mapped.
    if (base_out) {
      *base_out = ROSE_NODE_BASE_VADDR(node_id);
    }
    if (size_out) {
      *size_out = 0;
    }
    return true;
  }

  void * want = reinterpret_cast<void *>((uintptr_t)mn.vaddr);
  void * got = mmap(want, mn.size, PROT_READ | PROT_WRITE,
                    MAP_SHARED | MAP_FIXED_NOREPLACE, fd,
                    (off_t)((uint64_t)node_id * ROSE_PAGE_SIZE));
  if (got == MAP_FAILED) {
    if (errno == EEXIST) {
      // Band already present in this address space: success.
      if (base_out) {
        *base_out = mn.vaddr;
      }
      if (size_out) {
        *size_out = mn.size;
      }
      return true;
    }
    return false;
  }
  if (got != want) {
    munmap(got, mn.size);
    return false;
  }

  if (base_out) {
    *base_out = mn.vaddr;
  }
  if (size_out) {
    *size_out = mn.size;
  }
  return true;
}

/*
 * Map this node's own band, once, on first need.
 *
 * Called from the ROSE-native publisher and subscription creation paths rather
 * than from rmw_create_node: the kernel commits the arena when the band is
 * mapped, and most rmw nodes never carry a routed topic, so mapping at node
 * creation committed hundreds of megabytes per node for nothing.
 *
 * Idempotent, and reuses the context's mapped_nodes table so it composes with
 * the lazy mapping the take path already does for *source* bands. Both may run
 * concurrently on different threads, hence the mutex.
 */
inline bool
rose_ensure_band_mapped(RoseContextImpl * ctx, uint32_t node_id)
{
  if (!ctx) {
    return false;
  }
  std::lock_guard<std::mutex> lock(ctx->mapped_nodes_mutex);
  if (ctx->mapped_nodes.count(node_id) != 0) {
    return true;
  }
  uint64_t base = 0;
  uint64_t size = 0;
  if (!rose_map_node_band(ctx->rose_fd, node_id, &base, &size)) {
    return false;
  }
  ctx->mapped_nodes[node_id] = RoseMappedNode{base, size};
  return true;
}

/* The band the heap hook draws payload allocations from, or -1 without the hook.
 * Weak so rmw links and runs unpreloaded. */
extern "C" int rose_heaphook_arena_node(void) __attribute__((weak));

/*
 * Map every band this endpoint will touch.
 *
 * Two bands, not one, and they are usually different:
 *
 *   - the node's own band, because rmw_take treats its own node id as already
 *     mapped and would otherwise read a same-process publisher through an
 *     unmapped band;
 *   - the heap hook's pinned band, which is where message payloads and the
 *     publish master slot actually live. The hook pins the FIRST node created in
 *     the process, while this endpoint may belong to the tenth — a container
 *     hosts ~10 nodes.
 *
 * Mapping only the node's own band builds and starts cleanly and then moves no
 * data at all, because the hook hands out pointers into a band nobody mapped.
 * That was invisible until arenas became lazy, since mapping every node at
 * creation happened to cover both.
 */
inline bool
rose_ensure_endpoint_bands_mapped(RoseContextImpl * ctx, uint32_t own_node_id)
{
  if (!rose_ensure_band_mapped(ctx, own_node_id)) {
    return false;
  }
  if (rose_heaphook_arena_node) {
    const int hooked = rose_heaphook_arena_node();
    if (hooked >= 0 && (uint32_t)hooked != own_node_id) {
      return rose_ensure_band_mapped(ctx, (uint32_t)hooked);
    }
  }
  return true;
}

#endif  // RMW_ROSE_CPP__ROSE_NODE_MAP_HPP_
