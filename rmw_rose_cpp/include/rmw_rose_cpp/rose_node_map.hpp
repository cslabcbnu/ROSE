// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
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
 * Map `node_id`'s arena into this process at its fixed band. Two steps, because
 * the kernel does not install the VMA from ioctl context:
 *
 *   1. ROSE_MAP_NODE, which returns the band vaddr and mappable size
 *   2. mmap(/dev/rose) there with MAP_FIXED_NOREPLACE, offset = node_id * page
 *
 * EEXIST counts as success: another thread, or another node of this process,
 * mapped the band first.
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
 * Called from the ROSE-native publisher path rather than from rmw_create_node,
 * because mapping the band is what makes the kernel allocate the arena and most
 * rmw nodes never carry a routed topic.
 *
 * Idempotent, and shares the context's mapped_nodes table with the lazy mapping
 * the take path does for source bands. Both can run on different threads at
 * once, hence the mutex.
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
 * Map every band this endpoint will touch - two of them, usually different:
 *
 *   - the node's own band;
 *   - the heap hook's pinned band, where message payloads and the publish master
 *     slot actually live. The hook pins the FIRST node created in the process,
 *     while this endpoint may belong to any later node of that process.
 *
 * Mapping only the node's own band starts cleanly and then moves no data at all,
 * because the hook hands out pointers into a band nobody mapped.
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
