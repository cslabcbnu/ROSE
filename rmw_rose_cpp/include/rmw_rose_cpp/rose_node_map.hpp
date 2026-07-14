// SPDX-License-Identifier: Apache-2.0
#ifndef RMW_ROSE_CPP__ROSE_NODE_MAP_HPP_
#define RMW_ROSE_CPP__ROSE_NODE_MAP_HPP_

#include <errno.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

#include <cstdint>
#include <cstring>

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

#endif  // RMW_ROSE_CPP__ROSE_NODE_MAP_HPP_
