// SPDX-License-Identifier: Apache-2.0
#ifndef RMW_ROSE_CPP__ROSE_CONTEXT_HPP_
#define RMW_ROSE_CPP__ROSE_CONTEXT_HPP_

#include <atomic>

// Per-context ROSE state. One /dev/rose fd is opened per rmw context at
// rmw_init and closed at rmw_shutdown. The kernel keys all ownership on this
// fd (see rose_core.c fops->release), so keeping it open for the lifetime of
// the context is what ties process death to kernel-side cleanup.
struct RoseContextImpl {
  int rose_fd = -1;            // open("/dev/rose")
  std::atomic<uint64_t> gid_seq{1};  // local id source for gids
};

#endif  // RMW_ROSE_CPP__ROSE_CONTEXT_HPP_
