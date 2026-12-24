// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#ifndef RMW_ROSE_CPP__ROSE_CONTEXT_HPP_
#define RMW_ROSE_CPP__ROSE_CONTEXT_HPP_

#include <cstdint>
#include <mutex>
#include <unordered_map>
#include <unordered_set>

#include "rmw/init.h"
#include "rmw/init_options.h"

#include "rmw_rose_cpp/rose_ioctl.h"
#include "rmw_rose_cpp/rose_uring.hpp"

// A foreign node arena this process has mapped (subscriber-side lazy mapping).
// Arenas live at fixed per-node vaddr bands, identical in every process, so
// recording base/size is enough to answer "is this vaddr readable here".
struct RoseMappedNode {
  uint64_t base = 0;
  uint64_t size = 0;
};

// Per-context ROSE state. One /dev/rose fd is opened per rmw context at
// rmw_init and closed at rmw_shutdown. The kernel keys all ownership on this
// fd (see rose_core.c fops->release), so keeping it open for the lifetime of
// the context is what ties process death to kernel-side cleanup.
struct RoseContextImpl {
  int rose_fd = -1;            // open("/dev/rose")
  struct rose_query kernel{};  // what the loaded module reports (ROSE_QUERY)

  // Node arenas mapped into this process, keyed by node id. Process-wide (not
  // per-subscription): a node band can only be mapped once per address space,
  // and every subscription reading from the same source node shares it.
  // Guarded by mapped_nodes_mutex; take paths on different threads may race to
  // map the same node.
  std::unordered_map<uint32_t, RoseMappedNode> mapped_nodes;
  std::mutex mapped_nodes_mutex;
  rmw_init_options_t fts_options;   // fallback rmw's own options/context
  rmw_context_t      fts_context;
  rmw_guard_condition_t * bridge_guard = nullptr;

  /* ROSE_WAIT_URING: the direct wait as one io_uring_enter. The ring carries
   * the asynchronous takes (ROSE_URING_TAKE, one per subscription in flight)
   * and one POLL_ADD per guard-condition / delegate eventfd in flight. Set up
   * on first use; uring_mutex serialises waits and reaps on it. */
  RoseUring uring;
  bool uring_failed = false;
  std::mutex uring_mutex;
};

/* rmw_wait.cpp. The poll bookkeeping (which eventfds have a POLL_ADD armed,
 * which fired) is process-global: a guard condition's rmw context is the
 * delegate's, so it cannot lead back to a RoseContextImpl. */
bool rose_uring_setup(RoseContextImpl * ctx);
void rose_uring_reap(RoseContextImpl * ctx);          // caller holds uring_mutex
void rose_poll_forget(int efd);                       // a guard condition's eventfd is going away

#endif  // RMW_ROSE_CPP__ROSE_CONTEXT_HPP_
