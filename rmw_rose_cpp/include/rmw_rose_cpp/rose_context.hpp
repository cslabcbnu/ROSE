// SPDX-License-Identifier: Apache-2.0
#ifndef RMW_ROSE_CPP__ROSE_CONTEXT_HPP_
#define RMW_ROSE_CPP__ROSE_CONTEXT_HPP_


#include <atomic>
#include <cstdint>
#include <mutex>
#include <unordered_map>
#include <unordered_set>
#include <thread>
#include <atomic>
#include "rmw/init.h"
#include "rmw/init_options.h"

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
  std::atomic<uint64_t> gid_seq{1};  // local id source for gids

  // Node arenas mapped into this process, keyed by node id. Process-wide (not
  // per-subscription): a node band can only be mapped once per address space,
  // and every subscription reading from the same source node shares it.
  // Guarded by mapped_nodes_mutex; take paths on different threads may race to
  // map the same node.
  std::unordered_map<uint32_t, RoseMappedNode> mapped_nodes;
  std::mutex mapped_nodes_mutex;
  std::unordered_set<void *> rose_subs;   // registered RoseSubscriptionInfo*
  std::mutex rose_subs_mutex;
  rmw_init_options_t fts_options;   // fallback rmw's own options/context
  rmw_context_t      fts_context;
  rmw_guard_condition_t * bridge_guard = nullptr;
};

#endif  // RMW_ROSE_CPP__ROSE_CONTEXT_HPP_
