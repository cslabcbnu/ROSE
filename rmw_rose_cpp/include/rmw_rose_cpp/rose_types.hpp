// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#ifndef RMW_ROSE_CPP__ROSE_TYPES_HPP_
#define RMW_ROSE_CPP__ROSE_TYPES_HPP_

#include <cstdint>
#include <mutex>
#include <unordered_map>

#include "rmw/types.h"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"

#include "rmw_rose_cpp/rose_context.hpp"

// Implementation data hung off rmw handles (publisher->data, subscription->data,
// node->data).

struct RoseNodeInfo {
  RoseContextImpl * ctx = nullptr;
  int node_id = -1;
  rmw_guard_condition_t * graph_guard_condition = nullptr;
  // Twin node on the delegate: every delegated call made on behalf of this
  // node (services, graph, non-routed endpoints, destroy) goes through it.
  rmw_node_t * fts_node = nullptr;
};

// What CREATE_TOPIC / SUBSCRIBE returned for this endpoint's topic, shared by
// publisher and subscription. Payloads live in node arenas, so there is no
// per-topic mapping here.
struct RoseTopicMap {
  int      topic_id = -1;
  uint32_t ring_depth = 0;
  // Durability actually in force on the topic, as the kernel reports it back
  // from CREATE_TOPIC/SUBSCRIBE. Not necessarily what this endpoint asked for:
  // the topic label is shared, and a TRANSIENT_LOCAL publisher upgrades it.
  uint32_t durability = 0;      // enum rose_qos_durability
  uint64_t fixed_size = 0;
  uint64_t seg_size = 0;
};

struct RosePublisherInfo {
  RoseContextImpl * ctx = nullptr;
  int node_id = -1;
  RoseTopicMap topic;
  const rosidl_message_type_support_t * type_supports = nullptr;
  const rosidl_typesupport_introspection_cpp::MessageMembers * members = nullptr;
  rmw_gid_t gid{};
  uint32_t seq = 0;
  uint32_t req_depth = 1;   // depth the app asked for; get_actual_qos fallback
};

struct RoseSubscriptionInfo {
  RoseContextImpl * ctx = nullptr;
  int node_id = -1;
  int sub_id = -1;
  RoseTopicMap topic;
  const rosidl_message_type_support_t * type_supports = nullptr;
  const rosidl_typesupport_introspection_cpp::MessageMembers * members = nullptr;
  int eventfd = -1;            // subscriber wakeup, registered with the kernel
  rmw_guard_condition_t * bridge_gc = nullptr;
  rmw_gid_t gid{};
  uint32_t req_depth = 1;   // depth the app asked for; get_actual_qos fallback

  /* Outstanding loans. A loaned take deliberately does NOT return its slot:
   * the reader is looking straight at arena memory, so the kernel must keep
   * the slot pinned until rmw_return_loaned_message_from_subscription. The
   * pointer rclcpp hands back is the map key. */
  struct Loan {
    uint32_t src_node_id;
    uint32_t slot_id;
    void * owned;   // non-null: an rmw-built fallback copy to destroy on return
  };
  std::mutex loans_mutex;
  std::unordered_map<void *, Loan> loans;

  /* The slot this subscription finished with last and has not handed back yet.
   * With ROSE_TAKE_FOLD (default on) a return rides on the next TAKE instead
   * of costing its own syscall; one slot per subscription is held at most one
   * message longer than before. Flushed on destroy. */
  std::mutex pending_mutex;
  bool pending_valid = false;
  uint32_t pending_node = 0;
  uint32_t pending_slot = 0;

  /* ROSE_WAIT_URING: the asynchronous take. uring_inflight while a
   * ROSE_URING_TAKE for this subscription is parked in the kernel; when it
   * completes, uring_result holds what TAKE_P2 would have returned and
   * uring_ready says rmw_take may consume it without a syscall. The result
   * buffer is written from the publisher's context through a pinned page, so
   * it must not cross a page: 64-byte aligned, 48 bytes long. */
  bool uring_inflight = false;
  bool uring_ready = false;
  alignas(64) struct rose_p2_take uring_result {};
};

/* rmw_wait.cpp: whether the direct (ppoll) wait path is in use. */
bool rose_direct_wait_enabled();
/* Hand back whatever return is still pending (rmw_take.cpp). */
void rose_flush_pending_return(RoseSubscriptionInfo * info);
/* Move the parked return into a take request's RETURN fields (rmw_take.cpp). */
void rose_take_attach_return(RoseSubscriptionInfo * info, struct rose_p2_take & tm);
/* Before the subscription goes: cancel its parked take, return a stashed one. */
void rose_uring_forget(RoseSubscriptionInfo * info);

#endif  // RMW_ROSE_CPP__ROSE_TYPES_HPP_
