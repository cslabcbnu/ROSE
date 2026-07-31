// SPDX-License-Identifier: Apache-2.0
#ifndef RMW_ROSE_CPP__ROSE_TYPES_HPP_
#define RMW_ROSE_CPP__ROSE_TYPES_HPP_

#include <cstdint>
#include <mutex>
#include <unordered_map>

#include "rmw/types.h"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"

#include "rmw_rose_cpp/rose_context.hpp"

// Implementation data hung off rmw handles (publisher->data, subscription->data,
// node->data, guard_condition->data). These mirror the kernel-returned topic
// layout so the data-plane calls can compute arena addresses without another
// ioctl on the hot path.

struct RoseNodeInfo {
  RoseContextImpl * ctx = nullptr;
  int node_id = -1;
  rmw_guard_condition_t * graph_guard_condition = nullptr;
  rmw_node_t * fts_node = nullptr;  // back-pointer for rmw_destroy_node
};

// Common view of a mapped topic VMA, shared by publisher and subscription.
struct RoseTopicMap {
  int      topic_id = -1;
  uint32_t ring_depth = 0;
  // Durability actually in force on the topic, as the kernel reports it back
  // from CREATE_TOPIC/SUBSCRIBE. Not necessarily what this endpoint asked for:
  // the topic label is shared, and a TRANSIENT_LOCAL publisher upgrades it.
  uint32_t durability = 0;      // enum rose_qos_durability
  uint64_t fixed_size = 0;
  uint64_t seg_size = 0;
  uint64_t shm_size = 0;
  uint8_t * base = nullptr;    // mapped at ROSE_TOPIC_BASE_ADDR(topic_id)
  uint64_t desc_off = 0;
  uint64_t arena_off = 0;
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
};

struct RoseGuardConditionInfo {
  RoseContextImpl * ctx = nullptr;
  int eventfd = -1;            // trigger writes here; rmw_wait polls it
};

struct RoseWaitSetInfo {
  RoseContextImpl * ctx = nullptr;
  int epoll_fd = -1;
};

#endif  // RMW_ROSE_CPP__ROSE_TYPES_HPP_
