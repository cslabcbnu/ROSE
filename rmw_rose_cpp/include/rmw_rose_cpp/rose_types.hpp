// SPDX-License-Identifier: Apache-2.0
#ifndef RMW_ROSE_CPP__ROSE_TYPES_HPP_
#define RMW_ROSE_CPP__ROSE_TYPES_HPP_

#include <cstdint>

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
};

struct RoseSubscriptionInfo {
  RoseContextImpl * ctx = nullptr;
  int node_id = -1;
  int sub_id = -1;
  RoseTopicMap topic;
  const rosidl_message_type_support_t * type_supports = nullptr;
  const rosidl_typesupport_introspection_cpp::MessageMembers * members = nullptr;
  int eventfd = -1;            // subscriber wakeup, registered with the kernel
  rmw_gid_t gid{};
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
