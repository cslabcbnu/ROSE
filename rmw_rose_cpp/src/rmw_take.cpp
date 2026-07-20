// SPDX-License-Identifier: Apache-2.0
#include <errno.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cstring>
#include <mutex>

#include "rmw/error_handling.h"
#include "rmw/rmw.h"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_types.hpp"
#include "rmw_rose_cpp/rose_introspection.hpp"
#include "rmw_rose_cpp/rose_node_map.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"
#include "rmw_rose_cpp/rose_delegate.hpp"

namespace
{

/*
 * Make `node_id`'s arena readable in this process (lazy mapping) via the
 * canonical MAP_NODE + mmap sequence in rose_node_map.hpp.
 *
 * The context-wide cache exists because a band can only be installed once
 * per address space and every subscription in the process shares it. "Already
 * mapped" outcomes (another thread won the race, or this process owns other
 * nodes we cannot enumerate here) are folded into success by the helper.
 */
bool ensure_node_mapped(RoseContextImpl * ctx, uint32_t node_id, int own_node_id)
{
  if (own_node_id >= 0 && node_id == (uint32_t)own_node_id) {
    return true;  // this node's own arena, mapped at node creation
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

// State threaded through restore_message's ensure-mapped callback.
struct EnsureState
{
  RoseContextImpl * ctx;
  int own_node_id;
};

// Callback for VAR_ARENA_REF entries: derive the owning node from the fixed
// per-node band layout and map its arena on demand. A payload referenced by a
// message master may live in a different slot of the same source arena or, in
// principle, another node's; the band arithmetic covers both.
bool ensure_ref_mapped(uint64_t vaddr, uint64_t length, void * user)
{
  auto * st = static_cast<EnsureState *>(user);
  if (vaddr < ROSE_SYSTEM_BASE || vaddr + length > ROSE_TOPIC_BASE) {
    return false;  // not a node-arena address: refuse to touch it
  }
  const uint32_t node_id =
    (uint32_t)((vaddr - ROSE_SYSTEM_BASE) / ROSE_NODE_STRIDE);
  return ensure_node_mapped(st->ctx, node_id, st->own_node_id);
}

rmw_ret_t take_impl(
  RoseSubscriptionInfo * info, void * ros_message, bool * taken,
  rmw_message_info_t * message_info)
{
  *taken = false;

  if (!info || !info->ctx) {
    RMW_SET_ERROR_MSG("subscription not initialized");
    return RMW_RET_ERROR;
  }
  const int fd = info->ctx->rose_fd;

  // drain one token from the wakeup eventfd (best-effort; readiness is
  // authoritative in the kernel table, the eventfd only wakes the waiter)
  uint64_t drain;
  while (read(info->eventfd, &drain, sizeof(drain)) == (ssize_t)sizeof(drain)) {}

  struct rose_p2_take tm;
  memset(&tm, 0, sizeof(tm));
  tm.topic_id = (uint32_t)info->topic.topic_id;
  tm.sub_id   = (uint32_t)info->sub_id;

  if (ioctl(fd, ROSE_TAKE_P2, &tm) < 0) {
    // -EAGAIN: nothing available; not an error for take
    return RMW_RET_OK;
  }
  if (!tm.taken) {
    return RMW_RET_OK;
  }

  // The message master lives in the source node's arena; map it on first
  // contact with that node.
  if (!ensure_node_mapped(info->ctx, tm.src_node_id, info->node_id)) {
    struct rose_p2_return rt;
    memset(&rt, 0, sizeof(rt));
    rt.src_node_id = tm.src_node_id;
    rt.slot_id = tm.slot_id;
    ioctl(fd, ROSE_RETURN_SLOT_P2, &rt);
    RMW_SET_ERROR_MSG("failed to map source node arena");
    return RMW_RET_ERROR;
  }

  // Rebuild an owned message: fixed image + inline vars from the master slot,
  // arena-referenced payloads copied out of the source arena (the
  // subscriber-side single copy). Referenced bands are mapped on demand by
  // the callback.
  EnsureState st{info->ctx, info->node_id};
  const bool ok = rose::restore_message(
    info->members,
    reinterpret_cast<const uint8_t *>((uintptr_t)tm.vaddr),
    tm.msg_size, ros_message, ensure_ref_mapped, &st);

  // Always release the taken slot, success or not; the copy above is the
  // lifetime boundary for this subscriber.
  struct rose_p2_return rt;
  memset(&rt, 0, sizeof(rt));
  rt.src_node_id = tm.src_node_id;
  rt.slot_id = tm.slot_id;
  ioctl(fd, ROSE_RETURN_SLOT_P2, &rt);

  if (!ok) {
    RMW_SET_ERROR_MSG("restore_message failed");
    return RMW_RET_ERROR;
  }

  if (message_info) {
    memset(message_info, 0, sizeof(*message_info));
    message_info->publisher_gid.implementation_identifier = rose_identifier;
    memcpy(message_info->publisher_gid.data, &info->topic.topic_id, sizeof(int));
  }

  *taken = true;
  return RMW_RET_OK;
}

}  // namespace

extern "C"
{

rmw_ret_t
rmw_take(
  const rmw_subscription_t * subscription,
  void * ros_message,
  bool * taken,
  rmw_subscription_allocation_t * allocation)
{
  (void)allocation;
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(ros_message, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(taken, RMW_RET_INVALID_ARGUMENT);
  if (subscription->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().take(subscription, ros_message, taken, allocation);
  }
  if (subscription->implementation_identifier != rose_identifier) {
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }
  auto info = static_cast<RoseSubscriptionInfo *>(subscription->data);
  return take_impl(info, ros_message, taken, nullptr);
}

rmw_ret_t
rmw_take_with_info(
  const rmw_subscription_t * subscription,
  void * ros_message,
  bool * taken,
  rmw_message_info_t * message_info,
  rmw_subscription_allocation_t * allocation)
{
  (void)allocation;
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(ros_message, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(taken, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(message_info, RMW_RET_INVALID_ARGUMENT);
  if (subscription->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().take_with_info(
      subscription, ros_message, taken, message_info, allocation);
  }
  if (subscription->implementation_identifier != rose_identifier) {
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }
  auto info = static_cast<RoseSubscriptionInfo *>(subscription->data);
  return take_impl(info, ros_message, taken, message_info);
}

}  // extern "C"
