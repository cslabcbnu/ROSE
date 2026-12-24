// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#include <errno.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cstring>
#include <new>

#include "rmw/error_handling.h"
#include "rmw/rmw.h"
#include "rmw/allocators.h"
#include "rcutils/strdup.h"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_context.hpp"
#include "rmw_rose_cpp/rose_types.hpp"
#include "rmw_rose_cpp/rose_introspection.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"
#include "rmw_rose_cpp/rose_node_map.hpp"
#include "rmw_rose_cpp/rose_delegate.hpp"
#include "rmw_rose_cpp/rose_routing.hpp"
#include "rmw_rose_cpp/rose_endpoint.hpp"
#include "rmw_rose_cpp/rose_bridge.hpp"

/*
 * Messages are read out of the PUBLISHING node's arena, whose identity is only
 * known per-message at take time (ROSE_TAKE_P2 returns src_node_id). So
 * creating a subscription maps nothing: ROSE_SUBSCRIBE registers the
 * subscriber and its wakeup eventfd with the topic, and the take path
 * lazy-maps source node arenas on first contact (see rmw_take.cpp).
 */

extern "C"
{

rmw_subscription_t *
rmw_create_subscription(
  const rmw_node_t * node,
  const rosidl_message_type_support_t * type_support,
  const char * topic_name,
  const rmw_qos_profile_t * qos_policies,
  const rmw_subscription_options_t * subscription_options)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(type_support, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(topic_name, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(qos_policies, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription_options, nullptr);

  if (!rose_routes_topic(topic_name)) {
    auto ni = static_cast<RoseNodeInfo *>(node->data);
    if (!ni || !ni->fts_node) {
      RMW_SET_ERROR_MSG("rose node has no delegate twin");
      return nullptr;
    }
    rmw_subscription_t * dsub = rose_delegate().create_subscription(
      ni->fts_node, type_support, topic_name, qos_policies, subscription_options);
    // Its arrivals must reach the direct wait path without polling the
    // delegate (rose_delegate.hpp).
    rose_delegate_arm_subscription(dsub);
    return dsub;
  }

  auto node_info = static_cast<RoseNodeInfo *>(node->data);
  auto ctx = node_info->ctx;

  /* A subscription deliberately maps NOTHING here. It reads other nodes' bands,
   * and the take path maps each source on demand.
   *
   * Mapping the own band here would call MAP_NODE, which triggers
   * rose_ensure_node_arena() - so every pure subscriber would carry an arena it
   * can never draw from, since arena routing is gated on a native publisher
   * existing in the process. Only publishers map their own band
   * (rmw_create_publisher). */

  const rose::MessageMembers * members = rose::get_members(type_support);
  if (!members) {
    RMW_SET_ERROR_MSG("failed to get introspection members");
    return nullptr;
  }

  /* EFD_SEMAPHORE: the kernel adds one per message and a read takes ONE, so
   * the counter is the backlog. rclcpp takes one message per wake; with a
   * plain eventfd the drain zeroed the counter and a backlog that formed once
   * (a slow first frame at 100 Hz) kept the reader one message behind for
   * good, since the kernel re-signals only for retained topics. */
  int efd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC | EFD_SEMAPHORE);
  if (efd < 0) {
    RMW_SET_ERROR_MSG("failed to create subscription eventfd");
    return nullptr;
  }

  struct rose_topic_info ti;
  memset(&ti, 0, sizeof(ti));
  strncpy(ti.topic_name, topic_name, ROSE_TOPIC_NAME_MAX - 1);
  rose::type_name_of(members, ti.type_name, sizeof(ti.type_name));
  ti.layout_hash = rose::layout_hash_of(members);
  ti.node_id = node_info->node_id;
  ti.fixed_size = members->size_of_;
  ti.seg_size = rose::estimate_seg_size(members);
  // KEEP_LAST depth and durability are honoured; RELIABLE and KEEP_ALL are
  // downgraded, with a warning (rose_endpoint.hpp). Reliability itself is not
  // sent: the kernel ignores it.
  rose::warn_qos_downgrade(*qos_policies, topic_name, "subscription");
  ti.qos.history = ROSE_HISTORY_KEEP_LAST;
  ti.qos.depth = rose::ring_depth_for(*qos_policies);
  // A TRANSIENT_LOCAL reader asks the kernel to start its cursor behind the
  // topic head so it receives the retained history rather than only what is
  // published from now on. Volatile readers are unaffected.
  ti.qos.durability =
    (qos_policies->durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL)
      ? ROSE_DURABILITY_TRANSIENT_LOCAL
      : ROSE_DURABILITY_VOLATILE;
  ti.eventfd = efd;

  char wanted_type[ROSE_MAX_TYPE_NAME];
  memcpy(wanted_type, ti.type_name, sizeof(wanted_type));
  if (ioctl(ctx->rose_fd, ROSE_SUBSCRIBE, &ti) < 0) {
    const int e = errno;
    close(efd);
    if (e == EPROTO) {
      // The kernel wrote the topic's identity back into ti.
      RMW_SET_ERROR_MSG_WITH_FORMAT_STRING(
        "topic %s already carries type %s (layout %016llx); this subscription's %s does not match",
        topic_name, ti.type_name, (unsigned long long)ti.layout_hash, wanted_type);
    } else {
      RMW_SET_ERROR_MSG_WITH_FORMAT_STRING(
        "ROSE_SUBSCRIBE failed for %s: %s", topic_name, strerror(e));
    }
    return nullptr;
  }

  auto info = new (std::nothrow) RoseSubscriptionInfo();
  if (!info) {
    close(efd);
    return nullptr;
  }
  info->ctx = ctx;
  info->node_id = node_info->node_id;
  info->sub_id = ti.sub_id;
  info->type_supports = type_support;
  info->members = members;
  info->eventfd = efd;

  info->bridge_gc = rose_delegate().create_guard_condition(&ctx->fts_context);
  if (!info->bridge_gc) {
    close(efd);
    RMW_SET_ERROR_MSG("failed to create bridge guard condition");
    return nullptr;
  }
  info->topic.topic_id = ti.topic_id;
  info->topic.ring_depth = ti.ring_depth;
  info->topic.durability = ti.qos.durability;   // actual, see RoseTopicMap
  info->req_depth = ti.qos.depth;   // 0 = kernel default; get_actual_qos prefers ring_depth
  info->topic.fixed_size = ti.fixed_size;
  info->topic.seg_size = ti.seg_size;

  memset(&info->gid, 0, sizeof(info->gid));
  memcpy(info->gid.data, &ti.topic_id, sizeof(int));

  auto sub = rmw_subscription_allocate();
  if (!sub) {
    close(efd);
    delete info;
    return nullptr;
  }
  sub->implementation_identifier = rose_identifier;
  sub->data = info;

  {
    std::lock_guard<std::mutex> lk(rose_sub_registry_mutex());
    rose_sub_registry().insert(info);
  }

  if (!rose_bridge_register(efd, info->bridge_gc)) {
    {
      std::lock_guard<std::mutex> lk(rose_sub_registry_mutex());
      rose_sub_registry().erase(info);
    }
    rose_delegate().destroy_guard_condition(info->bridge_gc);
    close(efd);
    delete info;
    rmw_subscription_free(sub);
    RMW_SET_ERROR_MSG("failed to register sub with bridge");
    return nullptr;
  }

  rcutils_allocator_t alloc = rcutils_get_default_allocator();
  sub->topic_name = rcutils_strdup(topic_name, alloc);
  sub->options = *subscription_options;
  /* Loaned take is the zero-copy receive path: rclcpp's executor branches on
   * this flag and, when set, uses rcl_take_loaned_message + return instead of
   * rebuilding a message (rmw_take.cpp). Types the publisher cannot express as
   * a loanable image still work: take_loaned falls back to an owned copy. */
  sub->can_loan_messages = true;
  sub->is_cft_enabled = false;
  return sub;
}

rmw_ret_t
rmw_destroy_subscription(rmw_node_t * node, rmw_subscription_t * subscription)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);

  if (subscription->implementation_identifier == rose_delegate().identifier) {
    auto ni = node ? static_cast<RoseNodeInfo *>(node->data) : nullptr;
    if (!ni || !ni->fts_node) {
      return RMW_RET_INVALID_ARGUMENT;
    }
    return rose_delegate().destroy_subscription(ni->fts_node, subscription);
  }

  auto info = static_cast<RoseSubscriptionInfo *>(subscription->data);
  if (info) {
    struct rose_topic_info ti;
    memset(&ti, 0, sizeof(ti));
    ti.topic_id = info->topic.topic_id;
    ti.sub_id = info->sub_id;
    if (info->ctx) {
      rose_flush_pending_return(info);   // a return parked for a take that will not come
      ioctl(info->ctx->rose_fd, ROSE_UNSUBSCRIBE, &ti);
      rose_uring_forget(info);           // its asynchronous take, cancelled by the above
    }
    // Tear down the bridge registration BEFORE closing the eventfd, so the
    // bridge thread can never epoll a closed fd.
    if (info->eventfd >= 0) {
      rose_bridge_unregister(info->eventfd);
    }
    if (info->bridge_gc) {
      rose_delegate().destroy_guard_condition(info->bridge_gc);
      info->bridge_gc = nullptr;
    }
    if (info->eventfd >= 0) {
      close(info->eventfd);
    }
    {
      std::lock_guard<std::mutex> lk(rose_sub_registry_mutex());
      rose_sub_registry().erase(info);
    }
    delete info;
  }
  rcutils_allocator_t alloc = rcutils_get_default_allocator();
  if (subscription->topic_name) {
    alloc.deallocate(const_cast<char *>(subscription->topic_name), alloc.state);
  }
  rmw_subscription_free(subscription);
  return RMW_RET_OK;
}

rmw_ret_t
rmw_subscription_count_matched_publishers(
  const rmw_subscription_t * subscription, size_t * publisher_count)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher_count, RMW_RET_INVALID_ARGUMENT);
  if (subscription->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().subscription_count_matched_publishers(
      subscription, publisher_count);
  }
  // Real count from the kernel (see rmw_publisher.cpp for why constants hurt).
  auto info = static_cast<RoseSubscriptionInfo *>(subscription->data);
  if (!info || !info->ctx) {
    RMW_SET_ERROR_MSG("subscription not initialized");
    return RMW_RET_ERROR;
  }

  struct rose_topic_counts c;
  memset(&c, 0, sizeof(c));
  c.topic_id = (uint32_t)info->topic.topic_id;
  if (ioctl(info->ctx->rose_fd, ROSE_TOPIC_COUNTS, &c) < 0) {
    *publisher_count = 1;
    return RMW_RET_OK;
  }
  *publisher_count = (size_t)c.publisher_count;
  return RMW_RET_OK;
}

rmw_ret_t
rmw_subscription_get_actual_qos(
  const rmw_subscription_t * subscription, rmw_qos_profile_t * qos)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(qos, RMW_RET_INVALID_ARGUMENT);
  if (subscription->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().subscription_get_actual_qos(subscription, qos);
  }
  auto info = static_cast<RoseSubscriptionInfo *>(subscription->data);
  *qos = rmw_qos_profile_default;
  qos->history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  // Never report 0 — see rmw_publisher_get_actual_qos for why it is fatal.
  qos->depth = info ? (info->topic.ring_depth ? info->topic.ring_depth
                                              : info->req_depth)
                    : 1;
  if (qos->depth == 0) {
    qos->depth = 1;
  }
  qos->reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
  // Report what the kernel actually enforces, not a fixed value: rclcpp
  // uses this for compatibility and for its own late-joiner handling.
  qos->durability =
    (info && info->topic.durability == ROSE_DURABILITY_TRANSIENT_LOCAL)
      ? RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL
      : RMW_QOS_POLICY_DURABILITY_VOLATILE;
  return RMW_RET_OK;
}

rmw_ret_t
rmw_init_subscription_allocation(
  const rosidl_message_type_support_t * type_support,
  const rosidl_runtime_c__Sequence__bound * message_bounds,
  rmw_subscription_allocation_t * allocation)
{
  (void)type_support;
  (void)message_bounds;
  (void)allocation;
  return RMW_RET_UNSUPPORTED;
}

rmw_ret_t
rmw_fini_subscription_allocation(rmw_subscription_allocation_t * allocation)
{
  (void)allocation;
  return RMW_RET_UNSUPPORTED;
}

}  // extern "C"
