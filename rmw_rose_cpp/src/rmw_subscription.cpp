// SPDX-License-Identifier: Apache-2.0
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
#include "rmw_rose_cpp/rose_delegate.hpp"
#include "rmw_rose_cpp/rose_routing.hpp"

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

  // Routing decision, made once at creation: non-ROSE topics live entirely
  // on the delegate (handle carries its identifier; all later calls branch).
  if (!rose_routes_topic(topic_name)) {
    auto ni = static_cast<RoseNodeInfo *>(node->data);
    if (!ni || !ni->fts_node) {
      RMW_SET_ERROR_MSG("rose node has no delegate twin");
      return nullptr;
    }
    return rose_delegate().create_subscription(
      ni->fts_node, type_support, topic_name, qos_policies, subscription_options);
  }

  auto node_info = static_cast<RoseNodeInfo *>(node->data);
  auto ctx = node_info->ctx;

  const rose::MessageMembers * members = rose::get_members(type_support);
  if (!members) {
    RMW_SET_ERROR_MSG("failed to get introspection members");
    return nullptr;
  }

  int efd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  if (efd < 0) {
    RMW_SET_ERROR_MSG("failed to create subscription eventfd");
    return nullptr;
  }

  struct rose_topic_info ti;
  memset(&ti, 0, sizeof(ti));
  strncpy(ti.topic_name, topic_name, ROSE_TOPIC_NAME_MAX - 1);
  ti.type_name[0] = '\0';   // graph/debug only; see rmw_publisher.cpp
  ti.node_id = node_info->node_id;
  ti.fixed_size = members->size_of_;
  ti.seg_size = rose::estimate_seg_size(members);
  ti.qos.history = ROSE_HISTORY_KEEP_LAST;
  ti.qos.depth = qos_policies->depth ? (uint32_t)qos_policies->depth : 1;
  ti.eventfd = efd;

  if (ioctl(ctx->rose_fd, ROSE_SUBSCRIBE, &ti) < 0) {
    close(efd);
    RMW_SET_ERROR_MSG("ROSE_SUBSCRIBE ioctl failed");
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
  info->topic.topic_id = ti.topic_id;
  info->topic.ring_depth = ti.ring_depth;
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
  rcutils_allocator_t alloc = rcutils_get_default_allocator();
  sub->topic_name = rcutils_strdup(topic_name, alloc);
  sub->options = *subscription_options;
  sub->can_loan_messages = false;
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
      ioctl(info->ctx->rose_fd, ROSE_UNSUBSCRIBE, &ti);
    }
    if (info->eventfd >= 0) {
      close(info->eventfd);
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
  *publisher_count = 0;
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
  qos->depth = info ? info->topic.ring_depth : 1;
  qos->reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
  qos->durability = RMW_QOS_POLICY_DURABILITY_VOLATILE;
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
