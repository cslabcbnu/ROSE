// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#include <errno.h>
#include <sys/ioctl.h>

#include <cstdio>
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

/*
 * Message payloads live in the publishing NODE's arena, not in a per-topic
 * VMA. ROSE_CREATE_TOPIC only registers the topic with the kernel and returns
 * the topic id used by the publish path. The mapping work happens here too,
 * because a ROSE-native publisher is the first point at which a band can be
 * dereferenced: rose_ensure_endpoint_bands_mapped() maps the node's own band
 * and the heap hook's pinned band (rose_node_map.hpp), which is also what makes
 * the kernel commit the arena.
 */

/* Publisher-presence gate on the heap hook. Weak: rmw links and runs when the
 * hook is not preloaded (null → skipped, no zero-copy but no crash). */
extern "C" void rose_heaphook_publish_enable(void) __attribute__((weak));
extern "C" void rose_heaphook_publish_disable(void) __attribute__((weak));
/* Presence of the carve window decides whether a heap-owning type can be loaned; see
 * can_loan_messages below. Weak, so the rmw still links without the hook. */
extern "C" int rose_heaphook_carve_begin(void *, size_t) __attribute__((weak));
extern "C" size_t rose_heaphook_carve_used(const void *) __attribute__((weak));
extern "C" void rose_heaphook_carve_end(void *) __attribute__((weak));
extern "C"
{

rmw_publisher_t *
rmw_create_publisher(

  const rmw_node_t * node,
  const rosidl_message_type_support_t * type_support,
  const char * topic_name,
  const rmw_qos_profile_t * qos_profile,
  const rmw_publisher_options_t * publisher_options)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(type_support, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(topic_name, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(qos_profile, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher_options, nullptr);

  // Routing decision, made once at creation: non-ROSE topics live entirely
  // on the delegate (handle carries its identifier; all later calls branch).
  if (!rose_routes_topic(topic_name)) {
    auto ni = static_cast<RoseNodeInfo *>(node->data);
    if (!ni || !ni->fts_node) {
      RMW_SET_ERROR_MSG("rose node has no delegate twin");
      return nullptr;
    }
    return rose_delegate().create_publisher(
      ni->fts_node, type_support, topic_name, qos_profile, publisher_options);
  }

  auto node_info = static_cast<RoseNodeInfo *>(node->data);
  auto ctx = node_info->ctx;

  /* First ROSE-native endpoint in this process: map the arena band now. Node
   * creation does not, since that would give an arena to every rmw node whether
   * or not it carries a routed topic. */
  if (!rose_ensure_endpoint_bands_mapped(ctx, (uint32_t)node_info->node_id)) {
    RMW_SET_ERROR_MSG("failed to map node arena band");
    return nullptr;
  }

  const rose::MessageMembers * members = rose::get_members(type_support);
  if (!members) {
    RMW_SET_ERROR_MSG("failed to get introspection members");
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
  // downgraded, with a warning (rose_endpoint.hpp).
  rose::warn_qos_downgrade(*qos_profile, topic_name, "publisher");
  ti.qos.history = ROSE_HISTORY_KEEP_LAST;
  ti.qos.depth = rose::ring_depth_for(*qos_profile);
  ti.qos.reliability = ROSE_RELIABILITY_BEST_EFFORT;
  // A TRANSIENT_LOCAL publisher makes the kernel pin its last messages so a
  // late joiner gets them, with no copy and no history cache. Anything else
  // stays volatile.
  ti.qos.durability =
    (qos_profile->durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL)
      ? ROSE_DURABILITY_TRANSIENT_LOCAL
      : ROSE_DURABILITY_VOLATILE;

  char wanted_type[ROSE_MAX_TYPE_NAME];
  memcpy(wanted_type, ti.type_name, sizeof(wanted_type));
  if (ioctl(ctx->rose_fd, ROSE_CREATE_TOPIC, &ti) < 0) {
    const int e = errno;
    if (e == EPROTO) {
      // The kernel wrote the topic's identity back into ti.
      RMW_SET_ERROR_MSG_WITH_FORMAT_STRING(
        "topic %s already carries type %s (layout %016llx); this publisher's %s does not match",
        topic_name, ti.type_name, (unsigned long long)ti.layout_hash, wanted_type);
    } else {
      RMW_SET_ERROR_MSG_WITH_FORMAT_STRING(
        "ROSE_CREATE_TOPIC failed for %s: %s", topic_name, strerror(e));
    }
    return nullptr;
  }

  auto info = new (std::nothrow) RosePublisherInfo();
  if (!info) {
    return nullptr;
  }
  info->ctx = ctx;
  info->node_id = node_info->node_id;
  info->type_supports = type_support;
  info->members = members;
  info->topic.topic_id = ti.topic_id;
  info->topic.ring_depth = ti.ring_depth;
  info->topic.durability = ti.qos.durability;   // actual, see RoseTopicMap
  info->req_depth = ti.qos.depth;   // 0 = kernel default; get_actual_qos prefers ring_depth
  info->topic.fixed_size = ti.fixed_size;
  info->topic.seg_size = ti.seg_size;

  // gid = (topic_id, node_id). Take rebuilds the same pair from the slot's
  // source node, so message_info.publisher_gid names the publishing node
  // without a gid travelling through the kernel. Two publishers on one topic
  // in the same node share it.
  memset(&info->gid, 0, sizeof(info->gid));
  memcpy(info->gid.data, &ti.topic_id, sizeof(int));
  memcpy(info->gid.data + sizeof(int), &info->node_id, sizeof(int));

  auto pub = rmw_publisher_allocate();
  if (!pub) {
    delete info;
    return nullptr;
  }
  pub->implementation_identifier = rose_identifier;
  pub->data = info;
  rcutils_allocator_t alloc = rcutils_get_default_allocator();
  pub->topic_name = rcutils_strdup(topic_name, alloc);
  pub->options = *publisher_options;

  /* This process now holds a ROSE-native publisher: turn on arena routing so
   * the application's large message allocations land in the node band (the
   * publisher-side zero-copy invariant). Balanced in rmw_destroy_publisher. */
  if (rose_heaphook_publish_enable) {
    rose_heaphook_publish_enable();
  }

  /* Can this type be loaned? In place, or by carve with the heap hook preloaded
   * (see loanable_in_place / loanable_with_carve in rose_introspection.hpp).
   * Either way an init_function is required, so the object can be constructed in
   * the arena; borrow reports UNSUPPORTED otherwise and rclcpp falls back to an
   * ordinary publish. */
  pub->can_loan_messages =
    info->members && info->members->init_function &&
    (rose::loanable_in_place(info->members) ||
     (rose_heaphook_carve_begin && rose_heaphook_carve_used &&
      rose_heaphook_carve_end && rose::loanable_with_carve(info->members)));
  return pub;
}

rmw_ret_t
rmw_destroy_publisher(rmw_node_t * node, rmw_publisher_t * publisher)
{
  
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher, RMW_RET_INVALID_ARGUMENT);

  if (publisher->implementation_identifier == rose_delegate().identifier) {
    auto ni = node ? static_cast<RoseNodeInfo *>(node->data) : nullptr;
    if (!ni || !ni->fts_node) {
      return RMW_RET_INVALID_ARGUMENT;
    }
    return rose_delegate().destroy_publisher(ni->fts_node, publisher);
  }

  /* Native publisher teardown. The delegate case already returned above, so
   * this path is unconditionally a ROSE-native publisher. Drop the arena
   * routing refcount first (balances rmw_create_publisher); when the last
   * native publisher in this process goes away, routing turns off. */
  if (rose_heaphook_publish_disable) {
    rose_heaphook_publish_disable();
  }

  auto info = static_cast<RosePublisherInfo *>(publisher->data);
  delete info;
  rcutils_allocator_t alloc = rcutils_get_default_allocator();
  if (publisher->topic_name) {
    alloc.deallocate(const_cast<char *>(publisher->topic_name), alloc.state);
  }
  
  rmw_publisher_free(publisher);
  return RMW_RET_OK;

}

rmw_ret_t
rmw_publisher_get_actual_qos(const rmw_publisher_t * publisher, rmw_qos_profile_t * qos)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(qos, RMW_RET_INVALID_ARGUMENT);

  if (publisher->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().publisher_get_actual_qos(publisher, qos);
  }

  auto info = static_cast<RosePublisherInfo *>(publisher->data);
  *qos = rmw_qos_profile_default;
  qos->history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  // Depth must never come back 0: rclcpp rejects KEEP_LAST(0) outright
  // ("intraprocess communication ... zero qos history depth"), which kills
  // the whole node rather than degrading the topic. Prefer the kernel's
  // actual ring size, fall back to what the app asked for.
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
rmw_publisher_count_matched_subscriptions(
  const rmw_publisher_t * publisher, size_t * subscription_count)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription_count, RMW_RET_INVALID_ARGUMENT);

  if (publisher->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().publisher_count_matched_subscriptions(
      publisher, subscription_count);
  }
  /* This is on the publish path, not an introspection extra: rclcpp computes
   *   inter_process_publish_needed = get_subscription_count() >
   *                                 get_intra_process_subscription_count()
   * and skips rmw_publish altogether when it does not hold. Reporting a
   * constant 1 therefore silently removed any topic whose publisher and
   * subscriber share a process (every component container) from the ROSE data
   * plane — the publisher looked alive, the kernel just never saw a message.
   * Ask the kernel for the real subscriber count instead. */
  auto info = static_cast<RosePublisherInfo *>(publisher->data);
  if (!info || !info->ctx) {
    RMW_SET_ERROR_MSG("publisher not initialized");
    return RMW_RET_ERROR;
  }

  struct rose_topic_counts c;
  memset(&c, 0, sizeof(c));
  c.topic_id = (uint32_t)info->topic.topic_id;
  if (ioctl(info->ctx->rose_fd, ROSE_TOPIC_COUNTS, &c) < 0) {
    // Topic gone or query failed: claim one so the inter-process path stays
    // enabled. Over-reporting costs a publish nobody reads; under-reporting
    // loses data.
    *subscription_count = 1;
    return RMW_RET_OK;
  }
  *subscription_count = (size_t)c.subscriber_count;
  return RMW_RET_OK;
}

rmw_ret_t
rmw_publisher_assert_liveliness(const rmw_publisher_t * publisher)
{
  (void)publisher;
  return RMW_RET_OK;
}

rmw_ret_t
rmw_publisher_wait_for_all_acked(
  const rmw_publisher_t * publisher, rmw_time_t wait_timeout)
{
  (void)publisher;
  (void)wait_timeout;
  return RMW_RET_OK;  // best-effort: nothing to ack
}

rmw_ret_t
rmw_init_publisher_allocation(
  const rosidl_message_type_support_t * type_support,
  const rosidl_runtime_c__Sequence__bound * message_bounds,
  rmw_publisher_allocation_t * allocation)
{
  (void)type_support;
  (void)message_bounds;
  (void)allocation;
  return RMW_RET_UNSUPPORTED;
}

rmw_ret_t
rmw_fini_publisher_allocation(rmw_publisher_allocation_t * allocation)
{
  (void)allocation;
  return RMW_RET_UNSUPPORTED;
}

}  // extern "C"
