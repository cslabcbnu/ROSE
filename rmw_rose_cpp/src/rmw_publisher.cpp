// SPDX-License-Identifier: Apache-2.0
#include <errno.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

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

namespace
{

// Map a topic VMA at its fixed base address. Shared by publisher and
// subscription. MAP_FIXED_NOREPLACE turns an address clash into an error rather
// than a silent clobber.
bool map_topic(int fd, RoseTopicMap & tm)
{
  void * want = reinterpret_cast<void *>(ROSE_TOPIC_BASE_ADDR(tm.topic_id));
  void * got = mmap(want, tm.shm_size, PROT_READ | PROT_WRITE,
                    MAP_SHARED | MAP_FIXED_NOREPLACE, fd,
                    (off_t)ROSE_MMAP_OFFSET(tm.topic_id));
  if (got == MAP_FAILED) {
    return false;
  }
  if (got != want) {
    munmap(got, tm.shm_size);
    return false;
  }
  tm.base = static_cast<uint8_t *>(got);
  return true;
}

}  // namespace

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

  auto node_info = static_cast<RoseNodeInfo *>(node->data);
  auto ctx = node_info->ctx;

  const rose::MessageMembers * members = rose::get_members(type_support);
  if (!members) {
    RMW_SET_ERROR_MSG("failed to get introspection members");
    return nullptr;
  }

  struct rose_topic_info ti;
  memset(&ti, 0, sizeof(ti));
  strncpy(ti.topic_name, topic_name, ROSE_TOPIC_NAME_MAX - 1);
  // type_name is graph/debug metadata only; introspection field names for the
  // message type string differ across distributions, so we leave it empty in
  // phase 1 rather than depend on a specific field. pub/sub does not need it.
  ti.type_name[0] = '\0';
  ti.node_id = node_info->node_id;
  ti.fixed_size = members->size_of_;
  ti.seg_size = rose::estimate_seg_size(members);
  ti.qos.history = ROSE_HISTORY_KEEP_LAST;
  ti.qos.depth = qos_profile->depth ? (uint32_t)qos_profile->depth : 1;
  ti.qos.reliability = ROSE_RELIABILITY_BEST_EFFORT;
  ti.qos.durability = ROSE_DURABILITY_VOLATILE;

  if (ioctl(ctx->rose_fd, ROSE_CREATE_TOPIC, &ti) < 0) {
    int e = errno;
    fprintf(stderr,
            "[rose] CREATE_TOPIC failed topic='%s' errno=%d (%s) "
            "sizeof(ti)=%zu fixed=%lu seg=%lu depth=%u\n",
            topic_name, e, strerror(e), sizeof(ti),
            (unsigned long)ti.fixed_size, (unsigned long)ti.seg_size,
            ti.qos.depth);
    RMW_SET_ERROR_MSG("ROSE_CREATE_TOPIC ioctl failed");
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
  info->topic.fixed_size = ti.fixed_size;
  info->topic.seg_size = ti.seg_size;
  info->topic.shm_size = ti.shm_size;
  info->topic.desc_off = ti.desc_off;
  info->topic.arena_off = ti.arena_off;

  if (!map_topic(ctx->rose_fd, info->topic)) {
    delete info;
    RMW_SET_ERROR_MSG("failed to mmap topic VMA");
    return nullptr;
  }

  // gid: topic_id in the low bytes is enough to be locally unique for phase 1.
  memset(&info->gid, 0, sizeof(info->gid));
  memcpy(info->gid.data, &ti.topic_id, sizeof(int));

  auto pub = rmw_publisher_allocate();
  if (!pub) {
    munmap(info->topic.base, info->topic.shm_size);
    delete info;
    return nullptr;
  }
  pub->implementation_identifier = rose_identifier;
  pub->data = info;
  rcutils_allocator_t alloc = rcutils_get_default_allocator();
  pub->topic_name = rcutils_strdup(topic_name, alloc);
  pub->options = *publisher_options;
  pub->can_loan_messages = false;
  return pub;
}

rmw_ret_t
rmw_destroy_publisher(rmw_node_t * node, rmw_publisher_t * publisher)
{
  (void)node;
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher, RMW_RET_INVALID_ARGUMENT);
  auto info = static_cast<RosePublisherInfo *>(publisher->data);
  if (info) {
    if (info->topic.base) {
      munmap(info->topic.base, info->topic.shm_size);
    }
    delete info;
  }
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
  auto info = static_cast<RosePublisherInfo *>(publisher->data);
  *qos = rmw_qos_profile_default;
  qos->history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  qos->depth = info ? info->topic.ring_depth : 1;
  qos->reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
  qos->durability = RMW_QOS_POLICY_DURABILITY_VOLATILE;
  return RMW_RET_OK;
}

rmw_ret_t
rmw_publisher_count_matched_subscriptions(
  const rmw_publisher_t * publisher, size_t * subscription_count)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription_count, RMW_RET_INVALID_ARGUMENT);
  *subscription_count = 0;  // phase 1: graph matching not wired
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
