// SPDX-License-Identifier: Apache-2.0
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cstring>

#include "rmw/error_handling.h"
#include "rmw/rmw.h"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_types.hpp"
#include "rmw_rose_cpp/rose_introspection.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"

namespace
{

rmw_ret_t take_impl(
  RoseSubscriptionInfo * info, void * ros_message, bool * taken,
  rmw_message_info_t * message_info)
{
  *taken = false;

  // drain one token from the wakeup eventfd (best-effort; readiness is
  // authoritative in the kernel ring, the eventfd only wakes the waiter)
  uint64_t drain;
  while (read(info->eventfd, &drain, sizeof(drain)) == (ssize_t)sizeof(drain)) {}

  if (!info->topic.base) {
    return RMW_RET_OK;  // topic not mapped yet: nothing to take
  }

  struct rose_take_msg tm;
  memset(&tm, 0, sizeof(tm));
  tm.topic_id = info->topic.topic_id;
  tm.sub_id = info->sub_id;

  int ret = ioctl(info->ctx->rose_fd, ROSE_TAKE, &tm);
  if (ret < 0) {
    // -EAGAIN: nothing available; not an error for take
    return RMW_RET_OK;
  }

  const uint8_t * seg = info->topic.base + tm.msg_off;
  if (!rose::restore_message(info->members, seg, tm.msg_size, ros_message)) {
    // still return the slot so it can be recycled
    ioctl(info->ctx->rose_fd, ROSE_RETURN_SLOT, &tm);
    RMW_SET_ERROR_MSG("restore_message failed");
    return RMW_RET_ERROR;
  }

  // phase 1 plain path: we copied out an owned message, so we can return the
  // slot immediately (ref_count boundary). The loaned path (phase 2) would hold
  // the reference until the caller returns the loan.
  ioctl(info->ctx->rose_fd, ROSE_RETURN_SLOT, &tm);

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
  if (subscription->implementation_identifier != rose_identifier) {
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }
  auto info = static_cast<RoseSubscriptionInfo *>(subscription->data);
  return take_impl(info, ros_message, taken, message_info);
}

}  // extern "C"
