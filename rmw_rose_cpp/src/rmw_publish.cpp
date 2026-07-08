// SPDX-License-Identifier: Apache-2.0
#include <sys/ioctl.h>

#include <cstring>

#include "rmw/error_handling.h"
#include "rmw/rmw.h"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_types.hpp"
#include "rmw_rose_cpp/rose_introspection.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"

extern "C"
{

rmw_ret_t
rmw_publish(
  const rmw_publisher_t * publisher,
  const void * ros_message,
  rmw_publisher_allocation_t * allocation)
{
  (void)allocation;
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(ros_message, RMW_RET_INVALID_ARGUMENT);
  if (publisher->implementation_identifier != rose_identifier) {
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }

  auto info = static_cast<RosePublisherInfo *>(publisher->data);
  if (!info || !info->topic.base) {
    RMW_SET_ERROR_MSG("publisher topic not mapped");
    return RMW_RET_ERROR;
  }

  // 1) reserve a slot
  struct rose_publish_msg pm;
  memset(&pm, 0, sizeof(pm));
  pm.topic_id = info->topic.topic_id;
  if (ioctl(info->ctx->rose_fd, ROSE_ALLOC_SLOT, &pm) < 0) {
    RMW_SET_ERROR_MSG("ROSE_ALLOC_SLOT failed");
    return RMW_RET_ERROR;
  }

  // 2) flatten the message into the reserved arena segment (1-copy, no serialize)
  uint8_t * seg = info->topic.base + pm.seg_off;
  uint64_t written = rose::flatten_message(
    info->members, ros_message, seg, pm.seg_size);
  if (written == 0) {
    RMW_SET_ERROR_MSG("flatten failed or segment overflow");
    return RMW_RET_ERROR;
  }

  // 3) commit: publish the slot and wake subscribers
  pm.msg_off = pm.seg_off;
  pm.msg_size = written;
  if (ioctl(info->ctx->rose_fd, ROSE_COMMIT_SLOT, &pm) < 0) {
    RMW_SET_ERROR_MSG("ROSE_COMMIT_SLOT failed");
    return RMW_RET_ERROR;
  }

  info->seq = pm.seq;
  return RMW_RET_OK;
}

rmw_ret_t
rmw_publish_serialized_message(
  const rmw_publisher_t * publisher,
  const rmw_serialized_message_t * serialized_message,
  rmw_publisher_allocation_t * allocation)
{
  (void)publisher;
  (void)serialized_message;
  (void)allocation;
  return RMW_RET_UNSUPPORTED;  // ROSE never serializes
}

}  // extern "C"
