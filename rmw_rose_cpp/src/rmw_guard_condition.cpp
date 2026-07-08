// SPDX-License-Identifier: Apache-2.0
#include <sys/eventfd.h>
#include <unistd.h>

#include <cstdint>
#include <new>

#include "rmw/error_handling.h"
#include "rmw/rmw.h"
#include "rmw/allocators.h"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_context.hpp"
#include "rmw_rose_cpp/rose_types.hpp"

extern "C"
{

rmw_guard_condition_t *
rmw_create_guard_condition(rmw_context_t * context)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(context, nullptr);
  auto ctx = reinterpret_cast<RoseContextImpl *>(context->impl);

  auto gc = rmw_guard_condition_allocate();
  if (!gc) {
    RMW_SET_ERROR_MSG("failed to allocate guard condition");
    return nullptr;
  }

  auto info = new (std::nothrow) RoseGuardConditionInfo();
  if (!info) {
    rmw_guard_condition_free(gc);
    return nullptr;
  }
  info->ctx = ctx;
  info->eventfd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  if (info->eventfd < 0) {
    delete info;
    rmw_guard_condition_free(gc);
    RMW_SET_ERROR_MSG("failed to create guard condition eventfd");
    return nullptr;
  }

  gc->implementation_identifier = rose_identifier;
  gc->data = info;
  gc->context = context;
  return gc;
}

rmw_ret_t
rmw_destroy_guard_condition(rmw_guard_condition_t * guard_condition)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(guard_condition, RMW_RET_INVALID_ARGUMENT);
  auto info = static_cast<RoseGuardConditionInfo *>(guard_condition->data);
  if (info) {
    if (info->eventfd >= 0) {
      close(info->eventfd);
    }
    delete info;
  }
  rmw_guard_condition_free(guard_condition);
  return RMW_RET_OK;
}

rmw_ret_t
rmw_trigger_guard_condition(const rmw_guard_condition_t * guard_condition)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(guard_condition, RMW_RET_INVALID_ARGUMENT);
  if (guard_condition->implementation_identifier != rose_identifier) {
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }
  auto info = static_cast<RoseGuardConditionInfo *>(guard_condition->data);
  if (!info || info->eventfd < 0) {
    return RMW_RET_ERROR;
  }
  uint64_t one = 1;
  if (write(info->eventfd, &one, sizeof(one)) != (ssize_t)sizeof(one)) {
    // EAGAIN just means the counter is already non-zero; the wait will still wake.
  }
  return RMW_RET_OK;
}

}  // extern "C"
