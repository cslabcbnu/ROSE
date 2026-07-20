// SPDX-License-Identifier: Apache-2.0
//
// Guard conditions: pure delegation. The final wait architecture runs a single
// fastrtps wait set (ROSE subscription eventfds get bridged into it via a
// delegate guard condition), so every guard condition in the system must be a
// delegate one — a rose-local eventfd guard could never wake a fastrtps wait.
// Handles returned here carry the delegate's identifier; trigger/destroy are
// unconditional passthroughs (the delegate validates its own handles).

#include "rmw/error_handling.h"
#include "rmw/rmw.h"

#include "rmw_rose_cpp/rose_context.hpp"
#include "rmw_rose_cpp/rose_delegate.hpp"

extern "C"
{

rmw_guard_condition_t *
rmw_create_guard_condition(rmw_context_t * context)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(context, nullptr);
  auto ctx = reinterpret_cast<RoseContextImpl *>(context->impl);
  if (!ctx) {
    RMW_SET_ERROR_MSG("null context impl");
    return nullptr;
  }
  return rose_delegate().create_guard_condition(&ctx->fts_context);
}

rmw_ret_t
rmw_destroy_guard_condition(rmw_guard_condition_t * guard_condition)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(guard_condition, RMW_RET_INVALID_ARGUMENT);
  return rose_delegate().destroy_guard_condition(guard_condition);
}

rmw_ret_t
rmw_trigger_guard_condition(const rmw_guard_condition_t * guard_condition)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(guard_condition, RMW_RET_INVALID_ARGUMENT);
  return rose_delegate().trigger_guard_condition(guard_condition);
}

}  // extern "C"