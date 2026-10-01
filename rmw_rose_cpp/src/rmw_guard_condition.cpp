// SPDX-License-Identifier: Apache-2.0
//
// Guard conditions: delegate handle, plus a ROSE eventfd beside it.
//
// The handle itself is the delegate's, so identifier checks pass everywhere and
// the fallback wait path (the bridge, rose_bridge.*) can wait on it unchanged.
// Beside it sits an eventfd per guard condition, registered against the
// handle's `data` pointer -- the only thing rmw_wait's array carries.
//
// The eventfd is what makes the default wait path possible. Without it a guard
// condition can only be waited on through fastrtps, and every ROSE subscription
// wakeup would have to be bridged into that wait: the kernel signals the
// subscription eventfd, a bridge thread wakes on epoll and triggers a delegate
// guard condition, and only then does the executor thread leave the fastrtps
// wait -- two scheduler dispatches instead of one. With a pollable guard
// condition rmw_wait blocks directly on the subscription eventfds plus the
// guard-condition eventfds, and the bridge is not in the path.
//
// The delegate handle is kept rather than replaced because a ROSE-local eventfd
// alone can never wake a fastrtps wait, and the fallback path needs exactly
// that. A guard condition whose eventfd creation failed is simply not
// registered; rmw_wait then refuses the direct path for any set containing it.
//
// trigger writes both. At trigger time it is not known whether the next wait
// will take the direct path or the fallback, so both must be armed.

#include <errno.h>
#include <stdint.h>
#include <sys/eventfd.h>
#include <unistd.h>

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
  rmw_guard_condition_t * gc =
    rose_delegate().create_guard_condition(&ctx->fts_context);
  if (!gc) {
    return nullptr;
  }

  // NONBLOCK so draining in rmw_wait cannot block. EFD_SEMAPHORE is deliberately
  // NOT set: a guard condition is level-like ("something happened"), so many
  // triggers arriving before one wait must collapse into a single readable event
  // that one read clears. A semaphore eventfd would instead report one wakeup per
  // trigger and leave the executor spinning through stale wakeups.
  int efd = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  if (efd < 0) {
    // Not fatal. Without an eventfd this guard condition is simply not
    // registered, and rmw_wait refuses the direct path whenever it sees an
    // unregistered guard condition -- every wait on it takes the bridge.
    return gc;
  }
  rose_gc_register(gc->data, efd);
  return gc;
}

rmw_ret_t
rmw_destroy_guard_condition(rmw_guard_condition_t * guard_condition)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(guard_condition, RMW_RET_INVALID_ARGUMENT);
  // Unregister BEFORE the delegate frees the handle: once freed, `data` may be
  // reused by a later allocation, and a stale entry would then hand rmw_wait an
  // eventfd belonging to a destroyed guard condition.
  int efd = rose_gc_efd(guard_condition->data);
  rose_gc_unregister(guard_condition->data);
  if (efd >= 0) {
    /* A poll the uring wait armed on it stays with the old file and completes
     * later under a user_data nobody matches; forgetting the fd here is what
     * lets a new guard condition that reuses the number arm its own. */
    auto ctx = guard_condition->context
      ? reinterpret_cast<RoseContextImpl *>(guard_condition->context->impl) : nullptr;
    if (ctx) {
      std::lock_guard<std::mutex> pl(ctx->poll_mutex);
      ctx->poll_inflight.erase(efd);
      ctx->gc_fired.erase(efd);
    }
    ::close(efd);
  }
  return rose_delegate().destroy_guard_condition(guard_condition);
}

rmw_ret_t
rmw_trigger_guard_condition(const rmw_guard_condition_t * guard_condition)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(guard_condition, RMW_RET_INVALID_ARGUMENT);
  int efd = rose_gc_efd(guard_condition->data);
  if (efd >= 0) {
    const uint64_t one = 1;
    ssize_t n;
    do {
      n = ::write(efd, &one, sizeof(one));
    } while (n < 0 && errno == EINTR);
    // EAGAIN means the counter is already saturated, i.e. triggered and not yet
    // drained. That is the state a trigger wants, so it is not an error.
  }
  // Always arm the delegate too: the next wait may take the fallback path.
  return rose_delegate().trigger_guard_condition(guard_condition);
}

}  // extern "C"
