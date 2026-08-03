// SPDX-License-Identifier: Apache-2.0
//
// Hybrid wait (bridge architecture). A single fastrtps wait set does all the
// blocking. ROSE subscription readiness reaches it through per-sub delegate
// guard conditions driven by the process bridge thread (see rose_bridge.*):
//
//   - pull ROSE subs out of the subscriptions array (fastrtps must not see a
//     RoseSubscriptionInfo where it expects its own sub).
//   - append each ROSE sub's bridge guard condition to the guard_conditions
//     array, so the ONE delegate wait blocks on them too.
//   - after the delegate wait returns, mark a ROSE sub ready iff its eventfd
//     is readable — ONE poll() over all of them (non-destructive; rmw_take
//     drains it).
//   - restore both arrays to the caller's original shape/identity.
//
// No poll loop, no repeated delegate waits — the wait set is used exactly once
// per rmw_wait, honoring the fastrtps contract.

#include <poll.h>
#include <unistd.h>

#include <cstdint>
#include <vector>

#include "rmw/error_handling.h"
#include "rmw/rmw.h"

#include "rmw_rose_cpp/rose_context.hpp"
#include "rmw_rose_cpp/rose_delegate.hpp"
#include "rmw_rose_cpp/rose_types.hpp"

extern "C"
{

rmw_wait_set_t *
rmw_create_wait_set(rmw_context_t * context, size_t max_conditions)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(context, nullptr);
  auto ctx = reinterpret_cast<RoseContextImpl *>(context->impl);
  if (!ctx) {
    RMW_SET_ERROR_MSG("null context impl");
    return nullptr;
  }
  return rose_delegate().create_wait_set(&ctx->fts_context, max_conditions);
}

rmw_ret_t
rmw_destroy_wait_set(rmw_wait_set_t * wait_set)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(wait_set, RMW_RET_INVALID_ARGUMENT);
  return rose_delegate().destroy_wait_set(wait_set);
}

rmw_ret_t
rmw_wait(
  rmw_subscriptions_t * subscriptions,
  rmw_guard_conditions_t * guard_conditions,
  rmw_services_t * services,
  rmw_clients_t * clients,
  rmw_events_t * events,
  rmw_wait_set_t * wait_set,
  const rmw_time_t * wait_timeout)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(wait_set, RMW_RET_INVALID_ARGUMENT);

  // ── partition subscriptions: pull ROSE subs out by compaction ──
  struct RoseSlot { size_t orig_idx; RoseSubscriptionInfo * info; };
  std::vector<RoseSlot> rose_slots;
  std::vector<size_t> deleg_orig;
  size_t orig_sub_count = 0;

  if (subscriptions && subscriptions->subscriber_count) {
    orig_sub_count = subscriptions->subscriber_count;
    size_t w = 0;
    for (size_t i = 0; i < orig_sub_count; ++i) {
      void * p = subscriptions->subscribers[i];
      if (p && rose_is_registered_sub(p)) {
        rose_slots.push_back({i, static_cast<RoseSubscriptionInfo *>(p)});
      } else {
        subscriptions->subscribers[w++] = p;
        deleg_orig.push_back(i);
      }
    }
    subscriptions->subscriber_count = w;
  }

  // No ROSE subs → pure delegation, arrays untouched.
  if (rose_slots.empty()) {
    return rose_delegate().wait(
      subscriptions, guard_conditions, services, clients, events,
      wait_set, wait_timeout);
  }

  // ── swap in an extended guard-condition array: caller's gcs + our bridge
  // gcs. We do NOT mutate the caller's array; we point the struct at our own
  // storage for the duration of the delegate wait, then restore. ──
  void ** saved_gc_arr = nullptr;
  size_t  saved_gc_count = 0;
  std::vector<void *> ext_gcs;

  // rmw_guard_conditions_t stores `void ** guard_conditions` + a count. Guard
  // against a null guard_conditions arg (rclcpp always passes one, but be safe).
  static rmw_guard_conditions_t local_gcs;
  rmw_guard_conditions_t * gc_arg = guard_conditions;

  if (guard_conditions) {
    saved_gc_arr = guard_conditions->guard_conditions;
    saved_gc_count = guard_conditions->guard_condition_count;
    ext_gcs.reserve(saved_gc_count + rose_slots.size());
    for (size_t i = 0; i < saved_gc_count; ++i) {
      ext_gcs.push_back(saved_gc_arr[i]);
    }
  } else {
    gc_arg = &local_gcs;
  }
  for (auto & rs : rose_slots) {
    // fastrtps waits on the guard condition's *data* pointer, same convention
    // as subscribers. bridge_gc is a delegate handle; hand over its data.
    ext_gcs.push_back(rs.info->bridge_gc->data);
  }

  if (guard_conditions) {
    guard_conditions->guard_conditions = ext_gcs.data();
    guard_conditions->guard_condition_count = ext_gcs.size();
  } else {
    local_gcs.guard_conditions = ext_gcs.data();
    local_gcs.guard_condition_count = ext_gcs.size();
  }

  // ── the single delegate wait ──
  rmw_ret_t dret = rose_delegate().wait(
    subscriptions, gc_arg, services, clients, events, wait_set, wait_timeout);

  // ── restore guard_conditions to the caller's array/identity ──
  if (guard_conditions) {
    // The delegate wait nulled not-ready gcs in ext_gcs[0..saved_gc_count);
    // propagate that readiness back onto the caller's original array, then
    // restore the pointer/count.
    for (size_t i = 0; i < saved_gc_count; ++i) {
      saved_gc_arr[i] = ext_gcs[i];
    }
    guard_conditions->guard_conditions = saved_gc_arr;
    guard_conditions->guard_condition_count = saved_gc_count;
  }

  // ── determine ROSE readiness by non-destructive eventfd poll ──
  //
  // ONE poll() over every subscription's eventfd, not one call each. poll takes
  // an array precisely so a waiter can ask about many descriptors in a single
  // syscall, and asking one at a time made readiness cost O(subscriptions) in
  // syscalls per wait.
  //
  // That was the dominant cost of ROSE at topic scale, and not the one we had
  // been looking at. Counted on the 50-topic 1 KB workload, the subscriber made
  // 2,898,619 syscalls: 2,504,300 of them poll (86 %) against 100,112 data-plane
  // ioctls (3.5 %). CycloneDDS over iceoryx made 211,786 in total and none of
  // them poll. Fifty topics meant fifty syscalls per wait, so roughly fifty per
  // message delivered — batching the data-plane ioctls could never have reached
  // it, because the data plane was not where the syscalls were.
  bool any_rose = false;
  std::vector<bool> ready(rose_slots.size(), false);
  if (!rose_slots.empty()) {
    std::vector<struct pollfd> pfds(rose_slots.size());
    for (size_t k = 0; k < rose_slots.size(); ++k) {
      pfds[k].fd = rose_slots[k].info->eventfd;
      pfds[k].events = POLLIN;
      pfds[k].revents = 0;
    }
    // Timeout 0: this is a readiness check after the delegate wait has already
    // blocked, so it must not block again. A negative return leaves every entry
    // not-ready, which is the same conservative outcome the per-fd loop had.
    if (::poll(pfds.data(), (nfds_t)pfds.size(), 0) > 0) {
      for (size_t k = 0; k < rose_slots.size(); ++k) {
        if (pfds[k].revents & POLLIN) {
          ready[k] = true;
          any_rose = true;
        }
      }
    }
  }

  // ── restore subscriptions to original shape; set ROSE slots by readiness ──
  if (subscriptions && orig_sub_count) {
    std::vector<void *> dres(deleg_orig.size());
    for (size_t k = 0; k < deleg_orig.size(); ++k) {
      dres[k] = subscriptions->subscribers[k];
    }
    for (size_t i = 0; i < orig_sub_count; ++i) {
      subscriptions->subscribers[i] = nullptr;
    }
    for (size_t k = 0; k < deleg_orig.size(); ++k) {
      subscriptions->subscribers[deleg_orig[k]] = dres[k];
    }
    for (size_t k = 0; k < rose_slots.size(); ++k) {
      subscriptions->subscribers[rose_slots[k].orig_idx] =
        ready[k] ? static_cast<void *>(rose_slots[k].info) : nullptr;
    }
    subscriptions->subscriber_count = orig_sub_count;
  }

  if (dret != RMW_RET_OK && dret != RMW_RET_TIMEOUT) {
    return dret;
  }
  return (any_rose || dret == RMW_RET_OK) ? RMW_RET_OK : RMW_RET_TIMEOUT;
}

}  // extern "C"