// SPDX-License-Identifier: Apache-2.0
//
// Hybrid wait. Two paths; the wait set handle itself is always the delegate's.
//
// DEFAULT: the direct path. The executor blocks in one ppoll() over the ROSE
// subscription eventfds plus the guard-condition eventfds (every guard
// condition carries one; see rmw_guard_condition.cpp), so the kernel wakes the
// executor thread itself with no intermediate thread. Delegate entities in the
// same wait set (parameter services, /parameter_events, non-routed topics) are
// harvested with a zero-timeout delegate wait at a bounded interval; the split
// is by rate, as explained at the code. Taken whenever every guard condition
// in the set is pollable and ROSE_DIRECT_WAIT is not 0.
//
// FALLBACK: the bridge (rose_bridge.*). A single fastrtps wait set does all the
// blocking, and ROSE subscription readiness reaches it through per-sub
// delegate guard conditions triggered by the bridge thread:
//
//   - pull ROSE subs out of the subscriptions array (fastrtps must not see a
//     RoseSubscriptionInfo where it expects its own sub).
//   - append each ROSE sub's bridge guard condition to the guard_conditions
//     array, so the ONE delegate wait blocks on them too.
//   - after the delegate wait returns, mark a ROSE sub ready iff its eventfd
//     is readable -- ONE poll() over all of them (non-destructive; rmw_take
//     clears it).
//   - restore both arrays to the caller's original shape/identity.
//
// The wait set is entered exactly once per rmw_wait, as the fastrtps contract
// requires. The fallback costs an extra scheduler dispatch per wakeup (kernel
// -> bridge thread -> guard condition -> executor), which is why it is not the
// default; it is selected by a guard condition without an eventfd, or by
// ROSE_DIRECT_WAIT=0.
//
// With no ROSE subscriptions in the set, both paths collapse to a plain
// delegate wait.

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <poll.h>
#include <unistd.h>

#include <cstdint>
#include <vector>

#include "rmw/error_handling.h"
#include "rmw/rmw.h"
#include "rose_trace.hpp"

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

  // ── direct path: the executor blocks on ROSE descriptors itself ──
  //
  // A wait set is practically never entirely ROSE: rclcpp gives every node its
  // parameter services plus /parameter_events, so delegate entities are always
  // present. The split is therefore by RATE, not by presence. The ROSE
  // subscriptions carry data and are latency-critical; the delegate entities
  // are parameter services and their event topic, which fire at configuration
  // time. The executor blocks directly on the ROSE eventfds and guard-condition
  // eventfds, and delegate readiness is harvested with a zero-timeout delegate
  // wait at a bounded interval -- wakeups on the hot path cost one scheduler
  // dispatch instead of two, and the cold path pays a bounded delay instead.
  //
  // That delay is the honest cost of this design: a delegate entity becoming
  // ready while we sit in ppoll is not noticed until the poll returns, so the
  // timeout is capped at ROSE_DELEGATE_POLL_MS whenever delegate entities are
  // present. Parameter traffic tolerates it; a service CLIENT waiting on a
  // response does pay it, which is why it is a named, tunable bound rather than
  // a hidden one. With no delegate entities the cap is not applied at all and
  // the caller's timeout is used unchanged.
  const bool have_delegate_entities =
    !deleg_orig.empty() ||
    (services && services->service_count) ||
    (clients && clients->client_count) ||
    (events && events->event_count);

  // ROSE_DIRECT_WAIT (A/B switch, default 1): 0 disables the direct path so the
  // bridge fallback below is taken for every wait. Kept so the two paths can be
  // compared in one session, on one build, under one load.
  static const bool direct_enabled = []() {
      const char * e = ::getenv("ROSE_DIRECT_WAIT");
      return !e || e[0] != '0';
    }();

  // ROSE_DELEGATE_POLL_MS (tuning switch, default 20): how often the direct path
  // harvests delegate readiness, and hence the worst-case delay a delegate
  // entity sees. A short interval puts a delegate wait call on the data path
  // for no latency gain; a long one only defers delegate work. Clamped to >= 1.
  static const long delegate_poll_ns = []() {
      const char * e = ::getenv("ROSE_DELEGATE_POLL_MS");
      long ms = e ? ::strtol(e, nullptr, 10) : 20;
      if (ms < 1) {ms = 1;}
      return ms * 1000000L;
    }();

  // ROSE_WAIT_DEBUG (diagnostic, off by default): print the wait set's
  // composition once, so it is visible WHY the direct path was refused.
  static const bool wait_dbg = ::getenv("ROSE_WAIT_DEBUG") != nullptr;
  if (wait_dbg) {
    static bool told = false;
    if (!told) {
      told = true;
      fprintf(stderr,
        "[rose_wait] rose_subs=%zu deleg_subs=%zu services=%zu clients=%zu "
        "events=%zu gcs=%zu\n",
        rose_slots.size(), deleg_orig.size(),
        services ? services->service_count : 0,
        clients ? clients->client_count : 0,
        events ? events->event_count : 0,
        guard_conditions ? guard_conditions->guard_condition_count : 0);
      if (guard_conditions) {
        for (size_t i = 0; i < guard_conditions->guard_condition_count; ++i) {
          fprintf(stderr, "[rose_wait]   gc[%zu]=%p efd=%d\n", i,
            guard_conditions->guard_conditions[i],
            rose_gc_efd(guard_conditions->guard_conditions[i]));
        }
      }
    }
  }

  if (direct_enabled) {
    // Snapshot the delegate subscription handles NOW. The partition above left
    // them compacted at the front of the caller's array, and the ROSE readiness
    // write below overwrites that array wholesale -- so harvesting delegate
    // readiness afterwards has to work from a copy, not from the caller's
    // storage. Taking this before the ppoll is the whole reason it is correct.
    std::vector<void *> deleg_ptrs;
    deleg_ptrs.reserve(deleg_orig.size());
    for (size_t k = 0; k < deleg_orig.size(); ++k) {
      deleg_ptrs.push_back(subscriptions->subscribers[k]);
    }
    rmw_subscriptions_t deleg_subs_view;
    deleg_subs_view.subscriber_count = deleg_ptrs.size();
    deleg_subs_view.subscribers = deleg_ptrs.data();

    const size_t n_gc = guard_conditions ? guard_conditions->guard_condition_count : 0;
    std::vector<int> gc_efds(n_gc, -1);
    bool all_gc_pollable = true;
    for (size_t i = 0; i < n_gc; ++i) {
      gc_efds[i] = rose_gc_efd(guard_conditions->guard_conditions[i]);
      if (gc_efds[i] < 0) {
        all_gc_pollable = false;
        break;
      }
    }

    if (all_gc_pollable) {
      std::vector<struct pollfd> pfds(rose_slots.size() + n_gc);
      for (size_t k = 0; k < rose_slots.size(); ++k) {
        pfds[k].fd = rose_slots[k].info->eventfd;
        pfds[k].events = POLLIN;
        pfds[k].revents = 0;
      }
      for (size_t i = 0; i < n_gc; ++i) {
        pfds[rose_slots.size() + i].fd = gc_efds[i];
        pfds[rose_slots.size() + i].events = POLLIN;
        pfds[rose_slots.size() + i].revents = 0;
      }

      // ppoll, not poll: rmw_time_t is nanoseconds and poll's timeout is whole
      // milliseconds, so a sub-millisecond wait would truncate to 0 and turn a
      // blocking wait into a spin. A null wait_timeout means block indefinitely.
      struct timespec ts;
      const struct timespec * tsp = nullptr;
      if (wait_timeout) {
        ts.tv_sec = static_cast<time_t>(wait_timeout->sec);
        ts.tv_nsec = static_cast<long>(wait_timeout->nsec);
        tsp = &ts;
      }
      if (have_delegate_entities) {
        // Cap at the delegate poll interval. Also applies when the caller asked
        // to block forever, which is the usual case for an executor.
        const long long cap = delegate_poll_ns;
        const long long want = tsp
          ? (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec
          : cap;
        const long long use = want < cap ? want : cap;
        ts.tv_sec = (time_t)(use / 1000000000LL);
        ts.tv_nsec = (long)(use % 1000000000LL);
        tsp = &ts;
      }
      int pr;
      do {
        pr = ::ppoll(pfds.data(), (nfds_t)pfds.size(), tsp, nullptr);
      } while (pr < 0 && errno == EINTR);
      if (pr < 0) {
        RMW_SET_ERROR_MSG("rose direct wait: ppoll failed");
        return RMW_RET_ERROR;
      }
      if (pr > 0) {
        rose_trace::rec(rose_trace::WAIT_RET, 0, 0);   // woken: the thread is running again
      }

      bool any_ready = false;

      // Subscriptions: readiness only, never drained here -- rmw_take clears the
      // eventfd, exactly as on the bridge path.
      if (subscriptions && orig_sub_count) {
        for (size_t i = 0; i < orig_sub_count; ++i) {
          subscriptions->subscribers[i] = nullptr;
        }
        for (size_t k = 0; k < rose_slots.size(); ++k) {
          if (pfds[k].revents & POLLIN) {
            subscriptions->subscribers[rose_slots[k].orig_idx] =
              static_cast<void *>(rose_slots[k].info);
            any_ready = true;
          }
        }
        subscriptions->subscriber_count = orig_sub_count;
      }

      // Guard conditions: these ARE consumed by a wait, so drain the ones that
      // fired and null the ones that did not.
      //
      // The delegate's own trigger flag is deliberately left set. There is no rmw
      // call to clear it without waiting on it, and the cost of leaving it is
      // bounded: the first later fallback wait reports one spurious wakeup and
      // fastrtps resets the flag as it reports. rclcpp treats guard-condition
      // wakeups as "re-check your work", so a spurious one is safe -- whereas
      // dropping a real one would hang.
      for (size_t i = 0; i < n_gc; ++i) {
        if (pfds[rose_slots.size() + i].revents & POLLIN) {
          uint64_t v;
          ssize_t rn;
          do {
            rn = ::read(gc_efds[i], &v, sizeof(v));
          } while (rn < 0 && errno == EINTR);
          any_ready = true;
        } else {
          guard_conditions->guard_conditions[i] = nullptr;
        }
      }

      // Harvest delegate readiness without blocking. The arrays are already in
      // delegate shape for subscriptions (ROSE subs were compacted out above),
      // and the caller's guard-condition array must NOT be handed over -- it was
      // just resolved by the ppoll, and letting fastrtps null entries in it would
      // discard that result.
      // Harvest the delegate only when it can matter, not on every wakeup: doing
      // it every round puts a full fastrtps wait call on the data path and costs
      // CPU for no latency gain. A round that delivered ROSE data does not need
      // it: the next idle round, or the interval below, picks the delegate up.
      static thread_local struct timespec last_harvest = {0, 0};
      bool harvest = false;
      if (have_delegate_entities) {
        if (pr == 0) {
          harvest = true;             // idle round: nothing else to do anyway
        } else {
          struct timespec now;
          ::clock_gettime(CLOCK_MONOTONIC, &now);
          const long long dt =
            (long long)(now.tv_sec - last_harvest.tv_sec) * 1000000000LL +
            (now.tv_nsec - last_harvest.tv_nsec);
          if (dt >= delegate_poll_ns) {
            harvest = true;
            last_harvest = now;
          }
        }
      }

      if (harvest) {
        rmw_time_t zero{0, 0};
        rmw_ret_t dr = rose_delegate().wait(
          deleg_ptrs.empty() ? nullptr : &deleg_subs_view, nullptr,
          services, clients, events, wait_set, &zero);
        if (dr == RMW_RET_OK) {
          any_ready = true;
        } else if (dr != RMW_RET_TIMEOUT) {
          return dr;
        }
        // Fold the delegate subscription results back into the caller's array.
        for (size_t k = 0; k < deleg_orig.size(); ++k) {
          subscriptions->subscribers[deleg_orig[k]] = deleg_subs_view.subscribers[k];
        }
      } else if (!deleg_ptrs.empty()) {
        // Not harvested this round: report no delegate subscription as ready. The
        // ROSE readiness write already nulled them, so this is only a statement of
        // intent -- but leaving it implicit is how a stale pointer gets reported.
        for (size_t k = 0; k < deleg_orig.size(); ++k) {
          subscriptions->subscribers[deleg_orig[k]] = nullptr;
        }
      }

      return any_ready ? RMW_RET_OK : RMW_RET_TIMEOUT;
    }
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
  // syscall; asking one at a time makes readiness cost O(subscriptions) in
  // syscalls per wait, which at topic scale dominates the data-plane ioctls.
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