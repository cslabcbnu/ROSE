// SPDX-License-Identifier: Apache-2.0
#include <sys/epoll.h>
#include <sys/eventfd.h>
#include <unistd.h>

#include <cstdint>
#include <new>
#include <vector>

#include "rmw/error_handling.h"
#include "rmw/rmw.h"
#include "rmw/allocators.h"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_context.hpp"
#include "rmw_rose_cpp/rose_types.hpp"

extern "C"
{

rmw_wait_set_t *
rmw_create_wait_set(rmw_context_t * context, size_t max_conditions)
{
  (void)max_conditions;
  RMW_CHECK_ARGUMENT_FOR_NULL(context, nullptr);

  auto ws = rmw_wait_set_allocate();
  if (!ws) {
    return nullptr;
  }
  auto info = new (std::nothrow) RoseWaitSetInfo();
  if (!info) {
    rmw_wait_set_free(ws);
    return nullptr;
  }
  info->ctx = reinterpret_cast<RoseContextImpl *>(context->impl);
  info->epoll_fd = -1;  // created per-wait; nothing persistent needed

  ws->implementation_identifier = rose_identifier;
  ws->data = info;
  return ws;
}

rmw_ret_t
rmw_destroy_wait_set(rmw_wait_set_t * wait_set)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(wait_set, RMW_RET_INVALID_ARGUMENT);
  auto info = static_cast<RoseWaitSetInfo *>(wait_set->data);
  delete info;
  rmw_wait_set_free(wait_set);
  return RMW_RET_OK;
}

/*
 * rmw_wait blocks until at least one entity is ready, then nulls out the array
 * entries that are NOT ready (rcl inspects which slots survived). ROSE maps
 * every waitable to an eventfd (subscription wakeup fd, guard condition fd) and
 * polls them with epoll. Subscriptions also need a "data already pending" check
 * so a message committed before the wait is not missed; phase 1 relies on the
 * kernel having signaled the eventfd at COMMIT time, which epoll latches.
 */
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
  (void)services;
  (void)clients;
  (void)events;
  RMW_CHECK_ARGUMENT_FOR_NULL(wait_set, RMW_RET_INVALID_ARGUMENT);

  int epfd = epoll_create1(EPOLL_CLOEXEC);
  if (epfd < 0) {
    RMW_SET_ERROR_MSG("epoll_create1 failed");
    return RMW_RET_ERROR;
  }

  // Register subscription eventfds. Encode (kind<<32 | index) in epoll data.
  auto add_fd = [&](int fd, uint64_t tag) {
    struct epoll_event ev{};
    ev.events = EPOLLIN;
    ev.data.u64 = tag;
    epoll_ctl(epfd, EPOLL_CTL_ADD, fd, &ev);
  };

  const uint64_t KIND_SUB = 0, KIND_GC = 1;

  if (subscriptions) {
    for (size_t i = 0; i < subscriptions->subscriber_count; ++i) {
      auto sub = static_cast<RoseSubscriptionInfo *>(subscriptions->subscribers[i]);
      if (sub && sub->eventfd >= 0) {
        add_fd(sub->eventfd, (KIND_SUB << 32) | i);
      }
    }
  }
  if (guard_conditions) {
    for (size_t i = 0; i < guard_conditions->guard_condition_count; ++i) {
      auto gc = static_cast<RoseGuardConditionInfo *>(guard_conditions->guard_conditions[i]);
      if (gc && gc->eventfd >= 0) {
        add_fd(gc->eventfd, (KIND_GC << 32) | i);
      }
    }
  }

  int timeout_ms = -1;  // block forever
  if (wait_timeout) {
    uint64_t ns = (uint64_t)wait_timeout->sec * 1000000000ull + wait_timeout->nsec;
    timeout_ms = (int)(ns / 1000000ull);
  }

  std::vector<struct epoll_event> evs(64);
  int n = epoll_wait(epfd, evs.data(), (int)evs.size(), timeout_ms);

  // Mark readiness.
  std::vector<bool> sub_ready(subscriptions ? subscriptions->subscriber_count : 0, false);
  std::vector<bool> gc_ready(guard_conditions ? guard_conditions->guard_condition_count : 0, false);

  for (int e = 0; e < n; ++e) {
    uint64_t tag = evs[e].data.u64;
    uint64_t kind = tag >> 32;
    uint64_t idx = tag & 0xffffffffu;
    if (kind == KIND_SUB && idx < sub_ready.size()) {
      sub_ready[idx] = true;
      // drain guard/eventfd counter is not done for subscriptions: the kernel
      // take path consumes readiness. A non-blocking eventfd read keeps the
      // counter from latching stale wakeups across waits.
    } else if (kind == KIND_GC && idx < gc_ready.size()) {
      gc_ready[idx] = true;
      auto gc = static_cast<RoseGuardConditionInfo *>(
        guard_conditions->guard_conditions[idx]);
      uint64_t drain;
      if (gc && gc->eventfd >= 0) {
        while (read(gc->eventfd, &drain, sizeof(drain)) == (ssize_t)sizeof(drain)) {}
      }
    }
  }

  close(epfd);

  // Null out entries that are not ready.
  if (subscriptions) {
    for (size_t i = 0; i < subscriptions->subscriber_count; ++i) {
      if (!sub_ready[i]) {
        subscriptions->subscribers[i] = nullptr;
      }
    }
  }
  if (guard_conditions) {
    for (size_t i = 0; i < guard_conditions->guard_condition_count; ++i) {
      if (!gc_ready[i]) {
        guard_conditions->guard_conditions[i] = nullptr;
      }
    }
  }

  if (n == 0) {
    return RMW_RET_TIMEOUT;
  }
  if (n < 0) {
    return RMW_RET_ERROR;
  }
  return RMW_RET_OK;
}

}  // extern "C"
