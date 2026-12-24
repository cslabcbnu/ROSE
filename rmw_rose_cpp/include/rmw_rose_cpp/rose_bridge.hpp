// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
//
// eventfd -> delegate-guard-condition bridge: the FALLBACK wait path.
//
// By default rmw_wait blocks in ppoll() on ROSE's own descriptors and never
// touches this file (see rmw_wait.cpp). The bridge is used when a wait set
// holds something only the delegate can wait on -- a guard condition without
// a ROSE eventfd -- or when ROSE_DIRECT_WAIT=0 selects it for A/B comparison.
//
// On that path a SINGLE fastrtps wait set does all the blocking. ROSE
// subscription readiness (a kernel eventfd) is injected into it via a per-sub
// delegate guard condition: one process-wide bridge thread epolls every ROSE
// eventfd (edge-triggered) and, on wakeup, triggers the matching guard
// condition -- which is what fastrtps is actually waiting on. The wait set is
// entered exactly once per rmw_wait, as the fastrtps contract requires.
//
// Trigger discipline (must hold to avoid busy-loop / lost wakeups):
//   - the bridge NEVER read()s the eventfd; it only triggers the gc.
//   - EPOLLET: publish takes the eventfd count 0->1, the bridge wakes once.
//   - rmw_take clears the eventfd with one read (rmw_take.cpp drain_wakeup);
//     that resets the count so the next publish is again a rising edge.
//   - rmw_wait, before returning, polls each eventfd non-destructively as a
//     safety net for any edge the bridge coalesced.
#ifndef RMW_ROSE_CPP__ROSE_BRIDGE_HPP_
#define RMW_ROSE_CPP__ROSE_BRIDGE_HPP_

#include "rmw/rmw.h"

// Register a ROSE subscription's eventfd with the process bridge, associating
// it with the delegate guard condition to trigger on wakeup. Starts the bridge
// thread on first call. Idempotent per (eventfd) key.
bool rose_bridge_register(int eventfd, rmw_guard_condition_t * gc);

// Remove a subscription's eventfd from the bridge (subscription teardown).
void rose_bridge_unregister(int eventfd);

// The on-new-message path (rmw_subscription_set_on_new_message_callback, used
// by rclcpp's EventsExecutor). While a callback is set on a registered eventfd,
// the bridge thread DOES read the eventfd when it fires and calls
// callback(user_data, count) with the count it read, instead of triggering the
// guard condition; the executor that set it never waits on this subscription,
// so nothing else depends on the eventfd staying readable. Setting a callback
// while messages are already pending reports them at once. A null callback
// restores the guard-condition behaviour.
bool rose_bridge_set_callback(int eventfd, rmw_event_callback_t callback, const void * user_data);

void rose_bridge_shutdown();

#endif  // RMW_ROSE_CPP__ROSE_BRIDGE_HPP_