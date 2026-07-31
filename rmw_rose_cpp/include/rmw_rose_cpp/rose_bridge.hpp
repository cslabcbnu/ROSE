// SPDX-License-Identifier: Apache-2.0
//
// eventfd -> delegate-guard-condition bridge.
//
// The final hybrid wait runs a SINGLE fastrtps wait set. ROSE subscription
// readiness (a kernel eventfd) is injected into that wait via a per-sub
// delegate guard condition: one process-wide bridge thread epolls every ROSE
// eventfd (edge-triggered) and, on wakeup, triggers the matching guard
// condition — which is what fastrtps is actually waiting on. This removes the
// poll-loop that re-entered the delegate wait repeatedly (a fastrtps wait-set
// contract violation that corrupted the subscriber/guard arrays over
// successive calls).
//
// Trigger discipline (must hold to avoid busy-loop / lost wakeups):
//   - the bridge NEVER read()s the eventfd; it only triggers the gc.
//   - EPOLLET: publish takes the eventfd count 0->1, the bridge wakes once.
//   - rmw_take drains the eventfd (read loop); that resets the count so the
//     next publish is again a rising edge.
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

void rose_bridge_shutdown();

#endif  // RMW_ROSE_CPP__ROSE_BRIDGE_HPP_