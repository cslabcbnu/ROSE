// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
//
// On-new callbacks: the entry points rclcpp's EventsExecutor uses instead of a
// wait set. The executor registers one callback per entity and the rmw calls it,
// from its own thread, with the number of new items each time something arrives;
// the executor queues that many events and takes them in order.
//
// A ROSE subscription's arrivals are its kernel eventfd. The bridge thread
// already sits in epoll on every one of them (rose_bridge.cpp), so a callback is
// served by that thread: read the count, call back. Services, clients and
// delegate subscriptions are the delegate's, and its implementation is used.

#include "rmw/error_handling.h"
#include "rmw/rmw.h"

#include "rmw_rose_cpp/rose_bridge.hpp"
#include "rmw_rose_cpp/rose_delegate.hpp"
#include "rmw_rose_cpp/rose_types.hpp"

extern "C"
{

rmw_ret_t
rmw_subscription_set_on_new_message_callback(
  rmw_subscription_t * subscription, rmw_event_callback_t callback, const void * user_data)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  if (subscription->implementation_identifier == rose_delegate().identifier) {
    // A delegate entity always carries a callback: the executor's while it has
    // one, otherwise ours, which feeds the direct wait path (rose_delegate.hpp).
    if (!callback) {
      rose_delegate_arm_subscription(subscription);
      return RMW_RET_OK;
    }
    return rose_delegate().subscription_set_on_new_message_callback(
      subscription, callback, user_data);
  }
  auto info = static_cast<RoseSubscriptionInfo *>(subscription->data);
  if (!info || info->eventfd < 0) {
    RMW_SET_ERROR_MSG("subscription not initialized");
    return RMW_RET_ERROR;
  }
  if (!rose_bridge_set_callback(info->eventfd, callback, user_data)) {
    RMW_SET_ERROR_MSG("subscription eventfd is not registered with the bridge");
    return RMW_RET_ERROR;
  }
  return RMW_RET_OK;
}

rmw_ret_t
rmw_service_set_on_new_request_callback(
  rmw_service_t * service, rmw_event_callback_t callback, const void * user_data)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(service, RMW_RET_INVALID_ARGUMENT);
  if (!callback) {
    rose_delegate_arm_service(service);
    return RMW_RET_OK;
  }
  return rose_delegate().service_set_on_new_request_callback(service, callback, user_data);
}

rmw_ret_t
rmw_client_set_on_new_response_callback(
  rmw_client_t * client, rmw_event_callback_t callback, const void * user_data)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(client, RMW_RET_INVALID_ARGUMENT);
  if (!callback) {
    rose_delegate_arm_client(client);
    return RMW_RET_OK;
  }
  return rose_delegate().client_set_on_new_response_callback(client, callback, user_data);
}

}  // extern "C"
