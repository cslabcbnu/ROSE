// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
//
// (De)serialization and serialized take, forwarded to the delegate. ROSE-native
// topics never serialize (a subscriber reads the publisher's bytes in place),
// but rosbag2 and generic, type-erased subscriptions need these entry points,
// and the delegate speaks CDR (rmw_get_serialization_format returns "cdr").
// For a ROSE-native subscription the serialized take is UNSUPPORTED.
#include "rmw/error_handling.h"
#include "rmw/rmw.h"
#include "rmw/serialized_message.h"

#include "rmw_rose_cpp/rose_delegate.hpp"

extern "C"
{

rmw_ret_t
rmw_serialize(
  const void * ros_message,
  const rosidl_message_type_support_t * type_support,
  rmw_serialized_message_t * serialized_message)
{
  if (!rose_delegate().serialize) {
    RMW_SET_ERROR_MSG("rose delegate not loaded");
    return RMW_RET_ERROR;
  }
  return rose_delegate().serialize(ros_message, type_support, serialized_message);
}

rmw_ret_t
rmw_deserialize(
  const rmw_serialized_message_t * serialized_message,
  const rosidl_message_type_support_t * type_support,
  void * ros_message)
{
  if (!rose_delegate().deserialize) {
    RMW_SET_ERROR_MSG("rose delegate not loaded");
    return RMW_RET_ERROR;
  }
  return rose_delegate().deserialize(serialized_message, type_support, ros_message);
}

rmw_ret_t
rmw_take_serialized_message(
  const rmw_subscription_t * subscription,
  rmw_serialized_message_t * serialized_message,
  bool * taken,
  rmw_subscription_allocation_t * allocation)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(serialized_message, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(taken, RMW_RET_INVALID_ARGUMENT);

  if (subscription->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().take_serialized_message(
      subscription, serialized_message, taken, allocation);
  }
  return RMW_RET_UNSUPPORTED;
}

rmw_ret_t
rmw_take_serialized_message_with_info(
  const rmw_subscription_t * subscription,
  rmw_serialized_message_t * serialized_message,
  bool * taken,
  rmw_message_info_t * message_info,
  rmw_subscription_allocation_t * allocation)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(serialized_message, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(taken, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(message_info, RMW_RET_INVALID_ARGUMENT);

  if (subscription->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().take_serialized_message_with_info(
      subscription, serialized_message, taken, message_info, allocation);
  }
  return RMW_RET_UNSUPPORTED;
}

}  // extern "C"
