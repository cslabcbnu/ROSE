// SPDX-License-Identifier: Apache-2.0
//
// Helpers shared by rmw_create_publisher and rmw_create_subscription for
// ROSE-native endpoints: the type name handed to the kernel, and the warning
// issued when ROSE cannot honour part of the requested QoS.
#ifndef RMW_ROSE_CPP__ROSE_ENDPOINT_HPP_
#define RMW_ROSE_CPP__ROSE_ENDPOINT_HPP_

#include <cstddef>
#include <cstdio>
#include <cstring>

#include "rcutils/logging_macros.h"
#include "rmw/types.h"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"

namespace rose
{

// ROS type name ("pkg/msg/Type") from the introspection members, which carry it
// as a C++ namespace ("pkg::msg") and a name. Graph queries report this string;
// pub/sub itself never reads it.
inline void type_name_of(
  const rosidl_typesupport_introspection_cpp::MessageMembers * members,
  char * out, size_t out_len)
{
  if (!out || !out_len) {
    return;
  }
  out[0] = '\0';
  if (!members || !members->message_namespace_ || !members->message_name_) {
    return;
  }
  size_t n = 0;
  for (const char * p = members->message_namespace_; *p && n + 1 < out_len; ++p) {
    if (p[0] == ':' && p[1] == ':') {
      out[n++] = '/';
      ++p;
    } else {
      out[n++] = *p;
    }
  }
  if (n + 1 < out_len) {
    out[n++] = '/';
  }
  for (const char * p = members->message_name_; *p && n + 1 < out_len; ++p) {
    out[n++] = *p;
  }
  out[n] = '\0';
}

// What ROSE does with a QoS profile: KEEP_LAST depth and durability are
// honoured by the kernel. Reliability is always best-effort (a shared-memory
// ring has no retransmission) and KEEP_ALL is treated as KEEP_LAST with the
// requested depth. Say so once per endpoint instead of silently.
inline void warn_qos_downgrade(
  const rmw_qos_profile_t & qos, const char * topic, const char * role)
{
  if (qos.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE) {
    RCUTILS_LOG_WARN_NAMED(
      "rmw_rose_cpp",
      "%s on %s asked for RELIABLE; ROSE delivers best-effort", role, topic);
  }
  if (qos.history == RMW_QOS_POLICY_HISTORY_KEEP_ALL) {
    RCUTILS_LOG_WARN_NAMED(
      "rmw_rose_cpp",
      "%s on %s asked for KEEP_ALL; ROSE keeps the last %zu", role, topic,
      qos.depth ? qos.depth : (size_t)1);
  }
}

}  // namespace rose

#endif  // RMW_ROSE_CPP__ROSE_ENDPOINT_HPP_
