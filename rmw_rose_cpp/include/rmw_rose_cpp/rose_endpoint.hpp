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
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"

#include "rmw_rose_cpp/rose_introspection.hpp"

namespace rose
{

// ROS type name ("pkg/msg/Type") from the introspection members, which carry it
// as a namespace - "pkg::msg" from the C++ typesupport, "pkg__msg" from the C
// one - and a name. The kernel records it per topic and refuses a second type
// (see layout_hash_of); graph queries report it.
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
    if ((p[0] == ':' && p[1] == ':') || (p[0] == '_' && p[1] == '_')) {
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

// Fingerprint of a message layout, for the kernel's type check: two endpoints
// on one topic must agree on it or the second is refused (EPROTO). FNV-1a over
// the introspection tree - type name, struct size, and for every member its
// name, type id, array shape and offset, recursing into nested messages - so
// the same type built from the same .msg hashes alike everywhere, and a type
// with a different layout never does. Never returns 0, which means "unknown".
inline void layout_hash_mix(uint64_t & h, const void * p, size_t n)
{
  const unsigned char * b = static_cast<const unsigned char *>(p);
  for (size_t i = 0; i < n; ++i) {
    h ^= b[i];
    h *= 1099511628211ull;
  }
}

inline void layout_hash_mix_str(uint64_t & h, const char * s)
{
  layout_hash_mix(h, s ? s : "", s ? strlen(s) : 0);
  layout_hash_mix(h, "", 1);   // NUL terminator keeps "ab"+"c" apart from "a"+"bc"
}

inline void layout_hash_walk(
  uint64_t & h,
  const rosidl_typesupport_introspection_cpp::MessageMembers * mm, int depth)
{
  if (!mm || depth > 32) {
    return;
  }
  layout_hash_mix_str(h, mm->message_namespace_);
  layout_hash_mix_str(h, mm->message_name_);
  const uint64_t size_of = mm->size_of_;
  layout_hash_mix(h, &size_of, sizeof(size_of));
  for (uint32_t i = 0; i < mm->member_count_; ++i) {
    const auto & m = mm->members_[i];
    layout_hash_mix_str(h, m.name_);
    const uint64_t shape[5] = {
      m.type_id_, m.string_upper_bound_, m.is_array_ ? (m.is_upper_bound_ ? 2u : 1u) : 0u,
      m.array_size_, m.offset_};
    layout_hash_mix(h, shape, sizeof(shape));
    if (m.type_id_ == rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE && m.members_) {
      layout_hash_walk(h, get_members(m.members_), depth + 1);
    }
  }
}

inline uint64_t layout_hash_of(
  const rosidl_typesupport_introspection_cpp::MessageMembers * members)
{
  uint64_t h = 14695981039346656037ull;
  layout_hash_walk(h, members, 0);
  return h ? h : 1;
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
