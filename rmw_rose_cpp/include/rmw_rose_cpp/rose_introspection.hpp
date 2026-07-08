// SPDX-License-Identifier: Apache-2.0
#ifndef RMW_ROSE_CPP__ROSE_INTROSPECTION_HPP_
#define RMW_ROSE_CPP__ROSE_INTROSPECTION_HPP_

#include <cstdint>
#include <cstring>
#include <string>

#include "rosidl_typesupport_introspection_cpp/identifier.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rmw/error_handling.h"
#include "rmw/rmw.h"

// The C introspection typesupport identifier string. This is a stable rosidl
// constant; we spell it out here rather than referencing the exported symbol so
// there is no extra link dependency and no header-path assumption. If a future
// distribution ever changes it, update this one line.
#define ROSE_TYPESUPPORT_INTROSPECTION_C "rosidl_typesupport_introspection_c"

namespace rose
{

using MessageMembers = rosidl_typesupport_introspection_cpp::MessageMembers;
using MessageMember  = rosidl_typesupport_introspection_cpp::MessageMember;
namespace fields = rosidl_typesupport_introspection_cpp;

/*
 * Resolve the introspection handle for a message type support.
 *
 * rclcpp may hand us either the C++ or the C introspection typesupport
 * depending on how the message was generated / dispatched. We try C++ first,
 * then C. The two MessageMembers structs are layout-compatible for the fields
 * we use (member_count_, members_, size_of_, and per-member type_id_, offset_,
 * is_array_), so we reinterpret the C handle as the C++ type.
 *
 * get_message_typesupport_handle sets the rmw error state when an identifier
 * does not match; we reset it between attempts so a successful C lookup is not
 * masked by the failed C++ attempt.
 */
inline const MessageMembers *
get_members(const rosidl_message_type_support_t * type_supports)
{
  if (!type_supports) {
    return nullptr;
  }

  const rosidl_message_type_support_t * ts =
    get_message_typesupport_handle(
      type_supports,
      rosidl_typesupport_introspection_cpp::typesupport_identifier);
  if (ts) {
    return static_cast<const MessageMembers *>(ts->data);
  }
  rmw_reset_error();

  ts = get_message_typesupport_handle(
    type_supports,
    ROSE_TYPESUPPORT_INTROSPECTION_C);
  if (ts) {
    // C MessageMembers is layout-compatible with the C++ one for our uses.
    return reinterpret_cast<const MessageMembers *>(ts->data);
  }
  rmw_reset_error();

  return nullptr;
}

/*
 * Estimate the per-slot variable-part upper bound (seg_size hint) for a type.
 *
 * Phase 1 keeps this simple and conservative: the fixed struct size plus a
 * generous headroom for variable members. Bounded members could be summed
 * precisely, but a per-type default with an env override is enough to get the
 * data plane running. ROSE_SEG_SIZE (bytes) overrides for all topics; refine
 * per-type later.
 */
inline uint64_t
estimate_seg_size(const MessageMembers * members)
{
  uint64_t fixed = members ? members->size_of_ : 0;
  uint64_t hint = fixed + (64u * 1024u);  // 64 KiB headroom default

  if (const char * env = std::getenv("ROSE_SEG_SIZE")) {
    uint64_t v = strtoull(env, nullptr, 10);
    if (v > 0) {
      hint = v;
    }
  }
  return hint;
}

/*
 * Phase-1 flatten: copy a C++ message into a contiguous arena segment with no
 * serialization. The fixed struct is memcpy'd first; each variable member's
 * payload is copied into the segment's tail and the in-struct pointer is
 * rewritten to the segment address (valid in every process because the segment
 * is mapped at the same vaddr).
 *
 * Returns total bytes written, or 0 on overflow (caller reports -ENOSPC).
 *
 * NOTE: phase 1 handles the common leaf cases (string, primitive sequences).
 * Nested messages and arrays of messages are a follow-up; the recursion point
 * is marked. The restore side must mirror this layout exactly.
 */
uint64_t flatten_message(
  const MessageMembers * members,
  const void * ros_message,
  uint8_t * seg_base,     // arena segment start (also the absolute vaddr)
  uint64_t seg_capacity);

/*
 * Phase-1 restore: rebuild an owned C++ message from a flattened segment into
 * caller-provided storage that rclcpp will own and destroy. Copies variable
 * payloads out of the arena into freshly owned std::string/std::vector so the
 * destructor never frees arena memory.
 */
bool restore_message(
  const MessageMembers * members,
  const uint8_t * seg_base,
  uint64_t msg_size,
  void * ros_message_out);

}  // namespace rose

#endif  // RMW_ROSE_CPP__ROSE_INTROSPECTION_HPP_
