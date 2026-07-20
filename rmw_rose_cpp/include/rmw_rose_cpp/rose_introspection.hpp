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
 * Passed to the kernel at topic creation as sizing metadata. ROSE_SEG_SIZE
 * (bytes) overrides for all topics.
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
 * Node-arena data plane: a published message is materialized as one kernel
 * slot (the "message master") holding a self-describing flattened image:
 *
 *   [ SegHeader ]
 *   [ VarEntry * member_count ]   (var_count entries used)
 *   [ fixed struct image (members->size_of_) ]
 *   [ inline variable payloads ]
 *
 * Each variable member (string, primitive sequence) gets a VarEntry of one of
 * two kinds:
 *
 *   VAR_INLINE     payload copied into this slot; addr = offset from seg_base
 *   VAR_ARENA_REF  payload already lives in a node arena, placed there by the
 *                  allocation hook at message-construction time; addr = its
 *                  absolute vaddr, valid in every process because node arenas
 *                  map at fixed per-node bands. No copy is made: this is the
 *                  publisher-side zero-copy path.
 *
 * The restore side never trusts pointer fields inside the fixed image. Every
 * pointer-bearing member is first re-constructed (placement-new) as an owned
 * empty object, then filled from the VarEntry table, so the subscriber-side
 * destructor only ever frees memory it owns.
 *
 * Supported member set: primitive scalars, fixed-size primitive arrays
 * (inline in the struct image), std::string scalars, and vector-backed
 * sequences of non-bool primitives (bounded or unbounded). Anything else
 * (nested messages, string sequences, wstring, vector<bool>) makes
 * measure/flatten return 0 so publish fails loudly instead of corrupting.
 */

// Kind tags recorded in VarEntry::kind.
enum : uint32_t {
  VAR_INLINE    = 0,
  VAR_ARENA_REF = 1,
};

/*
 * Compute the exact slot size needed to flatten `ros_message`:
 * header + var table + fixed image + all inline payload bytes (arena-referenced
 * payloads contribute nothing). Returns 0 if the type contains an unsupported
 * member.
 */
uint64_t measure_flatten_size(
  const MessageMembers * members,
  const void * ros_message);

/*
 * Flatten a C++ message into `seg_base` (the slot's payload, an absolute
 * arena vaddr). Returns total bytes written, or 0 on unsupported member /
 * capacity overflow.
 */
uint64_t flatten_message(
  const MessageMembers * members,
  const void * ros_message,
  uint8_t * seg_base,
  uint64_t seg_capacity);

/*
 * Scan a flattened image and write up to `max` VAR_ARENA_REF vaddrs to `out`.
 * Returns the TOTAL number of arena references in the image (which may exceed
 * `max`; the caller must treat total > max as an error since unreported
 * references cannot be lifetime-pinned by the kernel). Returns UINT32_MAX on
 * a malformed image.
 */
uint32_t collect_arena_refs(
  const MessageMembers * members,
  const uint8_t * seg_base,
  uint64_t * out,
  uint32_t max);

/*
 * Called by restore for every VAR_ARENA_REF entry before the referenced bytes
 * are read. The callback must make [vaddr, vaddr+length) readable in this
 * process (lazy-map the owning node's arena) and return true, or return false
 * to abort the restore. `user` is passed through untouched.
 */
using EnsureMappedFn = bool (*)(uint64_t vaddr, uint64_t length, void * user);

/*
 * Rebuild an owned C++ message from a flattened slot into caller-provided
 * storage that rclcpp will own and destroy. Inline payloads are copied out of
 * the slot; arena-referenced payloads are copied out of the source node arena
 * after `ensure_mapped` makes it readable (the subscriber-side single copy).
 */
bool restore_message(
  const MessageMembers * members,
  const uint8_t * seg_base,
  uint64_t msg_size,
  void * ros_message_out,
  EnsureMappedFn ensure_mapped,
  void * ensure_user);

}  // namespace rose

#endif  // RMW_ROSE_CPP__ROSE_INTROSPECTION_HPP_
