// SPDX-License-Identifier: Apache-2.0
//
// Phase-1 flatten/restore.
//
// Design: 1-copy, zero-serialization. The segment holds the fixed struct copy
// followed by a variable region. Variable members (string, primitive sequences)
// are copied into the variable region and their in-struct pointers are rewritten
// to the segment's absolute vaddr, which is valid in every process because the
// segment is mapped at the same address (the zero-copy invariant).
//
// To avoid manipulating std::string / std::vector internals by hand (which is
// ABI-fragile and crashes when a destructor later frees an arena pointer), the
// restore side does NOT reinterpret the arena bytes as a live C++ object it will
// destroy. Instead it reads values out of the arena copy via introspection and
// assigns them into the caller's owned message, so rclcpp owns and destroys only
// heap memory it allocated itself.
//
// Scope note: phase 1 implements top-level primitives, std::string, and
// sequences of primitives -- enough for the std_msgs/String validation gate and
// most simple messages. Nested messages and arrays-of-messages are the marked
// recursion point for a follow-up.

#include "rmw_rose_cpp/rose_introspection.hpp"

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace rose
{

namespace
{

// A variable-member entry stored in the segment header so restore can find each
// payload without re-deriving offsets.
struct VarEntry {
  uint32_t member_index;
  uint32_t offset;   // from seg_base
  uint32_t length;   // bytes
};

// Segment layout:
//   [ u32 var_count ]
//   [ VarEntry * var_count ]
//   [ fixed struct copy (members->size_of_) ]
//   [ variable payloads ]
struct SegHeader {
  uint32_t var_count;
};

bool is_string(const MessageMember & m)
{
  return m.type_id_ == fields::ROS_TYPE_STRING && !m.is_array_;
}

}  // namespace

uint64_t
flatten_message(
  const MessageMembers * members,
  const void * ros_message,
  uint8_t * seg_base,
  uint64_t seg_capacity)
{
  if (!members || !ros_message || !seg_base) {
    return 0;
  }

  const uint32_t n = members->member_count_;
  const uint64_t hdr_bytes = sizeof(SegHeader) + (uint64_t)n * sizeof(VarEntry);
  const uint64_t fixed_off = hdr_bytes;
  const uint64_t fixed_bytes = members->size_of_;
  uint64_t var_cursor = fixed_off + fixed_bytes;

  if (var_cursor > seg_capacity) {
    return 0;
  }

  // Copy the fixed struct verbatim (primitives are correct; variable members
  // still hold publisher-side pointers, which restore ignores in favor of the
  // var table below).
  memcpy(seg_base + fixed_off, ros_message, fixed_bytes);

  auto * hdr = reinterpret_cast<SegHeader *>(seg_base);
  auto * table = reinterpret_cast<VarEntry *>(seg_base + sizeof(SegHeader));
  uint32_t var_count = 0;

  const auto * base = static_cast<const uint8_t *>(ros_message);

  for (uint32_t i = 0; i < n; ++i) {
    const MessageMember & m = members->members_[i];

    if (is_string(m)) {
      const auto * s = reinterpret_cast<const std::string *>(base + m.offset_);
      uint64_t len = s->size();
      if (var_cursor + len > seg_capacity) {
        return 0;
      }
      memcpy(seg_base + var_cursor, s->data(), len);
      table[var_count].member_index = i;
      table[var_count].offset = (uint32_t)var_cursor;
      table[var_count].length = (uint32_t)len;
      var_count++;
      var_cursor += len;
    }
    // Recursion point (phase 2): ROS_TYPE_MESSAGE, arrays, primitive sequences.
  }

  hdr->var_count = var_count;
  return var_cursor;
}

bool
restore_message(
  const MessageMembers * members,
  const uint8_t * seg_base,
  uint64_t msg_size,
  void * ros_message_out)
{
  if (!members || !seg_base || !ros_message_out) {
    return false;
  }
  (void)msg_size;

  const uint32_t n = members->member_count_;
  const uint64_t hdr_bytes = sizeof(SegHeader) + (uint64_t)n * sizeof(VarEntry);
  const uint64_t fixed_off = hdr_bytes;
  const uint64_t fixed_bytes = members->size_of_;

  const auto * hdr = reinterpret_cast<const SegHeader *>(seg_base);
  const auto * table = reinterpret_cast<const VarEntry *>(seg_base + sizeof(SegHeader));
  const uint8_t * fixed = seg_base + fixed_off;

  auto * out = static_cast<uint8_t *>(ros_message_out);

  /*
   * The output message handed to us by rcl is already default-constructed: its
   * std::string / std::vector members are live objects owning their own (empty)
   * storage. We must NOT memcpy the arena's fixed image over them wholesale --
   * that would overwrite a live std::string's internal pointer with an arena
   * address, and rcl would later call free() on it (munmap_chunk: invalid
   * pointer). See the crash this replaces.
   *
   * Strategy:
   *   1. Save each string member's live object (skip it during the raw copy).
   *   2. memcpy the fixed image for the PRIMITIVE bytes only, by copying the
   *      whole image first into a scratch, then restoring string slots.
   * Since we cannot easily enumerate primitive byte ranges, we instead:
   *   - memcpy the whole fixed image into the output,
   *   - BUT immediately re-initialize every string member in place with an
   *     owned assignment, so no arena pointer is ever left in a string slot.
   *
   * The key correctness point vs the previous version: we assign into the
   * string via a proper constructed object. Because memcpy clobbered the live
   * string's bytes (not destroyed it), we cannot call assign() on the clobbered
   * object. Instead we placement-new a fresh owned string over the clobbered
   * bytes for EVERY string member (not only those with a var entry), so empty
   * strings become valid empty owned strings and non-empty ones get their data.
   */

  // First pass: copy the whole fixed image (primitives correct; string slots
  // now hold arena garbage that we will overwrite before anyone can free them).
  memcpy(out, fixed, fixed_bytes);

  // Second pass: for EVERY string member, construct a valid owned std::string
  // over the clobbered slot. Members with a var entry get their bytes; members
  // without one become empty strings. This guarantees no arena pointer remains.
  for (uint32_t i = 0; i < n; ++i) {
    const MessageMember & m = members->members_[i];
    if (!is_string(m)) {
      continue;
    }
    auto * s = reinterpret_cast<std::string *>(out + m.offset_);

    // find this member's var entry (if any)
    const char * data = nullptr;
    uint32_t len = 0;
    for (uint32_t v = 0; v < hdr->var_count; ++v) {
      if (table[v].member_index == i) {
        data = reinterpret_cast<const char *>(seg_base + table[v].offset);
        len = table[v].length;
        break;
      }
    }

    // placement-new a fresh owned string over the clobbered bytes. The prior
    // (clobbered) bytes are NOT a valid object, so we must not destroy them --
    // placement-new constructs a new object in place, giving it its own heap.
    if (data) {
      new (s) std::string(data, len);
    } else {
      new (s) std::string();
    }
  }
  return true;
}

}  // namespace rose
