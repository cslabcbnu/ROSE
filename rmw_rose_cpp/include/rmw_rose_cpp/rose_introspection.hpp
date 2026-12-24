// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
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
 * Per-slot size budget for a type: the fixed struct image plus headroom for its
 * variable members. Default: size_of_ + 64 KiB. Two consumers:
 *
 *   - passed to the kernel at topic creation as seg_size (sizing metadata);
 *   - rmw_borrow_loaned_message sizes the carve window from it (seg_size minus
 *     the fixed image), so it bounds how much payload a loaned message may
 *     allocate in place.
 *
 * ROSE_SEG_SIZE (bytes) is an override that replaces the whole budget for every
 * topic in the process. A topic whose loaned payload exceeds the default (a
 * camera frame) must set it; publish_loaned refuses the message otherwise.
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
 * Slot layout. A published message is one kernel slot (the "message master")
 * carrying either a flattened image or a loanable object image - publish emits
 * one, not both, and SegHeader says which.
 *
 *   [ SegHeader ]
 *   [ VarEntry * var_count ]      (flattened form only)
 *   [ fixed struct image (members->size_of_) ]
 *   [ inline variable payloads ]  (flattened form only)
 *
 * In the flattened form each variable member gets a VarEntry:
 *
 *   VAR_INLINE     payload copied into this slot; addr = offset from seg_base
 *   VAR_ARENA_REF  payload already in a node arena, put there by the allocation
 *                  hook as the message was built; addr = its absolute vaddr,
 *                  valid in every process because bands are fixed. No copy.
 *   VAR_MSGSEQ     a sequence of messages, as a self-similar blob
 *
 * Restore never trusts a pointer field inside the fixed image: every
 * pointer-bearing member is placement-new'd as an owned empty object and then
 * filled, so the subscriber's destructor only frees memory it owns.
 *
 * Supported: primitive scalars, fixed-size primitive arrays, std::string
 * scalars, vector sequences of non-bool primitives, nested messages, arrays and
 * sequences of nested messages (up to kMaxDepth).
 *
 * Unsupported - measure/flatten return 0 so publish fails loudly rather than
 * corrupting: std::vector<std::string>, wstring, std::vector<bool> (bit-packed,
 * no data(), implementation-defined interior).
 */

// Kind tags recorded in VarEntry::kind.
enum : uint32_t {
  VAR_INLINE    = 0,
  VAR_ARENA_REF = 1,
  VAR_MSGSEQ    = 2,  // a message-sequence member; the blob is in the slot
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

/*
 * Collect the node-band pointers a live message image holds, for publish to
 * lifetime-pin. Returns the TOTAL count (which may exceed `max`, and the caller
 * must treat that as an error since unreported payloads cannot be pinned), or
 * UINT32_MAX on a malformed image. The live-image counterpart of
 * collect_arena_refs.
 */
uint32_t collect_image_refs(
  const MessageMembers * members,
  const uint8_t * img,
  uint64_t * out,
  uint32_t max);

/*
 * Every outward storage pointer in a live image, INCLUDING ones outside every
 * node arena - unlike collect_image_refs, which reports only arena addresses
 * because those are the ones the kernel must pin.
 *
 * publish_loaned needs the wider view: a loaned slot has no VarEntry table, so
 * the subscriber follows the object's own pointers, and one into the publisher's
 * heap is exactly the pointer that cannot survive the crossing. Filtering to
 * arena addresses would hide the case worth refusing.
 */
uint32_t collect_image_ptrs(
  const MessageMembers * members,
  const uint8_t * img,
  uint64_t * out,
  uint32_t max);

/*
 * Make every band a live message image points into readable. The live-image
 * counterpart of map_image_refs.
 */
bool map_image_refs_live(
  const MessageMembers * members,
  const uint8_t * img,
  EnsureMappedFn ensure_mapped,
  void * ensure_user);

/*
 * Deep-copy a slot's loanable object image into caller-owned storage — the
 * owned-take path when publish emitted only that image and no flattened one.
 * Returns false if the slot has no loanable image.
 */
bool copy_loanable_message(
  const MessageMembers * members,
  const uint8_t * seg_base,
  void * ros_message_out,
  EnsureMappedFn ensure_mapped,
  void * ensure_user);

/*
 * Write the slot header for a loanable-only slot: magic, no VarEntry table, and
 * the loanable image's offset. Used when publish skips the flattened image.
 */
void write_loanable_only_header(uint8_t * seg_base, uint32_t loan_off);

/* ─────────────────────────────────────────────────────────────
 * Loanable object image (subscriber-side zero-copy)
 *
 * The flattened image is a wire format, so a subscriber has to rebuild a C++
 * object from it - a 3 MB copy for a PointCloud2. rmw's loaned-message API
 * avoids that, but it requires the middleware to expose a GENUINE C++ object:
 * every vector and string inside it must already point at addresses valid in the
 * reading process.
 *
 * Node arenas map at fixed per-node bands, so an arena address means the same
 * thing everywhere, and that is what makes such an image possible. Its container
 * internals point either into a node arena (the payload the allocation hook put
 * there - never copied) or into the image region itself, for payloads that were
 * not arena-resident. The region is in the arena too, so both are shared-valid.
 *
 * The image is READ-ONLY raw bytes: no constructor ran, so no destructor may
 * run. rclcpp honours that with a no-op deleter and an explicit return, which is
 * why a loan must come back before the publisher's ring can lap the slot.
 *
 * A type that cannot be represented this way makes measure return 0 and the
 * region is simply omitted; take_loaned then falls back to an rmw-owned copy, so
 * there is no correctness cliff, only a lost optimisation.
 * ───────────────────────────────────────────────────────────── */

/*
 * Can this type be borrowed from the arena and filled IN PLACE, with no carve
 * window? Only when every payload byte lives inside the struct image, i.e. a
 * fixed-size array - which is also the shape that most needs a loan, since being
 * inline there is no malloc for the heap hook to intercept.
 *
 * A variable-length member does not qualify here, for ownership rather than
 * representability: its storage would be a separate allocation, and publish
 * hands the object to the kernel without destroying it, so nothing would free
 * it. See loanable_with_carve() for how a window closes that hole.
 */
bool loanable_in_place(const MessageMembers * members);

/*
 * Can this type be borrowed and filled in place GIVEN a carve window - that is,
 * with every allocation made while filling the message served from a reserved
 * tail of the loaned slot instead of a block beside it?
 *
 * The window closes the ownership hole above: the payload is inside the slot, so
 * the slot's lifetime frees it. Only representability remains, so this admits
 * everything the reference walker and the copier can follow (nested messages,
 * strings, primitive and message sequences) and refuses what they cannot
 * (wstring, vector<bool>). It is what puts sensor_msgs/Image and PointCloud2 on
 * the loan path.
 *
 * Kept separate from loanable_in_place() because it holds only when the heap
 * hook is preloaded; without it there is no window and the stricter answer is
 * the correct one.
 */
bool loanable_with_carve(const MessageMembers * members);

/*
 * Byte offset of the payload array inside the message struct, or 0 if the type has
 * none. Used to page-align the payload within a loaned slot so a device can be
 * given a dma-buf that covers exactly the payload and nothing else.
 */
uint64_t payload_member_offset(const MessageMembers * members);

/*
 * The largest live primitive-sequence payload in a filled message: returns a pointer to
 * its first byte and writes its length, or nullptr when the message has none. The
 * vector-shaped counterpart to payload_member_offset(), and it must be read from the
 * filled object because an unbounded member has no extent until the application resizes.
 */
const uint8_t * live_payload_span(
  const MessageMembers * members, const uint8_t * img, uint64_t * len_out);

uint64_t measure_loanable_size(
  const MessageMembers * members,
  const void * ros_message);

/*
 * Build the loanable image at `img_base`, which MUST be an absolute arena
 * vaddr (pointers written into the image point at it). Returns bytes written,
 * or 0 on unsupported member / capacity overflow.
 */
uint64_t build_loanable(
  const MessageMembers * members,
  const void * ros_message,
  uint8_t * img_base,
  uint64_t capacity);

/* Record / read where the loanable image sits inside a slot. 0 means the
 * publisher emitted none and the subscriber must fall back to a copy. */
void set_loanable_offset(uint8_t * seg_base, uint32_t offset);
uint32_t loanable_offset(const uint8_t * seg_base);

/*
 * Make every node arena the flattened image references readable in this
 * process. The loanable image's outward pointers are exactly these arena
 * vaddrs plus offsets into the slot itself, so once this succeeds the loanable
 * object is safe to dereference. Returns false if any band cannot be mapped.
 */
bool map_image_refs(
  const MessageMembers * members,
  const uint8_t * seg_base,
  EnsureMappedFn ensure_mapped,
  void * ensure_user);

}  // namespace rose

#endif  // RMW_ROSE_CPP__ROSE_INTROSPECTION_HPP_
