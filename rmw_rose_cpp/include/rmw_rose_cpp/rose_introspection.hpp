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
 * Supported member set: primitive scalars, fixed-size primitive arrays (inline
 * in the struct image), std::string scalars, vector-backed sequences of
 * non-bool primitives (bounded or unbounded), nested messages, fixed-size
 * arrays of nested messages, and vector-backed sequences of nested messages
 * (VAR_MSGSEQ, self-similar blob, nesting up to kMaxDepth).
 *
 * Still unsupported, and each for its own reason:
 *   std::vector<std::string>  no handler matches it — is_plain_string() wants
 *                             !is_array_ and the sequence handler wants a
 *                             non-zero primitive element size. Implementable
 *                             by composing the two existing mechanisms.
 *   wstring (std::u16string)  no handler matches ROS_TYPE_WSTRING. Same code
 *                             path as std::string with a 2-byte element.
 *   std::vector<bool>         the bit-packed specialization: no data(), and an
 *                             implementation-defined interior. Would need
 *                             word-level copying and would tie us to another
 *                             libstdc++ ABI detail.
 *
 * Any of them makes measure/flatten return 0, so publish fails loudly instead
 * of corrupting.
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
 * The flattened image above is a wire format: the subscriber must rebuild a
 * C++ object from it, and rebuilding a 3 MB PointCloud2 costs a 3 MB copy.
 * rmw's loaned-message API exists to avoid exactly that — rclcpp hands the
 * callback a shared_ptr straight onto middleware memory with a no-op deleter —
 * but it requires the middleware to expose a GENUINE C++ object, not a wire
 * image: every std::vector / std::string inside it must already point at
 * addresses valid in the reading process.
 *
 * ROSE can satisfy that because node arenas map at fixed per-node bands, so an
 * address in an arena means the same thing in every process. The loanable image
 * is a second, optional region of the same slot holding a struct image whose
 * container internals point either
 *
 *   - into a node arena (the payload the allocation hook already put there —
 *     this is the 3 MB, and it is never copied), or
 *   - into the loanable region itself, for payloads that were NOT arena
 *     resident (small vectors, message-sequence element arrays). The region
 *     lives in the arena too, so those pointers are equally shared-valid.
 *
 * The image is READ-ONLY and never destroyed by the reader: it is raw bytes,
 * no constructor ran and no destructor may. rclcpp's loaned path honours this
 * (no-op deleter + explicit return), which is why the loan must be returned
 * before the publisher's ring can lap the slot.
 *
 * Writing container internals directly is the same three-pointer vector view
 * the flatten path already relies on (see the ABI note in the .cpp). Strings
 * need it only when longer than the SSO buffer AND not arena-resident; short
 * strings live inside the struct image and are already valid. Types that would
 * need an unsupported layout make measure return 0, and the caller then simply
 * omits the region — take_loaned falls back to an rmw-owned copy, so there is
 * no correctness cliff, only a lost optimization.
 * ───────────────────────────────────────────────────────────── */

/*
 * Bytes needed for the loanable image of `ros_message` (struct image plus
 * in-region copies of non-arena payloads). Returns 0 if the type cannot be
 * represented as a loanable object.
 */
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
