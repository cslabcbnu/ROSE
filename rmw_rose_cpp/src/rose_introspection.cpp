// SPDX-License-Identifier: Apache-2.0
//
// Flatten/restore for the node-arena data plane. See rose_introspection.hpp
// for the wire layout and the VAR_INLINE / VAR_ARENA_REF contract.
//
// ABI note on sequences: every vector-backed member is accessed through a raw
// three-pointer view {begin, end, cap}. This matches libstdc++ and libc++
// std::vector<T> for trivially-copyable T. We never mutate a live vector
// through this view; flatten only reads it, and restore reconstructs vectors
// with placement-new before assigning. std::vector<bool> is a bit-packed
// specialization with a different layout and is deliberately unsupported.
//
// ABI note on element types: restore reconstructs sequence objects as
// std::vector<uintN_t> matching the element size, regardless of the declared
// element's signedness or floatness. All vector<T> with trivially-copyable T
// of equal size are layout- and destructor-identical, and payloads are copied
// as raw bits, so the caller observes a correctly filled vector of its own
// declared type.

#include "rmw_rose_cpp/rose_introspection.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"

#include <cstdint>
#include <cstring>
#include <new>
#include <string>
#include <vector>

namespace rose
{

namespace
{

constexpr uint32_t kSegMagic = 0x32534F52u;  // "ROS2" little-endian

// Slot payload prefix. `magic` catches header-format drift between publisher
// and subscriber builds early, as a clean take failure instead of garbage.
struct SegHeader {
  uint32_t magic;
  uint32_t var_count;
};

// One record per variable member.
//   kind == VAR_INLINE:    addr is an offset from seg_base
//   kind == VAR_ARENA_REF: addr is an absolute node-arena vaddr
struct VarEntry {
  uint32_t member_index;
  uint32_t kind;
  uint64_t addr;
  uint64_t length;
};

// Raw view of a vector-backed sequence (see ABI note at the top).
struct RawVec {
  const void * begin;
  const void * end;
  const void * cap;
};

// True if `p` falls inside the node-arena vaddr band. Node arenas occupy
// [ROSE_SYSTEM_BASE, ROSE_TOPIC_BASE); anything the allocation hook routed
// into a node arena tests true here, everything on the libc heap tests false.
inline bool in_node_band(const void * p)
{
  uint64_t v = (uint64_t)(uintptr_t)p;
  return v >= ROSE_SYSTEM_BASE && v < ROSE_TOPIC_BASE;
}

// Element size for primitive types usable in a generic sequence; 0 for
// everything that is not (bool is excluded: vector<bool> is bit-packed).
inline uint64_t primitive_elem_size(uint8_t type_id)
{
  switch (type_id) {
    case fields::ROS_TYPE_OCTET:
    case fields::ROS_TYPE_UINT8:
    case fields::ROS_TYPE_INT8:
    case fields::ROS_TYPE_CHAR:
      return 1;
    case fields::ROS_TYPE_UINT16:
    case fields::ROS_TYPE_INT16:
    case fields::ROS_TYPE_WCHAR:
      return 2;
    case fields::ROS_TYPE_UINT32:
    case fields::ROS_TYPE_INT32:
    case fields::ROS_TYPE_FLOAT:
      return 4;
    case fields::ROS_TYPE_UINT64:
    case fields::ROS_TYPE_INT64:
    case fields::ROS_TYPE_DOUBLE:
      return 8;
    case fields::ROS_TYPE_LONG_DOUBLE:
      return sizeof(long double);
    default:
      return 0;
  }
}

inline bool is_plain_string(const MessageMember & m)
{
  return m.type_id_ == fields::ROS_TYPE_STRING && !m.is_array_;
}

// Vector-backed sequence of a non-bool primitive: unbounded (array_size_ == 0)
// or bounded (is_upper_bound_). Fixed-size arrays (array_size_ > 0 and not an
// upper bound) live inline in the struct image and are NOT sequences.
inline bool is_primitive_sequence(const MessageMember & m)
{
  if (!m.is_array_ || primitive_elem_size(m.type_id_) == 0) {
    return false;
  }
  return m.array_size_ == 0 || m.is_upper_bound_;
}

// Fixed-size array of primitives: fully contained in the struct image, no
// pointers, nothing to record.
inline bool is_inline_primitive_array(const MessageMember & m)
{
  if (!m.is_array_ || m.array_size_ == 0 || m.is_upper_bound_) {
    return false;
  }
  return primitive_elem_size(m.type_id_) != 0 ||
         m.type_id_ == fields::ROS_TYPE_BOOLEAN;
}

inline bool is_primitive_scalar(const MessageMember & m)
{
  if (m.is_array_) {
    return false;
  }
  return primitive_elem_size(m.type_id_) != 0 ||
         m.type_id_ == fields::ROS_TYPE_BOOLEAN;
}

// Classification result for one variable member.
struct VarView {
  const uint8_t * data;   // payload start in the publisher's address space
  uint64_t length;        // payload bytes
  bool arena_ref;         // payload already lives in a node arena
};

// Classify one member of `ros_message`. Returns:
//   1  variable member, `out` filled
//   0  fixed member (fully covered by the struct image), nothing to record
//  -1  unsupported member type
inline int classify_member(
  const MessageMember & m, const uint8_t * base, VarView * out)
{
  if (is_primitive_scalar(m) || is_inline_primitive_array(m)) {
    return 0;
  }

  if (is_plain_string(m)) {
    const auto * s = reinterpret_cast<const std::string *>(base + m.offset_);
    out->data = reinterpret_cast<const uint8_t *>(s->data());
    out->length = s->size();
    // Short strings live in the SSO buffer inside the string object itself
    // and always take the inline path; only heap buffers that the allocation
    // hook routed into the arena test true here.
    out->arena_ref = out->length > 0 && in_node_band(out->data);
    return 1;
  }

  if (is_primitive_sequence(m)) {
    const auto * rv = reinterpret_cast<const RawVec *>(base + m.offset_);
    out->data = static_cast<const uint8_t *>(rv->begin);
    out->length = (uint64_t)((const uint8_t *)rv->end - (const uint8_t *)rv->begin);
    out->arena_ref = out->length > 0 && in_node_band(out->data);
    return 1;
  }

  // Nested messages, string/wstring sequences, wstring scalars, vector<bool>:
  // out of the supported set. Fail loudly at publish rather than silently
  // dropping payload.
  return -1;
}

inline uint64_t table_bytes(uint32_t member_count)
{
  return sizeof(SegHeader) + (uint64_t)member_count * sizeof(VarEntry);
}

}  // namespace

uint64_t
measure_flatten_size(const MessageMembers * members, const void * ros_message)
{
  if (!members || !ros_message) {
    return 0;
  }
  const auto * base = static_cast<const uint8_t *>(ros_message);
  const uint32_t n = members->member_count_;

  uint64_t need = table_bytes(n) + members->size_of_;

  for (uint32_t i = 0; i < n; ++i) {
    VarView v{};
    int c = classify_member(members->members_[i], base, &v);
    if (c < 0) {
      return 0;
    }
    if (c > 0 && !v.arena_ref) {
      need += v.length;
    }
  }
  return need;
}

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
  const uint64_t fixed_off = table_bytes(n);
  const uint64_t fixed_bytes = members->size_of_;
  uint64_t var_cursor = fixed_off + fixed_bytes;

  if (var_cursor > seg_capacity) {
    return 0;
  }

  // Copy the fixed struct verbatim. Primitive members are now correct; the
  // pointer fields of variable members still hold publisher-side values, which
  // restore ignores in favor of the var table below.
  memcpy(seg_base + fixed_off, ros_message, fixed_bytes);

  auto * hdr = reinterpret_cast<SegHeader *>(seg_base);
  auto * table = reinterpret_cast<VarEntry *>(seg_base + sizeof(SegHeader));
  uint32_t var_count = 0;

  const auto * base = static_cast<const uint8_t *>(ros_message);

  for (uint32_t i = 0; i < n; ++i) {
    VarView v{};
    int c = classify_member(members->members_[i], base, &v);
    if (c < 0) {
      return 0;
    }
    if (c == 0) {
      continue;
    }

    VarEntry & e = table[var_count++];
    e.member_index = i;
    e.length = v.length;

    if (v.arena_ref) {
      // Zero-copy: the payload was materialized in the node arena by the
      // allocation hook; record its absolute vaddr, valid in every process
      // that maps the owning node's band.
      e.kind = VAR_ARENA_REF;
      e.addr = (uint64_t)(uintptr_t)v.data;
    } else {
      if (var_cursor + v.length > seg_capacity) {
        return 0;
      }
      if (v.length > 0) {
        memcpy(seg_base + var_cursor, v.data, v.length);
      }
      e.kind = VAR_INLINE;
      e.addr = var_cursor;
      var_cursor += v.length;
    }
  }

  hdr->magic = kSegMagic;
  hdr->var_count = var_count;
  return var_cursor;
}

uint32_t
collect_arena_refs(
  const MessageMembers * members,
  const uint8_t * seg_base,
  uint64_t * out,
  uint32_t max)
{
  if (!members || !seg_base) {
    return UINT32_MAX;
  }
  const auto * hdr = reinterpret_cast<const SegHeader *>(seg_base);
  const auto * table =
    reinterpret_cast<const VarEntry *>(seg_base + sizeof(SegHeader));
  if (hdr->magic != kSegMagic || hdr->var_count > members->member_count_) {
    return UINT32_MAX;
  }

  uint32_t total = 0;
  for (uint32_t v = 0; v < hdr->var_count; ++v) {
    if (table[v].kind != VAR_ARENA_REF) {
      continue;
    }
    if (out && total < max) {
      out[total] = table[v].addr;
    }
    total++;
  }
  return total;
}

bool
restore_message(
  const MessageMembers * members,
  const uint8_t * seg_base,
  uint64_t msg_size,
  void * ros_message_out,
  EnsureMappedFn ensure_mapped,
  void * ensure_user)
{
  if (!members || !seg_base || !ros_message_out) {
    return false;
  }
  (void)msg_size;

  const uint32_t n = members->member_count_;
  const uint64_t fixed_off = table_bytes(n);
  const uint64_t fixed_bytes = members->size_of_;

  const auto * hdr = reinterpret_cast<const SegHeader *>(seg_base);
  const auto * table =
    reinterpret_cast<const VarEntry *>(seg_base + sizeof(SegHeader));
  const uint8_t * fixed = seg_base + fixed_off;

  if (hdr->magic != kSegMagic || hdr->var_count > n) {
    return false;
  }

  auto * out = static_cast<uint8_t *>(ros_message_out);

  /*
   * The output message handed to us by rcl is default-constructed: its string
   * and vector members are live objects owning their own (empty) storage.
   * Copying the fixed image over them clobbers those objects' internals with
   * publisher-side pointer values. So:
   *
   *   pass 1  copy the whole fixed image (primitives become correct; variable
   *           members now hold foreign garbage),
   *   pass 2  placement-new an owned EMPTY object over EVERY variable member,
   *           so no foreign pointer can survive to the destructor,
   *   pass 3  fill from the var table with assign() on the now-valid objects.
   *
   * The clobbered bytes in pass 2 are not a valid object, so they must not be
   * destroyed; placement-new constructs fresh in place. Pass 3 then operates
   * on valid owned objects only.
   */

  memcpy(out, fixed, fixed_bytes);

  for (uint32_t i = 0; i < n; ++i) {
    const MessageMember & m = members->members_[i];
    if (is_plain_string(m)) {
      new (out + m.offset_) std::string();
    } else if (is_primitive_sequence(m)) {
      // Layout-identical for all trivially-copyable element types of the same
      // size (see ABI note at the top); reconstruct by element size.
      switch (primitive_elem_size(m.type_id_)) {
        case 1:  new (out + m.offset_) std::vector<uint8_t>();  break;
        case 2:  new (out + m.offset_) std::vector<uint16_t>(); break;
        case 4:  new (out + m.offset_) std::vector<uint32_t>(); break;
        case 8:  new (out + m.offset_) std::vector<uint64_t>(); break;
        case 16: new (out + m.offset_) std::vector<long double>(); break;
        default: return false;
      }
    }
    // Fixed members: the image copy is already correct.
    // Unsupported members never reach here: flatten refuses the whole type.
  }

  for (uint32_t v = 0; v < hdr->var_count; ++v) {
    const VarEntry & e = table[v];
    if (e.member_index >= n) {
      return false;
    }
    const MessageMember & m = members->members_[e.member_index];

    const uint8_t * src = nullptr;
    if (e.length > 0) {
      if (e.kind == VAR_INLINE) {
        src = seg_base + e.addr;
      } else if (e.kind == VAR_ARENA_REF) {
        // The referenced bytes live in the source node's arena; make that
        // band readable in this process before touching it. This copy out of
        // the arena is the subscriber-side single copy.
        if (!ensure_mapped || !ensure_mapped(e.addr, e.length, ensure_user)) {
          return false;
        }
        src = reinterpret_cast<const uint8_t *>((uintptr_t)e.addr);
      } else {
        return false;
      }
    }

    if (is_plain_string(m)) {
      auto * s = reinterpret_cast<std::string *>(out + m.offset_);
      if (src) {
        s->assign(reinterpret_cast<const char *>(src), e.length);
      }
    } else if (is_primitive_sequence(m)) {
      const uint64_t esz = primitive_elem_size(m.type_id_);
      if (esz == 0 || e.length % esz != 0) {
        return false;
      }
      const uint64_t count = e.length / esz;
      if (src && count > 0) {
        // resize + memcpy instead of typed assign: inline payloads start at
        // arbitrary offsets inside the slot, so a typed source pointer could
        // be misaligned. memcpy carries raw bits with no alignment demand.
        switch (esz) {
          case 1: {
            auto * vec = reinterpret_cast<std::vector<uint8_t> *>(out + m.offset_);
            vec->resize(count);
            memcpy(vec->data(), src, e.length);
            break;
          }
          case 2: {
            auto * vec = reinterpret_cast<std::vector<uint16_t> *>(out + m.offset_);
            vec->resize(count);
            memcpy(vec->data(), src, e.length);
            break;
          }
          case 4: {
            auto * vec = reinterpret_cast<std::vector<uint32_t> *>(out + m.offset_);
            vec->resize(count);
            memcpy(vec->data(), src, e.length);
            break;
          }
          case 8: {
            auto * vec = reinterpret_cast<std::vector<uint64_t> *>(out + m.offset_);
            vec->resize(count);
            memcpy(vec->data(), src, e.length);
            break;
          }
          case 16: {
            auto * vec =
              reinterpret_cast<std::vector<long double> *>(out + m.offset_);
            vec->resize(count);
            memcpy(vec->data(), src, e.length);
            break;
          }
          default:
            return false;
        }
      }
    } else {
      // A var entry for a member kind flatten cannot emit: format drift.
      return false;
    }
  }

  return true;
}

}  // namespace rose
