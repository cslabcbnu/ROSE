// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
//
// Message image code for the node-arena data plane. See rose_introspection.hpp
// for the slot layout and the VAR_INLINE / VAR_ARENA_REF / VAR_MSGSEQ contract.
//
// Sections, in file order:
//
//   1. member-shape predicates and raw container views (RawVec, RawVecW, RawStrW)
//   2. flattened image: measure + flatten, one shared walker
//   3. loanable object image: measure + build, one shared walker; raw bytes
//      whose containers point into a node arena or into the image itself
//   4. restore: rebuild an owned message from a flattened image in three
//      passes (fixed-image copy, scrub of pointer-bearing members, fill)
//   5. copy_image_core: the owned-take path for a slot carrying only a
//      loanable image (same three passes, payload read off the live object)
//   6. walk_image_refs: the outward pointers of a live image, for publish to
//      pin (collect_image_refs / collect_image_ptrs) and for a reader to map
//      before dereferencing (map_image_refs_live)
//   7. loanability predicates and payload location: loanable_in_place,
//      loanable_with_carve, payload_member_offset, live_payload_span
//   8. the public entry points declared in the header
//
// Slot image layout (magic "ROS4", kSegMagic below): nested messages and
// sequences of messages, plus the optional loanable-image region. A nested
// scalar message contributes no entry of its own - its bytes are inline in the
// parent's fixed image and its variable members go into the SAME var table in
// depth-first order. A sequence of messages is one VAR_MSGSEQ entry whose
// payload is a self-similar blob:
//
//   [ u64 element_count ]
//   repeat element_count times, 8-byte aligned:
//     [ u64 element_image_size ][ element image (recursive flatten) ]
//
// Element images are flattened with force_inline: no VAR_ARENA_REF may occur
// inside a blob, because collect_arena_refs only scans the top-level table
// and an unscanned reference could not be lifetime-pinned by the kernel.
// Element payloads (e.g. PointField) are tiny, so inlining costs nothing.
//
// VarEntry::member_index is the depth-first ordinal of the entry, not a
// top-level member index: measure, flatten and restore all walk the same
// deterministic DFS, so ordinals correspond and double as a drift check.
//
// measure and flatten share ONE walker (seg == nullptr means measure) so the
// two can never disagree on a single byte.
//
// ABI note on sequences: every vector-backed member is accessed through a raw
// three-pointer view {begin, end, cap}. This matches libstdc++ and libc++
// std::vector<T>. We never mutate a live vector through this view; flatten
// only reads it, and restore reconstructs vectors before assigning. An
// all-zero three-pointer image is a valid EMPTY vector for any element type
// in both ABIs, which restore relies on for message-sequence members before
// calling the introspection resize_function. std::vector<bool> is bit-packed
// with a different layout and is deliberately unsupported.
//
// ABI note on element types: restore reconstructs primitive sequences as
// std::vector<uintN_t> matching the element size, regardless of the declared
// element's signedness or floatness. All vector<T> with trivially-copyable T
// of equal size are layout- and destructor-identical, and payloads are copied
// as raw bits, so the caller observes a correctly filled vector of its own
// declared type.

#include "rmw_rose_cpp/rose_introspection.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <new>
#include <string>
#include <vector>

namespace rose
{

namespace
{

// "ROS4" little-endian. Bumped on every layout change so a publisher and
// subscriber built across it fail cleanly at take instead of decoding garbage.
constexpr uint32_t kSegMagic = 0x34534F52u;

// Callback for walk_image_refs: one outward pointer and its length.
using ImageRefFn = bool (*)(uint64_t vaddr, uint64_t length, void * user);

// ROS message definitions cannot be recursive, so any depth beyond a few
// levels indicates a corrupt typesupport; bound it defensively.
constexpr uint32_t kMaxDepth = 16;

// Slot payload prefix. `magic` catches header-format drift between publisher
// and subscriber builds early, as a clean take failure instead of garbage.
struct SegHeader {
  uint32_t magic;
  uint32_t var_count;
  // Offset from seg_base of the loanable object image, or 0 if the publisher
  // did not emit one (type not loanable). Every other offset in the slot is
  // derived from table_bytes(), so growing this header shifts them all
  // consistently.
  uint32_t loan_off;
  uint32_t _pad;
};

// One record per variable member, in DFS order.
//   kind == VAR_INLINE:    addr is an offset from seg_base
//   kind == VAR_ARENA_REF: addr is an absolute node-arena vaddr
//   kind == VAR_MSGSEQ:    addr is an offset from seg_base of a blob
//                          (see layout note at the top)
struct VarEntry {
  uint32_t member_index;   // DFS ordinal (drift check)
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

inline uint64_t align8(uint64_t v)
{
  return (v + 7u) & ~(uint64_t)7u;
}

// True if `p` falls inside the node-arena region [ROSE_SYSTEM_BASE,
// ROSE_SYSTEM_END): anything the allocation hook routed into a node arena
// tests true here, everything on the libc heap tests false. Same bound the
// heap hook uses, so the two never disagree about whose pointer it is.
inline bool in_node_band(const void * p)
{
  uint64_t v = (uint64_t)(uintptr_t)p;
  return v >= ROSE_SYSTEM_BASE && v < ROSE_SYSTEM_END;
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

inline bool is_message_scalar(const MessageMember & m)
{
  return m.type_id_ == fields::ROS_TYPE_MESSAGE && !m.is_array_;
}

// Fixed-size array of nested messages: elements are inline in the struct
// image (std::array<T, N>), contiguous with stride sub->size_of_.
inline bool is_message_fixed_array(const MessageMember & m)
{
  return m.type_id_ == fields::ROS_TYPE_MESSAGE && m.is_array_ &&
         m.array_size_ > 0 && !m.is_upper_bound_;
}

// Vector-backed sequence of nested messages (bounded or unbounded).
inline bool is_message_sequence(const MessageMember & m)
{
  return m.type_id_ == fields::ROS_TYPE_MESSAGE && m.is_array_ &&
         (m.array_size_ == 0 || m.is_upper_bound_);
}

inline const MessageMembers * sub_members(const MessageMember & m)
{
  return get_members(m.members_);
}

inline uint64_t table_bytes(uint32_t entry_count)
{
  return sizeof(SegHeader) + (uint64_t)entry_count * sizeof(VarEntry);
}

/*
 * Number of var-table entries a type produces, walking the same DFS the
 * flatten walker uses. This is a static property of the type (no runtime
 * message needed): strings, primitive sequences and message sequences emit
 * one entry each; nested scalar messages and fixed message arrays emit their
 * children's entries. Returns -1 if the type contains an unsupported member.
 */
int64_t count_var_entries(const MessageMembers * members, uint32_t depth)
{
  if (!members || depth > kMaxDepth) {
    return -1;
  }
  int64_t cnt = 0;
  for (uint32_t i = 0; i < members->member_count_; ++i) {
    const MessageMember & m = members->members_[i];
    if (is_primitive_scalar(m) || is_inline_primitive_array(m)) {
      continue;
    }
    if (is_plain_string(m) || is_primitive_sequence(m)) {
      cnt += 1;
      continue;
    }
    if (is_message_scalar(m) || is_message_fixed_array(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub) {
        return -1;
      }
      int64_t c = count_var_entries(sub, depth + 1);
      if (c < 0) {
        return -1;
      }
      cnt += is_message_scalar(m) ? c : (int64_t)m.array_size_ * c;
      continue;
    }
    if (is_message_sequence(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub || count_var_entries(sub, depth + 1) < 0) {
        return -1;
      }
      cnt += 1;  // one VAR_MSGSEQ entry; element entries live in the blob
      continue;
    }
    // string/wstring sequences, wstring scalars, fixed string arrays,
    // vector<bool>: out of the supported set. Fail loudly at publish rather
    // than silently dropping payload.
    return -1;
  }
  return cnt;
}

// Classification result for one leaf variable member (string / prim seq).
struct VarView {
  const uint8_t * data;   // payload start in the publisher's address space
  uint64_t length;        // payload bytes
  bool arena_ref;         // payload already lives in a node arena
};

inline void view_string(const MessageMember & m, const uint8_t * base, VarView * out)
{
  const auto * s = reinterpret_cast<const std::string *>(base + m.offset_);
  out->data = reinterpret_cast<const uint8_t *>(s->data());
  out->length = s->size();
  // Short strings live in the SSO buffer inside the string object itself and
  // always take the inline path; only heap buffers that the allocation hook
  // routed into the arena test true here.
  out->arena_ref = out->length > 0 && in_node_band(out->data);
}

inline void view_prim_seq(const MessageMember & m, const uint8_t * base, VarView * out)
{
  const auto * rv = reinterpret_cast<const RawVec *>(base + m.offset_);
  out->data = static_cast<const uint8_t *>(rv->begin);
  out->length = (uint64_t)((const uint8_t *)rv->end - (const uint8_t *)rv->begin);
  out->arena_ref = out->length > 0 && in_node_band(out->data);
}

/*
 * Unified measure/flatten context. seg == nullptr selects measure mode: the
 * walker performs no writes and no capacity checks but advances the cursor
 * through exactly the same byte layout, so measure and flatten cannot drift.
 */
struct FlatCtx {
  uint8_t * seg;        // slot payload base, or nullptr (measure mode)
  uint64_t cap;         // capacity (UINT64_MAX in measure mode)
  VarEntry * table;     // var table base, or nullptr (measure mode)
  uint32_t ordinal;     // DFS entry ordinal
  uint64_t cursor;      // next inline-payload byte
  bool force_inline;    // inside a msgseq blob: arena refs forbidden
};

uint64_t flatten_core(
  const MessageMembers * members, const void * ros_message,
  uint8_t * seg, uint64_t cap, bool force_inline, uint32_t depth);

inline bool emit_leaf(FlatCtx & ctx, const VarView & vin)
{
  VarView v = vin;
  if (ctx.force_inline) {
    v.arena_ref = false;
  }

  uint32_t kind;
  uint64_t addr;
  if (v.arena_ref) {
    // Zero-copy: the payload was materialized in the node arena by the
    // allocation hook; record its absolute vaddr, valid in every process
    // that maps the owning node's band.
    kind = VAR_ARENA_REF;
    addr = (uint64_t)(uintptr_t)v.data;
  } else {
    if (ctx.seg) {
      if (ctx.cursor + v.length > ctx.cap) {
        return false;
      }
      if (v.length > 0) {
        memcpy(ctx.seg + ctx.cursor, v.data, v.length);
      }
    }
    kind = VAR_INLINE;
    addr = ctx.cursor;
    ctx.cursor += v.length;
  }

  if (ctx.table) {
    VarEntry & e = ctx.table[ctx.ordinal];
    e.member_index = ctx.ordinal;
    e.kind = kind;
    e.addr = addr;
    e.length = v.length;
  }
  ctx.ordinal++;
  return true;
}

bool walk_flatten(
  const MessageMembers * members, const uint8_t * base,
  FlatCtx & ctx, uint32_t depth)
{
  if (depth > kMaxDepth) {
    return false;
  }
  for (uint32_t i = 0; i < members->member_count_; ++i) {
    const MessageMember & m = members->members_[i];

    if (is_primitive_scalar(m) || is_inline_primitive_array(m)) {
      continue;  // fully covered by the fixed image
    }

    if (is_message_scalar(m)) {
      // Nested struct bytes are inline in the parent's fixed image; only its
      // variable members need entries, at accumulated offsets.
      const MessageMembers * sub = sub_members(m);
      if (!sub || !walk_flatten(sub, base + m.offset_, ctx, depth + 1)) {
        return false;
      }
      continue;
    }

    if (is_message_fixed_array(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub) {
        return false;
      }
      for (uint64_t k = 0; k < m.array_size_; ++k) {
        if (!walk_flatten(sub, base + m.offset_ + k * sub->size_of_, ctx, depth + 1)) {
          return false;
        }
      }
      continue;
    }

    if (is_plain_string(m)) {
      VarView v{};
      view_string(m, base, &v);
      if (!emit_leaf(ctx, v)) {
        return false;
      }
      continue;
    }

    if (is_primitive_sequence(m)) {
      VarView v{};
      view_prim_seq(m, base, &v);
      if (!emit_leaf(ctx, v)) {
        return false;
      }
      continue;
    }

    if (is_message_sequence(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub || !m.size_function || !m.get_const_function) {
        return false;
      }
      const void * seqobj = base + m.offset_;
      const uint64_t elem_count = (uint64_t)m.size_function(seqobj);

      const uint64_t blob = align8(ctx.cursor);
      if (ctx.seg) {
        if (blob + 8 > ctx.cap) {
          return false;
        }
        *reinterpret_cast<uint64_t *>(ctx.seg + blob) = elem_count;
      }
      uint64_t c2 = blob + 8;

      for (uint64_t k = 0; k < elem_count; ++k) {
        c2 = align8(c2);
        if (ctx.seg && c2 + 8 > ctx.cap) {
          return false;
        }
        const void * elem = m.get_const_function(seqobj, (size_t)k);
        const uint64_t img_off = c2 + 8;
        // Elements are flattened with force_inline: a VAR_ARENA_REF inside a
        // blob would escape collect_arena_refs and dangle (see top note).
        const uint64_t esz = flatten_core(
          sub, elem,
          ctx.seg ? ctx.seg + img_off : nullptr,
          ctx.seg ? (img_off <= ctx.cap ? ctx.cap - img_off : 0) : UINT64_MAX,
          true, depth + 1);
        if (esz == 0) {
          return false;
        }
        if (ctx.seg) {
          *reinterpret_cast<uint64_t *>(ctx.seg + c2) = esz;
        }
        c2 = img_off + esz;
      }

      if (ctx.table) {
        VarEntry & e = ctx.table[ctx.ordinal];
        e.member_index = ctx.ordinal;
        e.kind = VAR_MSGSEQ;
        e.addr = blob;
        e.length = c2 - blob;
      }
      ctx.ordinal++;
      ctx.cursor = c2;
      continue;
    }

    return false;  // unsupported member kind
  }
  return true;
}

/*
 * Flatten `ros_message` into `seg` (or measure it when seg == nullptr).
 * Returns total image bytes, 0 on unsupported member / capacity overflow.
 * The image is self-similar: msgseq blob elements are produced by recursing
 * into this same function.
 */
uint64_t flatten_core(
  const MessageMembers * members, const void * ros_message,
  uint8_t * seg, uint64_t cap, bool force_inline, uint32_t depth)
{
  if (!members || !ros_message || depth > kMaxDepth) {
    return 0;
  }
  const int64_t entry_count = count_var_entries(members, depth);
  if (entry_count < 0) {
    return 0;
  }

  const uint64_t fixed_off = table_bytes((uint32_t)entry_count);
  const uint64_t fixed_bytes = members->size_of_;

  FlatCtx ctx;
  ctx.seg = seg;
  ctx.cap = seg ? cap : UINT64_MAX;
  ctx.table = seg ? reinterpret_cast<VarEntry *>(seg + sizeof(SegHeader)) : nullptr;
  ctx.ordinal = 0;
  ctx.cursor = fixed_off + fixed_bytes;
  ctx.force_inline = force_inline;

  if (seg) {
    if (ctx.cursor > cap) {
      return 0;
    }
    // Copy the fixed struct verbatim. Primitive members (including those of
    // nested scalar messages, whose bytes are inline here) are now correct;
    // pointer fields of variable members hold publisher-side values, which
    // restore ignores in favor of the var table.
    memcpy(seg + fixed_off, ros_message, fixed_bytes);
  }

  const auto * base = static_cast<const uint8_t *>(ros_message);
  if (!walk_flatten(members, base, ctx, depth)) {
    return 0;
  }
  if ((int64_t)ctx.ordinal != entry_count) {
    return 0;  // walker/counter drift: refuse rather than corrupt
  }

  if (seg) {
    auto * hdr = reinterpret_cast<SegHeader *>(seg);
    hdr->magic = kSegMagic;
    hdr->var_count = ctx.ordinal;
    // No loanable image unless rmw_publish stamps one in afterwards.
    hdr->loan_off = 0;
    hdr->_pad = 0;
  }
  return ctx.cursor;
}

/* ═══════════════════════════════════════════════════════════════
 * Loanable object image (see the block comment in rose_introspection.hpp)
 *
 * One walker, measure/build unified the same way flatten does: ctx.base ==
 * nullptr means measure. Writes raw bytes only — no constructor runs here and
 * the reader must never destroy the result.
 * ═══════════════════════════════════════════════════════════════ */

// Mutating counterpart of RawVec: the three-pointer std::vector view the
// flatten path already documents as common to libstdc++ and libc++.
struct RawVecW {
  void * begin;
  void * end;
  void * cap;
};

/* libstdc++ std::string is {char* ptr; size_type size; union{size_type cap;
 * char sso[16];}}. We only ever write it for a long, non-arena string; short
 * strings are already inside the struct image. libc++ encodes long/short
 * differently, so loaning is disabled there rather than guessed at. */
#if defined(__GLIBCXX__)
constexpr bool kLoanableStringsSupported = true;
#else
constexpr bool kLoanableStringsSupported = false;
#endif
struct RawStrW {
  char * ptr;
  uint64_t size;
  uint64_t cap;
};

// A string whose characters live inside the string object itself (SSO).
inline bool string_is_sso(const std::string * s)
{
  const char * d = s->data();
  const auto * o = reinterpret_cast<const char *>(s);
  return d >= o && d < o + sizeof(std::string);
}

/*
 * Re-point a copied SSO string at its own buffer.
 *
 * A short std::string is self-referential: its data pointer targets the local
 * buffer inside the string object, so memcpy'ing the struct image leaves the
 * copy pointing at the ORIGINAL's buffer - an address that means nothing in the
 * reading process. The characters travelled with the image; only the pointer
 * needs rebasing.
 *
 * The local-buffer offset is measured from the live source string rather than
 * hardcoded, so it cannot drift from the standard library in use. The data
 * pointer sitting at offset 0 is libstdc++'s layout, which is why loaning is
 * gated on __GLIBCXX__.
 */
inline void loan_rebase_sso(uint8_t * dst_str, const std::string * src_str)
{
  const auto * src_bytes = reinterpret_cast<const char *>(src_str);
  const uint64_t sso_off = (uint64_t)(src_str->data() - src_bytes);
  char * local = reinterpret_cast<char *>(dst_str) + sso_off;
  memcpy(dst_str, &local, sizeof(char *));   // only the pointer field
}

inline uint64_t align_up(uint64_t v, uint64_t a)
{
  return (v + a - 1) & ~(a - 1);
}

struct LoanCtx {
  uint8_t * base;    // region base = absolute arena vaddr, or nullptr (measure)
  uint64_t cap;
  uint64_t cursor;   // next free byte in the region
  bool ok;
};

// Reserve `n` bytes at `align` in the region; returns the offset, or UINT64_MAX.
inline uint64_t loan_reserve(LoanCtx & ctx, uint64_t n, uint64_t align)
{
  const uint64_t off = align_up(ctx.cursor, align);
  if (off + n < off) {          // overflow
    ctx.ok = false;
    return UINT64_MAX;
  }
  if (ctx.base && off + n > ctx.cap) {
    ctx.ok = false;
    return UINT64_MAX;
  }
  ctx.cursor = off + n;
  return off;
}

bool loan_build(
  const MessageMembers * members, const uint8_t * src, uint64_t dst_off,
  LoanCtx & ctx, uint32_t depth);

// Copy a non-arena payload into the region and point `dst` at the copy.
// Returns false on capacity failure.
bool loan_adopt_payload(
  LoanCtx & ctx, const uint8_t * payload, uint64_t length, uint64_t align,
  uint64_t dst_off, bool as_string)
{
  const uint64_t extra = as_string ? 1 : 0;   // keep the NUL for c_str()
  const uint64_t off = loan_reserve(ctx, length + extra, align);
  if (off == UINT64_MAX) {
    return false;
  }
  if (!ctx.base) {
    return true;                              // measure mode
  }
  memcpy(ctx.base + off, payload, length);
  if (as_string) {
    ctx.base[off + length] = '\0';
  }
  uint8_t * dst = ctx.base + dst_off;
  if (as_string) {
    auto * s = reinterpret_cast<RawStrW *>(dst);
    s->ptr = reinterpret_cast<char *>(ctx.base + off);
    s->size = length;
    s->cap = length;
  } else {
    auto * v = reinterpret_cast<RawVecW *>(dst);
    v->begin = ctx.base + off;
    v->end = ctx.base + off + length;
    v->cap = v->end;
  }
  return true;
}

// Point `dst` straight at arena memory the allocation hook already placed
// there: the zero-copy case, no bytes moved.
inline void loan_point_at_arena(
  LoanCtx & ctx, const uint8_t * payload, uint64_t length, uint64_t dst_off,
  bool as_string)
{
  if (!ctx.base) {
    return;
  }
  uint8_t * dst = ctx.base + dst_off;
  auto * p = const_cast<uint8_t *>(payload);
  if (as_string) {
    auto * s = reinterpret_cast<RawStrW *>(dst);
    s->ptr = reinterpret_cast<char *>(p);
    s->size = length;
    s->cap = length;
  } else {
    auto * v = reinterpret_cast<RawVecW *>(dst);
    v->begin = p;
    v->end = p + length;
    v->cap = v->end;
  }
}

inline void loan_write_empty(LoanCtx & ctx, uint64_t dst_off, uint64_t bytes)
{
  if (ctx.base) {
    memset(ctx.base + dst_off, 0, bytes);   // valid empty vector in both ABIs
  }
}

/*
 * Materialize `src` (a live message) as a loanable image. `dst_off` is where
 * this message's struct image goes; the struct bytes are copied verbatim and
 * then every pointer-bearing member is repointed at shared-valid memory.
 */
bool loan_build(
  const MessageMembers * members, const uint8_t * src, uint64_t dst_off,
  LoanCtx & ctx, uint32_t depth)
{
  if (!members || depth > kMaxDepth) {
    return false;
  }
  if (ctx.base) {
    if (dst_off + members->size_of_ > ctx.cap) {
      return false;
    }
    memcpy(ctx.base + dst_off, src, members->size_of_);
  }

  for (uint32_t i = 0; i < members->member_count_; ++i) {
    const MessageMember & m = members->members_[i];

    // Fully contained in the struct image: already copied, nothing points out.
    if (is_primitive_scalar(m) || is_inline_primitive_array(m)) {
      continue;
    }

    if (is_plain_string(m)) {
      const auto * s =
        reinterpret_cast<const std::string *>(src + m.offset_);
      if (!kLoanableStringsSupported) {
        return false;                   // unknown string ABI: not loanable
      }
      if (string_is_sso(s)) {
        // Characters travelled inside the image; rebase the self-pointer.
        if (ctx.base) {
          loan_rebase_sso(ctx.base + dst_off + m.offset_, s);
        }
        continue;
      }
      const auto * d = reinterpret_cast<const uint8_t *>(s->data());
      if (in_node_band(d)) {
        loan_point_at_arena(ctx, d, s->size(), dst_off + m.offset_, true);
      } else if (!loan_adopt_payload(
                   ctx, d, s->size(), 1, dst_off + m.offset_, true)) {
        return false;
      }
      continue;
    }

    if (is_primitive_sequence(m)) {
      const auto * rv = reinterpret_cast<const RawVec *>(src + m.offset_);
      const auto * b = static_cast<const uint8_t *>(rv->begin);
      const uint64_t len =
        (uint64_t)(static_cast<const uint8_t *>(rv->end) - b);
      if (len == 0) {
        loan_write_empty(ctx, dst_off + m.offset_, sizeof(RawVecW));
      } else if (in_node_band(b)) {
        // The zero-copy case (e.g. PointCloud2::data).
        loan_point_at_arena(ctx, b, len, dst_off + m.offset_, false);
      } else if (!loan_adopt_payload(
                   ctx, b, len, 16, dst_off + m.offset_, false)) {
        return false;
      }
      continue;
    }

    if (is_message_scalar(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub ||
          !loan_build(sub, src + m.offset_, dst_off + m.offset_, ctx, depth + 1))
      {
        return false;
      }
      continue;
    }

    if (is_message_fixed_array(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub) {
        return false;
      }
      for (uint64_t k = 0; k < m.array_size_; ++k) {
        const uint64_t d = k * sub->size_of_;
        if (!loan_build(
            sub, src + m.offset_ + d, dst_off + m.offset_ + d, ctx, depth + 1))
        {
          return false;
        }
      }
      continue;
    }

    if (is_message_sequence(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub || sub->size_of_ == 0) {
        return false;
      }
      const auto * rv = reinterpret_cast<const RawVec *>(src + m.offset_);
      const auto * b = static_cast<const uint8_t *>(rv->begin);
      const uint64_t bytes =
        (uint64_t)(static_cast<const uint8_t *>(rv->end) - b);
      if (bytes == 0) {
        loan_write_empty(ctx, dst_off + m.offset_, sizeof(RawVecW));
        continue;
      }
      if (bytes % sub->size_of_ != 0) {
        return false;
      }
      const uint64_t count = bytes / sub->size_of_;
      // A real contiguous element array in the region, so the outer vector is
      // a genuine vector<Element>; each element is then materialized in place.
      const uint64_t arr = loan_reserve(ctx, bytes, 16);
      if (arr == UINT64_MAX) {
        return false;
      }
      for (uint64_t k = 0; k < count; ++k) {
        const uint64_t d = k * sub->size_of_;
        if (!loan_build(sub, b + d, arr + d, ctx, depth + 1)) {
          return false;
        }
      }
      if (ctx.base) {
        auto * v = reinterpret_cast<RawVecW *>(ctx.base + dst_off + m.offset_);
        v->begin = ctx.base + arr;
        v->end = ctx.base + arr + bytes;
        v->cap = v->end;
      }
      continue;
    }

    return false;   // outside the supported set: not loanable
  }
  return true;
}

/*
 * Restore pass 2 (recursive): placement-new an owned EMPTY object over every
 * variable member so no publisher-side pointer clobbered in by the fixed-
 * image copy can survive to a destructor. Message-sequence members are
 * zeroed: an all-zero three-pointer image is a valid empty std::vector for
 * any element type (see ABI note), ready for resize_function in pass 3.
 */
bool scrub_variable_members(
  const MessageMembers * members, uint8_t * out, uint32_t depth)
{
  if (!members || depth > kMaxDepth) {
    return false;
  }
  for (uint32_t i = 0; i < members->member_count_; ++i) {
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
    } else if (is_message_scalar(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub || !scrub_variable_members(sub, out + m.offset_, depth + 1)) {
        return false;
      }
    } else if (is_message_fixed_array(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub) {
        return false;
      }
      for (uint64_t k = 0; k < m.array_size_; ++k) {
        if (!scrub_variable_members(sub, out + m.offset_ + k * sub->size_of_, depth + 1)) {
          return false;
        }
      }
    } else if (is_message_sequence(m)) {
      memset(out + m.offset_, 0, sizeof(RawVec));  // valid empty vector
    }
    // Fixed members: the image copy is already correct.
    // Unsupported members never reach here: flatten refuses the whole type.
  }
  return true;
}

bool restore_core(
  const MessageMembers * members, const uint8_t * seg_base,
  void * ros_message_out, EnsureMappedFn ensure_mapped, void * ensure_user,
  uint32_t depth);

/*
 * Restore pass 3 (recursive): walk the same DFS as flatten, consuming var
 * entries in ordinal order and filling the (now valid, owned, empty)
 * variable members.
 */
bool walk_restore(
  const MessageMembers * members, const uint8_t * seg_base,
  const VarEntry * table, uint32_t var_count, uint32_t & idx,
  uint8_t * obj, EnsureMappedFn ensure_mapped, void * ensure_user,
  uint32_t depth)
{
  if (depth > kMaxDepth) {
    return false;
  }
  for (uint32_t i = 0; i < members->member_count_; ++i) {
    const MessageMember & m = members->members_[i];

    if (is_primitive_scalar(m) || is_inline_primitive_array(m)) {
      continue;
    }

    if (is_message_scalar(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub || !walk_restore(sub, seg_base, table, var_count, idx,
                                obj + m.offset_, ensure_mapped, ensure_user,
                                depth + 1))
      {
        return false;
      }
      continue;
    }

    if (is_message_fixed_array(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub) {
        return false;
      }
      for (uint64_t k = 0; k < m.array_size_; ++k) {
        if (!walk_restore(sub, seg_base, table, var_count, idx,
                          obj + m.offset_ + k * sub->size_of_,
                          ensure_mapped, ensure_user, depth + 1))
        {
          return false;
        }
      }
      continue;
    }

    // Leaf variable member: consume the next entry, in DFS order.
    if (idx >= var_count) {
      return false;
    }
    const VarEntry & e = table[idx];
    if (e.member_index != idx) {
      return false;  // ordinal drift between builds
    }
    idx++;

    if (is_message_sequence(m)) {
      if (e.kind != VAR_MSGSEQ) {
        return false;
      }
      const MessageMembers * sub = sub_members(m);
      if (!sub || !m.resize_function || !m.get_function) {
        return false;
      }
      const uint64_t blob_end = e.addr + e.length;
      if (e.length < 8) {
        return false;
      }
      const uint64_t elem_count =
        *reinterpret_cast<const uint64_t *>(seg_base + e.addr);

      void * seqobj = obj + m.offset_;
      m.resize_function(seqobj, (size_t)elem_count);  // default-constructs elements

      uint64_t off = e.addr + 8;
      for (uint64_t k = 0; k < elem_count; ++k) {
        off = align8(off);
        if (off + 8 > blob_end) {
          return false;
        }
        const uint64_t esz = *reinterpret_cast<const uint64_t *>(seg_base + off);
        const uint64_t img = off + 8;
        if (esz == 0 || img + esz > blob_end) {
          return false;
        }
        void * elem = m.get_function(seqobj, (size_t)k);
        if (!elem || !restore_core(sub, seg_base + img, elem,
                                   ensure_mapped, ensure_user, depth + 1))
        {
          return false;
        }
        off = img + esz;
      }
      continue;
    }

    // string / primitive sequence: resolve payload source.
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
      auto * s = reinterpret_cast<std::string *>(obj + m.offset_);
      if (src) {
        s->assign(reinterpret_cast<const char *>(src), e.length);
      }
      continue;
    }

    if (is_primitive_sequence(m)) {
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
            auto * vec = reinterpret_cast<std::vector<uint8_t> *>(obj + m.offset_);
            vec->resize(count);
            memcpy(vec->data(), src, e.length);
            break;
          }
          case 2: {
            auto * vec = reinterpret_cast<std::vector<uint16_t> *>(obj + m.offset_);
            vec->resize(count);
            memcpy(vec->data(), src, e.length);
            break;
          }
          case 4: {
            auto * vec = reinterpret_cast<std::vector<uint32_t> *>(obj + m.offset_);
            vec->resize(count);
            memcpy(vec->data(), src, e.length);
            break;
          }
          case 8: {
            auto * vec = reinterpret_cast<std::vector<uint64_t> *>(obj + m.offset_);
            vec->resize(count);
            memcpy(vec->data(), src, e.length);
            break;
          }
          case 16: {
            auto * vec =
              reinterpret_cast<std::vector<long double> *>(obj + m.offset_);
            vec->resize(count);
            memcpy(vec->data(), src, e.length);
            break;
          }
          default:
            return false;
        }
      }
      continue;
    }

    return false;  // entry for a member kind flatten cannot emit: drift
  }
  return true;
}

/*
 * Rebuild one owned message from one flattened image (top level or msgseq
 * element; the format is self-similar).
 *
 * The output storage is expected to hold a default-constructed message (rcl
 * hands us one at top level; resize_function default-constructs sequence
 * elements). Pass 1 copies the fixed image (primitives become correct;
 * variable members now hold foreign garbage), pass 2 scrubs every variable
 * member back to a valid owned empty object, pass 3 fills from the var table.
 */
bool restore_core(
  const MessageMembers * members, const uint8_t * seg_base,
  void * ros_message_out, EnsureMappedFn ensure_mapped, void * ensure_user,
  uint32_t depth)
{
  if (!members || !seg_base || !ros_message_out || depth > kMaxDepth) {
    return false;
  }

  const int64_t entry_count = count_var_entries(members, depth);
  if (entry_count < 0) {
    return false;
  }

  const auto * hdr = reinterpret_cast<const SegHeader *>(seg_base);
  if (hdr->magic != kSegMagic || (int64_t)hdr->var_count != entry_count) {
    return false;
  }

  const uint64_t fixed_off = table_bytes((uint32_t)entry_count);
  const auto * table =
    reinterpret_cast<const VarEntry *>(seg_base + sizeof(SegHeader));

  auto * out = static_cast<uint8_t *>(ros_message_out);

  memcpy(out, seg_base + fixed_off, members->size_of_);          // pass 1

  if (!scrub_variable_members(members, out, depth)) {            // pass 2
    return false;
  }

  uint32_t idx = 0;                                              // pass 3
  if (!walk_restore(members, seg_base, table, hdr->var_count, idx,
                    out, ensure_mapped, ensure_user, depth))
  {
    return false;
  }
  return idx == hdr->var_count;
}

/*
 * Deep-copy a live message image into caller-owned storage: the owned-take path
 * for a slot that carries ONLY a loanable image, which has no wire format to
 * rebuild from - just a C++ object whose internals point into the publisher's
 * arena.
 *
 * Same three passes as restore_core (raw bytes, scrub the pointer-bearing
 * members so the destination owns nothing of the source's, then fill each one),
 * differing only in where the payload comes from. Every pointer read out of the
 * source is in the publisher's band, so ensure_mapped must make it readable
 * first, exactly as on the VAR_ARENA_REF path.
 */
bool copy_image_core(
  const MessageMembers * members, const uint8_t * src, void * dst_msg,
  EnsureMappedFn ensure_mapped, void * ensure_user, uint32_t depth)
{
  if (!members || !src || !dst_msg || depth > kMaxDepth) {
    return false;
  }
  auto * out = static_cast<uint8_t *>(dst_msg);

  memcpy(out, src, members->size_of_);                       // pass 1
  if (!scrub_variable_members(members, out, depth)) {         // pass 2
    return false;
  }

  for (uint32_t i = 0; i < members->member_count_; ++i) {     // pass 3
    const MessageMember & m = members->members_[i];

    if (is_primitive_scalar(m) || is_inline_primitive_array(m)) {
      continue;   // carried by the pass-1 memcpy, nothing points outward
    }

    if (is_message_scalar(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub || !copy_image_core(sub, src + m.offset_, out + m.offset_,
                                   ensure_mapped, ensure_user, depth + 1))
      {
        return false;
      }
      continue;
    }

    if (is_message_fixed_array(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub) {
        return false;
      }
      for (uint64_t k = 0; k < m.array_size_; ++k) {
        const uint64_t off = m.offset_ + k * sub->size_of_;
        if (!copy_image_core(sub, src + off, out + off,
                             ensure_mapped, ensure_user, depth + 1))
        {
          return false;
        }
      }
      continue;
    }

    if (is_message_sequence(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub || !m.resize_function || !m.get_function || !m.size_function) {
        return false;
      }
      // The source sequence's element storage is in the publisher's band.
      const auto * sv = reinterpret_cast<const RawVecW *>(src + m.offset_);
      const auto * sbeg = static_cast<const uint8_t *>(sv->begin);
      const auto * send = static_cast<const uint8_t *>(sv->end);
      if (send < sbeg) {
        return false;
      }
      const uint64_t bytes = (uint64_t)(send - sbeg);
      if (bytes && (!ensure_mapped ||
                    !ensure_mapped((uint64_t)(uintptr_t)sbeg, bytes, ensure_user)))
      {
        return false;
      }
      const size_t count = sub->size_of_ ? (size_t)(bytes / sub->size_of_) : 0;

      void * dseq = out + m.offset_;
      m.resize_function(dseq, count);
      for (size_t k = 0; k < count; ++k) {
        void * delem = m.get_function(dseq, k);
        if (!delem || !copy_image_core(sub, sbeg + k * sub->size_of_, delem,
                                       ensure_mapped, ensure_user, depth + 1))
        {
          return false;
        }
      }
      continue;
    }

    if (is_plain_string(m)) {
      const auto * ss = reinterpret_cast<const RawStrW *>(src + m.offset_);
      const char * p = ss->ptr;
      const uint64_t len = (uint64_t)ss->size;
      // A short string lives inside the struct image, which pass 1 already
      // carried, so its characters are local; a long one points into the band.
      if (len && p) {
        const auto * sobj = reinterpret_cast<const std::string *>(src + m.offset_);
        if (!string_is_sso(sobj)) {
          if (!ensure_mapped ||
              !ensure_mapped((uint64_t)(uintptr_t)p, len, ensure_user))
          {
            return false;
          }
        }
        reinterpret_cast<std::string *>(out + m.offset_)->assign(p, (size_t)len);
      }
      continue;
    }

    if (is_primitive_sequence(m)) {
      const uint64_t esz = primitive_elem_size(m.type_id_);
      if (esz == 0) {
        return false;
      }
      const auto * sv = reinterpret_cast<const RawVecW *>(src + m.offset_);
      const auto * sbeg = static_cast<const uint8_t *>(sv->begin);
      const auto * send = static_cast<const uint8_t *>(sv->end);
      if (send < sbeg) {
        return false;
      }
      const uint64_t bytes = (uint64_t)(send - sbeg);
      if (!bytes) {
        continue;
      }
      if (!ensure_mapped ||
          !ensure_mapped((uint64_t)(uintptr_t)sbeg, bytes, ensure_user))
      {
        return false;
      }
      if (bytes % esz != 0) {
        return false;
      }
      const uint64_t count = bytes / esz;
      // Same reinterpret-by-element-size trick restore uses: every
      // std::vector<T> of an equally sized trivially copyable T has one layout,
      // and memcpy imposes no alignment requirement on the source.
      switch (esz) {
        case 1: { auto * v = reinterpret_cast<std::vector<uint8_t> *>(out + m.offset_);
                  v->resize(count); memcpy(v->data(), sbeg, bytes); break; }
        case 2: { auto * v = reinterpret_cast<std::vector<uint16_t> *>(out + m.offset_);
                  v->resize(count); memcpy(v->data(), sbeg, bytes); break; }
        case 4: { auto * v = reinterpret_cast<std::vector<uint32_t> *>(out + m.offset_);
                  v->resize(count); memcpy(v->data(), sbeg, bytes); break; }
        case 8: { auto * v = reinterpret_cast<std::vector<uint64_t> *>(out + m.offset_);
                  v->resize(count); memcpy(v->data(), sbeg, bytes); break; }
        case 16: { auto * v = reinterpret_cast<std::vector<long double> *>(out + m.offset_);
                  v->resize(count); memcpy(v->data(), sbeg, bytes); break; }
        default: return false;
      }
      continue;
    }

    return false;   // unsupported member kind
  }
  return true;
}

/*
 * Visit the outward pointers a live message image holds.
 *
 * A flattened image carries this in its VarEntry table, read by publish (which
 * slots to lifetime-pin) and by loaned take (which bands to map before the
 * reader dereferences them). A loanable-only slot has no table, so both read the
 * same facts off the object.
 *
 * By default only pointers inside a node band are reported: a short string keeps
 * its characters in the struct and a non-arena payload is ordinary libc memory,
 * so neither is a slot. With include_foreign, pointers outside every band are
 * reported too - what publish_loaned needs in order to refuse a payload that
 * escaped its slot.
 */
bool walk_image_refs(
  const MessageMembers * members, const uint8_t * img,
  ImageRefFn cb, void * user, uint32_t depth, bool include_foreign = false)
{
  if (!members || !img || depth > kMaxDepth) {
    return false;
  }
  for (uint32_t i = 0; i < members->member_count_; ++i) {
    const MessageMember & m = members->members_[i];

    if (is_primitive_scalar(m) || is_inline_primitive_array(m)) {
      continue;
    }

    if (is_message_scalar(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub || !walk_image_refs(sub, img + m.offset_, cb, user, depth + 1,
                                   include_foreign)) {
        return false;
      }
      continue;
    }

    if (is_message_fixed_array(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub) {
        return false;
      }
      for (uint64_t k = 0; k < m.array_size_; ++k) {
        if (!walk_image_refs(sub, img + m.offset_ + k * sub->size_of_,
                             cb, user, depth + 1, include_foreign))
        {
          return false;
        }
      }
      continue;
    }

    if (is_message_sequence(m) || is_primitive_sequence(m)) {
      const auto * v = reinterpret_cast<const RawVecW *>(img + m.offset_);
      const auto * beg = static_cast<const uint8_t *>(v->begin);
      const auto * end = static_cast<const uint8_t *>(v->end);
      if (!beg || end < beg) {
        continue;
      }
      const uint64_t bytes = (uint64_t)(end - beg);
      if (bytes && (include_foreign || in_node_band(beg)) &&
          !cb((uint64_t)(uintptr_t)beg, bytes, user))
      {
        return false;
      }
      if (is_message_sequence(m)) {
        // Element storage is one allocation; each element may hold more.
        const MessageMembers * sub = sub_members(m);
        if (!sub || !sub->size_of_) {
          return false;
        }
        const uint64_t count = bytes / sub->size_of_;
        for (uint64_t k = 0; k < count; ++k) {
          if (!walk_image_refs(sub, beg + k * sub->size_of_,
                               cb, user, depth + 1, include_foreign))
          {
            return false;
          }
        }
      }
      continue;
    }

    if (is_plain_string(m)) {
      const auto * sobj = reinterpret_cast<const std::string *>(img + m.offset_);
      if (string_is_sso(sobj)) {
        continue;             // characters travel inside the struct image
      }
      const auto * ss = reinterpret_cast<const RawStrW *>(img + m.offset_);
      if (ss->size && ss->ptr && (include_foreign || in_node_band(ss->ptr)) &&
          !cb((uint64_t)(uintptr_t)ss->ptr, (uint64_t)ss->size, user))
      {
        return false;
      }
      continue;
    }

    return false;
  }
  return true;
}

struct RefCollect {
  uint64_t * out;
  uint32_t max;
  uint32_t n;
};

bool ref_collect_cb(uint64_t vaddr, uint64_t length, void * user)
{
  (void)length;
  auto * c = static_cast<RefCollect *>(user);
  for (uint32_t i = 0; i < c->n && i < c->max; ++i) {
    if (c->out[i] == vaddr) {
      return true;      // one payload backing several members counts once
    }
  }
  if (c->n < c->max) {
    c->out[c->n] = vaddr;
  }
  c->n++;               // keep counting past max so the caller can reject
  return true;
}

struct RefMap {
  EnsureMappedFn fn;
  void * user;
};

bool ref_map_cb(uint64_t vaddr, uint64_t length, void * user)
{
  auto * m = static_cast<RefMap *>(user);
  return m->fn && m->fn(vaddr, length, m->user);
}

}  // namespace

uint32_t
collect_image_refs(
  const MessageMembers * members, const uint8_t * img,
  uint64_t * out, uint32_t max)
{
  if (!members || !img || !out) {
    return UINT32_MAX;
  }
  RefCollect c{out, max, 0};
  if (!walk_image_refs(members, img, ref_collect_cb, &c, 0)) {
    return UINT32_MAX;
  }
  return c.n;
}

uint32_t
collect_image_ptrs(
  const MessageMembers * members, const uint8_t * img,
  uint64_t * out, uint32_t max)
{
  if (!members || !img || !out) {
    return UINT32_MAX;
  }
  RefCollect c{out, max, 0};
  if (!walk_image_refs(members, img, ref_collect_cb, &c, 0, true)) {
    return UINT32_MAX;
  }
  return c.n;
}

bool
map_image_refs_live(
  const MessageMembers * members, const uint8_t * img,
  EnsureMappedFn ensure_mapped, void * ensure_user)
{
  if (!members || !img || !ensure_mapped) {
    return false;
  }
  RefMap m{ensure_mapped, ensure_user};
  return walk_image_refs(members, img, ref_map_cb, &m, 0);
}

bool
copy_loanable_message(
  const MessageMembers * members, const uint8_t * seg_base,
  void * ros_message_out, EnsureMappedFn ensure_mapped, void * ensure_user)
{
  const uint32_t loan_off = loanable_offset(seg_base);
  if (!members || !seg_base || !ros_message_out || loan_off == 0) {
    return false;
  }
  return copy_image_core(members, seg_base + loan_off, ros_message_out,
                         ensure_mapped, ensure_user, 0);
}

void
write_loanable_only_header(uint8_t * seg_base, uint32_t loan_off)
{
  auto * hdr = reinterpret_cast<SegHeader *>(seg_base);
  hdr->magic = kSegMagic;
  hdr->var_count = 0;      // no VarEntry table: there is no flattened image
  hdr->loan_off = loan_off;
  hdr->_pad = 0;
}

uint64_t
payload_member_offset(const MessageMembers * members)
{
  if (!members || !members->members_) {
    return 0;
  }
  /* The payload is the fixed-size array member -- the one a device would be told to
   * fill. Picked by largest array_size_ rather than by position, because a type may
   * carry small fixed arrays (a covariance matrix, a 4-element quaternion) that are
   * not the payload. Returns 0 when there is no such member, which callers read as
   * "nothing to align". */
  uint64_t best_off = 0, best_len = 0;
  for (uint32_t i = 0; i < members->member_count_; ++i) {
    const auto & m = members->members_[i];
    if (!m.is_array_ || m.array_size_ == 0 || m.is_upper_bound_) {
      continue;
    }
    if (m.array_size_ > best_len) {
      best_len = m.array_size_;
      best_off = m.offset_;
    }
  }
  return best_off;
}

namespace
{
/* Every member shape the reference walker and the copier can follow. Anything else --
 * a wstring, a vector<bool> (whose bits are not addressable bytes) -- has no pointer
 * the subscriber could be handed, so it cannot travel in a loanable slot. */
bool carveable_shape(const MessageMembers * members, uint32_t depth)
{
  if (!members || !members->members_ || depth > kMaxDepth) {
    return false;
  }
  for (uint32_t i = 0; i < members->member_count_; ++i) {
    const auto & m = members->members_[i];
    if (is_primitive_scalar(m) || is_inline_primitive_array(m) ||
        is_plain_string(m) || is_primitive_sequence(m))
    {
      continue;
    }
    if (is_message_scalar(m) || is_message_fixed_array(m) || is_message_sequence(m)) {
      const MessageMembers * sub = sub_members(m);
      if (!sub || !carveable_shape(sub, depth + 1)) {
        return false;
      }
      continue;
    }
    return false;
  }
  return true;
}
}  // namespace

bool
loanable_with_carve(const MessageMembers * members)
{
  return carveable_shape(members, 0);
}

const uint8_t *
live_payload_span(const MessageMembers * members, const uint8_t * img, uint64_t * len_out)
{
  /* The largest live primitive sequence in the object -- the vector a device would be
   * told to fill. Chosen by byte length rather than by declaration order for the same
   * reason payload_member_offset() picks the largest fixed array: a type may carry
   * small vectors beside the payload (PointCloud2's `fields`, an Image's future
   * metadata) and the payload is the big one.
   *
   * Read from the LIVE object, not the type: an unbounded member has no size until the
   * application has resized it, so this is only meaningful after the message is filled.
   * That is the ordering difference from the fixed-array shape, where the window exists
   * the moment the slot is borrowed. */
  if (!members || !members->members_ || !len_out) {
    return nullptr;
  }
  const uint8_t * best = nullptr;
  uint64_t best_len = 0;
  for (uint32_t i = 0; i < members->member_count_; ++i) {
    const auto & m = members->members_[i];
    if (!is_primitive_sequence(m)) {
      continue;
    }
    const auto * v = reinterpret_cast<const RawVecW *>(img + m.offset_);
    const auto * beg = static_cast<const uint8_t *>(v->begin);
    const auto * end = static_cast<const uint8_t *>(v->end);
    if (!beg || end < beg) {
      continue;
    }
    const uint64_t bytes = (uint64_t)(end - beg);
    if (bytes > best_len) {
      best_len = bytes;
      best = beg;
    }
  }
  *len_out = best_len;
  return best_len ? best : nullptr;
}

bool
loanable_in_place(const MessageMembers * members)
{
  if (!members || !members->members_) {
    return false;
  }
  for (uint32_t i = 0; i < members->member_count_; ++i) {
    const auto & m = members->members_[i];
    // Nested messages would need their own members walked, and a nested type can
    // itself carry a vector. Out of scope rather than half-supported.
    if (m.type_id_ == fields::ROS_TYPE_MESSAGE) {
      return false;
    }
    // Strings and wstrings own heap storage exactly as a vector does.
    if (m.type_id_ == fields::ROS_TYPE_STRING ||
        m.type_id_ == fields::ROS_TYPE_WSTRING) {
      return false;
    }
    // Sequences: unbounded (array_size_ == 0) or bounded (is_upper_bound_). A
    // fixed-size array is is_array_ with a real array_size_ and no upper bound --
    // the one shape a publisher-side loan exists for.
    if (m.is_array_ && (m.array_size_ == 0 || m.is_upper_bound_)) {
      return false;
    }
  }
  return true;
}

uint64_t
measure_flatten_size(const MessageMembers * members, const void * ros_message)
{
  return flatten_core(members, ros_message, nullptr, UINT64_MAX, false, 0);
}

uint64_t
measure_loanable_size(const MessageMembers * members, const void * ros_message)
{
  if (!members || !ros_message) {
    return 0;
  }
  LoanCtx ctx{nullptr, UINT64_MAX, (uint64_t)members->size_of_, true};
  if (!loan_build(
      members, static_cast<const uint8_t *>(ros_message), 0, ctx, 0) || !ctx.ok)
  {
    return 0;
  }
  return ctx.cursor;
}

uint64_t
build_loanable(
  const MessageMembers * members,
  const void * ros_message,
  uint8_t * img_base,
  uint64_t capacity)
{
  if (!members || !ros_message || !img_base) {
    return 0;
  }
  if (capacity < members->size_of_) {
    return 0;
  }
  LoanCtx ctx{img_base, capacity, (uint64_t)members->size_of_, true};
  if (!loan_build(
      members, static_cast<const uint8_t *>(ros_message), 0, ctx, 0) || !ctx.ok)
  {
    return 0;
  }
  return ctx.cursor;
}

uint64_t
flatten_message(
  const MessageMembers * members,
  const void * ros_message,
  uint8_t * seg_base,
  uint64_t seg_capacity)
{
  if (!seg_base) {
    return 0;
  }
  return flatten_core(members, ros_message, seg_base, seg_capacity, false, 0);
}

void
set_loanable_offset(uint8_t * seg_base, uint32_t offset)
{
  if (seg_base) {
    reinterpret_cast<SegHeader *>(seg_base)->loan_off = offset;
  }
}

uint32_t
loanable_offset(const uint8_t * seg_base)
{
  if (!seg_base) {
    return 0;
  }
  const auto * hdr = reinterpret_cast<const SegHeader *>(seg_base);
  return hdr->magic == kSegMagic ? hdr->loan_off : 0;
}

bool
map_image_refs(
  const MessageMembers * members,
  const uint8_t * seg_base,
  EnsureMappedFn ensure_mapped,
  void * ensure_user)
{
  if (!members || !seg_base) {
    return false;
  }
  const int64_t entry_count = count_var_entries(members, 0);
  const auto * hdr = reinterpret_cast<const SegHeader *>(seg_base);
  if (entry_count < 0 || hdr->magic != kSegMagic ||
      (int64_t)hdr->var_count != entry_count)
  {
    return false;
  }
  const auto * table =
    reinterpret_cast<const VarEntry *>(seg_base + sizeof(SegHeader));
  for (uint32_t v = 0; v < hdr->var_count; ++v) {
    if (table[v].kind != VAR_ARENA_REF || table[v].length == 0) {
      continue;
    }
    if (!ensure_mapped ||
        !ensure_mapped(table[v].addr, table[v].length, ensure_user))
    {
      return false;
    }
  }
  return true;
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
  const int64_t entry_count = count_var_entries(members, 0);
  const auto * hdr = reinterpret_cast<const SegHeader *>(seg_base);
  if (entry_count < 0 || hdr->magic != kSegMagic ||
      (int64_t)hdr->var_count != entry_count)
  {
    return UINT32_MAX;
  }
  const auto * table =
    reinterpret_cast<const VarEntry *>(seg_base + sizeof(SegHeader));

  // Only the top-level table can carry arena refs: msgseq blobs are flattened
  // with force_inline precisely so that this scan is complete.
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
  (void)msg_size;
  return restore_core(
    members, seg_base, ros_message_out, ensure_mapped, ensure_user, 0);
}

}  // namespace rose