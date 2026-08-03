// SPDX-License-Identifier: Apache-2.0
#include <sys/ioctl.h>

#include <algorithm>
#include <cstdlib>
#include <cstring>

#include "rmw/error_handling.h"
#include "rmw/rmw.h"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_types.hpp"
#include "rmw_rose_cpp/rose_introspection.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"
#include "rmw_rose_cpp/rose_delegate.hpp"

/* Provided by librose_heaphook.so when preloaded: the node band this process
 * draws arena allocations from. Weak, so rmw runs without the hook. */
extern "C" int rose_heaphook_arena_node(void) __attribute__((weak));

extern "C"
{

/*
 * Node-arena publish path.
 *
 * The message's large payloads (vectors, long strings) were already placed in
 * this node's arena by the allocation hook when the application constructed
 * the message, so they are never copied here. Publish only materializes a
 * small "message master" slot:
 *
 *   1. measure   exact flatten size (header + fixed image + inline payloads;
 *                arena-resident payloads contribute nothing)
 *   2. alloc     one slot for the master via ROSE_ALLOC_SLOT_P2
 *   3. flatten   fixed image + var table into the slot; arena payloads are
 *                recorded as absolute-vaddr references (VAR_ARENA_REF)
 *   4. publish   ROSE_PUBLISH_P2 registers the slot in the topic-global table
 *                and wakes subscriber eventfds
 *   5. release   folded into step 4 via ROSE_P2_PUB_RELEASE; the slot survives
 *                as long as unreceiving subscribers remain (deferred-reclaim
 *                lifetime), then is reclaimed
 *
 * The slot's absolute payload address is arena_node_base + payload_off. One
 * arena band serves the whole process (see arena_node below): a process may
 * host many rmw nodes, but a published message and every payload it references
 * must sit in a single band for the kernel to pin them.
 */
rmw_ret_t
rmw_publish(
  const rmw_publisher_t * publisher,
  const void * ros_message,
  rmw_publisher_allocation_t * allocation)
{
  (void)allocation;
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(ros_message, RMW_RET_INVALID_ARGUMENT);

  if (publisher->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().publish(publisher, ros_message, allocation);
  }

  auto info = static_cast<RosePublisherInfo *>(publisher->data);
  if (!info || !info->ctx) {
    RMW_SET_ERROR_MSG("publisher not initialized");
    return RMW_RET_ERROR;
  }
  const int fd = info->ctx->rose_fd;

  /* The master slot must live in the same band as the payloads it references:
   * ROSE_PUBLISH_P2 rejects a reference pointing outside the publishing node's
   * band. With the hook preloaded that band is process-wide and generally
   * belongs to some other node of this process (containers host many nodes),
   * so follow the hook rather than this publisher's own node. Without the hook
   * there are no arena references and our own node is the right choice. */
  int arena_node = info->node_id;
  if (rose_heaphook_arena_node) {
    const int hooked = rose_heaphook_arena_node();
    if (hooked >= 0) {
      arena_node = hooked;
    }
  }

  // 1) exact size of the master slot
  const uint64_t flat_need =
    rose::measure_flatten_size(info->members, ros_message);
  if (flat_need == 0) {
    RMW_SET_ERROR_MSG(
      "message type contains members outside the supported set "
      "(nested message / string sequence / wstring / bool sequence)");
    return RMW_RET_ERROR;
  }

  /* Plus a loanable object image, appended so subscribers can borrow the
   * message instead of rebuilding it (rmw_take_loaned_message). It costs only
   * the struct image and copies of the payloads that are NOT arena-resident —
   * for a 3 MB PointCloud2 that is a few hundred bytes, because the data
   * vector is referenced, not copied. A type that cannot be represented this
   * way measures 0 and is simply published without the region; take_loaned
   * then falls back to a copy. */
  const uint64_t loan_align = 16;
  const uint64_t loan_need =
    rose::measure_loanable_size(info->members, ros_message);

  /* One image, not two.
   *
   * Both used to be written every publish: the flattened wire image at offset 0
   * and the loanable object image after it. For a payload the hook could not
   * intercept — a fixed-size uint8[N] lives inline in the struct, so there is no
   * malloc to route into the arena — that meant the same megabyte copied twice
   * into a slot twice as large. The slot size is what hurt: publish walked the
   * arena twice as fast, so every page had to be faulted in. Profiled at 130.8
   * faults per message against 2.6 for the variable-size case (61.5 ms against
   * 8.5 ms of fault time), and that difference was the entire end-to-end gap —
   * kernel ioctl time was identical at 11.8 ms against 11.6 ms.
   *
   * So when the type is loanable, emit only the loanable image: it is a real C++
   * object, and an owned reader deep-copies out of it (rose::copy_loanable_message)
   * instead of rebuilding from a wire format. The loanable image goes at
   * loan_at, still leaving room for the flattened one, because build_loanable
   * can fail at write time and the fallback needs somewhere to go — but only
   * one of the two is ever written, so the slot is sized by the larger, not the
   * sum. */
  const uint64_t loan_at = (sizeof(uint64_t) * 2 + loan_align - 1) & ~(loan_align - 1);
  const bool want_single = [] {
      const char * e = std::getenv("ROSE_SINGLE_IMAGE");
      return !(e && e[0] == '0');
    }();
  const uint64_t need = !loan_need ? flat_need
    : (want_single ? std::max(flat_need, loan_at + loan_need)
                   : ((flat_need + loan_align - 1) & ~(loan_align - 1)) + loan_need);

  // 2) reserve the master slot in this node's arena
  struct rose_p2_alloc a;
  memset(&a, 0, sizeof(a));
  a.size = need;
  a.node_id = (uint32_t)arena_node;

  if (ioctl(fd, ROSE_ALLOC_SLOT_P2, &a) < 0) {
    RMW_SET_ERROR_MSG("ROSE_ALLOC_SLOT_P2 failed");
    return RMW_RET_ERROR;
  }
  uint8_t * payload = reinterpret_cast<uint8_t *>(
    (uintptr_t)(ROSE_NODE_BASE_VADDR(arena_node) + a.payload_off));

  // helper: give the slot back on any failure below
  auto release_slot = [&]() {
      struct rose_p2_free fr;
      memset(&fr, 0, sizeof(fr));
      fr.payload_off = a.payload_off;
      fr.node_id = (uint32_t)arena_node;
      ioctl(fd, ROSE_FREE_SLOT, &fr);
    };

  /* 3) write exactly one image.
   *
   * Preferred: the loanable object image alone, with a header that says the slot
   * has no VarEntry table. Its internal pointers have to be absolute arena
   * vaddrs, which is why it is built in the slot rather than in scratch memory.
   *
   * Fallback: build_loanable can still fail at write time even when measure
   * said the type was representable, and a type that is not loanable at all
   * measures 0. Either way the flattened image is written instead and readers
   * take the restore path exactly as before. */
  /* Selectable so the two shapes can be compared in one session. Emitting one
   * image halves the bytes written and the slot size, which should halve the
   * page faults too — but a single measurement of the fixed-size 1 MB case came
   * out worse (962 us against 877, 326 faults per message against 131), and the
   * run-to-run spread there is wide enough (sd 371 us) that one sample cannot
   * settle it. ROSE_SINGLE_IMAGE=0 restores the both-images behaviour.
   *
   * Default on: for every type where the hook does intercept the payload — which
   * is every real ROS 2 sensor message — the loanable image is a few hundred
   * bytes and writing one instead of two is unambiguously less work. */
  static const bool single_image = [] {
      const char * e = std::getenv("ROSE_SINGLE_IMAGE");
      return !(e && e[0] == '0');
    }();

  uint64_t total = 0;
  uint64_t loan_off = 0;
  if (loan_need && single_image) {
    const uint64_t built = rose::build_loanable(
      info->members, ros_message, payload + loan_at, loan_need);
    if (built) {
      rose::write_loanable_only_header(payload, (uint32_t)loan_at);
      total = loan_at + built;
      loan_off = loan_at;
    }
  }
  if (total == 0) {
    const uint64_t written =
      rose::flatten_message(info->members, ros_message, payload, flat_need);
    if (written == 0) {
      release_slot();
      RMW_SET_ERROR_MSG("flatten failed");
      return RMW_RET_ERROR;
    }
    total = written;
    /* Both-images mode: append the loanable region after the flattened one, as
     * before, so take_loaned still has an object to hand out. */
    if (loan_need && !single_image) {
      const uint64_t at = (written + loan_align - 1) & ~(loan_align - 1);
      if (at + loan_need <= need) {
        const uint64_t built = rose::build_loanable(
          info->members, ros_message, payload + at, loan_need);
        if (built) {
          rose::set_loanable_offset(payload, (uint32_t)at);
          total = at + built;
          loan_off = at;
        }
      }
    }
  }

  // 4) register the slot with the topic and wake subscribers. The kernel
  // lifetime-pins every referenced arena payload alongside the message slot,
  // so the publisher may free its message immediately after this returns.
  struct rose_p2_publish pm;
  memset(&pm, 0, sizeof(pm));
  pm.slot_id = a.slot_id;
  pm.topic_id = (uint32_t)info->topic.topic_id;
  pm.msg_size = total;
  pm.node_id = (uint32_t)arena_node;
  // Collected into a local array rather than straight into pm.ref_vaddrs: the
  // ABI field is __u64 (unsigned long long) while introspection deals in
  // uint64_t (unsigned long here). Same width, but distinct types, so a cast
  // would be a strict-aliasing violation for no gain — this copies 64 bytes.
  static_assert(sizeof(uint64_t) == sizeof(pm.ref_vaddrs[0]),
                "arena ref width must match the publish ABI");
  uint64_t refs[ROSE_P2_MAX_REFS];
  /* Which image was emitted decides where the payload pointers are read from.
   * collect_arena_refs walks the flattened VarEntry table; a loanable-only slot
   * has no table, so the same facts come off the live object instead. */
  const uint32_t nrefs = (loan_off != 0 && single_image)
    ? rose::collect_image_refs(
        info->members, payload + loan_off, refs, ROSE_P2_MAX_REFS)
    : rose::collect_arena_refs(
        info->members, payload, refs, ROSE_P2_MAX_REFS);
  for (uint32_t r = 0; r < nrefs && r < ROSE_P2_MAX_REFS; ++r) {
    pm.ref_vaddrs[r] = refs[r];
  }
  if (nrefs == UINT32_MAX || nrefs > ROSE_P2_MAX_REFS) {
    release_slot();
    RMW_SET_ERROR_MSG("message references more arena payloads than the "
                      "publish ABI can lifetime-pin");
    return RMW_RET_ERROR;
  }

  pm.ref_count = nrefs;
  /* 5) hand our ownership to the kernel — in the same syscall.
   *
   * This used to be a separate ROSE_FREE_SLOT right after the publish, which is
   * one more syscall on every message for no decision in between. That matters
   * more than it looks: at 1 KB a message costs 16.9 us of kernel time over ~5.2
   * ioctls, and the cost is the round-trip, not the work inside — halving the
   * arena (and the slot table the allocator scans) moved alloc from 4.01 to 3.68
   * us, i.e. not at all. Fewer calls is the only lever.
   *
   * Semantics are identical: with unreceiving subscribers pending the slot is
   * deferred and reclaimed after the last ROSE_RETURN_SLOT_P2; with none it is
   * reclaimed immediately. The flag only says when ownership is dropped. */
  static const bool fold_release = [] {
      const char * e = std::getenv("ROSE_PUB_RELEASE");
      return !(e && e[0] == '0');
    }();
  if (fold_release) {
    pm.flags |= ROSE_P2_PUB_RELEASE;
  }

  if (ioctl(fd, ROSE_PUBLISH_P2, &pm) < 0) {
    release_slot();
    RMW_SET_ERROR_MSG("ROSE_PUBLISH_P2 failed");
    return RMW_RET_ERROR;
  }
  info->seq = pm.seq;

  if (!fold_release) {
    release_slot();       // ROSE_PUB_RELEASE=0: the pre-merge two-syscall path
  }

  return RMW_RET_OK;
}

rmw_ret_t
rmw_publish_serialized_message(
  const rmw_publisher_t * publisher,
  const rmw_serialized_message_t * serialized_message,
  rmw_publisher_allocation_t * allocation)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(serialized_message, RMW_RET_INVALID_ARGUMENT);

  if (publisher->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().publish_serialized_message(
      publisher, serialized_message, allocation);
  }
  return RMW_RET_UNSUPPORTED;  // ROSE never serializes
}

}  // extern "C"
