// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <mutex>
#include <unordered_map>

#include <algorithm>
#include <cstdlib>
#include <cstring>

#include "rmw/error_handling.h"
#include "rmw/rmw.h"
#include "rose_trace.hpp"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_types.hpp"
#include "rmw_rose_cpp/rose_introspection.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"
#include "rmw_rose_cpp/rose_delegate.hpp"

/* Provided by librose_heaphook.so when preloaded: the node band this process
 * draws arena allocations from. Weak, so rmw runs without the hook. */
extern "C" int rose_heaphook_arena_node(void) __attribute__((weak));
/* Loan carve window: makes an unbounded payload land INSIDE the loaned slot instead of in
 * a separate arena block. Weak, so the rmw still works without the hook -- in which case
 * an unbounded type simply cannot be loaned. */
extern "C" int rose_heaphook_carve_begin(void *, size_t) __attribute__((weak));
extern "C" size_t rose_heaphook_carve_used(const void *) __attribute__((weak));
extern "C" void rose_heaphook_carve_end(void *) __attribute__((weak));
extern "C" int rose_heaphook_carve_activate(const void *) __attribute__((weak));
extern "C" void rose_heaphook_route_suspend(void) __attribute__((weak));
extern "C" void rose_heaphook_route_resume(void) __attribute__((weak));
/* Slot cache and deferred frees (ROSE_ALLOC_BATCH, ROSE_FREE_DEFER): a slot of a
 * size this node keeps asking for comes from a batch the hook fetched earlier,
 * and the frees the hook parked since the last publish ride on this one. */
extern "C" int rose_heaphook_alloc_slot(int, size_t, uint32_t *, unsigned long long *) __attribute__((weak));
extern "C" unsigned rose_heaphook_take_frees(int, unsigned long long *, unsigned) __attribute__((weak));

namespace
{
/* ALLOC_SLOT_P2, or the hook's cache when it can serve the size. */
int rose_alloc_slot(int fd, struct rose_p2_alloc * a)
{
  if (rose_heaphook_alloc_slot &&
    rose_heaphook_alloc_slot((int)a->node_id, (size_t)a->size, &a->slot_id, &a->payload_off) == 0)
  {
    return 0;
  }
  return ioctl(fd, ROSE_ALLOC_SLOT_P2, a);
}

/* Attach the frees the hook has parked for this node. */
void rose_attach_frees(struct rose_p2_publish & pm)
{
  pm.free_count = rose_heaphook_take_frees
    ? rose_heaphook_take_frees((int)pm.node_id, pm.free_offs, ROSE_P2_MAX_FREES) : 0;
}
}  // namespace

namespace
{

/* The band a publisher must allocate from. ROSE_PUBLISH_P2 refuses a reference
 * that points outside the publishing node's band, and with the hook preloaded the
 * band is process-wide and generally belongs to some other node of this process
 * (containers host many nodes) -- so follow the hook when it is there. Without
 * the hook there are no arena references and the publisher's own node is the
 * right choice. Shared by rmw_publish and rmw_borrow_loaned_message. */
int loan_arena_node(RosePublisherInfo * info)
{
  int n = info->node_id;
  if (rose_heaphook_arena_node) {
    const int hooked = rose_heaphook_arena_node();
    if (hooked >= 0) { n = hooked; }
  }
  return n;
}

/* ROSE_SINGLE_IMAGE (A/B switch, default 1): publish writes ONE image per slot,
 * the loanable object image when the type allows it and the flattened image
 * otherwise. 0 writes both (flattened first, loanable appended), so the two
 * slot shapes can be compared in one session. */
const bool single_image = [] {
    const char * e = std::getenv("ROSE_SINGLE_IMAGE");
    return !(e && e[0] == '0');
  }();

}  // namespace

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
 * arena band serves the whole process (see loan_arena_node above): a process may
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

  /* The master slot must live in the same band as the payloads it references
   * (see loan_arena_node). */
  const int arena_node = loan_arena_node(info);

  // 1) exact size of the master slot
  const uint64_t flat_need =
    rose::measure_flatten_size(info->members, ros_message);
  if (flat_need == 0) {
    RMW_SET_ERROR_MSG(
      "message type contains members outside the supported set "
      "(string sequence / wstring / bool sequence)");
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

  /* Size for ONE image, not both. When the type is loanable only the loanable
   * object image is emitted: it is a real C++ object, and an owned reader
   * deep-copies out of it rather than rebuilding from a wire format.
   *
   * Writing both would double the slot for a payload the hook cannot intercept
   * (a fixed uint8[N] is inline in the struct), and slot size is what drives the
   * subscriber's page-fault count. Room for the flattened image is still
   * reserved, because build_loanable can fail at write time, so the slot is
   * sized by the larger of the two rather than their sum. */
  const uint64_t loan_at = (sizeof(uint64_t) * 2 + loan_align - 1) & ~(loan_align - 1);
  const uint64_t need = !loan_need ? flat_need
    : (single_image ? std::max(flat_need, loan_at + loan_need)
                    : ((flat_need + loan_align - 1) & ~(loan_align - 1)) + loan_need);

  // 2) reserve the master slot in this node's arena
  struct rose_p2_alloc a;
  memset(&a, 0, sizeof(a));
  a.size = need;
  a.node_id = (uint32_t)arena_node;

  if (rose_alloc_slot(fd, &a) < 0) {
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
   * take the restore path.
   *
   * ROSE_SINGLE_IMAGE=0 (see single_image above) writes both images instead. */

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
    /* Both-images mode: append the loanable region after the flattened one, so
     * take_loaned still has an object to hand out. */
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
  /* 5) drop our ownership in the same syscall rather than issuing a separate
   * ROSE_FREE_SLOT: at small message sizes the cost of a publish is syscall
   * round trips, not work. Semantics are the same either way - the flag only
   * says when ownership is dropped; pending subscribers still defer reclaim.
   *
   * ROSE_PUB_RELEASE (A/B switch, default 1): 0 issues the separate FREE_SLOT
   * ioctl after PUBLISH instead, so the two-syscall shape stays measurable. */
  static const bool fold_release = [] {
      const char * e = std::getenv("ROSE_PUB_RELEASE");
      return !(e && e[0] == '0');
    }();
  if (fold_release) {
    pm.flags |= ROSE_P2_PUB_RELEASE;
  }

  rose_attach_frees(pm);
  const uint64_t t_pub_call = rose_trace::enabled() ? rose_trace::now() : 0;
  if (ioctl(fd, ROSE_PUBLISH_P2, &pm) < 0) {
    release_slot();
    RMW_SET_ERROR_MSG("ROSE_PUBLISH_P2 failed");
    return RMW_RET_ERROR;
  }
  info->seq = pm.seq;
  if (t_pub_call) {
    rose_trace::rec_at(rose_trace::PUB_CALL, t_pub_call, pm.topic_id, pm.seq);
    rose_trace::rec(rose_trace::PUB_RET, pm.topic_id, pm.seq);
  }

  if (!fold_release) {
    release_slot();       // ROSE_PUB_RELEASE=0: separate FREE_SLOT syscall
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

/* ── publisher-side loans ───────────────────────────────────────────────────
 *
 * The application asks for a message that already lives in the arena, fills it
 * in place and publishes it without a copy - the same contract iceoryx2 and
 * agnocast offer.
 *
 *   borrow  : allocate a slot, construct the message in it with the type's own
 *             init_function, stamp the loanable-only header, hand back the object
 *   publish : collect the arena references and hand the slot to the topic. No
 *             image is written - the object IS the image
 *   return  : the application changed its mind; destroy and free
 *
 * The non-loaned path is implicit zero-copy instead: the hook intercepts the
 * payload malloc and publish only references it. That covers a uint8[] but not a
 * uint8[N], which is inline in the struct with no malloc to intercept, so the
 * fixed shape pays a full payload copy per publish. Loans remove the difference,
 * because the struct image itself is arena-resident.
 */
namespace
{
/* std::vector<T> as libstdc++ lays it out: three pointers. Used to point a
 * message's vector member at an adopted dma-buf, and to empty it again. */
struct AdoptedVec {
  void * begin;
  void * end;
  void * cap;
};

struct PubLoan {
  uint32_t slot_id;       // what PUBLISH identifies the slot by
  uint64_t payload_off;   // what FREE identifies it by
  uint64_t carve_at;      // slot-relative start of the reserved payload window, 0 if none
  uint64_t carve_len;
  uint8_t * payload;      // slot base (header lives here)
  uint64_t loan_at;       // object offset within the slot
  int arena_node;
  int fence_fd = -1;      // sync_file the publish waits on (rose_attach_fence), or -1
  // dma-bufs adopted as payloads (rose_adopt_dmabuf): the band address each
  // import landed at and the vector member that points there, so publish lists
  // them as references and return empties the vector before the destructor runs.
  uint32_t nadopted = 0;
  uint64_t adopted[ROSE_P2_MAX_REFS] = {};
  void * adopted_member[ROSE_P2_MAX_REFS] = {};
};
std::mutex & pub_loans_mutex()
{
  static std::mutex m;
  return m;
}
std::unordered_map<void *, PubLoan> & pub_loans()
{
  static std::unordered_map<void *, PubLoan> m;
  return m;
}

/* Holds the loan table's lock and keeps the rmw's own allocations out of the
 * arena and out of any open carve window.
 *
 * The second part fixes a crash: inserting into this unordered_map can rehash,
 * a rehash is a malloc, and with a window open that malloc was served from it -
 * so the bucket array ended up inside a loaned slot, which was then published,
 * reclaimed and reused. Suspending makes the invariant structural rather than an
 * ordering convention: rmw bookkeeping cannot land in memory the rmw hands out.
 * free() is unaffected, since it classifies by address. */
class LoanTableGuard
{
public:
  LoanTableGuard()
  : lk_(pub_loans_mutex())
  {
    if (rose_heaphook_route_suspend) { rose_heaphook_route_suspend(); }
  }
  ~LoanTableGuard()
  {
    if (rose_heaphook_route_resume) { rose_heaphook_route_resume(); }
  }

private:
  std::lock_guard<std::mutex> lk_;
};

/* All three carve symbols or none: they are one mechanism, and a partial resolution
 * would open a window nobody could measure or close. */
bool carve_supported()
{
  return rose_heaphook_carve_begin && rose_heaphook_carve_used &&
         rose_heaphook_carve_end;
}

/* How many distinct payload pointers publish can validate in one message. Independent of
 * ROSE_P2_MAX_REFS (the kernel's pin-list limit), because a carved loan lists no
 * references at all -- the payloads are inside the slot. This bounds only the local
 * check, so it can be generous. */
constexpr uint32_t kMaxLoanPtrs = 64;

uint64_t page_size()
{
  static const uint64_t p = (uint64_t)sysconf(_SC_PAGESIZE);
  return p;
}

uint64_t align_up(uint64_t v, uint64_t a)
{
  return (v + a - 1) & ~(a - 1);
}
}  // namespace

extern "C"
{

rmw_ret_t
rmw_borrow_loaned_message(
  const rmw_publisher_t * publisher,
  const rosidl_message_type_support_t * type_support,
  void ** ros_message)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(ros_message, RMW_RET_INVALID_ARGUMENT);
  if (publisher->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().borrow_loaned_message(
      publisher, type_support, ros_message);
  }
  auto info = static_cast<RosePublisherInfo *>(publisher->data);
  if (!info || !info->ctx || !info->members) {
    RMW_SET_ERROR_MSG("publisher not initialized");
    return RMW_RET_ERROR;
  }
  /* init_function is what makes in-arena construction possible; a type support
   * without it cannot be constructed in place and must take the copy path. */
  if (!info->members->init_function) {
    RMW_SET_ERROR_MSG("type support has no init_function; cannot construct in the arena");
    return RMW_RET_UNSUPPORTED;
  }
  /* Self-contained (in place) or carveable (needs the hook's carve window): see
   * loanable_in_place / loanable_with_carve in rose_introspection.hpp. The two
   * need different slots. */
  const bool self_contained = rose::loanable_in_place(info->members);
  const bool needs_carve =
    !self_contained && carve_supported() && rose::loanable_with_carve(info->members);
  if (!self_contained && !needs_carve) {
    RMW_SET_ERROR_MSG(
      carve_supported()
        ? "type has a member no loanable slot can carry (wstring or vector<bool>)"
        : "type owns heap storage and the ROSE heap hook is not preloaded, so there is "
          "nowhere in the slot to put it; LD_PRELOAD librose_heaphook.so to loan it");
    return RMW_RET_UNSUPPORTED;
  }

  const int fd = info->ctx->rose_fd;
  const int arena_node = loan_arena_node(info);

  /* Where the object image starts inside the slot. Layout matches the non-loaned
   * slot so subscribers need no special case: header at offset 0, object at the
   * same aligned offset publish uses, and past it an optional carve window for
   * whatever the type's variable members allocate.
   *
   * 16 is the minimum (the header is two u64s), but a type with a payload array
   * is pushed further in so the ARRAY lands on a page boundary. A dma-buf is
   * whole pages, so at the minimum offset a device filling from page 0 would
   * overwrite the header and land the frame 32 bytes early. Costs under a page
   * per slot, and only for types with a payload array. */
  const uint64_t loan_align = 16;
  const uint64_t min_at = (sizeof(uint64_t) * 2 + loan_align - 1) & ~(loan_align - 1);
  const uint64_t pay_off = rose::payload_member_offset(info->members);
  uint64_t loan_at = min_at;
  if (pay_off) {
    const uint64_t page = (uint64_t)sysconf(_SC_PAGESIZE);
    const uint64_t rem = pay_off % page;
    loan_at = rem ? (page - rem) : 0;
    while (loan_at < min_at) {
      loan_at += page;
    }
  }
  /* The slot must hold the object AND a whole number of pages of payload, because
   * the dma-buf window exported over the payload is page-granular. Sizing it to the
   * object alone left the last partial page outside the slot, and the export then
   * failed EINVAL -- the window ran 2048 bytes past the end. */
  uint64_t need = loan_at + info->members->size_of_;
  if (pay_off) {
    const uint64_t page = (uint64_t)sysconf(_SC_PAGESIZE);
    const uint64_t pay_len = info->members->size_of_ - pay_off;
    const uint64_t aligned = (pay_len + page - 1) & ~(page - 1);
    const uint64_t with_window = loan_at + pay_off + aligned;
    if (with_window > need) {
      need = with_window;
    }
  }

  /* The carve window: a page-aligned tail of the slot reserved for whatever the
   * application allocates while filling the message.
   *
   * Sized from the topic's seg_size less the fixed image, so ROSE_SEG_SIZE alone
   * governs both the kernel's view of the topic and this reservation. Reserved
   * rather than grown, because a slot's size is fixed at ALLOC while the
   * application's resize happens later. Page-aligned so the payload can be
   * handed to a device as a dma-buf.
   *
   * The default budget holds no camera frame, deliberately: a frame-sized topic
   * must say so, and publish refuses loudly if it did not. */
  uint64_t carve_at = 0, carve_len = 0;
  if (needs_carve) {
    const uint64_t fixed = info->members->size_of_;
    const uint64_t budget =
      info->topic.seg_size > fixed ? info->topic.seg_size - fixed : 0;
    carve_at = align_up(loan_at + fixed, page_size());
    carve_len = align_up(budget, page_size());
    need = carve_at + carve_len;
  }

  struct rose_p2_alloc a;
  memset(&a, 0, sizeof(a));
  a.size = need;
  a.node_id = (uint32_t)arena_node;
  if (rose_alloc_slot(fd, &a) < 0) {
    RMW_SET_ERROR_MSG("ROSE_ALLOC_SLOT_P2 failed (borrow)");
    return RMW_RET_ERROR;
  }
  uint8_t * payload = reinterpret_cast<uint8_t *>(
    (uintptr_t)(ROSE_NODE_BASE_VADDR(arena_node) + a.payload_off));

  void * obj = payload + loan_at;

  /* Opened BEFORE init_function, so anything the type's own constructors
   * allocate is in the slot too. A member with a non-empty default (a string, a
   * vector with a default extent) allocates during construction, and outside the
   * window that memory is ordinary process heap that nothing will free once the
   * object is handed to the kernel. Page alignment of the payload is unaffected,
   * since the hook rounds window allocations of a page or more up to a page. */
  if (carve_len && rose_heaphook_carve_begin(payload + carve_at, (size_t)carve_len) != 0) {
    /* This thread already holds as many loans with windows as the hook can track. Release
     * the slot rather than hand it out unwindowed: without a window the application's
     * resize lands outside the slot, and publish would refuse it anyway -- later, and
     * after the caller had already filled a frame into the wrong place. Nothing to fini,
     * since the object has not been constructed yet. */
    struct rose_p2_free fr;
    memset(&fr, 0, sizeof(fr));
    fr.payload_off = a.payload_off;
    fr.node_id = (uint32_t)arena_node;
    ioctl(fd, ROSE_FREE_SLOT, &fr);
    RMW_SET_ERROR_MSG(
      "too many loans with carve windows open on this thread; publish or return one "
      "before borrowing another");
    return RMW_RET_ERROR;
  }

  /* SKIP, not ALL: placement-new runs either way, so vectors and strings are
   * still constructed by their own default constructors; SKIP only drops the
   * value-initialisation of POD members. The caller borrowed this buffer in
   * order to fill it, and with ALL a large payload array is zeroed here and then
   * overwritten - two full writes where the loan exists to have one. The cost
   * shows up as publisher CPU, not latency, because the zeroing happens before
   * the publish timestamp is taken. */
  info->members->init_function(obj, rosidl_runtime_cpp::MessageInitialization::SKIP);
  rose::write_loanable_only_header(payload, (uint32_t)loan_at);

  {
    LoanTableGuard lk;
    pub_loans()[obj] =
      PubLoan{a.slot_id, a.payload_off, carve_at, carve_len, payload, loan_at, arena_node};
  }
  *ros_message = obj;
  return RMW_RET_OK;
}

rmw_ret_t
rmw_publish_loaned_message(
  const rmw_publisher_t * publisher,
  void * ros_message,
  rmw_publisher_allocation_t * allocation)
{
  (void)allocation;
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(ros_message, RMW_RET_INVALID_ARGUMENT);
  if (publisher->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().publish_loaned_message(
      publisher, ros_message, allocation);
  }
  auto info = static_cast<RosePublisherInfo *>(publisher->data);
  if (!info || !info->ctx) {
    RMW_SET_ERROR_MSG("publisher not initialized");
    return RMW_RET_ERROR;
  }
  PubLoan loan;
  {
    LoanTableGuard lk;
    auto it = pub_loans().find(ros_message);
    if (it == pub_loans().end()) {
      RMW_SET_ERROR_MSG("message was not loaned by this rmw");
      return RMW_RET_INVALID_ARGUMENT;
    }
    loan = it->second;
    pub_loans().erase(it);
  }
  const int fd = info->ctx->rose_fd;

  /* Give the loan back to the caller and explain why. Publish is allowed to fail, but it
   * is not allowed to consume the slot on the way: the caller still owns the message and
   * must be able to return it. */
  auto refuse = [&](const char * why) {
      LoanTableGuard lk;
      pub_loans()[ros_message] = loan;
      RMW_SET_ERROR_MSG(why);
      return RMW_RET_ERROR;
    };

  /* How much of THIS loan's window the application took. Keyed by the window's base, so
   * it is this loan's number even when later loans have been borrowed since -- which is
   * the normal case for a capture loop holding one slot per driver buffer. */
  const uint64_t carve_used =
    loan.carve_len
      ? (uint64_t)rose_heaphook_carve_used(loan.payload + loan.carve_at) : 0;

  /* collect_image_ptrs, not collect_image_refs: refs reports only arena
   * addresses, so a pointer into the publisher's own libc heap would be absent
   * from the list and pass validation unseen. That is the pointer most worth
   * catching - an arena address at least means the same bytes in the reader,
   * while a heap address resolves to unrelated memory there. */
  uint64_t ptrs[kMaxLoanPtrs];
  const uint32_t nptrs = rose::collect_image_ptrs(
    info->members, loan.payload + loan.loan_at, ptrs, kMaxLoanPtrs);
  if (nptrs == UINT32_MAX) {
    return refuse("loaned message has a member shape that cannot be validated");
  }
  if (nptrs > kMaxLoanPtrs) {
    /* Cannot see them all, so cannot prove they are all in the slot. Refusing beats
     * validating a prefix and publishing on the strength of it. */
    return refuse("loaned message has more distinct payloads than publish can validate");
  }

  /* Every pointer the object carries must lie inside this slot's carve window.
   *
   * A pointer outside it is a payload that did not fit: it became a separate
   * block, and publish hands the object to the kernel without destroying it, so
   * nothing will ever free that block - one leaked payload per publish. Hence an
   * escape is refused by name, with the knob to change; falling through to the
   * copy path would hide a leak that is invisible until the process dies.
   *
   * Pointers that ARE inside the window are dropped rather than listed as
   * references: those bytes belong to the master slot, and listing one would
   * make the slot its own reference and pin it twice per subscriber. */
  const uint64_t win_lo = loan.carve_at;
  const uint64_t win_hi = loan.carve_at + carve_used;
  for (uint32_t r = 0; r < nptrs; ++r) {
    const uint64_t off = ptrs[r] - (uint64_t)(uintptr_t)loan.payload;
    const bool inside = loan.carve_len && off >= win_lo && off < win_hi;
    /* An adopted dma-buf lives in the band's import window, outside every
     * slot; it is listed as a reference below and the kernel pins it. */
    bool adopted = false;
    for (uint32_t a = 0; a < loan.nadopted; ++a) {
      adopted |= (ptrs[r] == loan.adopted[a]);
    }
    if (adopted) {
      continue;
    }
    if (!inside) {
      char msg[320];
      snprintf(msg, sizeof(msg),
               "loaned message has a payload outside its own slot (window %" PRIu64
               " bytes reserved, %" PRIu64 " used): it would never be freed, and the "
               "subscriber would follow the pointer into unrelated memory. Raise "
               "ROSE_SEG_SIZE above %" PRIu64 " for this topic, or fill the loan before "
               "borrowing another (see rose_activate_loan)",
               loan.carve_len, carve_used,
               (uint64_t)info->members->size_of_ + carve_used + (64u * 1024u));
      return refuse(msg);
    }
  }

  struct rose_p2_publish pm;
  memset(&pm, 0, sizeof(pm));
  pm.slot_id = loan.slot_id;
  pm.topic_id = (uint32_t)info->topic.topic_id;
  /* The image the subscriber may read runs to the end of the carved payload, not to the
   * end of the struct. take_loaned bounds-checks the loan offset against this value;
   * restore_message ignores it. */
  pm.msg_size = std::max<uint64_t>(
    loan.loan_at + info->members->size_of_, loan.carve_at + carve_used);
  pm.node_id = (uint32_t)loan.arena_node;
  pm.ref_count = 0;
  pm.flags |= ROSE_P2_PUB_RELEASE;
  /* Adopted imports ride along as references. The publisher never touches them
   * again, so their ownership goes with the publish (RELEASE_REFS) - which is
   * also the only way to release them behind a fence. */
  for (uint32_t a = 0; a < loan.nadopted; ++a) {
    pm.ref_vaddrs[pm.ref_count++] = loan.adopted[a];
  }
  if (loan.nadopted) {
    pm.flags |= ROSE_P2_PUB_RELEASE_REFS;
  }

  rose_attach_frees(pm);
  if (loan.fence_fd >= 0) {
    /* rose_attach_fence: the kernel publishes when the device signals and
     * holds its own reference on the fence, so ours closes here. On refusal
     * the loan, fence included, goes back to the caller. */
    struct rose_p2_publish_fenced pf;
    memset(&pf, 0, sizeof(pf));
    pf.pub = pm;
    pf.fence_fd = loan.fence_fd;
    if (ioctl(fd, ROSE_PUBLISH_FENCED, &pf) < 0) {
      return refuse("ROSE_PUBLISH_FENCED failed (publish_loaned)");
    }
    close(loan.fence_fd);
  } else {
    const uint64_t t_pub_call = rose_trace::enabled() ? rose_trace::now() : 0;
    if (ioctl(fd, ROSE_PUBLISH_P2, &pm) < 0) {
      return refuse("ROSE_PUBLISH_P2 failed (publish_loaned)");
    }
    if (t_pub_call) {
      rose_trace::rec_at(rose_trace::PUB_CALL, t_pub_call, pm.topic_id, pm.seq);
      rose_trace::rec(rose_trace::PUB_RET, pm.topic_id, pm.seq);
    }
  }
  /* Only on success. Every refusal above leaves the window open, because the caller
   * still holds the message and will return it -- and return runs the destructors, whose
   * free() calls have to still recognise the carved pointers as slot-owned. */
  if (loan.carve_len) {
    rose_heaphook_carve_end(loan.payload + loan.carve_at);
  }
  return RMW_RET_OK;
}

rmw_ret_t
rmw_return_loaned_message_from_publisher(
  const rmw_publisher_t * publisher,
  void * loaned_message)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(loaned_message, RMW_RET_INVALID_ARGUMENT);
  if (publisher->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().return_loaned_message_from_publisher(
      publisher, loaned_message);
  }
  auto info = static_cast<RosePublisherInfo *>(publisher->data);
  if (!info || !info->ctx) {
    RMW_SET_ERROR_MSG("publisher not initialized");
    return RMW_RET_ERROR;
  }
  PubLoan loan;
  {
    LoanTableGuard lk;
    auto it = pub_loans().find(loaned_message);
    if (it == pub_loans().end()) {
      RMW_SET_ERROR_MSG("message was not loaned by this rmw");
      return RMW_RET_INVALID_ARGUMENT;
    }
    loan = it->second;
    pub_loans().erase(it);
  }
  if (loan.fence_fd >= 0) {
    close(loan.fence_fd);   // the publish it was meant for is not happening
  }
  /* Adopted imports: empty the vectors first so the destructors below free
   * nothing, then hand each import back to the kernel. */
  for (uint32_t a = 0; a < loan.nadopted; ++a) {
    auto * v = static_cast<AdoptedVec *>(loan.adopted_member[a]);
    v->begin = v->end = v->cap = nullptr;
    struct rose_p2_free fr;
    memset(&fr, 0, sizeof(fr));
    fr.node_id = (uint32_t)loan.arena_node;
    fr.payload_off = loan.adopted[a] - ROSE_NODE_BASE_VADDR(loan.arena_node);
    ioctl(info->ctx->rose_fd, ROSE_FREE_SLOT, &fr);
  }
  /* fini BEFORE carve_end, and the order is not cosmetic: the destructors free the
   * vectors and strings the application built, and free() only knows to ignore those
   * pointers while the window that produced them is still open. Closing first would send
   * a carved pointer -- an arena address inside a live slot -- down arena_free(), handing
   * the allocator back a fragment of a slot the kernel still owns. */
  if (info->members && info->members->fini_function) {
    info->members->fini_function(loaned_message);
  }
  if (loan.carve_len) {
    rose_heaphook_carve_end(loan.payload + loan.carve_at);
  }
  struct rose_p2_free fr;
  memset(&fr, 0, sizeof(fr));
  fr.payload_off = loan.payload_off;
  fr.node_id = (uint32_t)loan.arena_node;
  if (ioctl(info->ctx->rose_fd, ROSE_FREE_SLOT, &fr) < 0) {
    RMW_SET_ERROR_MSG("ROSE_FREE_SLOT failed (return_loaned)");
    return RMW_RET_ERROR;
  }
  return RMW_RET_OK;
}

}  // extern "C"

/* Say which loaned message is about to be filled; pass NULL when done.
 *
 * The hook otherwise assumes the most recently borrowed loan, which is right
 * whenever a message is filled straight after being borrowed. A capture loop
 * breaks that: it borrows a slot per driver buffer up front and then writes into
 * whichever one the driver returns, so an allocation for an older loan would
 * land in the newest one's slot and publish would refuse it.
 *
 * The NULL call matters just as much, because an open window captures EVERY
 * allocation on the thread - a capture loop's unrelated work would otherwise be
 * placed inside a loaned slot and freed with it, surfacing much later in some
 * other destructor. So bracket the fill: activate(msg) ... activate(nullptr).
 *
 * Needed only when writing to a loan that is not the newest; harmless otherwise.
 * A plain C symbol resolved by dlsym, because rmw has nothing to hang it on.
 * Returns 0, or -1 with errno set. */
extern "C" __attribute__((visibility("default")))
int rose_activate_loan(const rmw_publisher_t * publisher, void * ros_message)
{
  if (!publisher) { errno = EINVAL; return -1; }
  if (!rose_heaphook_carve_activate) { errno = ENOSYS; return -1; }
  if (!ros_message) {           // "done filling" — see the note above
    rose_heaphook_carve_activate(nullptr);
    return 0;
  }

  PubLoan loan;
  {
    LoanTableGuard lk;
    auto it = pub_loans().find(ros_message);
    if (it == pub_loans().end()) { errno = ENOENT; return -1; }
    loan = it->second;
  }
  if (!loan.carve_len) { return 0; }   // nothing to activate: no heap-owning members
  if (rose_heaphook_carve_activate(loan.payload + loan.carve_at) != 0) {
    errno = ENOENT;   /* window gone: the loan was published or returned on this thread */
    return -1;
  }
  return 0;
}

/* Hand a loaned message's payload to a device as a dma-buf, so the device DMAs
 * straight into topic memory.
 *
 * A plain C symbol rather than part of the rmw interface, because rmw has no
 * notion of a device buffer. A sensor node resolves it with dlsym and falls back
 * when absent, so one binary still runs on every other rmw. Without it the
 * kernel's export ioctl is unreachable from a node at all: it needs the slot id
 * and the fd that OWNS the node, and an application has only an address and its
 * own fd.
 *
 * The returned fd holds a reference on the slot, so the kernel will not reclaim
 * it while the device may still be writing. Returns the fd, or -1 with errno.
 *
 * visibility("default") is explicit so the symbol stays reachable by dlsym
 * even if the build ever switches to -fvisibility=hidden. */
extern "C" __attribute__((visibility("default")))
int rose_export_loaned_dmabuf(const rmw_publisher_t * publisher,
                              void * ros_message)
{
  if (!publisher || !ros_message) { errno = EINVAL; return -1; }
  auto info = static_cast<RosePublisherInfo *>(publisher->data);
  if (!info || !info->ctx) { errno = EINVAL; return -1; }

  PubLoan loan;
  {
    LoanTableGuard lk;
    auto it = pub_loans().find(ros_message);
    if (it == pub_loans().end()) { errno = ENOENT; return -1; }
    loan = it->second;
  }
  /* Export the PAYLOAD, not the slot. borrow placed the payload on a page boundary
   * precisely so this window exists; exporting the whole slot would hand the device the
   * loanable header and the scalar fields as well.
   *
   * Where the payload is depends on the type's shape, and so does WHEN this can be
   * called:
   *
   *   uint8[N]   inline in the struct image, at a known offset. The window exists from
   *              the moment the slot is borrowed.
   *   uint8[]    a vector, whose storage the application's resize() took out of the
   *              carve window. It has no extent until that resize happens, so the caller
   *              must fill (or at least size) the message BEFORE exporting. That is the
   *              one ordering difference between the two shapes, and getting it wrong is
   *              reported as ENODATA rather than silently exporting nothing.
   *
   * Both end up page-aligned -- the first by borrow's placement, the second by the
   * hook rounding window allocations of a page or more up to a page. */
  const uint64_t page = (uint64_t)sysconf(_SC_PAGESIZE);
  const uint64_t pay_off = rose::payload_member_offset(info->members);
  uint64_t start = 0, len = 0;
  if (pay_off) {
    start = loan.loan_at + pay_off;
    len = info->members->size_of_ - pay_off;
  } else if (loan.carve_len) {
    uint64_t span = 0;
    const uint8_t * p =
      rose::live_payload_span(info->members, loan.payload + loan.loan_at, &span);
    if (!p || !span) { errno = ENODATA; return -1; }   /* not sized yet: resize first */
    start = (uint64_t)(p - loan.payload);
    len = span;
    /* It must be in THIS slot's window. A payload that escaped the window is in another
     * block entirely, and exporting a subrange computed against this slot would point
     * the device at whatever else happens to live at that offset. */
    if (start < loan.carve_at || start + len > loan.carve_at + loan.carve_len) {
      errno = EFAULT;
      return -1;
    }
  }

  struct rose_p2_dmabuf ex;
  memset(&ex, 0, sizeof(ex));
  ex.node_id = (uint32_t)loan.arena_node;
  ex.slot_id = loan.slot_id;
  if (len) {
    if (start % page) { errno = EPROTO; return -1; }   /* borrow should have aligned it */
    ex.flags = ROSE_DMABUF_SUBRANGE;
    ex.payload_off = start;
    ex.size = (len + page - 1) & ~(page - 1);
  }
  if (ioctl(info->ctx->rose_fd, ROSE_EXPORT_DMABUF, &ex) != 0) {
    return -1;
  }
  return ex.fd;
}

/* Attach a sync_file fence to a loaned message. The next publish of that message
 * (rclcpp's ordinary publish(std::move(loaned))) goes through ROSE_PUBLISH_FENCED:
 * the kernel publishes the slot when the fence signals, so the application hands
 * the loan to the device, receives the device's completion fence, attaches it and
 * publishes without waiting - no CPU thread sits between the device finishing
 * and subscribers being woken. Pairs with rose_export_loaned_dmabuf(), which is
 * how the device got the slot in the first place. The fd is duplicated; the
 * caller keeps and closes its own. A fence attached earlier is replaced.
 *
 * After the publish returns the application must not touch the message: the
 * device may still be writing, and the kernel owns the slot from then on. A
 * fence that never signals (or signals an error) drops the message, and the
 * kernel logs one line.
 *
 * Returns 0, or -1 with errno: ENOENT (not a loaned message), ENOTSUP (the loaded
 * module has no fenced publish), EBADF (bad fd). Resolved with dlsym like the
 * export call, so a node still runs on any other rmw. */
extern "C" __attribute__((visibility("default")))
int rose_attach_fence(const rmw_publisher_t * publisher, void * ros_message,
                      int sync_file_fd)
{
  if (!publisher || !ros_message || sync_file_fd < 0) { errno = EINVAL; return -1; }
  auto info = static_cast<RosePublisherInfo *>(publisher->data);
  if (!info || !info->ctx) { errno = EINVAL; return -1; }
  if (!(info->ctx->kernel.features & ROSE_FEAT_FENCED_PUBLISH)) { errno = ENOTSUP; return -1; }
  const int dup_fd = dup(sync_file_fd);
  if (dup_fd < 0) { return -1; }   // errno from dup (EBADF)

  LoanTableGuard lk;
  auto it = pub_loans().find(ros_message);
  if (it == pub_loans().end()) { close(dup_fd); errno = ENOENT; return -1; }
  if (it->second.fence_fd >= 0) { close(it->second.fence_fd); }
  it->second.fence_fd = dup_fd;
  return 0;
}

/* Adopt a device-owned dma-buf as the payload of a loaned message. This is the
 * import path's one entry point: for a device that insists on owning its
 * buffers (the export path, where ROSE owns the slot and the device fills it,
 * is the primary design). The dma-buf is imported into the publisher's band,
 * and `vector_member` - a std::vector<uint8_t>-shaped member of the loaned
 * message, e.g. &msg->data, which must still be empty - is pointed at those
 * pages, so the ordinary publish(std::move(loaned)) references them without a
 * copy. The kernel pins the import for every subscriber and takes over its
 * lifetime with the publish; returning the loan instead hands it back. Combine
 * with rose_attach_fence() for a device that also signals completion.
 *
 * `size` is the byte count to expose (0 = the whole dma-buf), and the vector
 * reports exactly that many elements. The application must not resize the
 * vector afterwards, and must not let the device write into the buffer again
 * until the message has been consumed. `release_eventfd` (or -1) is how it
 * knows: the kernel writes 1 to it once, when the last subscriber, retention
 * pin and device reference are gone and the import has been handed back to the
 * exporter. Waiting on that eventfd before requeuing the buffer to the driver
 * makes a device buffer ring safe with no depth heuristic. One eventfd per
 * buffer is the natural shape.
 *
 * Returns 0, or -1 with errno: ENOENT (not a loaned message), EBUSY (the vector
 * already has storage), ENOSPC (too many adopted payloads), ENOTSUP (no import
 * support in the loaded module), or the import ioctl's own error (EOPNOTSUPP
 * for a dma-buf without struct pages, EBADF, ENOMEM). Resolved with dlsym like
 * the export call, so a node still runs on any other rmw. */
extern "C" __attribute__((visibility("default")))
int rose_adopt_dmabuf(const rmw_publisher_t * publisher, void * ros_message,
                      void * vector_member, int dmabuf_fd, size_t size,
                      int release_eventfd)
{
  if (!publisher || !ros_message || !vector_member || dmabuf_fd < 0) { errno = EINVAL; return -1; }
  auto info = static_cast<RosePublisherInfo *>(publisher->data);
  if (!info || !info->ctx) { errno = EINVAL; return -1; }
  if (!(info->ctx->kernel.features & ROSE_FEAT_DMABUF_IMPORT)) { errno = ENOTSUP; return -1; }
  auto * vec = static_cast<AdoptedVec *>(vector_member);
  if (vec->begin || vec->cap) { errno = EBUSY; return -1; }
  if (size == 0) {
    const off_t whole = lseek(dmabuf_fd, 0, SEEK_END);
    if (whole <= 0) { errno = EINVAL; return -1; }
    size = (size_t)whole;
  }

  LoanTableGuard lk;
  auto it = pub_loans().find(ros_message);
  if (it == pub_loans().end()) { errno = ENOENT; return -1; }
  PubLoan & loan = it->second;
  if (loan.nadopted >= ROSE_P2_MAX_REFS) { errno = ENOSPC; return -1; }

  struct rose_p2_dmabuf im;
  memset(&im, 0, sizeof(im));
  im.node_id = (uint32_t)loan.arena_node;
  im.fd = dmabuf_fd;
  im.size = size;
  if (ioctl(info->ctx->rose_fd, ROSE_IMPORT_DMABUF, &im) < 0) { return -1; }   // errno from the kernel
  if (release_eventfd >= 0) {
    struct rose_slot_watch w;
    memset(&w, 0, sizeof(w));
    w.node_id = (uint32_t)loan.arena_node;
    w.slot_id = im.slot_id;
    w.eventfd = release_eventfd;
    if (ioctl(info->ctx->rose_fd, ROSE_SLOT_WATCH, &w) < 0) {
      // Undo the import: the caller asked for a notification it will not get.
      const int e = errno;
      struct rose_p2_free fr;
      memset(&fr, 0, sizeof(fr));
      fr.node_id = (uint32_t)loan.arena_node;
      fr.payload_off = im.payload_off;
      ioctl(info->ctx->rose_fd, ROSE_FREE_SLOT, &fr);
      errno = e;
      return -1;
    }
  }

  uint8_t * at = reinterpret_cast<uint8_t *>(
    (uintptr_t)(ROSE_NODE_BASE_VADDR(loan.arena_node) + im.payload_off));
  vec->begin = at;
  vec->end = at + size;
  vec->cap = at + size;
  loan.adopted[loan.nadopted] = (uint64_t)(uintptr_t)at;
  loan.adopted_member[loan.nadopted] = vector_member;
  loan.nadopted++;
  return 0;
}
