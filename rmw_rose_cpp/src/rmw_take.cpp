// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#include <errno.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cstdlib>
#include <time.h>
#include <cstring>
#include <mutex>

#include "rmw/error_handling.h"
#include "rmw/rmw.h"
#include "rose_trace.hpp"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_types.hpp"
#include "rmw_rose_cpp/rose_introspection.hpp"
#include "rmw_rose_cpp/rose_node_map.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"
#include "rmw_rose_cpp/rose_delegate.hpp"

/* Provided by librose_heaphook.so when preloaded; weak so rmw runs without it
 * (no hook means no arena routing to suspend in the first place). */
extern "C" void rose_heaphook_route_suspend(void) __attribute__((weak));
extern "C" void rose_heaphook_route_resume(void) __attribute__((weak));

namespace
{

/* Clear the wakeup eventfd.
 *
 * ONE read, not a drain loop. The fd is created without EFD_SEMAPHORE, so a
 * single read returns the whole accumulated count and zeroes the counter; a
 * second read could only return EAGAIN and would cost every take a syscall
 * for nothing.
 *
 * Losing the count is fine: readiness is authoritative in the kernel's topic
 * table, and the kernel re-signals while anything remains unread. The eventfd
 * only wakes the waiter. */
void drain_wakeup(int efd)
{
  uint64_t v;
  (void)!read(efd, &v, sizeof(v));
}

/* ROSE_TAKE_FOLD (default 1): the drain above and the RETURN_SLOT_P2 that
 * follows every message ride on the TAKE ioctl (ROSE_P2_TAKE_DRAIN,
 * ROSE_P2_TAKE_RETURN). 0 keeps the four-syscall shape, so it stays measurable. */
static bool take_fold_enabled()
{
  static const bool v = [] {
      const char * e = std::getenv("ROSE_TAKE_FOLD");
      return !(e && e[0] == '0');
    }();
  return v;
}

/* Bridge wait path only: its epoll is edge-triggered and the bridge thread does
 * not read the eventfd, so with a backlog there is no new edge after the first
 * message. After a take, if the (semaphore) eventfd still has a count, put it
 * back and trigger the bridge guard condition so the executor comes round
 * again. Costs syscalls only while a backlog exists, on the fallback path. */
static void bridge_backlog_nudge(RoseSubscriptionInfo * info)
{
  if (rose_direct_wait_enabled() || !info->bridge_gc || info->eventfd < 0) {
    return;
  }
  uint64_t v = 0;
  if (::read(info->eventfd, &v, sizeof(v)) == (ssize_t)sizeof(v)) {
    (void)!::write(info->eventfd, &v, sizeof(v));
    rose_delegate().trigger_guard_condition(info->bridge_gc);
  }
}

/* The reader is done with (node, slot). Folded: parked for the next take, unless
 * one is already parked (several loans returned between takes), in which case
 * the older one goes back now. Unfolded: RETURN_SLOT_P2, as before. */
static void release_taken(RoseSubscriptionInfo * info, uint32_t node, uint32_t slot)
{
  if (take_fold_enabled()) {
    std::lock_guard<std::mutex> lk(info->pending_mutex);
    if (!info->pending_valid) {
      info->pending_valid = true;
      info->pending_node = node;
      info->pending_slot = slot;
      return;
    }
  }
  struct rose_p2_return rt;
  memset(&rt, 0, sizeof(rt));
  rt.src_node_id = node;
  rt.slot_id = slot;
  ioctl(info->ctx->rose_fd, ROSE_RETURN_SLOT_P2, &rt);
}

/* Before a TAKE: attach the parked return and ask for the in-kernel drain, or,
 * unfolded, drain from here as rmw always did. */
static void arm_take(RoseSubscriptionInfo * info, struct rose_p2_take & tm)
{
  if (!take_fold_enabled()) {
    drain_wakeup(info->eventfd);
    return;
  }
  tm.flags = ROSE_P2_TAKE_DRAIN;
  std::lock_guard<std::mutex> lk(info->pending_mutex);
  if (info->pending_valid) {
    tm.flags |= ROSE_P2_TAKE_RETURN;
    tm.ret_node_id = info->pending_node;
    tm.ret_slot_id = info->pending_slot;
    info->pending_valid = false;
  }
}

}  // namespace

void rose_take_attach_return(RoseSubscriptionInfo * info, struct rose_p2_take & tm)
{
  std::lock_guard<std::mutex> lk(info->pending_mutex);
  if (info->pending_valid) {
    tm.flags |= ROSE_P2_TAKE_RETURN;
    tm.ret_node_id = info->pending_node;
    tm.ret_slot_id = info->pending_slot;
    info->pending_valid = false;
  }
}

/* The message an asynchronous take delivered, if one is stashed. */
static bool take_stashed(RoseSubscriptionInfo * info, struct rose_p2_take & tm)
{
  if (!info->uring_ready) {
    return false;
  }
  tm = info->uring_result;
  info->uring_ready = false;
  return true;
}

void rose_uring_forget(RoseSubscriptionInfo * info)
{
  RoseContextImpl * ctx = info->ctx;
  if (info->uring_ready) {
    /* Delivered, never consumed: the slot is pinned for us. */
    struct rose_p2_return rt;
    memset(&rt, 0, sizeof(rt));
    rt.src_node_id = info->uring_result.src_node_id;
    rt.slot_id = info->uring_result.slot_id;
    ioctl(ctx->rose_fd, ROSE_RETURN_SLOT_P2, &rt);
    info->uring_ready = false;
  }
  if (!info->uring_inflight || !ctx->uring.ok()) {
    return;
  }
  /* UNSUBSCRIBE (done by the caller) completed the parked take with
   * -ECANCELED; reap until that completion is seen, so no CQE ever names this
   * subscription after it is freed. */
  std::lock_guard<std::mutex> ul(ctx->uring_mutex);
  for (int tries = 0; info->uring_inflight && tries < 50; ++tries) {
    struct timespec ts{0, 20000000};
    ctx->uring.enter(1, &ts);
    rose_uring_reap(ctx);
  }
}

void rose_flush_pending_return(RoseSubscriptionInfo * info)
{
  uint32_t node, slot;
  {
    std::lock_guard<std::mutex> lk(info->pending_mutex);
    if (!info->pending_valid) {
      return;
    }
    info->pending_valid = false;
    node = info->pending_node;
    slot = info->pending_slot;
  }
  struct rose_p2_return rt;
  memset(&rt, 0, sizeof(rt));
  rt.src_node_id = node;
  rt.slot_id = slot;
  ioctl(info->ctx->rose_fd, ROSE_RETURN_SLOT_P2, &rt);
}

namespace
{

/*
 * Make `node_id`'s arena readable in this process (lazy mapping) via the
 * canonical MAP_NODE + mmap sequence in rose_node_map.hpp.
 *
 * The context-wide cache exists because a band can only be installed once
 * per address space and every subscription in the process shares it. "Already
 * mapped" outcomes (another thread won the race, or this process owns other
 * nodes we cannot enumerate here) are folded into success by the helper.
 *
 * The subscriber's own band gets no short-circuit: rmw_create_subscription maps
 * nothing, so every source node, this one included, resolves the same way.
 */
bool ensure_node_mapped(RoseContextImpl * ctx, uint32_t node_id)
{
  std::lock_guard<std::mutex> lock(ctx->mapped_nodes_mutex);
  if (ctx->mapped_nodes.count(node_id) != 0) {
    return true;
  }

  uint64_t base = 0;
  uint64_t size = 0;
  if (!rose_map_node_band(ctx->rose_fd, node_id, &base, &size)) {
    return false;
  }

  ctx->mapped_nodes[node_id] = RoseMappedNode{base, size};
  return true;
}

// State threaded through restore_message's ensure-mapped callback.
struct EnsureState
{
  RoseContextImpl * ctx;
};

// Callback for VAR_ARENA_REF entries: derive the owning node from the fixed
// per-node band layout and map its arena on demand. A payload referenced by a
// message master may live in a different slot of the same source arena or, in
// principle, another node's; the band arithmetic covers both.
bool ensure_ref_mapped(uint64_t vaddr, uint64_t length, void * user)
{
  auto * st = static_cast<EnsureState *>(user);
  if (vaddr < ROSE_SYSTEM_BASE || vaddr + length > ROSE_SYSTEM_END) {
    return false;  // not a node-arena address: refuse to touch it
  }
  const uint32_t node_id =
    (uint32_t)((vaddr - ROSE_SYSTEM_BASE) / ROSE_NODE_STRIDE);
  return ensure_node_mapped(st->ctx, node_id);
}

rmw_ret_t take_impl(
  RoseSubscriptionInfo * info, void * ros_message, bool * taken,
  rmw_message_info_t * message_info)
{
  *taken = false;

  if (!info || !info->ctx) {
    RMW_SET_ERROR_MSG("subscription not initialized");
    return RMW_RET_ERROR;
  }
  const int fd = info->ctx->rose_fd;

  struct rose_p2_take tm;
  memset(&tm, 0, sizeof(tm));
  if (!take_stashed(info, tm)) {
    tm.topic_id = (uint32_t)info->topic.topic_id;
    tm.sub_id   = (uint32_t)info->sub_id;
    arm_take(info, tm);

    const uint64_t t_take_call = rose_trace::enabled() ? rose_trace::now() : 0;
    if (ioctl(fd, ROSE_TAKE_P2, &tm) < 0) {
      // "Nothing new" is rc 0 with taken == 0. A negative rc is a real failure:
      // bad topic or sub id, a subscription this fd does not own, EFAULT.
      RMW_SET_ERROR_MSG_WITH_FORMAT_STRING("ROSE_TAKE_P2 failed: %s", strerror(errno));
      return RMW_RET_ERROR;
    }
    if (!tm.taken) {
      return RMW_RET_OK;   // nothing available
    }
    if (t_take_call) {
      rose_trace::rec_at(rose_trace::TAKE_CALL, t_take_call, tm.topic_id, tm.seq);
      rose_trace::rec(rose_trace::TAKE_RET, tm.topic_id, tm.seq);
    }
  }
  bridge_backlog_nudge(info);

  // The message master lives in the source node's arena; map it on first
  // contact with that node.
  if (!ensure_node_mapped(info->ctx, tm.src_node_id)) {
    release_taken(info, tm.src_node_id, tm.slot_id);
    RMW_SET_ERROR_MSG("failed to map source node arena");
    return RMW_RET_ERROR;
  }

  // Rebuild an owned message: fixed image + inline vars from the master slot,
  // arena-referenced payloads copied out of the source arena (the
  // subscriber-side single copy). Referenced bands are mapped on demand by
  // the callback.
  // The rebuilt message is application-owned: rclcpp destroys it and it is
  // never published, so its buffers gain nothing from living at a shared
  // vaddr. Keep them out of the arena — otherwise every received pointcloud
  // costs an ALLOC/FREE round trip for a 3 MB buffer nobody shares, and
  // burns ring space the publisher needs. Reads from the source arena are
  // unaffected; only this thread's allocations are diverted.
  EnsureState st{info->ctx};
  if (rose_heaphook_route_suspend) {
    rose_heaphook_route_suspend();
  }
  /* A loanable-only slot carries no wire image to restore from, so copy out of
   * the object image instead. Both shapes are valid input; the branch is simply
   * on which one publish chose to emit (rmw_publish.cpp writes one image, not
   * both, because a duplicate would double the slot and with it the page-fault
   * count). */
  const auto * seg0 = reinterpret_cast<const uint8_t *>((uintptr_t)tm.vaddr);
  const bool ok = rose::loanable_offset(seg0)
    ? rose::copy_loanable_message(
        info->members, seg0, ros_message, ensure_ref_mapped, &st)
    : rose::restore_message(
        info->members, seg0, tm.msg_size, ros_message, ensure_ref_mapped, &st);
  if (rose_heaphook_route_resume) {
    rose_heaphook_route_resume();
  }

  // Always release the taken slot, success or not; the copy above is the
  // lifetime boundary for this subscriber.
  release_taken(info, tm.src_node_id, tm.slot_id);

  if (!ok) {
    RMW_SET_ERROR_MSG("restore_message failed");
    return RMW_RET_ERROR;
  }

  if (message_info) {
    memset(message_info, 0, sizeof(*message_info));
    message_info->publisher_gid.implementation_identifier = rose_identifier;
    // (topic_id, source node id): the pair rmw_create_publisher put in its gid.
    memcpy(message_info->publisher_gid.data, &info->topic.topic_id, sizeof(int));
    memcpy(message_info->publisher_gid.data + sizeof(int), &tm.src_node_id, sizeof(uint32_t));
  }

  *taken = true;
  return RMW_RET_OK;
}

/*
 * Loaned take: hand the reader a pointer straight into the publisher's arena.
 *
 * The slot carries a loanable object image - a real C++ object whose containers
 * point at arena addresses, which mean the same thing here because node arenas
 * map at fixed bands. So there is nothing to rebuild and nothing to copy: 3 MB
 * of PointCloud2 is delivered as one pointer. rclcpp wraps it in a shared_ptr
 * with a no-op deleter and returns it when the callback ends.
 *
 * Unlike the owned path the slot is NOT returned here; it stays pinned until the
 * loan comes back, which is what stops the publisher's ring from lapping memory
 * the reader is still looking at.
 *
 * If the slot has no loanable image, fall back to building an owned message and
 * loaning that instead - same cost as the owned path, and return_loaned destroys
 * it since the memory is then rmw's own.
 */
rmw_ret_t take_loaned_impl(
  RoseSubscriptionInfo * info, void ** loaned_message, bool * taken,
  rmw_message_info_t * message_info)
{
  *taken = false;
  *loaned_message = nullptr;

  if (!info || !info->ctx) {
    RMW_SET_ERROR_MSG("subscription not initialized");
    return RMW_RET_ERROR;
  }
  const int fd = info->ctx->rose_fd;

  struct rose_p2_take tm;
  memset(&tm, 0, sizeof(tm));
  if (!take_stashed(info, tm)) {
    tm.topic_id = (uint32_t)info->topic.topic_id;
    tm.sub_id   = (uint32_t)info->sub_id;
    arm_take(info, tm);

    const uint64_t t_take_call = rose_trace::enabled() ? rose_trace::now() : 0;
    if (ioctl(fd, ROSE_TAKE_P2, &tm) < 0) {
      RMW_SET_ERROR_MSG_WITH_FORMAT_STRING("ROSE_TAKE_P2 failed: %s", strerror(errno));
      return RMW_RET_ERROR;
    }
    if (!tm.taken) {
      return RMW_RET_OK;   // nothing available
    }
    if (t_take_call) {
      rose_trace::rec_at(rose_trace::TAKE_CALL, t_take_call, tm.topic_id, tm.seq);
      rose_trace::rec(rose_trace::TAKE_RET, tm.topic_id, tm.seq);
    }
  }
  bridge_backlog_nudge(info);

  auto return_slot = [&]() {
      release_taken(info, tm.src_node_id, tm.slot_id);
    };

  if (!ensure_node_mapped(info->ctx, tm.src_node_id)) {
    return_slot();
    RMW_SET_ERROR_MSG("failed to map source node arena");
    return RMW_RET_ERROR;
  }

  const auto * seg = reinterpret_cast<const uint8_t *>((uintptr_t)tm.vaddr);
  EnsureState st{info->ctx};
  void * result = nullptr;
  void * owned = nullptr;

  const uint32_t loan_off = rose::loanable_offset(seg);
  if (loan_off != 0 && loan_off < tm.msg_size) {
    // Zero-copy path. Every arena band the image points into must be readable
    // before the reader dereferences it.
    /* A loanable-only slot has no VarEntry table, so the bands to map are read
     * off the live object rather than out of one. */
    if (!rose::map_image_refs_live(
          info->members, seg + loan_off, ensure_ref_mapped, &st))
    {
      return_slot();
      RMW_SET_ERROR_MSG("failed to map a referenced node arena");
      return RMW_RET_ERROR;
    }
    result = const_cast<uint8_t *>(seg) + loan_off;
  } else {
    // Fallback: build an owned message and loan it. Keep its buffers out of
    // the arena for the same reason the owned take path does.
    if (!info->members->init_function) {
      return_slot();
      RMW_SET_ERROR_MSG("type support has no init_function for a loan fallback");
      return RMW_RET_ERROR;
    }
    owned = malloc(info->members->size_of_);
    if (!owned) {
      return_slot();
      return RMW_RET_BAD_ALLOC;
    }
    if (rose_heaphook_route_suspend) {
      rose_heaphook_route_suspend();
    }
    info->members->init_function(
      owned, rosidl_runtime_cpp::MessageInitialization::ALL);
    // Reached when the slot has no loanable image (publish emitted the
    // flattened one, so restore is the right reader) or when the recorded
    // offset lies at or past msg_size; a corrupt offset fails inside restore
    // instead of being dereferenced.
    const bool ok = rose::restore_message(
      info->members, seg, tm.msg_size, owned, ensure_ref_mapped, &st);
    if (rose_heaphook_route_resume) {
      rose_heaphook_route_resume();
    }
    if (!ok) {
      if (info->members->fini_function) {
        info->members->fini_function(owned);
      }
      free(owned);
      return_slot();
      RMW_SET_ERROR_MSG("restore_message failed building a loan fallback");
      return RMW_RET_ERROR;
    }
    result = owned;
  }

  {
    std::lock_guard<std::mutex> lock(info->loans_mutex);
    info->loans[result] =
      RoseSubscriptionInfo::Loan{tm.src_node_id, tm.slot_id, owned};
  }

  if (message_info) {
    memset(message_info, 0, sizeof(*message_info));
    message_info->publisher_gid.implementation_identifier = rose_identifier;
    // (topic_id, source node id): the pair rmw_create_publisher put in its gid.
    memcpy(message_info->publisher_gid.data, &info->topic.topic_id, sizeof(int));
    memcpy(message_info->publisher_gid.data + sizeof(int), &tm.src_node_id, sizeof(uint32_t));
  }

  *loaned_message = result;
  *taken = true;
  return RMW_RET_OK;
}

}  // namespace

extern "C"
{

rmw_ret_t
rmw_take(
  const rmw_subscription_t * subscription,
  void * ros_message,
  bool * taken,
  rmw_subscription_allocation_t * allocation)
{
  (void)allocation;
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(ros_message, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(taken, RMW_RET_INVALID_ARGUMENT);
  if (subscription->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().take(subscription, ros_message, taken, allocation);
  }
  if (subscription->implementation_identifier != rose_identifier) {
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }
  auto info = static_cast<RoseSubscriptionInfo *>(subscription->data);
  return take_impl(info, ros_message, taken, nullptr);
}

rmw_ret_t
rmw_take_with_info(
  const rmw_subscription_t * subscription,
  void * ros_message,
  bool * taken,
  rmw_message_info_t * message_info,
  rmw_subscription_allocation_t * allocation)
{
  (void)allocation;
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(ros_message, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(taken, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(message_info, RMW_RET_INVALID_ARGUMENT);
  if (subscription->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().take_with_info(
      subscription, ros_message, taken, message_info, allocation);
  }
  if (subscription->implementation_identifier != rose_identifier) {
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }
  auto info = static_cast<RoseSubscriptionInfo *>(subscription->data);
  return take_impl(info, ros_message, taken, message_info);
}

rmw_ret_t
rmw_take_loaned_message(
  const rmw_subscription_t * subscription,
  void ** loaned_message,
  bool * taken,
  rmw_subscription_allocation_t * allocation)
{
  return rmw_take_loaned_message_with_info(
    subscription, loaned_message, taken, nullptr, allocation);
}

rmw_ret_t
rmw_take_loaned_message_with_info(
  const rmw_subscription_t * subscription,
  void ** loaned_message,
  bool * taken,
  rmw_message_info_t * message_info,
  rmw_subscription_allocation_t * allocation)
{
  (void)allocation;
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(loaned_message, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(taken, RMW_RET_INVALID_ARGUMENT);
  if (subscription->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().take_loaned_message_with_info(
      subscription, loaned_message, taken, message_info, allocation);
  }
  if (subscription->implementation_identifier != rose_identifier) {
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }
  auto info = static_cast<RoseSubscriptionInfo *>(subscription->data);
  return take_loaned_impl(info, loaned_message, taken, message_info);
}

rmw_ret_t
rmw_return_loaned_message_from_subscription(
  const rmw_subscription_t * subscription,
  void * loaned_message)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(loaned_message, RMW_RET_INVALID_ARGUMENT);
  if (subscription->implementation_identifier == rose_delegate().identifier) {
    return rose_delegate().return_loaned_message_from_subscription(
      subscription, loaned_message);
  }
  if (subscription->implementation_identifier != rose_identifier) {
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }
  auto info = static_cast<RoseSubscriptionInfo *>(subscription->data);
  if (!info || !info->ctx) {
    RMW_SET_ERROR_MSG("subscription not initialized");
    return RMW_RET_ERROR;
  }

  RoseSubscriptionInfo::Loan loan;
  {
    std::lock_guard<std::mutex> lock(info->loans_mutex);
    auto it = info->loans.find(loaned_message);
    if (it == info->loans.end()) {
      RMW_SET_ERROR_MSG("pointer was not loaned by this subscription");
      return RMW_RET_INVALID_ARGUMENT;
    }
    loan = it->second;
    info->loans.erase(it);
  }

  // Destroy the fallback copy, if that is what we loaned. The zero-copy image
  // is raw arena bytes: no constructor ran on it, so none may be undone.
  if (loan.owned) {
    if (info->members->fini_function) {
      info->members->fini_function(loan.owned);
    }
    free(loan.owned);
  }

  // Unpin the slot: the reader is done, so the publisher's ring may reuse it.
  release_taken(info, loan.src_node_id, loan.slot_id);
  return RMW_RET_OK;
}

}  // extern "C"

/* Export the payload of a message this subscription has taken as a read-only
 * dma-buf, so a device can consume the message where it lies - an accelerator
 * reading its input straight out of topic memory, with no copy into a runtime
 * buffer. The counterpart of rose_export_loaned_dmabuf() on the publisher side:
 * that one hands a device a slot to fill, this one hands a device a message to
 * read. The message must have come from rmw_take_loaned_message (the zero-copy
 * take; a fallback copy has no arena pages and is refused with ENODATA), and
 * the fd may outlive the loan: the kernel pins the payload until the device
 * closes it, so a slow device holds the publisher's arena like a slow reader.
 * Whether the payload sits in the publisher's slot, a slot it references, or a
 * buffer it adopted from another device makes no difference here.
 *
 * Returns the fd, or -1 with errno: ENOENT (not a loaned message of this
 * subscription), ENODATA (no arena-resident payload), ENOTSUP (module without
 * reader export), EPERM/EINVAL from the kernel. Resolve it through a handle on
 * the loaded rmw (dlopen RTLD_NOLOAD + dlsym), as for the other entry points. */
extern "C" __attribute__((visibility("default")))
int rose_export_taken_dmabuf(const rmw_subscription_t * subscription,
                             const void * loaned_message)
{
  if (!subscription || !loaned_message) { errno = EINVAL; return -1; }
  auto info = static_cast<RoseSubscriptionInfo *>(subscription->data);
  if (!info || !info->ctx || !info->members) { errno = EINVAL; return -1; }
  if (!(info->ctx->kernel.features & ROSE_FEAT_READER_EXPORT)) { errno = ENOTSUP; return -1; }

  RoseSubscriptionInfo::Loan loan;
  {
    std::lock_guard<std::mutex> lock(info->loans_mutex);
    auto it = info->loans.find(const_cast<void *>(loaned_message));
    if (it == info->loans.end()) { errno = ENOENT; return -1; }
    loan = it->second;
  }
  if (loan.owned) { errno = ENODATA; return -1; }   // rmw-built copy, not arena bytes

  // The payload: a fixed uint8[N] inline in the struct, or the live extent of
  // the message's largest primitive sequence.
  const uint8_t * obj = static_cast<const uint8_t *>(loaned_message);
  const uint8_t * ptr = nullptr;
  uint64_t len = 0;
  const uint64_t pay_off = rose::payload_member_offset(info->members);
  if (pay_off) {
    ptr = obj + pay_off;
    len = info->members->size_of_ - pay_off;
  } else {
    ptr = rose::live_payload_span(info->members, obj, &len);
  }
  if (!ptr || !len) { errno = ENODATA; return -1; }

  const uint64_t base = ROSE_NODE_BASE_VADDR(loan.src_node_id);
  const uint64_t v = (uint64_t)(uintptr_t)ptr;
  if (v < base || v >= base + ROSE_NODE_STRIDE) { errno = EFAULT; return -1; }
  const uint64_t page = (uint64_t)sysconf(_SC_PAGESIZE);
  if ((v - base) % page) { errno = EPROTO; return -1; }   // publish aligns payloads

  struct rose_p2_dmabuf ex;
  memset(&ex, 0, sizeof(ex));
  ex.node_id = loan.src_node_id;
  ex.slot_id = loan.slot_id;
  ex.flags = ROSE_DMABUF_SUBRANGE | ROSE_DMABUF_READER;
  ex.payload_off = v - base;
  ex.size = (len + page - 1) & ~(page - 1);
  if (ioctl(info->ctx->rose_fd, ROSE_EXPORT_DMABUF, &ex) < 0) { return -1; }
  return ex.fd;
}
