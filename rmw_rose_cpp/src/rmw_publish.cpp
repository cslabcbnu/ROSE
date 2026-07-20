// SPDX-License-Identifier: Apache-2.0
#include <sys/ioctl.h>

#include <cstring>

#include "rmw/error_handling.h"
#include "rmw/rmw.h"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_types.hpp"
#include "rmw_rose_cpp/rose_introspection.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"
#include "rmw_rose_cpp/rose_delegate.hpp"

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
 *   5. release   ROSE_FREE_SLOT hands our ownership back to the kernel; the
 *                slot survives as long as unreceiving subscribers remain
 *                (deferred-reclaim lifetime), then is reclaimed
 *
 * The slot's absolute payload address is node_base + payload_off. The alloc
 * ioctl carries no node id: the kernel resolves the calling fd's node, which
 * assumes one node per process — the same assumption the allocation hook
 * makes when it computes arena pointers.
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

  // 1) exact size of the master slot
  const uint64_t need = rose::measure_flatten_size(info->members, ros_message);
  if (need == 0) {
    RMW_SET_ERROR_MSG(
      "message type contains members outside the supported set "
      "(nested message / string sequence / wstring / bool sequence)");
    return RMW_RET_ERROR;
  }

  // 2) reserve the master slot in this node's arena
  struct rose_p2_alloc a;
  memset(&a, 0, sizeof(a));
  a.size = need;
  a.node_id = (uint32_t)info->node_id;

  if (ioctl(fd, ROSE_ALLOC_SLOT_P2, &a) < 0) {
    RMW_SET_ERROR_MSG("ROSE_ALLOC_SLOT_P2 failed");
    return RMW_RET_ERROR;
  }
  uint8_t * payload = reinterpret_cast<uint8_t *>(
    (uintptr_t)(ROSE_NODE_BASE_VADDR(info->node_id) + a.payload_off));

  // helper: give the slot back on any failure below
  auto release_slot = [&]() {
      struct rose_p2_free fr;
      memset(&fr, 0, sizeof(fr));
      fr.payload_off = a.payload_off;
      fr.node_id = (uint32_t)info->node_id;
      ioctl(fd, ROSE_FREE_SLOT, &fr);
    };

  // 3) flatten the master: fixed image + inline vars + arena references
  const uint64_t written =
    rose::flatten_message(info->members, ros_message, payload, need);
  if (written == 0) {
    release_slot();
    RMW_SET_ERROR_MSG("flatten failed");
    return RMW_RET_ERROR;
  }

  // 4) register the slot with the topic and wake subscribers. The kernel
  // lifetime-pins every referenced arena payload alongside the message slot,
  // so the publisher may free its message immediately after this returns.
  struct rose_p2_publish pm;
  memset(&pm, 0, sizeof(pm));
  pm.slot_id = a.slot_id;
  pm.topic_id = (uint32_t)info->topic.topic_id;
  pm.msg_size = written;
  pm.node_id = (uint32_t)info->node_id;
  const uint32_t nrefs = rose::collect_arena_refs(
    info->members, payload, pm.ref_vaddrs, ROSE_P2_MAX_REFS);
  if (nrefs == UINT32_MAX || nrefs > ROSE_P2_MAX_REFS) {
    release_slot();
    RMW_SET_ERROR_MSG("message references more arena payloads than the "
                      "publish ABI can lifetime-pin");
    return RMW_RET_ERROR;
  }

  pm.ref_count = nrefs;
  if (ioctl(fd, ROSE_PUBLISH_P2, &pm) < 0) {
    release_slot();
    RMW_SET_ERROR_MSG("ROSE_PUBLISH_P2 failed");
    return RMW_RET_ERROR;
  }
  info->seq = pm.seq;

  // 5) hand our ownership to the kernel. With unreceiving subscribers pending
  // the slot is deferred (kept alive) and reclaimed after the last
  // ROSE_RETURN_SLOT_P2; with none it is reclaimed immediately.
  release_slot();

  return RMW_RET_OK;
}

rmw_ret_t
rmw_publish_serialized_message(
  const rmw_publisher_t * publisher,
  const rmw_serialized_message_t * serialized_message,
  rmw_publisher_allocation_t * allocation)
{
  (void)publisher;
  (void)serialized_message;
  (void)allocation;
  return RMW_RET_UNSUPPORTED;  // ROSE never serializes
}

}  // extern "C"
