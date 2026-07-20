// SPDX-License-Identifier: Apache-2.0
#include <sys/ioctl.h>

#include <cstring>
#include <new>

#include "rcutils/strdup.h"
#include "rmw/allocators.h"
#include "rmw/error_handling.h"
#include "rmw/rmw.h"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_context.hpp"
#include "rmw_rose_cpp/rose_types.hpp"
#include "rmw_rose_cpp/rose_node_map.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"
#include "rmw_rose_cpp/rose_delegate.hpp"

/*
 * The heap hook (librose_heaphook.so) is injected via LD_PRELOAD. When present,
 * it exports rose_heaphook_attach(fd, node_id); we call it right after creating
 * a node so the hook knows which /dev/rose fd and node band to route large
 * allocations into. Weak symbol: the rmw still links and runs when the hook is
 * NOT preloaded (attach is then null → skipped, no publisher-side zero-copy).
 */
extern "C" void rose_heaphook_attach(int fd, int node_id) __attribute__((weak));

extern "C"
{

rmw_node_t *
rmw_create_node(rmw_context_t * context, const char * name, const char * namespace_)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(context, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(name, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(namespace_, nullptr);
  if (context->implementation_identifier != rose_identifier) {
    RMW_SET_ERROR_MSG("expected rose context");
    return nullptr;
  }
  auto ctx = reinterpret_cast<RoseContextImpl *>(context->impl);

  struct rose_node_info kinfo;
  memset(&kinfo, 0, sizeof(kinfo));
  strncpy(kinfo.name, name, ROSE_NODE_NAME_MAX - 1);
  if (ioctl(ctx->rose_fd, ROSE_CREATE_NODE, &kinfo) < 0) {
    RMW_SET_ERROR_MSG("ROSE_CREATE_NODE ioctl failed");
    return nullptr;
  }

  /* Map this node's arena at its fixed band. Everything downstream — the heap
   * hook writing message payloads, the publish path flattening the message
   * master — dereferences band addresses, so the mapping must exist before
   * either can run. The kernel does not install it from CREATE_NODE; the
   * explicit MAP_NODE + mmap sequence here does (see rose_node_map.hpp). */
  if (!rose_map_node_band(ctx->rose_fd, (uint32_t)kinfo.node_id, nullptr, nullptr)) {
    ioctl(ctx->rose_fd, ROSE_DESTROY_NODE, (unsigned long)kinfo.node_id);
    RMW_SET_ERROR_MSG("failed to map node arena band");
    return nullptr;
  }

  /* Turn on allocation routing for this process's large mallocs. If the hook is
   * not preloaded, rose_heaphook_attach is null (weak) and we skip it. */
  if (rose_heaphook_attach) {
    rose_heaphook_attach(ctx->rose_fd, kinfo.node_id);
  }

  /* Twin node on the fallback rmw: services, graph and non-routed topics for
   * this node live there. Created against the twin context from rmw_init. */
  auto & dlg = rose_delegate();
  rmw_node_t * fts_node = dlg.create_node(&ctx->fts_context, name, namespace_);
  if (!fts_node) {
    ioctl(ctx->rose_fd, ROSE_DESTROY_NODE, (unsigned long)kinfo.node_id);
    RMW_SET_ERROR_MSG("rose delegate: fastrtps create_node failed");
    return nullptr;
  }

  rmw_node_t * node = rmw_node_allocate();
  if (!node) {
    RMW_SET_ERROR_MSG("failed to allocate node");
    return nullptr;
  }

  auto info = new (std::nothrow) RoseNodeInfo();
  if (!info) {
    rmw_node_free(node);
    RMW_SET_ERROR_MSG("failed to allocate node impl");
    return nullptr;
  }

  info->ctx = ctx;
  info->node_id = kinfo.node_id;
  info->fts_node = fts_node;
  
  // Graph changes are the delegate's discovery events; borrow its guard.
  // Owned by the twin node — do not destroy it ourselves.
  info->graph_guard_condition = const_cast<rmw_guard_condition_t *>(
    rose_delegate().node_get_graph_guard_condition(fts_node));
  if (!info->graph_guard_condition) {
    rose_delegate().destroy_node(fts_node);
    ioctl(ctx->rose_fd, ROSE_DESTROY_NODE, (unsigned long)kinfo.node_id);
    delete info;
    rmw_node_free(node);
    RMW_SET_ERROR_MSG("delegate graph guard condition unavailable");
    return nullptr;
  }

  node->implementation_identifier = rose_identifier;
  node->data = info;
  node->context = context;

  rcutils_allocator_t alloc = rcutils_get_default_allocator();
  node->name = rcutils_strdup(name, alloc);
  node->namespace_ = rcutils_strdup(namespace_, alloc);
  if (!node->name || !node->namespace_) {
    rmw_destroy_node(node);
    RMW_SET_ERROR_MSG("failed to copy node name/namespace");
    return nullptr;
  }
  return node;
}

rmw_ret_t
rmw_destroy_node(rmw_node_t * node)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  if (node->implementation_identifier != rose_identifier) {
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }
  auto info = static_cast<RoseNodeInfo *>(node->data);
  if (info) {
    if (info->fts_node) {
      rose_delegate().destroy_node(info->fts_node);
    }
    if (info->ctx) {
      ioctl(info->ctx->rose_fd, ROSE_DESTROY_NODE, (unsigned long)info->node_id);
    }
    delete info;
  }
  rcutils_allocator_t alloc = rcutils_get_default_allocator();
  if (node->name) {
    alloc.deallocate(const_cast<char *>(node->name), alloc.state);
  }
  if (node->namespace_) {
    alloc.deallocate(const_cast<char *>(node->namespace_), alloc.state);
  }
  rmw_node_free(node);
  return RMW_RET_OK;
}

const rmw_guard_condition_t *
rmw_node_get_graph_guard_condition(const rmw_node_t * node)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, nullptr);
  auto info = static_cast<RoseNodeInfo *>(node->data);
  if (!info) {
    return nullptr;
  }
  return info->graph_guard_condition;
}

}  // extern "C"
