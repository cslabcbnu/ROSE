// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
//
// Graph queries: the delegate's answer merged with the kernel's. Topics on the
// ROSE data plane never enter DDS discovery, so the delegate does not know
// them; ROSE_GET_TOPICS lists them with their type and the kernel's own
// publisher/subscriber counts, and the two lists are joined by name (a topic
// routed to ROSE has no DDS endpoints, and vice versa). Nodes need no merge:
// every node has a delegate twin (RoseNodeInfo::fts_node) and is discoverable
// through it, so node-name queries go to the delegate alone.
#include <sys/ioctl.h>

#include <cstring>
#include <string>
#include <vector>

#include "rcutils/allocator.h"
#include "rcutils/strdup.h"
#include "rcutils/types/string_array.h"
#include "rmw/error_handling.h"
#include "rmw/names_and_types.h"
#include "rmw/rmw.h"
#include "rmw/get_topic_names_and_types.h"

#include "rmw_rose_cpp/rose_context.hpp"
#include "rmw_rose_cpp/rose_delegate.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"
#include "rmw_rose_cpp/rose_types.hpp"

namespace
{
RoseNodeInfo * info_of(const rmw_node_t * node)
{
  return static_cast<RoseNodeInfo *>(node->data);
}

// The kernel's topic list. Grows the buffer until the kernel's count fits;
// a module without ROSE_GET_TOPICS yields an empty list.
std::vector<struct rose_graph_topic> rose_topics(RoseContextImpl * ctx)
{
  std::vector<struct rose_graph_topic> v;
  if (!ctx || !(ctx->kernel.features & ROSE_FEAT_GRAPH)) {
    return v;
  }
  v.resize(64);
  for (int attempt = 0; attempt < 4; ++attempt) {
    struct rose_get_topics gt;
    memset(&gt, 0, sizeof(gt));
    gt.entries = (uint64_t)(uintptr_t)v.data();
    gt.capacity = (uint32_t)v.size();
    if (ioctl(ctx->rose_fd, ROSE_GET_TOPICS, &gt) < 0) {
      v.clear();
      return v;
    }
    if (gt.count <= v.size()) {
      v.resize(gt.count);
      return v;
    }
    v.resize(gt.count + 16);
  }
  v.clear();
  return v;
}

size_t rose_count(RoseContextImpl * ctx, const char * topic_name, bool publishers)
{
  for (const auto & t : rose_topics(ctx)) {
    if (strcmp(t.name, topic_name) == 0) {
      return publishers ? t.publisher_count : t.subscriber_count;
    }
  }
  return 0;
}

bool has_name(const rmw_names_and_types_t & nt, const char * name)
{
  for (size_t i = 0; i < nt.names.size; ++i) {
    if (nt.names.data[i] && strcmp(nt.names.data[i], name) == 0) {
      return true;
    }
  }
  return false;
}
}  // namespace

extern "C"
{

rmw_ret_t
rmw_count_publishers(
  const rmw_node_t * node, const char * topic_name, size_t * count)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(topic_name, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(count, RMW_RET_INVALID_ARGUMENT);
  auto info = info_of(node);
  if (!info || !info->fts_node) {
    RMW_SET_ERROR_MSG("node has no delegate twin");
    return RMW_RET_ERROR;
  }
  rmw_ret_t rc = rose_delegate().count_publishers(info->fts_node, topic_name, count);
  if (rc == RMW_RET_OK) {
    *count += rose_count(info->ctx, topic_name, true);
  }
  return rc;
}

rmw_ret_t
rmw_count_subscribers(
  const rmw_node_t * node, const char * topic_name, size_t * count)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(topic_name, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(count, RMW_RET_INVALID_ARGUMENT);
  auto info = info_of(node);
  if (!info || !info->fts_node) {
    RMW_SET_ERROR_MSG("node has no delegate twin");
    return RMW_RET_ERROR;
  }
  rmw_ret_t rc = rose_delegate().count_subscribers(info->fts_node, topic_name, count);
  if (rc == RMW_RET_OK) {
    *count += rose_count(info->ctx, topic_name, false);
  }
  return rc;
}

rmw_ret_t
rmw_get_topic_names_and_types(
  const rmw_node_t * node,
  rcutils_allocator_t * allocator,
  bool no_demangle,
  rmw_names_and_types_t * topic_names_and_types)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(allocator, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(topic_names_and_types, RMW_RET_INVALID_ARGUMENT);
  auto info = info_of(node);
  if (!info || !info->fts_node) {
    RMW_SET_ERROR_MSG("node has no delegate twin");
    return RMW_RET_ERROR;
  }

  // The delegate's list first, into a scratch result.
  rmw_names_and_types_t dds = rmw_get_zero_initialized_names_and_types();
  rmw_ret_t rc = rose_delegate().get_topic_names_and_types(
    info->fts_node, allocator, no_demangle, &dds);
  if (rc != RMW_RET_OK) {
    return rc;
  }

  // ROSE topics the delegate does not know, with a type name to report.
  std::vector<struct rose_graph_topic> extra;
  for (const auto & t : rose_topics(info->ctx)) {
    if (t.type_name[0] && !has_name(dds, t.name)) {
      extra.push_back(t);
    }
  }
  if (extra.empty()) {
    *topic_names_and_types = dds;
    return RMW_RET_OK;
  }

  const size_t total = dds.names.size + extra.size();
  rc = rmw_names_and_types_init(topic_names_and_types, total, allocator);
  if (rc != RMW_RET_OK) {
    rmw_names_and_types_fini(&dds);
    return rc;
  }
  size_t k = 0;
  for (size_t i = 0; i < dds.names.size; ++i, ++k) {
    topic_names_and_types->names.data[k] = rcutils_strdup(dds.names.data[i], *allocator);
    if (rcutils_string_array_init(
        &topic_names_and_types->types[k], dds.types[i].size, allocator) != RCUTILS_RET_OK)
    {
      rmw_names_and_types_fini(topic_names_and_types);
      rmw_names_and_types_fini(&dds);
      return RMW_RET_BAD_ALLOC;
    }
    for (size_t j = 0; j < dds.types[i].size; ++j) {
      topic_names_and_types->types[k].data[j] = rcutils_strdup(dds.types[i].data[j], *allocator);
    }
  }
  for (const auto & t : extra) {
    topic_names_and_types->names.data[k] = rcutils_strdup(t.name, *allocator);
    if (rcutils_string_array_init(&topic_names_and_types->types[k], 1, allocator) !=
      RCUTILS_RET_OK)
    {
      rmw_names_and_types_fini(topic_names_and_types);
      rmw_names_and_types_fini(&dds);
      return RMW_RET_BAD_ALLOC;
    }
    topic_names_and_types->types[k].data[0] = rcutils_strdup(t.type_name, *allocator);
    ++k;
  }
  rmw_names_and_types_fini(&dds);
  return RMW_RET_OK;
}

rmw_ret_t
rmw_get_node_names(
  const rmw_node_t * node,
  rcutils_string_array_t * node_names,
  rcutils_string_array_t * node_namespaces)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  auto info = info_of(node);
  if (!info || !info->fts_node) {
    RMW_SET_ERROR_MSG("node has no delegate twin");
    return RMW_RET_ERROR;
  }
  return rose_delegate().get_node_names(info->fts_node, node_names, node_namespaces);
}

rmw_ret_t
rmw_get_node_names_with_enclaves(
  const rmw_node_t * node,
  rcutils_string_array_t * node_names,
  rcutils_string_array_t * node_namespaces,
  rcutils_string_array_t * enclaves)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  auto info = info_of(node);
  if (!info || !info->fts_node) {
    RMW_SET_ERROR_MSG("node has no delegate twin");
    return RMW_RET_ERROR;
  }
  return rose_delegate().get_node_names_with_enclaves(
    info->fts_node, node_names, node_namespaces, enclaves);
}

}  // extern "C"
