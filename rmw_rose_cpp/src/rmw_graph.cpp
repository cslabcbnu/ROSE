// SPDX-License-Identifier: Apache-2.0
#include <sys/ioctl.h>

#include <cstdlib>
#include <cstring>

#include "rcutils/allocator.h"
#include "rcutils/strdup.h"
#include "rcutils/types/string_array.h"
#include "rmw/error_handling.h"
#include "rmw/names_and_types.h"
#include "rmw/rmw.h"
#include "rmw/get_topic_names_and_types.h"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_context.hpp"
#include "rmw_rose_cpp/rose_types.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"

namespace
{
RoseContextImpl * ctx_of(const rmw_node_t * node)
{
  auto info = static_cast<RoseNodeInfo *>(node->data);
  return info ? info->ctx : nullptr;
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
  *count = 0;

  auto ctx = ctx_of(node);
  if (!ctx) {
    return RMW_RET_ERROR;
  }
  auto g = static_cast<struct rose_graph_topics *>(calloc(1, sizeof(struct rose_graph_topics)));
  if (!g) {
    return RMW_RET_BAD_ALLOC;
  }
  if (ioctl(ctx->rose_fd, ROSE_GET_TOPICS, g) == 0) {
    for (int i = 0; i < g->count; ++i) {
      if (g->topics[i].valid && strcmp(g->topics[i].name, topic_name) == 0) {
        *count = (size_t)g->topics[i].publisher_count;
        break;
      }
    }
  }
  free(g);
  return RMW_RET_OK;
}

rmw_ret_t
rmw_count_subscribers(
  const rmw_node_t * node, const char * topic_name, size_t * count)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(topic_name, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(count, RMW_RET_INVALID_ARGUMENT);
  *count = 0;

  auto ctx = ctx_of(node);
  if (!ctx) {
    return RMW_RET_ERROR;
  }
  auto g = static_cast<struct rose_graph_topics *>(calloc(1, sizeof(struct rose_graph_topics)));
  if (!g) {
    return RMW_RET_BAD_ALLOC;
  }
  if (ioctl(ctx->rose_fd, ROSE_GET_TOPICS, g) == 0) {
    for (int i = 0; i < g->count; ++i) {
      if (g->topics[i].valid && strcmp(g->topics[i].name, topic_name) == 0) {
        *count = (size_t)g->topics[i].subscriber_count;
        break;
      }
    }
  }
  free(g);
  return RMW_RET_OK;
}

rmw_ret_t
rmw_get_topic_names_and_types(
  const rmw_node_t * node,
  rcutils_allocator_t * allocator,
  bool no_demangle,
  rmw_names_and_types_t * topic_names_and_types)
{
  (void)no_demangle;
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(allocator, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(topic_names_and_types, RMW_RET_INVALID_ARGUMENT);

  auto ctx = ctx_of(node);
  if (!ctx) {
    return RMW_RET_ERROR;
  }
  auto g = static_cast<struct rose_graph_topics *>(calloc(1, sizeof(struct rose_graph_topics)));
  if (!g) {
    return RMW_RET_BAD_ALLOC;
  }
  if (ioctl(ctx->rose_fd, ROSE_GET_TOPICS, g) != 0) {
    free(g);
    return RMW_RET_ERROR;
  }

  int n = g->count;
  rmw_ret_t rc = rmw_names_and_types_init(topic_names_and_types, (size_t)n, allocator);
  if (rc != RMW_RET_OK) {
    free(g);
    return rc;
  }
  for (int i = 0; i < n; ++i) {
    topic_names_and_types->names.data[i] = rcutils_strdup(g->topics[i].name, *allocator);
    rcutils_ret_t sr =
      rcutils_string_array_init(&topic_names_and_types->types[i], 1, allocator);
    (void)sr;
    topic_names_and_types->types[i].data[0] =
      rcutils_strdup(g->topics[i].type_name, *allocator);
  }
  free(g);
  return RMW_RET_OK;
}

rmw_ret_t
rmw_get_node_names(
  const rmw_node_t * node,
  rcutils_string_array_t * node_names,
  rcutils_string_array_t * node_namespaces)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(node_names, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(node_namespaces, RMW_RET_INVALID_ARGUMENT);

  auto ctx = ctx_of(node);
  if (!ctx) {
    return RMW_RET_ERROR;
  }
  auto g = static_cast<struct rose_graph_nodes *>(calloc(1, sizeof(struct rose_graph_nodes)));
  if (!g) {
    return RMW_RET_BAD_ALLOC;
  }
  if (ioctl(ctx->rose_fd, ROSE_GET_NODES, g) != 0) {
    free(g);
    return RMW_RET_ERROR;
  }

  rcutils_allocator_t alloc = rcutils_get_default_allocator();
  int n = g->count;
  rcutils_string_array_init(node_names, (size_t)n, &alloc);
  rcutils_string_array_init(node_namespaces, (size_t)n, &alloc);
  for (int i = 0; i < n; ++i) {
    node_names->data[i] = rcutils_strdup(g->nodes[i].name, alloc);
    node_namespaces->data[i] = rcutils_strdup(g->nodes[i].ns, alloc);
  }
  free(g);
  return RMW_RET_OK;
}

rmw_ret_t
rmw_get_node_names_with_enclaves(
  const rmw_node_t * node,
  rcutils_string_array_t * node_names,
  rcutils_string_array_t * node_namespaces,
  rcutils_string_array_t * enclaves)
{
  rmw_ret_t rc = rmw_get_node_names(node, node_names, node_namespaces);
  if (rc != RMW_RET_OK) {
    return rc;
  }
  rcutils_allocator_t alloc = rcutils_get_default_allocator();
  size_t n = node_names->size;
  rcutils_string_array_init(enclaves, n, &alloc);
  for (size_t i = 0; i < n; ++i) {
    enclaves->data[i] = rcutils_strdup("/", alloc);
  }
  return RMW_RET_OK;
}

}  // extern "C"
