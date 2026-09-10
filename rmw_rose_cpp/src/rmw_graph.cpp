// SPDX-License-Identifier: Apache-2.0
//
// Graph queries are answered by the delegate. ROSE keeps per-topic counts in
// the kernel (ROSE_TOPIC_COUNTS, behind the matched-count calls) but no
// name-indexed graph, and the legacy ROSE_GET_NODES / ROSE_GET_TOPICS ioctls
// were never implemented. Every node has a delegate twin
// (RoseNodeInfo::fts_node), so node names and non-ROSE topics come back exactly
// as rmw_fastrtps reports them. Topics listed in ROSE_TOPICS are not visible
// here; see README, "Caveats".
#include "rmw/error_handling.h"
#include "rmw/rmw.h"
#include "rmw/get_topic_names_and_types.h"

#include "rmw_rose_cpp/rose_delegate.hpp"
#include "rmw_rose_cpp/rose_types.hpp"

namespace
{
rmw_node_t * twin_of(const rmw_node_t * node)
{
  auto info = static_cast<RoseNodeInfo *>(node->data);
  return info ? info->fts_node : nullptr;
}
}  // namespace

extern "C"
{

rmw_ret_t
rmw_count_publishers(
  const rmw_node_t * node, const char * topic_name, size_t * count)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  rmw_node_t * twin = twin_of(node);
  if (!twin) {
    RMW_SET_ERROR_MSG("node has no delegate twin");
    return RMW_RET_ERROR;
  }
  return rose_delegate().count_publishers(twin, topic_name, count);
}

rmw_ret_t
rmw_count_subscribers(
  const rmw_node_t * node, const char * topic_name, size_t * count)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  rmw_node_t * twin = twin_of(node);
  if (!twin) {
    RMW_SET_ERROR_MSG("node has no delegate twin");
    return RMW_RET_ERROR;
  }
  return rose_delegate().count_subscribers(twin, topic_name, count);
}

rmw_ret_t
rmw_get_topic_names_and_types(
  const rmw_node_t * node,
  rcutils_allocator_t * allocator,
  bool no_demangle,
  rmw_names_and_types_t * topic_names_and_types)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  rmw_node_t * twin = twin_of(node);
  if (!twin) {
    RMW_SET_ERROR_MSG("node has no delegate twin");
    return RMW_RET_ERROR;
  }
  return rose_delegate().get_topic_names_and_types(
    twin, allocator, no_demangle, topic_names_and_types);
}

rmw_ret_t
rmw_get_node_names(
  const rmw_node_t * node,
  rcutils_string_array_t * node_names,
  rcutils_string_array_t * node_namespaces)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  rmw_node_t * twin = twin_of(node);
  if (!twin) {
    RMW_SET_ERROR_MSG("node has no delegate twin");
    return RMW_RET_ERROR;
  }
  return rose_delegate().get_node_names(twin, node_names, node_namespaces);
}

rmw_ret_t
rmw_get_node_names_with_enclaves(
  const rmw_node_t * node,
  rcutils_string_array_t * node_names,
  rcutils_string_array_t * node_namespaces,
  rcutils_string_array_t * enclaves)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  rmw_node_t * twin = twin_of(node);
  if (!twin) {
    RMW_SET_ERROR_MSG("node has no delegate twin");
    return RMW_RET_ERROR;
  }
  return rose_delegate().get_node_names_with_enclaves(
    twin, node_names, node_namespaces, enclaves);
}

}  // extern "C"
