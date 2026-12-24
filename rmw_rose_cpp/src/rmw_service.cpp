// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
//
// Services and clients: pure delegation to the fallback rmw (fastrtps).
//
// ROSE owns the large-message pub/sub data plane only. Service transport runs
// entirely on the delegate: handles returned here carry the delegate's
// implementation_identifier, and every call below forwards unconditionally.
// The only translation needed is node handles — callers pass our rose node,
// the delegate needs its twin (RoseNodeInfo::fts_node).

#include "rmw/error_handling.h"
#include "rmw/rmw.h"

#include "rmw_rose_cpp/rose_delegate.hpp"
#include "rmw_rose_cpp/rose_types.hpp"

// rose node handle -> delegate twin node, or nullptr with error set.
static const rmw_node_t * fts_node_of(const rmw_node_t * node)
{
  if (!node) {
    RMW_SET_ERROR_MSG("null node");
    return nullptr;
  }
  auto info = static_cast<RoseNodeInfo *>(node->data);
  if (!info || !info->fts_node) {
    RMW_SET_ERROR_MSG("rose node has no delegate twin");
    return nullptr;
  }
  return info->fts_node;
}

extern "C"
{

rmw_service_t *
rmw_create_service(
  const rmw_node_t * node,
  const rosidl_service_type_support_t * type_support,
  const char * service_name,
  const rmw_qos_profile_t * qos_profile)
{
  const rmw_node_t * fn = fts_node_of(node);
  if (!fn) {
    return nullptr;
  }
  rmw_service_t * s = rose_delegate().create_service(fn, type_support, service_name, qos_profile);
  rose_delegate_arm_service(s);   // requests reach the direct wait path without polling
  return s;
}

rmw_ret_t
rmw_destroy_service(rmw_node_t * node, rmw_service_t * service)
{
  const rmw_node_t * fn = fts_node_of(node);
  if (!fn) {
    return RMW_RET_INVALID_ARGUMENT;
  }
  return rose_delegate().destroy_service(
    const_cast<rmw_node_t *>(fn), service);
}

rmw_client_t *
rmw_create_client(
  const rmw_node_t * node,
  const rosidl_service_type_support_t * type_support,
  const char * service_name,
  const rmw_qos_profile_t * qos_profile)
{
  const rmw_node_t * fn = fts_node_of(node);
  if (!fn) {
    return nullptr;
  }
  rmw_client_t * c = rose_delegate().create_client(fn, type_support, service_name, qos_profile);
  rose_delegate_arm_client(c);   // responses reach the direct wait path without polling
  return c;
}

rmw_ret_t
rmw_destroy_client(rmw_node_t * node, rmw_client_t * client)
{
  const rmw_node_t * fn = fts_node_of(node);
  if (!fn) {
    return RMW_RET_INVALID_ARGUMENT;
  }
  return rose_delegate().destroy_client(const_cast<rmw_node_t *>(fn), client);
}

rmw_ret_t
rmw_send_request(
  const rmw_client_t * client, const void * ros_request, int64_t * sequence_id)
{
  return rose_delegate().send_request(client, ros_request, sequence_id);
}

rmw_ret_t
rmw_take_request(
  const rmw_service_t * service,
  rmw_service_info_t * request_header,
  void * ros_request,
  bool * taken)
{
  return rose_delegate().take_request(service, request_header, ros_request, taken);
}

rmw_ret_t
rmw_send_response(
  const rmw_service_t * service,
  rmw_request_id_t * request_header,
  void * ros_response)
{
  return rose_delegate().send_response(service, request_header, ros_response);
}

rmw_ret_t
rmw_take_response(
  const rmw_client_t * client,
  rmw_service_info_t * request_header,
  void * ros_response,
  bool * taken)
{
  return rose_delegate().take_response(client, request_header, ros_response, taken);
}

rmw_ret_t
rmw_service_server_is_available(
  const rmw_node_t * node, const rmw_client_t * client, bool * is_available)
{
  const rmw_node_t * fn = fts_node_of(node);
  if (!fn) {
    return RMW_RET_INVALID_ARGUMENT;
  }
  return rose_delegate().service_server_is_available(fn, client, is_available);
}

rmw_ret_t
rmw_service_request_subscription_get_actual_qos(
  const rmw_service_t * service, rmw_qos_profile_t * qos)
{
  return rose_delegate().service_request_subscription_get_actual_qos(service, qos);
}

rmw_ret_t
rmw_service_response_publisher_get_actual_qos(
  const rmw_service_t * service, rmw_qos_profile_t * qos)
{
  return rose_delegate().service_response_publisher_get_actual_qos(service, qos);
}

rmw_ret_t
rmw_client_request_publisher_get_actual_qos(
  const rmw_client_t * client, rmw_qos_profile_t * qos)
{
  return rose_delegate().client_request_publisher_get_actual_qos(client, qos);
}

rmw_ret_t
rmw_client_response_subscription_get_actual_qos(
  const rmw_client_t * client, rmw_qos_profile_t * qos)
{
  return rose_delegate().client_response_subscription_get_actual_qos(client, qos);
}

}  // extern "C"