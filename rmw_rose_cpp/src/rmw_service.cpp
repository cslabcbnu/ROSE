// SPDX-License-Identifier: Apache-2.0
//
// Minimal service/client support.
//
// ROS 2 Jazzy creates a ~/get_type_description service on EVERY node and rcl
// aborts node construction if rmw_create_service returns null. Full service
// transport is a phase-2 item (it maps onto a request/reply topic pair over the
// kernel Topic Runtime), but nodes must be able to start now. So we return
// valid, well-formed handles and accept requests/responses as no-ops: the
// service simply never fires a callback. This unblocks the pub/sub data-plane
// validation without pulling in the full service machinery.

#include <cstring>
#include <new>

#include "rcutils/strdup.h"
#include "rmw/allocators.h"
#include "rmw/error_handling.h"
#include "rmw/rmw.h"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_context.hpp"
#include "rmw_rose_cpp/rose_types.hpp"

// Opaque impl for a service/client handle. Phase 1 carries just enough to be a
// valid handle; no request/reply plumbing yet.
struct RoseServiceInfo {
	  RoseContextImpl * ctx = nullptr;
};
struct RoseClientInfo {
	  RoseContextImpl * ctx = nullptr;
};

extern "C"
{

	rmw_service_t *
	rmw_create_service(
	  const rmw_node_t * node,
	    const rosidl_service_type_support_t * type_support,
		  const char * service_name,
		    const rmw_qos_profile_t * qos_profile)
	{
		  (void)type_support;
		    (void)qos_profile;
			  RMW_CHECK_ARGUMENT_FOR_NULL(node, nullptr);
			    RMW_CHECK_ARGUMENT_FOR_NULL(service_name, nullptr);

				  auto node_info = static_cast<RoseNodeInfo *>(node->data);

				    rmw_service_t * srv = rmw_service_allocate();
					  if (!srv) {
						      RMW_SET_ERROR_MSG("failed to allocate service");
							      return nullptr;
								    }
									  auto info = new (std::nothrow) RoseServiceInfo();
									    if (!info) {
											    rmw_service_free(srv);
												    return nullptr;
													  }
													    info->ctx = node_info ? node_info->ctx : nullptr;

														  srv->implementation_identifier = rose_identifier;
														    srv->data = info;
															  rcutils_allocator_t alloc = rcutils_get_default_allocator();
															    srv->service_name = rcutils_strdup(service_name, alloc);
																  return srv;
	}

	rmw_ret_t
	rmw_destroy_service(rmw_node_t * node, rmw_service_t * service)
	{
		  (void)node;
		    RMW_CHECK_ARGUMENT_FOR_NULL(service, RMW_RET_INVALID_ARGUMENT);
			  auto info = static_cast<RoseServiceInfo *>(service->data);
			    delete info;
				  rcutils_allocator_t alloc = rcutils_get_default_allocator();
				    if (service->service_name) {
						    alloc.deallocate(const_cast<char *>(service->service_name), alloc.state);
							  }
							    rmw_service_free(service);
								  return RMW_RET_OK;
	}

	rmw_client_t *
	rmw_create_client(
	  const rmw_node_t * node,
	    const rosidl_service_type_support_t * type_support,
		  const char * service_name,
		    const rmw_qos_profile_t * qos_profile)
	{
		  (void)type_support;
		    (void)qos_profile;
			  RMW_CHECK_ARGUMENT_FOR_NULL(node, nullptr);
			    RMW_CHECK_ARGUMENT_FOR_NULL(service_name, nullptr);

				  auto node_info = static_cast<RoseNodeInfo *>(node->data);

				    rmw_client_t * cli = rmw_client_allocate();
					  if (!cli) {
						      RMW_SET_ERROR_MSG("failed to allocate client");
							      return nullptr;
								    }
									  auto info = new (std::nothrow) RoseClientInfo();
									    if (!info) {
											    rmw_client_free(cli);
												    return nullptr;
													  }
													    info->ctx = node_info ? node_info->ctx : nullptr;

														  cli->implementation_identifier = rose_identifier;
														    cli->data = info;
															  rcutils_allocator_t alloc = rcutils_get_default_allocator();
															    cli->service_name = rcutils_strdup(service_name, alloc);
																  return cli;
	}

	rmw_ret_t
	rmw_destroy_client(rmw_node_t * node, rmw_client_t * client)
	{
		  (void)node;
		    RMW_CHECK_ARGUMENT_FOR_NULL(client, RMW_RET_INVALID_ARGUMENT);
			  auto info = static_cast<RoseClientInfo *>(client->data);
			    delete info;
				  rcutils_allocator_t alloc = rcutils_get_default_allocator();
				    if (client->service_name) {
						    alloc.deallocate(const_cast<char *>(client->service_name), alloc.state);
							  }
							    rmw_client_free(client);
								  return RMW_RET_OK;
	}

	// Request/response transport is phase 2. Take reports "nothing available";
	// send reports success so callers do not treat it as a hard error.
	rmw_ret_t
	rmw_send_request(
	  const rmw_client_t * client, const void * ros_request, int64_t * sequence_id)
	{
		  (void)client;
		    (void)ros_request;
			  if (sequence_id) {
				      *sequence_id = 0;
					    }
						  return RMW_RET_OK;
	}

	rmw_ret_t
	rmw_take_request(
	  const rmw_service_t * service,
	    rmw_service_info_t * request_header,
		  void * ros_request,
		    bool * taken)
	{
		  (void)service;
		    (void)request_header;
			  (void)ros_request;
			    if (taken) {
					    *taken = false;
						  }
						    return RMW_RET_OK;
	}

	rmw_ret_t
	rmw_send_response(
	  const rmw_service_t * service,
	    rmw_request_id_t * request_header,
		  void * ros_response)
	{
		  (void)service;
		    (void)request_header;
			  (void)ros_response;
			    return RMW_RET_OK;
	}

	rmw_ret_t
	rmw_take_response(
	  const rmw_client_t * client,
	    rmw_service_info_t * request_header,
		  void * ros_response,
		    bool * taken)
	{
		  (void)client;
		    (void)request_header;
			  (void)ros_response;
			    if (taken) {
					    *taken = false;
						  }
						    return RMW_RET_OK;
	}

	rmw_ret_t
	rmw_service_server_is_available(
	  const rmw_node_t * node, const rmw_client_t * client, bool * is_available)
	{
		  (void)node;
		    (void)client;
			  if (is_available) {
				      *is_available = false;
					    }
						  return RMW_RET_OK;
	}

	// rcl queries these right after creating a service/client; returning UNSUPPORTED
	// makes node construction abort. Report a valid default profile.
	rmw_ret_t
	rmw_service_request_subscription_get_actual_qos(
	  const rmw_service_t * service, rmw_qos_profile_t * qos)
	{
		  (void)service;
		    RMW_CHECK_ARGUMENT_FOR_NULL(qos, RMW_RET_INVALID_ARGUMENT);
			  *qos = rmw_qos_profile_services_default;
			    return RMW_RET_OK;
	}

	rmw_ret_t
	rmw_service_response_publisher_get_actual_qos(
	  const rmw_service_t * service, rmw_qos_profile_t * qos)
	{
		  (void)service;
		    RMW_CHECK_ARGUMENT_FOR_NULL(qos, RMW_RET_INVALID_ARGUMENT);
			  *qos = rmw_qos_profile_services_default;
			    return RMW_RET_OK;
	}

	rmw_ret_t
	rmw_client_request_publisher_get_actual_qos(
	  const rmw_client_t * client, rmw_qos_profile_t * qos)
	{
		  (void)client;
		    RMW_CHECK_ARGUMENT_FOR_NULL(qos, RMW_RET_INVALID_ARGUMENT);
			  *qos = rmw_qos_profile_services_default;
			    return RMW_RET_OK;
	}

	rmw_ret_t
	rmw_client_response_subscription_get_actual_qos(
	  const rmw_client_t * client, rmw_qos_profile_t * qos)
	{
		  (void)client;
		    RMW_CHECK_ARGUMENT_FOR_NULL(qos, RMW_RET_INVALID_ARGUMENT);
			  *qos = rmw_qos_profile_services_default;
			    return RMW_RET_OK;
	}

}  // extern "C"
