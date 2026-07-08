// SPDX-License-Identifier: Apache-2.0
//
// rmw_stubs.cpp — stub definitions for rmw functions ROSE does not implement in
// phase 1 (services, events, loaned messages, serialization, dynamic types,
// content filters, on-new callbacks, network flow, log severity).
//
// An rmw implementation must define every function it is responsible for or the
// shared library fails to link. The set of functions an implementation owns is
// the one rmw_fastrtps defines; helpers such as rmw_get_zero_initialized_*,
// allocators, string-array and qos-conversion utilities are provided by librmw
// and must NOT be redefined here.
//
// Functions ROSE actually implements are in the hand-written rmw_*.cpp files and
// are not present here (no double definition).
//
// Regenerate with scripts/gen_stubs.py against the target ROS 2 distribution if
// signatures drift.

#include "rmw/rmw.h"
#include "rmw/types.h"
#include "rmw/event.h"
#include "rmw/serialized_message.h"
#include "rmw/get_topic_endpoint_info.h"
#include "rmw/get_node_info_and_types.h"
#include "rmw/get_service_names_and_types.h"
#include "rmw/network_flow_endpoint_array.h"
#include "rmw/dynamic_message_type_support.h"

extern "C"
{

	rmw_ret_t
	rmw_borrow_loaned_message(const rmw_publisher_t * publisher, const rosidl_message_type_support_t * type_support, void ** ros_message)
	{
		  (void)publisher;
		    (void)type_support;
			  (void)ros_message;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_client_set_on_new_response_callback(rmw_client_t * client, rmw_event_callback_t callback, const void * user_data)
	{
		  (void)client;
		    (void)callback;
			  (void)user_data;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_count_clients(const rmw_node_t * node, const char * service_name, size_t * count)
	{
		  (void)node;
		    (void)service_name;
			  (void)count;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_count_services(const rmw_node_t * node, const char * service_name, size_t * count)
	{
		  (void)node;
		    (void)service_name;
			  (void)count;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_deserialize(const rmw_serialized_message_t * serialized_message, const rosidl_message_type_support_t * type_support, void * ros_message)
	{
		  (void)serialized_message;
		    (void)type_support;
			  (void)ros_message;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_event_set_callback(rmw_event_t * event, rmw_event_callback_t callback, const void * user_data)
	{
		  (void)event;
		    (void)callback;
			  (void)user_data;
			    return RMW_RET_UNSUPPORTED;
	}
	bool
	rmw_event_type_is_supported(rmw_event_type_t rmw_event_type)
	{
		  (void)rmw_event_type;
		    return false;
	}
	rmw_ret_t
	rmw_get_client_names_and_types_by_node(const rmw_node_t * node, rcutils_allocator_t * allocator, const char * node_name, const char * node_namespace, rmw_names_and_types_t * service_names_and_types)
	{
		  (void)node;
		    (void)allocator;
			  (void)node_name;
			    (void)node_namespace;
				  (void)service_names_and_types;
				    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_get_gid_for_client(const rmw_client_t * client, rmw_gid_t * gid)
	{
		  (void)client;
		    (void)gid;
			  return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_get_publisher_names_and_types_by_node(const rmw_node_t * node, rcutils_allocator_t * allocator, const char * node_name, const char * node_namespace, bool no_demangle, rmw_names_and_types_t * topic_names_and_types)
	{
		  (void)node;
		    (void)allocator;
			  (void)node_name;
			    (void)node_namespace;
				  (void)no_demangle;
				    (void)topic_names_and_types;
					  return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_get_publishers_info_by_topic(const rmw_node_t * node, rcutils_allocator_t * allocator, const char * topic_name, bool no_mangle, rmw_topic_endpoint_info_array_t * publishers_info)
	{
		  (void)node;
		    (void)allocator;
			  (void)topic_name;
			    (void)no_mangle;
				  (void)publishers_info;
				    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_get_serialized_message_size(const rosidl_message_type_support_t * type_support, const rosidl_runtime_c__Sequence__bound * message_bounds, size_t * size)
	{
		  (void)type_support;
		    (void)message_bounds;
			  (void)size;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_get_service_names_and_types(const rmw_node_t * node, rcutils_allocator_t * allocator, rmw_names_and_types_t * service_names_and_types)
	{
		  (void)node;
		    (void)allocator;
			  (void)service_names_and_types;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_get_service_names_and_types_by_node(const rmw_node_t * node, rcutils_allocator_t * allocator, const char * node_name, const char * node_namespace, rmw_names_and_types_t * service_names_and_types)
	{
		  (void)node;
		    (void)allocator;
			  (void)node_name;
			    (void)node_namespace;
				  (void)service_names_and_types;
				    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_get_subscriber_names_and_types_by_node(const rmw_node_t * node, rcutils_allocator_t * allocator, const char * node_name, const char * node_namespace, bool no_demangle, rmw_names_and_types_t * topic_names_and_types)
	{
		  (void)node;
		    (void)allocator;
			  (void)node_name;
			    (void)node_namespace;
				  (void)no_demangle;
				    (void)topic_names_and_types;
					  return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_get_subscriptions_info_by_topic(const rmw_node_t * node, rcutils_allocator_t * allocator, const char * topic_name, bool no_mangle, rmw_topic_endpoint_info_array_t * subscriptions_info)
	{
		  (void)node;
		    (void)allocator;
			  (void)topic_name;
			    (void)no_mangle;
				  (void)subscriptions_info;
				    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_network_flow_endpoint_array_fini(rmw_network_flow_endpoint_array_t * network_flow_endpoint_array)
	{
		  (void)network_flow_endpoint_array;
		    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_publish_loaned_message(const rmw_publisher_t * publisher, void * ros_message, rmw_publisher_allocation_t * allocation)
	{
		  (void)publisher;
		    (void)ros_message;
			  (void)allocation;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_publisher_event_init(rmw_event_t * rmw_event, const rmw_publisher_t * publisher, rmw_event_type_t event_type)
	{
		  (void)rmw_event;
		    (void)publisher;
			  (void)event_type;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_publisher_get_network_flow_endpoints(const rmw_publisher_t * publisher, rcutils_allocator_t * allocator, rmw_network_flow_endpoint_array_t * network_flow_endpoint_array)
	{
		  (void)publisher;
		    (void)allocator;
			  (void)network_flow_endpoint_array;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_return_loaned_message_from_publisher(const rmw_publisher_t * publisher, void * loaned_message)
	{
		  (void)publisher;
		    (void)loaned_message;
			  return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_return_loaned_message_from_subscription(const rmw_subscription_t * subscription, void * loaned_message)
	{
		  (void)subscription;
		    (void)loaned_message;
			  return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_serialization_support_init(const char * serialization_lib_name, rcutils_allocator_t * allocator, rosidl_dynamic_typesupport_serialization_support_t * serialization_support)
	{
		  (void)serialization_lib_name;
		    (void)allocator;
			  (void)serialization_support;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_serialize(const void * ros_message, const rosidl_message_type_support_t * type_support, rmw_serialized_message_t * serialized_message)
	{
		  (void)ros_message;
		    (void)type_support;
			  (void)serialized_message;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_service_set_on_new_request_callback(rmw_service_t * service, rmw_event_callback_t callback, const void * user_data)
	{
		  (void)service;
		    (void)callback;
			  (void)user_data;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_set_log_severity(rmw_log_severity_t severity)
	{
		  (void)severity;
		    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_subscription_event_init(rmw_event_t * rmw_event, const rmw_subscription_t * subscription, rmw_event_type_t event_type)
	{
		  (void)rmw_event;
		    (void)subscription;
			  (void)event_type;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_subscription_get_content_filter(const rmw_subscription_t * subscription, rcutils_allocator_t * allocator, rmw_subscription_content_filter_options_t * options)
	{
		  (void)subscription;
		    (void)allocator;
			  (void)options;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_subscription_get_network_flow_endpoints(const rmw_subscription_t * subscription, rcutils_allocator_t * allocator, rmw_network_flow_endpoint_array_t * network_flow_endpoint_array)
	{
		  (void)subscription;
		    (void)allocator;
			  (void)network_flow_endpoint_array;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_subscription_set_content_filter(rmw_subscription_t * subscription, const rmw_subscription_content_filter_options_t * options)
	{
		  (void)subscription;
		    (void)options;
			  return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_subscription_set_on_new_message_callback(rmw_subscription_t * subscription, rmw_event_callback_t callback, const void * user_data)
	{
		  (void)subscription;
		    (void)callback;
			  (void)user_data;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_take_dynamic_message(const rmw_subscription_t * subscription, rosidl_dynamic_typesupport_dynamic_data_t * dynamic_message, bool * taken, rmw_subscription_allocation_t * allocation)
	{
		  (void)subscription;
		    (void)dynamic_message;
			  (void)taken;
			    (void)allocation;
				  return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_take_dynamic_message_with_info(const rmw_subscription_t * subscription, rosidl_dynamic_typesupport_dynamic_data_t * dynamic_message, bool * taken, rmw_message_info_t * message_info, rmw_subscription_allocation_t * allocation)
	{
		  (void)subscription;
		    (void)dynamic_message;
			  (void)taken;
			    (void)message_info;
				  (void)allocation;
				    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_take_event(const rmw_event_t * event_handle, void * event_info, bool * taken)
	{
		  (void)event_handle;
		    (void)event_info;
			  (void)taken;
			    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_take_loaned_message(const rmw_subscription_t * subscription, void ** loaned_message, bool * taken, rmw_subscription_allocation_t * allocation)
	{
		  (void)subscription;
		    (void)loaned_message;
			  (void)taken;
			    (void)allocation;
				  return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_take_loaned_message_with_info(const rmw_subscription_t * subscription, void ** loaned_message, bool * taken, rmw_message_info_t * message_info, rmw_subscription_allocation_t * allocation)
	{
		  (void)subscription;
		    (void)loaned_message;
			  (void)taken;
			    (void)message_info;
				  (void)allocation;
				    return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_take_sequence(const rmw_subscription_t * subscription, size_t count, rmw_message_sequence_t * message_sequence, rmw_message_info_sequence_t * message_info_sequence, size_t * taken, rmw_subscription_allocation_t * allocation)
	{
		  (void)subscription;
		    (void)count;
			  (void)message_sequence;
			    (void)message_info_sequence;
				  (void)taken;
				    (void)allocation;
					  return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_take_serialized_message(const rmw_subscription_t * subscription, rmw_serialized_message_t * serialized_message, bool * taken, rmw_subscription_allocation_t * allocation)
	{
		  (void)subscription;
		    (void)serialized_message;
			  (void)taken;
			    (void)allocation;
				  return RMW_RET_UNSUPPORTED;
	}
	rmw_ret_t
	rmw_take_serialized_message_with_info(const rmw_subscription_t * subscription, rmw_serialized_message_t * serialized_message, bool * taken, rmw_message_info_t * message_info, rmw_subscription_allocation_t * allocation)
	{
		  (void)subscription;
		    (void)serialized_message;
			  (void)taken;
			    (void)message_info;
				  (void)allocation;
				    return RMW_RET_UNSUPPORTED;
	}

}  // extern "C"
