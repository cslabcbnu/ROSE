// SPDX-License-Identifier: Apache-2.0
//
// Delegate table for the fallback rmw (rmw_fastrtps_cpp).
//
// ROSE handles the large-message pub/sub data plane; everything else
// (services, graph, events, small topics) is delegated to a real DDS rmw
// loaded via dlopen(RTLD_LOCAL) so its rmw_* symbols never collide with
// ours. Routing key: every rmw handle carries the implementation_identifier
// of the backend that created it, so dispatchers branch on that pointer.
#ifndef RMW_ROSE_CPP__ROSE_DELEGATE_HPP_
#define RMW_ROSE_CPP__ROSE_DELEGATE_HPP_

#include "rmw/rmw.h"
#include "rmw/init.h"
#include "rmw/event.h"

// One entry per delegated symbol: member declaration + dlsym loading stay in
// lockstep via rose_delegate.cpp's ROSE_DLG_LOAD list.
struct RoseDelegate
{
  void * dl = nullptr;
  const char * identifier = nullptr;   // fastrtps identifier (routing tag)

  // init / shutdown
  decltype(&rmw_init_options_init) init_options_init = nullptr;
  decltype(&rmw_init_options_fini) init_options_fini = nullptr;
  decltype(&rmw_init)              init = nullptr;
  decltype(&rmw_shutdown)          shutdown = nullptr;
  decltype(&rmw_context_fini)      context_fini = nullptr;

  // node
  decltype(&rmw_create_node)  create_node = nullptr;
  decltype(&rmw_destroy_node) destroy_node = nullptr;

  // pub/sub (delegated for non-ROSE-routed topics)
  decltype(&rmw_create_publisher)     create_publisher = nullptr;
  decltype(&rmw_destroy_publisher)    destroy_publisher = nullptr;
  decltype(&rmw_publish)              publish = nullptr;
  decltype(&rmw_create_subscription)  create_subscription = nullptr;
  decltype(&rmw_destroy_subscription) destroy_subscription = nullptr;
  decltype(&rmw_take_with_info)       take_with_info = nullptr;

  // guard conditions / wait sets (stage 2: everything waits on fastrtps)
  decltype(&rmw_create_guard_condition)  create_guard_condition = nullptr;
  decltype(&rmw_destroy_guard_condition) destroy_guard_condition = nullptr;
  decltype(&rmw_trigger_guard_condition) trigger_guard_condition = nullptr;
  decltype(&rmw_create_wait_set)         create_wait_set = nullptr;
  decltype(&rmw_destroy_wait_set)        destroy_wait_set = nullptr;
  decltype(&rmw_wait)                    wait = nullptr;

  // services (pure delegation)
  decltype(&rmw_create_service)  create_service = nullptr;
  decltype(&rmw_destroy_service) destroy_service = nullptr;
  decltype(&rmw_create_client)   create_client = nullptr;
  decltype(&rmw_destroy_client)  destroy_client = nullptr;
  decltype(&rmw_send_request)    send_request = nullptr;
  decltype(&rmw_take_request)    take_request = nullptr;
  decltype(&rmw_send_response)   send_response = nullptr;
  decltype(&rmw_take_response)   take_response = nullptr;
  decltype(&rmw_service_server_is_available) service_server_is_available = nullptr;
  decltype(&rmw_service_request_subscription_get_actual_qos)
    service_request_subscription_get_actual_qos = nullptr;
  decltype(&rmw_service_response_publisher_get_actual_qos)
    service_response_publisher_get_actual_qos = nullptr;
  decltype(&rmw_client_request_publisher_get_actual_qos)
    client_request_publisher_get_actual_qos = nullptr;
  decltype(&rmw_client_response_subscription_get_actual_qos)
    client_response_subscription_get_actual_qos = nullptr;
  decltype(&rmw_node_get_graph_guard_condition) node_get_graph_guard_condition = nullptr;
  decltype(&rmw_take)                               take = nullptr;
  decltype(&rmw_subscription_count_matched_publishers)
    subscription_count_matched_publishers = nullptr;
  decltype(&rmw_subscription_get_actual_qos)        subscription_get_actual_qos = nullptr;
  decltype(&rmw_publisher_count_matched_subscriptions)
    publisher_count_matched_subscriptions = nullptr;
  decltype(&rmw_publisher_get_actual_qos)           publisher_get_actual_qos = nullptr;

  // ...graph/event/serialization entries get appended as stage 2 build
  // errors reveal what rclcpp actually calls (see build-driven fill-in note)

  bool load();          // dlopen + dlsym all of the above; false on any miss
  void unload();
};

RoseDelegate & rose_delegate();   // process-wide singleton

#endif  // RMW_ROSE_CPP__ROSE_DELEGATE_HPP_