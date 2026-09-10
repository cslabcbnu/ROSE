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
#include "rmw/get_topic_names_and_types.h"

#include <unordered_map>
#include <unordered_set>
#include <mutex>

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

  // graph: every ROSE node has a delegate twin, and rmw_graph.cpp asks it
  decltype(&rmw_count_publishers)             count_publishers = nullptr;
  decltype(&rmw_count_subscribers)            count_subscribers = nullptr;
  decltype(&rmw_get_topic_names_and_types)    get_topic_names_and_types = nullptr;
  decltype(&rmw_get_node_names)               get_node_names = nullptr;
  decltype(&rmw_get_node_names_with_enclaves) get_node_names_with_enclaves = nullptr;

  // pub/sub (delegated for non-ROSE-routed topics)
  decltype(&rmw_create_publisher)     create_publisher = nullptr;
  decltype(&rmw_destroy_publisher)    destroy_publisher = nullptr;
  decltype(&rmw_publish)              publish = nullptr;
  decltype(&rmw_create_subscription)  create_subscription = nullptr;
  decltype(&rmw_destroy_subscription) destroy_subscription = nullptr;
  decltype(&rmw_take_with_info)       take_with_info = nullptr;
  decltype(&rmw_take_serialized_message_with_info)
    take_serialized_message_with_info = nullptr;

  // serialized pub/sub + (de)serialization — rosbag2 / generic sub 경로
  decltype(&rmw_publish_serialized_message) publish_serialized_message = nullptr;
  decltype(&rmw_take_serialized_message)    take_serialized_message = nullptr;
  decltype(&rmw_serialize)                  serialize = nullptr;
  decltype(&rmw_deserialize)                deserialize = nullptr;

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

// loaned messages — pure delegation (fastrtps SHM loan); ROSE-native
  // handles keep can_loan=false and never reach these.
  decltype(&rmw_borrow_loaned_message) borrow_loaned_message = nullptr;
  decltype(&rmw_return_loaned_message_from_publisher)
    return_loaned_message_from_publisher = nullptr;
  decltype(&rmw_publish_loaned_message) publish_loaned_message = nullptr;
  decltype(&rmw_take_loaned_message) take_loaned_message = nullptr;
  decltype(&rmw_take_loaned_message_with_info)
    take_loaned_message_with_info = nullptr;
  decltype(&rmw_return_loaned_message_from_subscription)
    return_loaned_message_from_subscription = nullptr;

  bool load();          // dlopen + dlsym all of the above; false on any miss
  void unload();
};

RoseDelegate & rose_delegate();   // process-wide singleton

// Process-wide registry of ROSE-routed subscription info pointers. rmw_wait
// receives bare data pointers with no identifier; membership here is the only
// safe way to tell a ROSE sub from a delegate sub WITHOUT dereferencing (a
// delegate sub's bytes are not a RoseSubscriptionInfo).
inline std::unordered_set<void *> & rose_sub_registry()
{
  static std::unordered_set<void *> s;
  return s;
}
inline std::mutex & rose_sub_registry_mutex()
{
  static std::mutex m;
  return m;
}
inline bool rose_is_registered_sub(void * p)
{
  std::lock_guard<std::mutex> lk(rose_sub_registry_mutex());
  return rose_sub_registry().count(p) != 0;
}

// ── guard conditions: delegate handle + a ROSE eventfd beside it ──
//
// Guard conditions stay DELEGATE handles, so the fallback wait and every
// identifier check behave exactly as before. What is added is an eventfd per
// guard condition, registered here against the handle's `data` pointer (the
// only thing rmw_wait's array carries). That makes a guard condition pollable,
// which is what lets rmw_wait block on ROSE's own descriptors instead of
// bridging every wakeup through a fastrtps wait -- measured at 32-64 us for the
// bridge-thread hop alone on a 1 KB message.
//
// trigger writes BOTH: the eventfd for the direct path and the delegate for the
// fallback path, because at trigger time it is not known which path the next
// wait will take.
inline std::unordered_map<void *, int> & rose_gc_registry()
{
  static std::unordered_map<void *, int> m;
  return m;
}
inline std::mutex & rose_gc_registry_mutex()
{
  static std::mutex m;
  return m;
}
inline void rose_gc_register(void * data, int efd)
{
  std::lock_guard<std::mutex> lk(rose_gc_registry_mutex());
  rose_gc_registry()[data] = efd;
}
// -1 when the handle is not one of ours, which is the signal rmw_wait uses to
// refuse the direct path rather than silently ignoring a guard condition.
inline int rose_gc_efd(void * data)
{
  std::lock_guard<std::mutex> lk(rose_gc_registry_mutex());
  auto it = rose_gc_registry().find(data);
  return it == rose_gc_registry().end() ? -1 : it->second;
}
inline void rose_gc_unregister(void * data)
{
  std::lock_guard<std::mutex> lk(rose_gc_registry_mutex());
  rose_gc_registry().erase(data);
}

#endif  // RMW_ROSE_CPP__ROSE_DELEGATE_HPP_