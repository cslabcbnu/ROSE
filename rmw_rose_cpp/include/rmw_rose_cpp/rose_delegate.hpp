// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
//
// Delegate table for the fallback rmw (rmw_fastrtps_cpp).
//
// ROSE owns the pub/sub data plane for the topics listed in ROSE_TOPICS,
// including loaned messages on those topics. Everything else -- services,
// graph queries, every other topic, and the fallback wait path -- goes to a
// real DDS rmw loaded via dlopen(RTLD_LOCAL) so its rmw_* symbols never
// collide with ours. Routing key: every rmw handle carries the
// implementation_identifier of the backend that created it, so dispatchers
// branch on that pointer.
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

  // serialized pub/sub + (de)serialization: the rosbag2 / generic-subscription path
  decltype(&rmw_publish_serialized_message) publish_serialized_message = nullptr;
  decltype(&rmw_take_serialized_message)    take_serialized_message = nullptr;
  decltype(&rmw_serialize)                  serialize = nullptr;
  decltype(&rmw_deserialize)                deserialize = nullptr;

  // guard conditions / wait sets: the handles are the delegate's. The default
  // wait path polls them through their ROSE eventfds; the fallback path waits
  // on them here (rmw_wait.cpp).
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

  // on-new callbacks (rclcpp EventsExecutor): delegate handles get the
  // delegate's; ROSE subscriptions are served by the bridge (rose_bridge.hpp).
  decltype(&rmw_subscription_set_on_new_message_callback)
    subscription_set_on_new_message_callback = nullptr;
  decltype(&rmw_service_set_on_new_request_callback)
    service_set_on_new_request_callback = nullptr;
  decltype(&rmw_client_set_on_new_response_callback)
    client_set_on_new_response_callback = nullptr;
  decltype(&rmw_take)                               take = nullptr;
  decltype(&rmw_subscription_count_matched_publishers)
    subscription_count_matched_publishers = nullptr;
  decltype(&rmw_subscription_get_actual_qos)        subscription_get_actual_qos = nullptr;
  decltype(&rmw_publisher_count_matched_subscriptions)
    publisher_count_matched_subscriptions = nullptr;
  decltype(&rmw_publisher_get_actual_qos)           publisher_get_actual_qos = nullptr;

  // loaned messages: reached only for delegate handles. ROSE-native handles
  // implement loans themselves (rmw_publish.cpp / rmw_take.cpp).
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

// ── delegate readiness without polling ──
//
// A wait set is practically never entirely ROSE: rclcpp gives every node its
// parameter services plus /parameter_events, and those are the delegate's. The
// direct wait path (rmw_wait.cpp) blocks on ROSE descriptors, so it needs a
// descriptor that becomes readable when a DELEGATE entity has something. That
// is this eventfd: every delegate subscription, service and client gets the
// delegate's own on-new callback pointed at rose_delegate_ready_cb, which
// writes the eventfd; rmw_wait polls it beside the ROSE eventfds and asks the
// delegate (zero-timeout wait) only when it fires. Before this the direct path
// asked the delegate on a timer, and that zero-timeout fastrtps wait ran on
// nearly every ROSE wakeup at camera rates -- 60 us on x86, 100 us on the Pi,
// more than the ROSE message itself.
//
// One eventfd per process, not per wait set: a level-like counter that one
// read clears. Two executors with delegate entities in one process would share
// it; the one that does not win the drain is picked up by its own safety
// harvest (ROSE_DELEGATE_POLL_MS). rclcpp's EventsExecutor installing its own
// callback on a delegate entity replaces ours, which is right: that entity is
// then served by events, not by a wait set; clearing it re-installs ours.
int rose_delegate_ready_efd();              // -1 if it could not be created
void rose_delegate_ready_cb(const void * user_data, size_t count);
void rose_delegate_arm_subscription(rmw_subscription_t * sub);
void rose_delegate_arm_service(rmw_service_t * service);
void rose_delegate_arm_client(rmw_client_t * client);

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
// One eventfd per guard condition, keyed by the handle's `data` pointer (the
// only thing rmw_wait's array carries). Why a guard condition needs one, and
// what trigger does with it, is explained in rmw_guard_condition.cpp.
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