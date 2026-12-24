// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#include "rmw_rose_cpp/rose_delegate.hpp"

#include <dlfcn.h>
#include <errno.h>
#include <stdint.h>
#include <sys/eventfd.h>
#include <unistd.h>

#include "rmw/error_handling.h"

RoseDelegate & rose_delegate()
{
  static RoseDelegate d;
  return d;
}

int rose_delegate_ready_efd()
{
  // NONBLOCK so the drain in rmw_wait cannot block; no EFD_SEMAPHORE so any
  // number of delegate arrivals collapse into one readable event.
  static const int efd = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  return efd;
}

void rose_delegate_ready_cb(const void * user_data, size_t count)
{
  (void)user_data;
  (void)count;
  const int efd = rose_delegate_ready_efd();
  if (efd < 0) {
    return;
  }
  const uint64_t one = 1;
  ssize_t n;
  do {
    n = ::write(efd, &one, sizeof(one));
  } while (n < 0 && errno == EINTR);
}

void rose_delegate_arm_subscription(rmw_subscription_t * sub)
{
  if (sub && rose_delegate().subscription_set_on_new_message_callback) {
    (void)rose_delegate().subscription_set_on_new_message_callback(
      sub, rose_delegate_ready_cb, nullptr);
  }
}

void rose_delegate_arm_service(rmw_service_t * service)
{
  if (service && rose_delegate().service_set_on_new_request_callback) {
    (void)rose_delegate().service_set_on_new_request_callback(
      service, rose_delegate_ready_cb, nullptr);
  }
}

void rose_delegate_arm_client(rmw_client_t * client)
{
  if (client && rose_delegate().client_set_on_new_response_callback) {
    (void)rose_delegate().client_set_on_new_response_callback(
      client, rose_delegate_ready_cb, nullptr);
  }
}

// Keep the symbol name and the member in one line so the table cannot drift.
#define ROSE_DLG_LOAD(member, symbol) \
  do { \
    member = reinterpret_cast<decltype(member)>(dlsym(dl, symbol)); \
    if (!member) { \
      RMW_SET_ERROR_MSG("rose delegate: missing symbol " symbol); \
      return false; \
    } \
  } while (0)

bool RoseDelegate::load()
{
  if (dl) {
    return true;   // already loaded
  }
  // RTLD_LOCAL is the point: fastrtps defines the same rmw_* names we do.
  dl = dlopen("librmw_fastrtps_cpp.so", RTLD_NOW | RTLD_LOCAL | RTLD_DEEPBIND);
  if (!dl) {
    RMW_SET_ERROR_MSG("rose delegate: dlopen librmw_fastrtps_cpp.so failed");
    return false;
  }

  const char * (*get_id)();
  ROSE_DLG_LOAD(get_id, "rmw_get_implementation_identifier");
  identifier = get_id();

  ROSE_DLG_LOAD(init_options_init, "rmw_init_options_init");
  ROSE_DLG_LOAD(init_options_fini, "rmw_init_options_fini");
  ROSE_DLG_LOAD(init,              "rmw_init");
  ROSE_DLG_LOAD(shutdown,          "rmw_shutdown");
  ROSE_DLG_LOAD(context_fini,      "rmw_context_fini");

  ROSE_DLG_LOAD(count_publishers,             "rmw_count_publishers");
  ROSE_DLG_LOAD(count_subscribers,            "rmw_count_subscribers");
  ROSE_DLG_LOAD(get_topic_names_and_types,    "rmw_get_topic_names_and_types");
  ROSE_DLG_LOAD(get_node_names,               "rmw_get_node_names");
  ROSE_DLG_LOAD(get_node_names_with_enclaves, "rmw_get_node_names_with_enclaves");
  ROSE_DLG_LOAD(create_node,       "rmw_create_node");
  ROSE_DLG_LOAD(destroy_node,      "rmw_destroy_node");
  ROSE_DLG_LOAD(create_publisher,  "rmw_create_publisher");
  ROSE_DLG_LOAD(destroy_publisher, "rmw_destroy_publisher");
  ROSE_DLG_LOAD(publish,           "rmw_publish");
  ROSE_DLG_LOAD(create_subscription,  "rmw_create_subscription");
  ROSE_DLG_LOAD(destroy_subscription, "rmw_destroy_subscription");
  ROSE_DLG_LOAD(take_with_info,    "rmw_take_with_info");
  ROSE_DLG_LOAD(create_guard_condition,  "rmw_create_guard_condition");
  ROSE_DLG_LOAD(destroy_guard_condition, "rmw_destroy_guard_condition");
  ROSE_DLG_LOAD(trigger_guard_condition, "rmw_trigger_guard_condition");
  ROSE_DLG_LOAD(create_wait_set,   "rmw_create_wait_set");
  ROSE_DLG_LOAD(destroy_wait_set,  "rmw_destroy_wait_set");
  ROSE_DLG_LOAD(wait,              "rmw_wait");
  ROSE_DLG_LOAD(subscription_set_on_new_message_callback,
    "rmw_subscription_set_on_new_message_callback");
  ROSE_DLG_LOAD(service_set_on_new_request_callback,
    "rmw_service_set_on_new_request_callback");
  ROSE_DLG_LOAD(client_set_on_new_response_callback,
    "rmw_client_set_on_new_response_callback");
  ROSE_DLG_LOAD(create_service,    "rmw_create_service");
  ROSE_DLG_LOAD(destroy_service,   "rmw_destroy_service");
  ROSE_DLG_LOAD(create_client,     "rmw_create_client");
  ROSE_DLG_LOAD(destroy_client,    "rmw_destroy_client");
  ROSE_DLG_LOAD(send_request,      "rmw_send_request");
  ROSE_DLG_LOAD(take_request,      "rmw_take_request");
  ROSE_DLG_LOAD(send_response,     "rmw_send_response");
  ROSE_DLG_LOAD(take_response,     "rmw_take_response");
  ROSE_DLG_LOAD(service_server_is_available, "rmw_service_server_is_available");
  ROSE_DLG_LOAD(service_request_subscription_get_actual_qos,
                "rmw_service_request_subscription_get_actual_qos");
  ROSE_DLG_LOAD(service_response_publisher_get_actual_qos,
                "rmw_service_response_publisher_get_actual_qos");
  ROSE_DLG_LOAD(client_request_publisher_get_actual_qos,
                "rmw_client_request_publisher_get_actual_qos");
  ROSE_DLG_LOAD(client_response_subscription_get_actual_qos,
                "rmw_client_response_subscription_get_actual_qos");
  ROSE_DLG_LOAD(node_get_graph_guard_condition,
                "rmw_node_get_graph_guard_condition");
                ROSE_DLG_LOAD(take, "rmw_take");
  ROSE_DLG_LOAD(subscription_count_matched_publishers,
                "rmw_subscription_count_matched_publishers");
  ROSE_DLG_LOAD(subscription_get_actual_qos, "rmw_subscription_get_actual_qos");
  ROSE_DLG_LOAD(publisher_count_matched_subscriptions,
                "rmw_publisher_count_matched_subscriptions");
  ROSE_DLG_LOAD(publisher_get_actual_qos, "rmw_publisher_get_actual_qos");
  ROSE_DLG_LOAD(publish_serialized_message, "rmw_publish_serialized_message");
  ROSE_DLG_LOAD(take_serialized_message,    "rmw_take_serialized_message");
  ROSE_DLG_LOAD(serialize,                  "rmw_serialize");
  ROSE_DLG_LOAD(deserialize,                "rmw_deserialize");
  ROSE_DLG_LOAD(take_serialized_message_with_info,
                "rmw_take_serialized_message_with_info");

  ROSE_DLG_LOAD(borrow_loaned_message, "rmw_borrow_loaned_message");
  ROSE_DLG_LOAD(return_loaned_message_from_publisher,
                "rmw_return_loaned_message_from_publisher");
  ROSE_DLG_LOAD(publish_loaned_message, "rmw_publish_loaned_message");
  ROSE_DLG_LOAD(take_loaned_message, "rmw_take_loaned_message");
  ROSE_DLG_LOAD(take_loaned_message_with_info,
                "rmw_take_loaned_message_with_info");
  ROSE_DLG_LOAD(return_loaned_message_from_subscription,
                "rmw_return_loaned_message_from_subscription");
  return true;
}

void RoseDelegate::unload()
{
  if (dl) {
    dlclose(dl);
    dl = nullptr;
  }
}