#pragma once
typedef struct rosidl_message_type_support_t {
  const char * typesupport_identifier;
  const void * data;
} rosidl_message_type_support_t;
inline const rosidl_message_type_support_t * get_message_typesupport_handle(
  const rosidl_message_type_support_t * ts, const char *) { return ts; }
