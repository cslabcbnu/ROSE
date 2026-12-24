// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#pragma once
#include <cstdint>
#include <cstddef>
namespace rosidl_typesupport_introspection_cpp {
struct MessageMember {
  const char * name_;
  uint8_t type_id_;
  bool is_array_;
  size_t array_size_;
  bool is_upper_bound_;
  uint32_t offset_;
};
struct MessageMembers {
  uint32_t member_count_;
  size_t size_of_;
  const MessageMember * members_;
};
extern const char * typesupport_identifier;
}
