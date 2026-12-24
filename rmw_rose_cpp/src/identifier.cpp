// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#include "rmw/rmw.h"

#include "rmw_rose_cpp/identifier.hpp"

const char * const rose_identifier = "rmw_rose_cpp";
const char * const rose_serialization_format = "cdr";  // delegate (fastrtps) speaks CDR

extern "C"
{

const char *
rmw_get_implementation_identifier(void)
{
  return rose_identifier;
}

const char *
rmw_get_serialization_format(void)
{
  return rose_serialization_format;
}

}  // extern "C"
