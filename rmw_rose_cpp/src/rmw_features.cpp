// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#include "rmw/features.h"
#include "rmw/rmw.h"
#include "rmw/types.h"

extern "C"
{

// Every rmw_feature_t reports false, for ROSE-native and delegate handles
// alike (the query is not forwarded):
//
//   MESSAGE_INFO_PUBLICATION_SEQUENCE_NUMBER / RECEPTION_SEQUENCE_NUMBER
//     rmw_take zeroes message_info apart from publisher_gid; no sequence
//     numbers are filled in.
//   MIDDLEWARE_SUPPORTS_TYPE_DISCOVERY / CAN_TAKE_DYNAMIC_MESSAGE
//     not implemented.
//
// Loaned messages are not an rmw_feature_t: they are advertised per handle via
// can_loan_messages, which ROSE-native publishers and subscriptions set.
bool
rmw_feature_supported(rmw_feature_t feature)
{
  (void)feature;
  return false;
}

}  // extern "C"
