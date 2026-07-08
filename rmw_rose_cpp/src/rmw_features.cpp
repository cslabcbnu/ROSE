// SPDX-License-Identifier: Apache-2.0
#include "rmw/features.h"
#include "rmw/rmw.h"
#include "rmw/types.h"

extern "C"
{

// Phase 1 exposes no optional features (no loaned messages, no content filter,
// no unique network flow endpoints yet).
bool
rmw_feature_supported(rmw_feature_t feature)
{
  (void)feature;
  return false;
}

}  // extern "C"
