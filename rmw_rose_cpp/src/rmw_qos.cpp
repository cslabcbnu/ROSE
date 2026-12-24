// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#include <cstdio>

#include "rmw/error_handling.h"
#include "rmw/qos_profiles.h"
#include "rmw/rmw.h"
#include "rmw/types.h"

extern "C"
{

/*
 * Compatibility as ROSE actually behaves, not as DDS would match. The kernel
 * honours KEEP_LAST depth and durability; reliability is always best-effort.
 * So no pair of profiles fails to communicate, and the answer is never ERROR.
 * Two requests are downgraded and reported as WARNING so rcl surfaces them:
 * a RELIABLE subscription (delivered best-effort), and a TRANSIENT_LOCAL
 * subscription against a VOLATILE publisher (it receives live messages but no
 * retained history, because only a TRANSIENT_LOCAL publisher pins any).
 */
rmw_ret_t
rmw_qos_profile_check_compatible(
  const rmw_qos_profile_t publisher_profile,
  const rmw_qos_profile_t subscription_profile,
  rmw_qos_compatibility_type_t * compatibility,
  char * reason,
  size_t reason_size)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(compatibility, RMW_RET_INVALID_ARGUMENT);
  if (reason && reason_size) {
    reason[0] = '\0';
  }
  *compatibility = RMW_QOS_COMPATIBILITY_OK;

  const char * why = nullptr;
  if (subscription_profile.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE) {
    why = "subscription asked for RELIABLE; ROSE delivers best-effort";
  } else if (
    subscription_profile.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL &&
    publisher_profile.durability != RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL)
  {
    why = "subscription asked for TRANSIENT_LOCAL history that a VOLATILE "
      "publisher does not retain";
  }
  if (why) {
    *compatibility = RMW_QOS_COMPATIBILITY_WARNING;
    if (reason && reason_size) {
      snprintf(reason, reason_size, "%s", why);
    }
  }
  return RMW_RET_OK;
}

}  // extern "C"
