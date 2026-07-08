// SPDX-License-Identifier: Apache-2.0
#include "rmw/error_handling.h"
#include "rmw/qos_profiles.h"
#include "rmw/rmw.h"
#include "rmw/types.h"

extern "C"
{

/*
 * Phase 1 supports History (KEEP_LAST) + Depth; other policies are carried but
 * inert (reliability downgraded to best-effort, durability volatile). We report
 * every requested profile as compatible so rcl proceeds; a stricter check can
 * be added when reliable/durable land in phase 2.
 */
rmw_ret_t
rmw_qos_profile_check_compatible(
  const rmw_qos_profile_t publisher_profile,
  const rmw_qos_profile_t subscription_profile,
  rmw_qos_compatibility_type_t * compatibility,
  char * reason,
  size_t reason_size)
{
  (void)publisher_profile;
  (void)subscription_profile;
  (void)reason;
  (void)reason_size;
  RMW_CHECK_ARGUMENT_FOR_NULL(compatibility, RMW_RET_INVALID_ARGUMENT);
  *compatibility = RMW_QOS_COMPATIBILITY_OK;
  return RMW_RET_OK;
}

}  // extern "C"
