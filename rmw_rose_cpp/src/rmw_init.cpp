// SPDX-License-Identifier: Apache-2.0
#include <fcntl.h>
#include <unistd.h>

#include <cstring>
#include <new>

#include "rcutils/strdup.h"
#include "rmw/error_handling.h"
#include "rmw/init.h"
#include "rmw/init_options.h"
#include "rmw/rmw.h"

#include "rmw_rose_cpp/identifier.hpp"
#include "rmw_rose_cpp/rose_context.hpp"

extern "C"
{

rmw_ret_t
rmw_init_options_init(rmw_init_options_t * init_options, rcutils_allocator_t allocator)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(init_options, RMW_RET_INVALID_ARGUMENT);
  if (init_options->implementation_identifier != nullptr) {
    RMW_SET_ERROR_MSG("expected zero-initialized init_options");
    return RMW_RET_INVALID_ARGUMENT;
  }
  init_options->instance_id = 0;
  init_options->implementation_identifier = rose_identifier;
  init_options->allocator = allocator;
  init_options->impl = nullptr;
  init_options->enclave = nullptr;
  init_options->domain_id = RMW_DEFAULT_DOMAIN_ID;
  init_options->security_options = rmw_get_default_security_options();
  init_options->localhost_only = RMW_LOCALHOST_ONLY_DEFAULT;
  init_options->discovery_options = rmw_get_zero_initialized_discovery_options();
  return RMW_RET_OK;
}

rmw_ret_t
rmw_init_options_copy(const rmw_init_options_t * src, rmw_init_options_t * dst)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(src, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(dst, RMW_RET_INVALID_ARGUMENT);
  if (src->implementation_identifier != rose_identifier) {
    RMW_SET_ERROR_MSG("expected rose init_options");
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }
  if (dst->implementation_identifier != nullptr) {
    RMW_SET_ERROR_MSG("expected zero-initialized dst");
    return RMW_RET_INVALID_ARGUMENT;
  }
  const rcutils_allocator_t & a = src->allocator;
  rmw_init_options_t tmp = *src;
  tmp.enclave = nullptr;
  if (src->enclave) {
    tmp.enclave = rcutils_strdup(src->enclave, a);
    if (!tmp.enclave) {
      return RMW_RET_BAD_ALLOC;
    }
  }
  *dst = tmp;
  return RMW_RET_OK;
}

rmw_ret_t
rmw_init_options_fini(rmw_init_options_t * init_options)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(init_options, RMW_RET_INVALID_ARGUMENT);
  rcutils_allocator_t & a = init_options->allocator;
  if (init_options->enclave) {
    a.deallocate(init_options->enclave, a.state);
  }
  *init_options = rmw_get_zero_initialized_init_options();
  return RMW_RET_OK;
}

rmw_ret_t
rmw_init(const rmw_init_options_t * options, rmw_context_t * context)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(options, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(context, RMW_RET_INVALID_ARGUMENT);
  if (options->implementation_identifier != rose_identifier) {
    RMW_SET_ERROR_MSG("expected rose init_options");
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }

  context->instance_id = options->instance_id;
  context->implementation_identifier = rose_identifier;
  context->actual_domain_id =
    (options->domain_id == RMW_DEFAULT_DOMAIN_ID) ? 0u : options->domain_id;

  auto impl = new (std::nothrow) RoseContextImpl();
  if (!impl) {
    RMW_SET_ERROR_MSG("failed to allocate context impl");
    return RMW_RET_BAD_ALLOC;
  }

  impl->rose_fd = open("/dev/rose", O_RDWR | O_CLOEXEC);
  if (impl->rose_fd < 0) {
    delete impl;
    RMW_SET_ERROR_MSG("failed to open /dev/rose - is rose_core.ko loaded?");
    return RMW_RET_ERROR;
  }

  context->impl = reinterpret_cast<rmw_context_impl_t *>(impl);
  return RMW_RET_OK;
}

rmw_ret_t
rmw_shutdown(rmw_context_t * context)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(context, RMW_RET_INVALID_ARGUMENT);
  if (context->implementation_identifier != rose_identifier) {
    RMW_SET_ERROR_MSG("expected rose context");
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }
  auto impl = reinterpret_cast<RoseContextImpl *>(context->impl);
  if (impl && impl->rose_fd >= 0) {
    close(impl->rose_fd);   // fd close triggers kernel-side cleanup
    impl->rose_fd = -1;
  }
  return RMW_RET_OK;
}

rmw_ret_t
rmw_context_fini(rmw_context_t * context)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(context, RMW_RET_INVALID_ARGUMENT);
  auto impl = reinterpret_cast<RoseContextImpl *>(context->impl);
  delete impl;
  *context = rmw_get_zero_initialized_context();
  return RMW_RET_OK;
}

}  // extern "C"
