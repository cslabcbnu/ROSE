// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
//
// Topic routing policy for the hybrid rmw.
//
// Default: nothing routes to ROSE (pure delegation). Topics are
// opted into the ROSE data plane via ROSE_TOPICS, a colon-separated list of
// fully qualified topic names, e.g.  ROSE_TOPICS=/blob:/points_raw
// Everything else — including all ROS-internal topics (rosout,
// parameter_events, /tf ...) — runs on the delegate.
#ifndef RMW_ROSE_CPP__ROSE_ROUTING_HPP_
#define RMW_ROSE_CPP__ROSE_ROUTING_HPP_

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

inline bool rose_routes_topic(const char * topic_name)
{
  static const char * env = std::getenv("ROSE_TOPICS");
  if (!env || !topic_name) {
    return false;
  }
  const size_t tlen = std::strlen(topic_name);
  const char * p = env;
  while (*p) {
    const char * sep = std::strchr(p, ':');
    const size_t len = sep ? (size_t)(sep - p) : std::strlen(p);
    if (len == tlen && std::strncmp(p, topic_name, len) == 0) {
      return true;
    }
    p = sep ? sep + 1 : p + len;
  }

  // ROSE_ROUTE_DEBUG (diagnostic, off by default): report every topic that is
  // NOT routed to ROSE.
  if (std::getenv("ROSE_ROUTE_DEBUG")) {
    fprintf(stderr, "[rose-route] MISS topic='%s' env='%s'\n",
            topic_name, env ? env : "(null)");
  }
  return false;
}

#endif  // RMW_ROSE_CPP__ROSE_ROUTING_HPP_