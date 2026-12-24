// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#ifndef RMW_ROSE_CPP__IDENTIFIER_HPP_
#define RMW_ROSE_CPP__IDENTIFIER_HPP_

// Implementation identifier string, compared by rmw on every typed handle to
// guard against mixing rmw implementations. Every handle ROSE creates stores
// this, and every entry point checks it.
extern const char * const rose_identifier;

// Serialization format token. ROSE-native topics never serialize; rmw_serialize
// and friends are forwarded to the delegate, so the token advertised is the
// delegate's ("cdr").
extern const char * const rose_serialization_format;

#endif  // RMW_ROSE_CPP__IDENTIFIER_HPP_
