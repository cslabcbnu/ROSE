// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
// Unit test for the VarEntry v2 flatten/restore path, run against stub
// introspection headers. Covers: inline payloads, arena-referenced payloads
// (band-mapped memory + ensure_mapped callback), empty members, and
// unsupported-type rejection.
#include "rmw_rose_cpp/rose_introspection.hpp"
#include "rmw_rose_cpp/rose_ioctl.h"

#include <sys/mman.h>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using rose::MessageMember;
using rose::MessageMembers;
namespace f = rosidl_typesupport_introspection_cpp;

// Blob-like test message: uint32 seq + uint8[] data + string name
struct TestMsg {
  uint32_t seq;
  std::vector<uint8_t> data;
  std::string name;
};

static uint32_t off_of_seq, off_of_data, off_of_name;

static MessageMember g_members_arr[3];
static MessageMembers g_members;

static void init_members()
{
  TestMsg probe;
  off_of_seq  = (uint32_t)((char *)&probe.seq  - (char *)&probe);
  off_of_data = (uint32_t)((char *)&probe.data - (char *)&probe);
  off_of_name = (uint32_t)((char *)&probe.name - (char *)&probe);

  g_members_arr[0] = {"seq",  f::ROS_TYPE_UINT32, false, 0, false, off_of_seq};
  g_members_arr[1] = {"data", f::ROS_TYPE_UINT8,  true,  0, false, off_of_data};
  g_members_arr[2] = {"name", f::ROS_TYPE_STRING, false, 0, false, off_of_name};
  g_members = {3, sizeof(TestMsg), g_members_arr};
}

static int g_ensure_calls = 0;
static bool ensure_ok(uint64_t vaddr, uint64_t len, void *)
{
  (void)vaddr; (void)len;
  g_ensure_calls++;
  return true;
}

static void test_inline_roundtrip()
{
  TestMsg in;
  in.seq = 0xA1B2C3D4;
  in.data = {1, 2, 3, 4, 5, 6, 7};
  in.name = "hello rose";

  uint64_t need = rose::measure_flatten_size(&g_members, &in);
  assert(need > 0);

  std::vector<uint8_t> slot(need);
  uint64_t written = rose::flatten_message(&g_members, &in, slot.data(), need);
  assert(written == need);   // measure must be exact for the inline path

  TestMsg out;  // default-constructed, as rcl hands it to rmw_take
  g_ensure_calls = 0;
  bool ok = rose::restore_message(
    &g_members, slot.data(), written, &out, ensure_ok, nullptr);
  assert(ok);
  assert(g_ensure_calls == 0);          // nothing referenced the arena
  assert(out.seq == in.seq);
  assert(out.data == in.data);
  assert(out.name == in.name);
  printf("[ok] inline roundtrip (need=%llu)\n", (unsigned long long)need);
}

static void test_arena_ref_roundtrip()
{
  // Simulate a node arena: anonymous mapping inside the node vaddr band.
  const uint64_t band = ROSE_NODE_BASE_VADDR(7);
  void * arena = mmap((void *)(uintptr_t)band, 1 << 20, PROT_READ | PROT_WRITE,
                      MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
  assert(arena != MAP_FAILED && (uint64_t)(uintptr_t)arena == band);

  // Payload "already materialized in the arena by the allocation hook".
  const size_t payload_len = 300000;
  uint8_t * payload = (uint8_t *)arena + 4096;
  for (size_t i = 0; i < payload_len; ++i) {
    payload[i] = (uint8_t)(i * 31 + 7);
  }

  // Hand-build the publisher-side message with its vector view pointing into
  // the band (never destructed as a real vector).
  alignas(TestMsg) unsigned char raw[sizeof(TestMsg)];
  memset(raw, 0, sizeof(raw));
  auto * in = reinterpret_cast<TestMsg *>(raw);
  in->seq = 42;
  struct RawVec { void * b; void * e; void * c; };
  auto * rv = reinterpret_cast<RawVec *>(raw + off_of_data);
  rv->b = payload;
  rv->e = payload + payload_len;
  rv->c = payload + payload_len;
  new (raw + off_of_name) std::string("ref case");

  uint64_t need = rose::measure_flatten_size(&g_members, in);
  assert(need > 0);
  // The 300 KB payload must NOT be part of the master slot.
  assert(need < 4096);

  std::vector<uint8_t> slot(need);
  uint64_t written = rose::flatten_message(&g_members, in, slot.data(), need);
  assert(written == need);

  TestMsg out;
  g_ensure_calls = 0;
  bool ok = rose::restore_message(
    &g_members, slot.data(), written, &out, ensure_ok, nullptr);
  assert(ok);
  assert(g_ensure_calls == 1);          // exactly the arena-ref payload
  assert(out.seq == 42);
  assert(out.data.size() == payload_len);
  assert(memcmp(out.data.data(), payload, payload_len) == 0);
  assert(out.name == "ref case");

  reinterpret_cast<std::string *>(raw + off_of_name)->~basic_string();
  munmap(arena, 1 << 20);
  printf("[ok] arena-ref roundtrip (master slot=%llu bytes for %zu-byte payload)\n",
         (unsigned long long)written, payload_len);
}

static void test_empty_members()
{
  TestMsg in;
  in.seq = 1;
  // data and name left empty

  uint64_t need = rose::measure_flatten_size(&g_members, &in);
  assert(need > 0);
  std::vector<uint8_t> slot(need);
  uint64_t written = rose::flatten_message(&g_members, &in, slot.data(), need);
  assert(written == need);

  TestMsg out;
  out.data = {9, 9, 9};       // pre-filled: restore must clear it
  out.name = "stale";
  bool ok = rose::restore_message(
    &g_members, slot.data(), written, &out, ensure_ok, nullptr);
  assert(ok);
  assert(out.seq == 1);
  assert(out.data.empty());
  assert(out.name.empty());
  printf("[ok] empty members\n");
}

static void test_unsupported_rejected()
{
  MessageMember bad[1] = {
    {"nested", f::ROS_TYPE_MESSAGE, false, 0, false, 0}};
  MessageMembers mm = {1, 64, bad};
  unsigned char raw[64] = {0};
  assert(rose::measure_flatten_size(&mm, raw) == 0);
  assert(rose::flatten_message(&mm, raw, raw, 64) == 0);

  MessageMember boolseq[1] = {
    {"flags", f::ROS_TYPE_BOOLEAN, true, 0, false, 0}};
  MessageMembers mm2 = {1, 64, boolseq};
  assert(rose::measure_flatten_size(&mm2, raw) == 0);
  printf("[ok] unsupported types rejected\n");
}

static void test_bad_magic_rejected()
{
  TestMsg in;
  in.seq = 5;
  uint64_t need = rose::measure_flatten_size(&g_members, &in);
  std::vector<uint8_t> slot(need);
  rose::flatten_message(&g_members, &in, slot.data(), need);
  slot[0] ^= 0xFF;  // corrupt magic
  TestMsg out;
  assert(!rose::restore_message(
    &g_members, slot.data(), need, &out, ensure_ok, nullptr));
  printf("[ok] bad magic rejected\n");
}


static void test_collect_arena_refs()
{
  const uint64_t band = ROSE_NODE_BASE_VADDR(9);
  void * arena = mmap((void *)(uintptr_t)band, 1 << 20, PROT_READ | PROT_WRITE,
                      MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
  assert(arena != MAP_FAILED);
  uint8_t * payload = (uint8_t *)arena + 8192;

  alignas(TestMsg) unsigned char raw[sizeof(TestMsg)];
  memset(raw, 0, sizeof(raw));
  auto * in = reinterpret_cast<TestMsg *>(raw);
  in->seq = 3;
  struct RawVec { void * b; void * e; void * c; };
  auto * rv = reinterpret_cast<RawVec *>(raw + off_of_data);
  rv->b = payload; rv->e = payload + 5000; rv->c = payload + 5000;
  new (raw + off_of_name) std::string("x");

  uint64_t need = rose::measure_flatten_size(&g_members, in);
  std::vector<uint8_t> slot(need);
  assert(rose::flatten_message(&g_members, in, slot.data(), need) == need);

  uint64_t refs[8] = {0};
  uint32_t n = rose::collect_arena_refs(&g_members, slot.data(), refs, 8);
  assert(n == 1);
  assert(refs[0] == (uint64_t)(uintptr_t)payload);

  // inline-only image must report zero refs
  TestMsg small; small.seq = 1; small.data = {1,2,3}; small.name = "y";
  uint64_t need2 = rose::measure_flatten_size(&g_members, &small);
  std::vector<uint8_t> slot2(need2);
  rose::flatten_message(&g_members, &small, slot2.data(), need2);
  assert(rose::collect_arena_refs(&g_members, slot2.data(), refs, 8) == 0);

  // malformed image
  slot[0] ^= 0xFF;
  assert(rose::collect_arena_refs(&g_members, slot.data(), refs, 8) == UINT32_MAX);

  reinterpret_cast<std::string *>(raw + off_of_name)->~basic_string();
  munmap(arena, 1 << 20);
  printf("[ok] collect_arena_refs\n");
}

int main()

{
  init_members();
  test_inline_roundtrip();
  test_arena_ref_roundtrip();
  test_empty_members();
  test_unsupported_rejected();
  test_bad_magic_rejected();
  test_collect_arena_refs();
  printf("all tests passed\n");
  return 0;
}
