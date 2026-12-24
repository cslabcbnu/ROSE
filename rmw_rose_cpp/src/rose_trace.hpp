// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
//
// Per-message timestamps along the rmw's own path, for decomposing publish ->
// callback latency into the pieces the paper's latency numbers hide: the publish
// ioctl, the kernel wake and the thread's return from ppoll, the executor's
// wait-set rebuild and callback selection, the take, and rclcpp's dispatch.
//
// Off unless ROSE_TRACE_FILE is set. Records go to a fixed in-memory array (no
// allocation, no I/O on the hot path) and are written out at exit to
// "<ROSE_TRACE_FILE>.<pid>" as CSV: kind,t_ns,topic,seq,tid. The kernel's
// sequence number is what joins a publisher's records with a subscriber's;
// WAIT_RET has no sequence, so it is matched to the next TAKE_CALL on the same
// thread by the analysis script.
#pragma once

#include <sys/syscall.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>

namespace rose_trace
{

enum Kind : uint8_t { PUB_CALL = 1, PUB_RET = 2, WAIT_RET = 3, TAKE_CALL = 4, TAKE_RET = 5 };

struct Rec
{
  uint64_t t;
  uint32_t topic;
  uint32_t seq;
  uint32_t tid;
  uint8_t kind;
};

static constexpr size_t kMax = 1u << 20;   // 1M records, 24 MB, plenty for a run

struct State
{
  Rec * recs = nullptr;
  std::atomic<size_t> n{0};
  const char * path = nullptr;

  State()
  {
    path = std::getenv("ROSE_TRACE_FILE");
    if (path && path[0]) {
      recs = static_cast<Rec *>(std::calloc(kMax, sizeof(Rec)));
    }
  }
  ~State()
  {
    if (!recs) {return;}
    char name[512];
    std::snprintf(name, sizeof(name), "%s.%d", path, (int)getpid());
    FILE * f = std::fopen(name, "w");
    if (f) {
      std::fprintf(f, "kind,t_ns,topic,seq,tid\n");
      const size_t cnt = n.load() < kMax ? n.load() : kMax;
      for (size_t i = 0; i < cnt; ++i) {
        std::fprintf(f, "%u,%lu,%u,%u,%u\n", recs[i].kind, (unsigned long)recs[i].t,
          recs[i].topic, recs[i].seq, recs[i].tid);
      }
      std::fclose(f);
    }
    std::free(recs);
  }
};

inline State & state()
{
  static State s;
  return s;
}

inline bool enabled() {return state().recs != nullptr;}

inline uint64_t now()
{
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

inline void rec_at(Kind k, uint64_t t, uint32_t topic, uint32_t seq)
{
  State & s = state();
  if (!s.recs) {return;}
  const size_t i = s.n.fetch_add(1, std::memory_order_relaxed);
  if (i >= kMax) {return;}
  s.recs[i] = Rec{t, topic, seq, (uint32_t)syscall(SYS_gettid), k};
}

inline void rec(Kind k, uint32_t topic, uint32_t seq) {rec_at(k, now(), topic, seq);}

}  // namespace rose_trace
