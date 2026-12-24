// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#include "rmw_rose_cpp/rose_bridge.hpp"

#include <sys/epoll.h>
#include <errno.h>
#include <pthread.h>
#include <time.h>
#include <unistd.h>
#include <sys/eventfd.h>
#include <unistd.h>

#include <atomic>
#include <mutex>
#include <thread>
#include <unordered_map>

#include "rmw_rose_cpp/rose_delegate.hpp"
#include "rose_trace.hpp"

namespace
{

struct Bridge
{
  int epfd = -1;
  int ctlfd = -1;                 // eventfd to wake epoll on registry changes
  std::thread thr;
  std::once_flag started;
  std::atomic<bool> stop{false};

  // eventfd -> guard condition, plus the optional on-new-message callback that
  // replaces the guard condition while set. Guarded by mtx. The epoll loop
  // takes it only after epoll_wait returns, so no lock is held while blocked.
  // A callback runs WITH mtx held: it is rclcpp's enqueue-and-notify, and the
  // lock is what makes clearing it (rmw_subscription_set_on_new_message_callback
  // with null, just before the subscription is destroyed) a barrier against a
  // call in flight on this thread.
  struct Entry
  {
    rmw_guard_condition_t * gc = nullptr;
    rmw_event_callback_t cb = nullptr;
    const void * user_data = nullptr;
  };
  std::mutex mtx;
  std::unordered_map<int, Entry> maps;

  /* Stop and join the thread here as well as in rose_bridge_shutdown(), because
   * destroying a joinable std::thread calls std::terminate - and an application
   * that exits without completing rclcpp's shutdown path reaches this destructor
   * with the thread still running. An rmw must not abort a process over that.
   *
   * A plain join, not a timed one: after pthread_timedjoin_np succeeds the
   * std::thread still believes it is joinable and detach() throws ESRCH, which
   * only changes which exception terminates the process. Blocking is safe
   * because the loop's only blocking call is epoll_wait(-1) and the kick below
   * wakes it. */
  ~Bridge()
  {
    if (!thr.joinable()) {
      return;
    }
    stop.store(true, std::memory_order_release);
    if (ctlfd >= 0) {
      const uint64_t one = 1;
      ssize_t n;
      do {
        n = ::write(ctlfd, &one, sizeof(one));
      } while (n < 0 && errno == EINTR);
    }
    thr.join();
  }
};

Bridge & bridge()
{
  static Bridge b;
  return b;
}

// The bridge thread must never route its own allocations into a node arena:
// it publishes nothing, and a stray arena pointer here would be a slot with no
// message. The heap hook already gates on publisher presence, but in a mixed
// (pub+sub) process arena routing may be ON while this thread runs. Keep the
// thread's own footprint tiny (epoll only) so it never crosses the size
// threshold; no large allocations happen on this path.
void bridge_loop()
{
  Bridge & b = bridge();
  constexpr int MAX_EVENTS = 64;
  struct epoll_event evs[MAX_EVENTS];

  while (!b.stop.load(std::memory_order_acquire)) {
    int n = epoll_wait(b.epfd, evs, MAX_EVENTS, -1);
    if (n < 0) {
      continue;  // EINTR etc.
    }
    for (int i = 0; i < n; ++i) {
      int fd = evs[i].data.fd;
      if (fd == b.ctlfd) {
        // registry-change kick: drain and re-loop (epoll set already updated
        // by the registering thread via epoll_ctl before signaling ctlfd).
        uint64_t drain;
        while (read(b.ctlfd, &drain, sizeof(drain)) == (ssize_t)sizeof(drain)) {}
        continue;
      }
      // A ROSE eventfd fired. With an on-new-message callback set, read the
      // count (one read zeroes it; the kernel adds 1 per message) and hand it to
      // the callback -- the events executor takes exactly that many times.
      // Otherwise trigger the guard condition and do NOT read(): rmw_take owns
      // the drain on the wait-set path.
      rmw_guard_condition_t * gc = nullptr;
      {
        std::lock_guard<std::mutex> lk(b.mtx);
        auto it = b.maps.find(fd);
        if (it != b.maps.end()) {
          if (it->second.cb) {
            // The eventfd is a semaphore: each read takes one, so drain it in a
            // loop and hand the callback the total (the executor takes that many).
            uint64_t total = 0, v = 0;
            for (;;) {
              const ssize_t rn = ::read(fd, &v, sizeof(v));
              if (rn == (ssize_t)sizeof(v)) {total += v; continue;}
              if (rn < 0 && errno == EINTR) {continue;}
              break;
            }
            if (total > 0) {
              rose_trace::rec(rose_trace::WAIT_RET, 0, 0);   // woken: a user thread is running
              it->second.cb(it->second.user_data, (size_t)total);
            }
            continue;
          }
          gc = it->second.gc;
        }
      }
      if (gc) {
        rose_delegate().trigger_guard_condition(gc);
      }
    }
  }
}

bool ensure_started(Bridge & b)
{
  bool ok = true;
  std::call_once(b.started, [&]() {
    b.epfd = epoll_create1(EPOLL_CLOEXEC);
    if (b.epfd < 0) { ok = false; return; }
    b.ctlfd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (b.ctlfd < 0) { ok = false; return; }

    struct epoll_event ev;
    ev.events = EPOLLIN;                 // ctlfd is level-triggered; we drain it
    ev.data.fd = b.ctlfd;
    if (epoll_ctl(b.epfd, EPOLL_CTL_ADD, b.ctlfd, &ev) < 0) { ok = false; return; }

    b.thr = std::thread(bridge_loop);
  });
  return ok;
}

void kick(Bridge & b)
{
  uint64_t one = 1;
  ssize_t w = write(b.ctlfd, &one, sizeof(one));
  (void)w;
}

}  // namespace

bool rose_bridge_register(int eventfd_fd, rmw_guard_condition_t * gc)
{
  Bridge & b = bridge();
  if (!ensure_started(b)) {
    return false;
  }
  {
    std::lock_guard<std::mutex> lk(b.mtx);
    b.maps[eventfd_fd].gc = gc;
  }
  struct epoll_event ev;
  ev.events = EPOLLIN | EPOLLET;         // edge-triggered: fire once per 0->1
  ev.data.fd = eventfd_fd;
  if (epoll_ctl(b.epfd, EPOLL_CTL_ADD, eventfd_fd, &ev) < 0) {
    std::lock_guard<std::mutex> lk(b.mtx);
    b.maps.erase(eventfd_fd);
    return false;
  }
  kick(b);
  return true;
}

void rose_bridge_unregister(int eventfd_fd)
{
  Bridge & b = bridge();
  if (b.epfd < 0) {
    return;
  }
  epoll_ctl(b.epfd, EPOLL_CTL_DEL, eventfd_fd, nullptr);
  {
    std::lock_guard<std::mutex> lk(b.mtx);
    b.maps.erase(eventfd_fd);
  }
  kick(b);
}

bool rose_bridge_set_callback(int eventfd_fd, rmw_event_callback_t callback, const void * user_data)
{
  Bridge & b = bridge();
  std::lock_guard<std::mutex> lk(b.mtx);
  auto it = b.maps.find(eventfd_fd);
  if (it == b.maps.end()) {
    return false;
  }
  it->second.cb = callback;
  it->second.user_data = callback ? user_data : nullptr;
  if (callback) {
    // Messages that arrived before the callback existed: the executor has no
    // other way to learn about them, so report them now. The read also resets
    // the count, so the next publish is a fresh edge for the bridge thread.
    uint64_t v = 0;
    ssize_t rn;
    uint64_t total = 0;
    for (;;) {
      rn = ::read(eventfd_fd, &v, sizeof(v));
      if (rn == (ssize_t)sizeof(v)) {total += v; continue;}
      if (rn < 0 && errno == EINTR) {continue;}
      break;
    }
    v = total; rn = total ? (ssize_t)sizeof(v) : -1;
    if (rn == (ssize_t)sizeof(v) && v > 0) {
      callback(user_data, (size_t)v);
    }
  }
  return true;
}

void rose_bridge_shutdown()
{
  Bridge & b = bridge();
  // If the thread was never started (e.g. a pub-only process that registered
  // no subscriptions), there is nothing to join. joinable() covers that.
  if (!b.thr.joinable()) {
    return;
  }
  b.stop.store(true, std::memory_order_release);
  kick(b);              // wake epoll_wait(-1) so the loop re-checks stop
  b.thr.join();
  // Now the loop is gone; tear down the epoll/ctl fds it owned.
  if (b.epfd >= 0) { close(b.epfd); b.epfd = -1; }
  if (b.ctlfd >= 0) { close(b.ctlfd); b.ctlfd = -1; }
}