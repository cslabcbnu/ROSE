// SPDX-License-Identifier: Apache-2.0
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

namespace
{

struct Bridge
{
  int epfd = -1;
  int ctlfd = -1;                 // eventfd to wake epoll on registry changes
  std::thread thr;
  std::once_flag started;
  std::atomic<bool> stop{false};

  // eventfd -> guard condition. Guarded by mtx. The epoll loop reads it only
  // after being woken via ctlfd, so no lock is held across epoll_wait.
  std::mutex mtx;
  std::unordered_map<int, rmw_guard_condition_t *> maps;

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
      // A ROSE eventfd fired. Trigger its guard condition — do NOT read() it;
      // rmw_take owns the drain. Look up under lock (short critical section).
      rmw_guard_condition_t * gc = nullptr;
      {
        std::lock_guard<std::mutex> lk(b.mtx);
        auto it = b.maps.find(fd);
        if (it != b.maps.end()) {
          gc = it->second;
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
    b.maps[eventfd_fd] = gc;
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