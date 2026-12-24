// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
#ifndef RMW_ROSE_CPP__ROSE_URING_HPP_
#define RMW_ROSE_CPP__ROSE_URING_HPP_

/* A minimal io_uring, raw syscalls and ring memory only, enough for what the
 * direct wait needs: URING_CMD (the asynchronous take on /dev/rose), POLL_ADD
 * (guard-condition and delegate eventfds) and ASYNC_CANCEL. No liburing
 * dependency, so it builds the same on the dev host and the robot.
 *
 * SQE128: the take request rides in the SQE's command area, which only the
 * 128-byte layout has. One ring per context; callers serialise with the
 * context's uring mutex. */

#include <linux/io_uring.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <ctime>

struct RoseUring
{
  int ring_fd = -1;
  unsigned sq_entries = 0;
  unsigned cq_entries = 0;
  unsigned * sq_head = nullptr;
  unsigned * sq_tail = nullptr;
  unsigned * sq_mask = nullptr;
  unsigned * sq_array = nullptr;
  unsigned * cq_head = nullptr;
  unsigned * cq_tail = nullptr;
  unsigned * cq_mask = nullptr;
  char * sqes = nullptr;                 // 128-byte entries
  struct io_uring_cqe * cqes = nullptr;
  void * ring_mem = nullptr;
  size_t ring_sz = 0;
  size_t sqes_sz = 0;
  unsigned local_tail = 0;               // next SQE index to hand out
  unsigned pending = 0;                  // handed out, not yet submitted

  bool ok() const {return ring_fd >= 0;}

  bool init(unsigned entries)
  {
    struct io_uring_params p;
    memset(&p, 0, sizeof(p));
    p.flags = IORING_SETUP_SQE128;
    const int fd = (int)syscall(__NR_io_uring_setup, entries, &p);
    if (fd < 0) {
      return false;
    }
    if (!(p.features & IORING_FEAT_SINGLE_MMAP)) {
      close(fd);
      return false;
    }
    const size_t sq_sz = p.sq_off.array + (size_t)p.sq_entries * sizeof(unsigned);
    const size_t cq_sz = p.cq_off.cqes + (size_t)p.cq_entries * sizeof(struct io_uring_cqe);
    ring_sz = sq_sz > cq_sz ? sq_sz : cq_sz;
    ring_mem = mmap(nullptr, ring_sz, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_POPULATE,
        fd, IORING_OFF_SQ_RING);
    if (ring_mem == MAP_FAILED) {
      close(fd);
      ring_mem = nullptr;
      return false;
    }
    sqes_sz = (size_t)p.sq_entries * 128;
    void * s = mmap(nullptr, sqes_sz, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_POPULATE,
        fd, IORING_OFF_SQES);
    if (s == MAP_FAILED) {
      munmap(ring_mem, ring_sz);
      ring_mem = nullptr;
      close(fd);
      return false;
    }
    sqes = static_cast<char *>(s);
    char * r = static_cast<char *>(ring_mem);
    sq_head = reinterpret_cast<unsigned *>(r + p.sq_off.head);
    sq_tail = reinterpret_cast<unsigned *>(r + p.sq_off.tail);
    sq_mask = reinterpret_cast<unsigned *>(r + p.sq_off.ring_mask);
    sq_array = reinterpret_cast<unsigned *>(r + p.sq_off.array);
    cq_head = reinterpret_cast<unsigned *>(r + p.cq_off.head);
    cq_tail = reinterpret_cast<unsigned *>(r + p.cq_off.tail);
    cq_mask = reinterpret_cast<unsigned *>(r + p.cq_off.ring_mask);
    cqes = reinterpret_cast<struct io_uring_cqe *>(r + p.cq_off.cqes);
    sq_entries = p.sq_entries;
    cq_entries = p.cq_entries;
    local_tail = *sq_tail;
    ring_fd = fd;
    return true;
  }

  void fini()
  {
    if (sqes) {munmap(sqes, sqes_sz); sqes = nullptr;}
    if (ring_mem) {munmap(ring_mem, ring_sz); ring_mem = nullptr;}
    if (ring_fd >= 0) {close(ring_fd); ring_fd = -1;}
  }

  /* A zeroed SQE, or null when the submission ring is full. */
  struct io_uring_sqe * get_sqe()
  {
    const unsigned head = __atomic_load_n(sq_head, __ATOMIC_ACQUIRE);
    if (local_tail - head >= sq_entries) {
      return nullptr;
    }
    const unsigned idx = local_tail & *sq_mask;
    auto * sqe = reinterpret_cast<struct io_uring_sqe *>(sqes + (size_t)idx * 128);
    memset(sqe, 0, 128);
    sq_array[idx] = idx;
    local_tail++;
    pending++;
    return sqe;
  }

  /* Submit what was handed out and, with min_complete > 0, wait for that many
   * completions to be in the ring (a bounded wait when ts is given). Returns
   * the syscall's result: < 0 with errno set, ETIME on a timeout. */
  int enter(unsigned min_complete, const struct timespec * ts)
  {
    __atomic_store_n(sq_tail, local_tail, __ATOMIC_RELEASE);
    const unsigned to_submit = pending;
    pending = 0;
    unsigned flags = 0;
    struct io_uring_getevents_arg arg;
    memset(&arg, 0, sizeof(arg));
    const void * argp = nullptr;
    size_t argsz = 0;
    if (min_complete) {
      flags |= IORING_ENTER_GETEVENTS;
      if (ts) {
        flags |= IORING_ENTER_EXT_ARG;
        arg.ts = (uint64_t)(uintptr_t)ts;
        argp = &arg;
        argsz = sizeof(arg);
      }
    } else if (!to_submit) {
      return 0;   // nothing to do, no syscall
    }
    int r;
    do {
      r = (int)syscall(__NR_io_uring_enter, ring_fd, to_submit, min_complete, flags, argp, argsz);
    } while (r < 0 && errno == EINTR);
    return r;
  }

  /* The next completion not yet seen, copied out; false when there is none. */
  bool next(struct io_uring_cqe * out)
  {
    const unsigned head = *cq_head;
    const unsigned tail = __atomic_load_n(cq_tail, __ATOMIC_ACQUIRE);
    if (head == tail) {
      return false;
    }
    *out = cqes[head & *cq_mask];
    __atomic_store_n(cq_head, head + 1, __ATOMIC_RELEASE);
    return true;
  }
};

#endif  // RMW_ROSE_CPP__ROSE_URING_HPP_
