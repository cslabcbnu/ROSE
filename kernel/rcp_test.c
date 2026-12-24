// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
// Smoke test for rose_cp210x.ko (ring version) without ROS: dma-heap buffers, prints packets.
// usage: rcp_test DEV BAUD SECS [start-hex-bytes...]   e.g. rcp_test /dev/rose_cp210x_1-1.4 230400 5 AA 55 F0 0F
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <linux/dma-heap.h>
#include "rose_cp210x.h"
#define NB 4
int main(int argc, char **argv) {
  const char *dev = argc > 1 ? argv[1] : "/dev/rose_cp210x_1-1.2";
  int baud = argc > 2 ? atoi(argv[2]) : 9600, secs = argc > 3 ? atoi(argv[3]) : 5;
  int heap = open("/dev/dma_heap/system", O_RDWR); if (heap < 0) { perror("dma_heap"); return 1; }
  int cfd = open(dev, O_RDWR); if (cfd < 0) { perror(dev); return 1; }
  struct rose_cp_setup s = { .baud = baud, .dtr = argc > 4 ? 0 : 1, .rts = 1 };
  if (ioctl(cfd, ROSE_CP_SETUP, &s)) { perror("SETUP"); return 1; }
  struct rose_cp_ring *ring = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, cfd, 0);
  if (ring == MAP_FAILED) { perror("mmap"); return 1; }
  printf("ring magic %08x nrec %u\n", ring->magic, ring->nrec);
  unsigned char *map[NB]; unsigned idx2buf[ROSE_CP_NBUF] = {0};
  for (int i = 0; i < NB; i++) {
    struct dma_heap_allocation_data a = { .len = 4096, .fd_flags = O_RDWR | O_CLOEXEC };
    if (ioctl(heap, DMA_HEAP_IOCTL_ALLOC, &a)) { perror("heap alloc"); return 1; }
    map[i] = mmap(NULL, 4096, PROT_READ, MAP_SHARED, a.fd, 0);
    struct rose_cp_qbuf q = { .fd = a.fd, .len = 4096 };
    if (ioctl(cfd, ROSE_CP_QBUF, &q)) { perror("QBUF"); return 1; }
    idx2buf[q.idx] = i;
  }
  if (ioctl(cfd, ROSE_CP_STREAMON)) { perror("STREAMON"); return 1; }
  if (argc > 4) {  // start packet after a settle, as the SDK does
    usleep(300000);
    unsigned char pkt[16]; int n = 0;
    for (int i = 4; i < argc && n < 16; i++) pkt[n++] = (unsigned char)strtoul(argv[i], NULL, 16);
    struct rose_cp_write w = { .ptr = (unsigned long)pkt, .len = n };
    int r = ioctl(cfd, ROSE_CP_WRITE, &w); printf("start packet: %d\n", r);
  }
  struct timespec t0; clock_gettime(CLOCK_MONOTONIC, &t0);
  unsigned long total = 0, recs = 0, shown = 0; unsigned tail = ring->tail;
  for (;;) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    if (t.tv_sec - t0.tv_sec >= secs) break;
    unsigned head = __atomic_load_n(&ring->head, __ATOMIC_ACQUIRE);
    if (head == tail) { struct pollfd pf = { cfd, POLLIN, 0 }; poll(&pf, 1, 500); continue; }
    int was_full = (head - tail) >= ring->nrec;
    while (tail != head) {
      struct rose_cp_rec *r = &ring->rec[tail & (ring->nrec - 1)];
      total += r->len; recs++;
      if (shown < 12) { shown++; printf("[idx %u off %u len %u flags %u t %llu] ", r->idx, r->off, r->len, r->flags, (unsigned long long)r->t_ns);
        for (unsigned k = 0; k < r->len && k < 16; k++) printf("%02x ", map[idx2buf[r->idx]][r->off + k]); printf("\n"); }
      if (r->flags & ROSE_CP_REC_LAST) { struct rose_cp_qbuf q = { .fd = -1, .idx = r->idx, .len = 4096 }; if (ioctl(cfd, ROSE_CP_QBUF, &q)) perror("requeue"); }
      tail++;
    }
    __atomic_store_n(&ring->tail, tail, __ATOMIC_RELEASE);
    if (was_full) ioctl(cfd, ROSE_CP_KICK);
  }
  printf("total %lu bytes in %lu packets over %d s; dropped %u errors %u\n", total, recs, secs, ring->dropped, ring->errors);
  if (argc > 4) { unsigned char stop[4] = {0xAA,0x55,0xF5,0x0A}; struct rose_cp_write w = { .ptr = (unsigned long)stop, .len = 4 }; ioctl(cfd, ROSE_CP_WRITE, &w); }
  ioctl(cfd, ROSE_CP_STREAMOFF);
  return 0;
}
