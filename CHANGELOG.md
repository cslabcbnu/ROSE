# Changelog

## Unreleased - license change

From this version on, ROSE is distributed under two licenses (see the License section of README.md):

- Userspace (`rmw_rose_cpp/`, `heaphook/`, tools, tests, scripts): **PolyForm Noncommercial 1.0.0**,
  with commercial licenses available (COMMERCIAL.md). These files were Apache-2.0 up to v1.4.1.
- Kernel modules (`rose_core.c`, `rose_cp210x.c`, `rose_dmatest.c`): **GPL-2.0**, unchanged.
  `rose_dmatest.c` was wrongly marked Apache-2.0 in its SPDX line while declaring `MODULE_LICENSE("GPL")`.
- Kernel/userspace headers (`rose_ioctl.h`, `rose_cp210x.h`, `rose_dmatest.h`):
  **GPL-2.0 WITH Linux-syscall-note**, so userspace code may include them.

Releases up to and including v1.4.1 remain available under their original terms.
Every source file now carries an SPDX line and a copyright line. Contributions require the CLA (CLA.md).

## v1.4.1 (2026-11-04) - the code the full paper was measured on

`main` at v1.4 was not what ran under the paper's experiments: the modules
loaded on the x86 host and the TurtleBot from 2026-10-12 on carried the fixes
below, and the lidar / GPS measurements used a driver that was never committed.
This release puts both in the tree. `rose_core.ko` built from it has the same
srcversion (`51F3C614B0D9B620B76BE76`) as the modules the measurements ran on.
No ABI change (still 5).

### rose_cp210x: a USB-UART bridge driver that receives into ROSE slots
`kernel/rose_cp210x.c`, `rose_cp210x.h`, with `rcp_test.c` as a smoke test that
needs no ROS. The stock path for a USB serial sensor copies twice (URB buffer to
tty buffer, tty buffer to the reader). This driver takes a dma-buf exported from
a loaned ROSE message and points its bulk IN URBs at those pages, so the host
controller writes the device's bytes into the message slot. Each completed
packet is recorded with its position and arrival time in an mmap'd ring: no
syscall per packet, one wake per burst, one requeue per buffer. Bind it by
unbinding the interface from `cp210x` first (same VID:PID). It is what the
paper's LDS-03 lidar and GPS measurements ran on; the nodes that use it live in
the bench tree, not here.

### Lifetime accounting survives process exit
Found checking the Design text against the code for the full paper (2026-10-09).
Three gaps, all in what happens when a process goes away:

- **A subscription that ended kept its references.** `rose_release_owner` and
  `rose_unsubscribe` dropped the subscription but not what it counted for: one
  `unrecv_subs` on every message published since it subscribed that it had not
  taken, and one `ref_count` on every message it held. Once the publisher let
  go, those slots stayed ZOMBIE for good (the ring's lap accounting only counts
  live subscriptions). First seen in the import experiment, where a listener
  that exited first left two driver buffers pinned forever. Now
  `rose_sub_settle` runs under the topic lock before the subscription goes:
  entries with `seq >= max(tail, since)` (`since` = head at subscribe, so a
  TRANSIENT_LOCAL late joiner does not settle history it was never counted
  in) lose one unrecv on the master and each referenced slot, and the
  subscription's held list (`held[]`, up to 32 takes not yet returned, kept by
  TAKE / RETURN) loses its refs; each reclaim is tried at once. Counters:
  `settled_unrecv_total`, `settled_ref_total`.
- **An owner's fd close tore the arena down regardless of who still referenced
  it.** `rose_free_node_arena` ran from release with no look at ref_count,
  unrecv_subs, retain_pins or dmabuf_pins, which contradicts the design's one
  rule (the kernel decides a slot's lifetime from its references). Now
  `rose_node_orphan` releases ownership of every BORROWED/COMMITTED slot (ZOMBIE
  where referenced, FREE otherwise); with nothing live the arena is freed as
  before, otherwise the node becomes an orphan (no owner, nothing can be
  allocated or published) and the reclaim paths schedule
  `rose_node_teardown_work`, which frees the arena once every slot is FREE,
  after invalidating the ring entries that still name it so a late TAKE does
  not hand out an address into freed memory. The reader's mapping of the band
  stays valid meanwhile (test_release 2: the bytes are still there after the
  owner exited). Counters: `orphan_nodes`, `orphan_teardowns_total`.
- **A reader export only locks the file, and that stays so.** `ROSE_DMABUF_READER`
  opens the dma-buf O_RDONLY but a device may map it in any direction. Refusing
  every direction but DMA_TO_DEVICE was tried and withdrawn the same day: on
  the Pi the ISP's importer (`vc_sm_cma`, which hands the buffer to the
  firmware) maps every dma-buf BIDIRECTIONAL regardless of the queue, so the
  camera -> ISP chain lost its input, and the importer's error path then
  unmapped the ERR_PTR it had been given (an Oops in `rose_dmabuf_unmap`).
  What remains: `rose_dmabuf_priv.reader` is recorded, a FROM_DEVICE map of a
  reader export is logged once, and `rose_dmabuf_unmap` ignores an error
  pointer. The direction is a documented limitation (the device-side promise
  is the driver's, not the kernel's).

Also folded in from the Pi's evaluated build: the **import cache sync**
(`dma_sync_sgtable_for_cpu` + the exporter's `begin_cpu_access` at import,
`end_cpu_access` at release); without it a cache-incoherent SoC read stale
lines from a reused driver buffer (2 of 110 frames in the import sweep).

None of this is on the hot path: publish, take and the DMA data path are
unchanged, so the paper's measurements stand. ABI unchanged (no header
change). New test: `test_release` (subscriber close / unsubscribe with
pending and held messages; owner exit with a live reader; owner exit with
nothing referenced). Unit tests, the 1 MB soak and the Pi camera -> ISP chain
pass on the new module.

### publish: a referenced payload slot carries the topic id
Found recording Autoware's lidar PointCloud2 topics with rose_record on x86.
WRITE_SLOT and URING_WRITE admit a caller that owns the slot or subscribes to
the slot's topic; a loaned message whose `data` vector lives in its own slot
(the heaphook's allocation, listed in `ref_vaddrs` at publish) had that slot's
`topic_id` left at -1, so a subscriber writing the payload got -EPERM on every
frame. The sensor_msgs/Image runs never hit it because their talker's payload
sat in the master slot. `rose_do_publish` now stamps each referenced slot with
the topic as it pins it. No ABI change.

### populate_cma: a partly backed range gets no run
Found when the v1.4 camera sweep on the Pi showed the ROSE dma path's delivery
stalling 2-9 ms every ring cycle (p90 6.5 ms against a 200 us median; v1.3 had
2 ms every fifth frame, v1.2 none). The reader's take was blocked on the node
lock behind the publisher's slot allocation, which sat in `cma_alloc` (page
migration, RCU grace periods). `rose_populate_cma` meant "install a run only
if none of the range is backed" but returned early only when all of it was: a
range with some pages present (a recycled camera slot - the exported payload
sub-range carries a run, the header pages do not) went on to `dma_alloc_pages`,
failed the install at the first present page and freed the run again, on
every allocation of that range. Any backed page now leaves the range alone.
On the Pi, 1080p dma: p90 6.5 ms -> 0.23 ms, p99 0.24 ms, median unchanged.
No ABI change.

## v1.4 (2026-10-02) - the paper freeze: recorder path, ABI 5

### URING_WRITE: the asynchronous form of WRITE_SLOT (ABI 5)
`ROSE_URING_WRITE` is WRITE_SLOT as an io_uring command (SQE128, the
`rose_p2_write` in the command area). The bio vector is built as for
WRITE_SLOT, but the kiocb carries a completion instead of being synchronous,
the slot is pinned with a reader reference for the I/O's duration, and the
command completes from a work item once the device is done with the pages.
The caller may therefore return its loan the moment the command is in flight
and one callback thread can keep any number of cameras on the disk; with
WRITE_SLOT the loan has to be held until the bytes are on disk, so the
parallelism had to come from executor threads or from cutting the frame into
pieces written concurrently (`rose_record --chunks K --pool P`). `rose_record`
submits it with `ROSE_RECORD_URING=1`; the file it writes replays byte-exact
through `ros2 bag play`. One thing the first run taught: the recorder's own
4 KB prefix and tail blocks must go through the ring as well (plain
`IORING_OP_WRITE` from writer-owned buffers), because a synchronous direct
`pwrite` on the same inode waits behind the in-flight payload write (ext4
serialises them), which put the whole device time back into the callback.
With all three writes submitted, the callback spends 0.6 ms per 1080p frame.
On the NVMe cells, one executor thread records 99 % of 1080p x 4 and 4K x 1
(746 MB/s, the disk's line) with 0.03-0.04 core, where rosbag2 records
91-92 % with 1.3-1.4 cores; the control pair's latency is unchanged.

A node's arena now waits for writes in flight from its slots before it is
freed. The first sweep ended in an oops: the publisher exited while the
recorder's asynchronous write of one of its slots was still reading the
pages, the arena went away under the device, and the completion dereferenced
the freed slot table. Each node counts its in-flight writes (WRITE_SLOT and
URING_WRITE), `rose_free_node_arena` waits for zero (30 s bound), and the
completion checks the slot table before touching it.

### WRITE_SLOT: a recorder that does not copy (ABI 4)
`ROSE_WRITE_SLOT` writes a byte range of a slot the caller has taken (or
owns) to a file the caller opened, at a file offset, through a bio-vector
iterator over the slot's own pages and `vfs_iocb_iter_write` - the way the
loop device writes. With `O_DIRECT` the block layer builds bios on those
pages and the device reads them in place; the CPU touches only the vector.
The arena is a pfn mapping, so a plain `O_DIRECT` `write()` from the slot's
address is refused by `get_user_pages`; this is how a recorder gets the bytes
to disk without touching them. Synchronous; the take keeps the slot pinned.
The recorder itself (`rose_record`, in the bench tree) writes a standard MCAP
file: a 4 KB block per message holding a padding record, the Message record
header and the CDR prefix of the Image, sized so the payload begins on a 4 KB
boundary; the payload's aligned part by WRITE_SLOT; a tail block for the last
partial block. `ros2 bag info`, `reindex` and `play` read it unchanged, and
a frame-pattern checker verified the replayed bytes. Bytes copied per frame:
0.13 % at 1080p (the two blocks).

### Two rmw bugs found while measuring the recorder
- **A reader stayed one message behind once a backlog formed.** At 100 Hz
  every message was delivered one period late (10.1 ms) while publish, wake
  and take were all within 100 µs of each other; the trace showed TAKE
  returning the entry before the one just published. rmw's drain zeroed the
  eventfd count, rclcpp takes one message per wake, and the kernel
  re-signalled only on retained topics. The subscription eventfd is now
  `EFD_SEMAPHORE` (one count per take, the counter is the backlog), the
  bridge drains in a loop, the bridge wait path re-triggers its guard
  condition when a count is left, and the kernel re-signals whenever more
  is waiting. The 100 Hz A/B figures above were taken without a backlog.
- **The MultiThreadedExecutor spun at a full core.** On a direct-wait round
  that does not harvest the delegate, rmw_wait left the delegate's services,
  clients and events as passed, which rcl reads as ready; every parameter
  service was executed on every wake, and the MultiThreadedExecutor
  re-triggers its interrupt guard condition after each executable, waking
  the next wait at once (seven triggers per round). Those arrays are now
  nulled when not harvested. The SingleThreadedExecutor only wasted the
  work. `ROSE_WAIT_TRACE=1` prints one line per direct wait.

### io_uring: the take as a kernel-side wait (ABI 3)
`/dev/rose` gains `uring_cmd`. `ROSE_URING_TAKE` is a TAKE_P2 that waits in
the kernel: if a message is there it is taken at once; otherwise the command
is parked on the subscription and the publish that delivers the next message
performs the take, writes the result into the reader's buffer (a page pinned
at issue, so this works from the publisher's context) and completes the CQE.
The reader's eventfd is not signalled for that message. Cancelled on
UNSUBSCRIBE and on ring exit; completions are issued outside the topic lock,
because the issue path holds the ring's lock while it takes ours.

With `ROSE_WAIT_URING=1` the rmw's direct wait becomes one `io_uring_enter`:
an asynchronous take per ROSE subscription (carrying the previous slot's
return), a `POLL_ADD` per guard-condition and delegate eventfd, then the wait.
A completed take is stashed in its subscription and `rmw_take` consumes it
without a syscall. The ring is a raw one (`rose_uring.hpp`, SQE128), so there
is no liburing dependency. Counted with strace on x86 over 200 messages: the
reader's TAKE ioctls go from 200 to 0 and ppoll from 205 to 0, replaced by
255 `io_uring_enter` calls (one per message plus the idle rounds); the
publisher's publish() grows by about 3 µs on x86, since it now performs the
reader's take and posts the completion. Latency: publish-to-callback does not
move on either host (x86 loaned 15–17 µs either way; Pi loaned 64 KiB–3 MiB
80–260 µs p50 with ppoll and 81–261 µs with the ring, p99 equal or better),
and publish() costs 4–15 µs more on the Pi. The wake through the CQE's task
work is no faster than eventfd_signal plus ppoll; what io_uring buys is the
syscall count, not the latency. Results in
`exp6_sensor/results/ioctl_ab_{x86,pi}_1001u`.

### Fewer syscalls per message (ABI 2)
Per message a publisher of a heap-hooked type made four ioctls (ALLOC the
payload, ALLOC the master, PUBLISH, FREE the payload) and a subscriber two
plus a read and a ppoll (read the eventfd, TAKE, RETURN). Three folds, each
behind an environment switch so the shape stays measurable:
- **TAKE carries the previous return and the eventfd drain**
  (`ROSE_P2_TAKE_RETURN`, `ROSE_P2_TAKE_DRAIN`; `ROSE_TAKE_FOLD=0` restores
  the old shape). The slot a reader finished with is parked and handed back
  on its next TAKE; the kernel reads the subscription's own eventfd under the
  topic lock, where publish signals, so nothing is lost between drain and
  ring check. One slot per subscription is held one message longer; flushed
  on destroy.
- **ALLOC_SLOTS_P2 and a slot cache in the heap hook** (`ROSE_ALLOC_BATCH`,
  default 4, 0/1 off). A size a node keeps asking for is fetched four at a
  time and served from the cache; only never-published slots live there.
  Costs the first touch of the extra slots once.
- **Frees ride on the next publish** (`rose_p2_publish.free_offs`,
  `ROSE_FREE_DEFER=0` off). The hook parks a freed payload's offset and the
  next PUBLISH of that node frees it in the kernel exactly as FREE_SLOT did.
  Bounded (16); with no publish to carry them, frees go the old way.
Counted with strace over 200 messages (x86): publisher ioctls per message
4 → 4 → 2.5 → 1.5 across the three folds, subscriber 2 → 1 with the read
gone. Latency (x86, Xeon E5-2696 v4, deep idle off): publish() 7 → 5 µs;
owned take, 64 KiB, publish-to-callback 29 → 24 µs p50 and 132 → 70 µs p99
(the RETURN sat before the callback there); the loaned path's 15–17 µs and
the larger sizes do not move, because a syscall is about a microsecond on
this host and the copy or the wake dominate. On the Pi 4, where a syscall
costs more, 64 KiB with all three folds (three repeats): publish() 32 → 24 µs,
owned take publish-to-callback 109 → 101 µs p50, loaned 83 → 79 µs; larger
sizes are inside their run-to-run noise. The cache's extra slots cost
2–3 k first-touch faults once at 3 MiB.

### Huge zone: not for a node that exports to a device
- **A node bound to a device no longer takes slots from the huge zone.** The
  zone's chunks are ordinary `GFP_KERNEL` memory, and neither the device
  populate (`rose_populate_cma`, which skips pages already present) nor the
  attach-time re-backing (which leaves zone chunks alone) replaces them. On the
  TurtleBot with `huge_mb=64`, a unicam ring's fifth slot came from the zone,
  outside the device's 1 GB window and split across two chunks; the driver
  bounced it through swiotlb ("swiotlb buffer is full (sz: 2088960 bytes)",
  "Error getting dmabuf scatterlist"), the talker exited and 1 frame of 150
  arrived. The allocation now checks `n->dma_dev`, which the attach-time fit
  sets on the first export, so the device's layout wins as the comment there
  already said it should. Real camera, 1080p raw10, dma, after the fix:
  `huge_mb=64` p50 196–197 µs and `huge_mb=0` 194 µs, no loss in either; the
  zone still serves CPU-filled nodes (4.1 MB fill 12.7 → 5.9 ms on the Pi).
- First measurement of the zone on arm64 (Pi 4): same verdict as x86.
  Publish-to-callback does not move; TRANSIENT_LOCAL 3 MiB fill 9.4 → 4.1 ms;
  `test_huge` passes. Steady-state access through a PMD mapping is 10–20 %
  slower than through PTEs on the Cortex-A72 (cause not isolated), one more
  reason the zone stays a retention and warm-up mechanism.

## v1.3 (2026-09-22)

The release that looked for a kernel-side executor and found a delegate call on
the data path instead. A per-message trace through the rmw split publish-to-
callback into stages; the largest stage turned out to be the hybrid rmw polling
FastDDS on every ROSE wakeup, not rclcpp. With that gone, publish-to-callback on
the dma path is 13 µs on x86 and 88 µs on the Pi, flat in the number of
subscriptions, and both rclcpp executors run on ROSE. Also: devices without an
IOMMU are fitted at attach time, with no module parameters.

### rmw: no delegate call on a ROSE wakeup
- **The delegate is no longer polled from the wait path.** The direct wait used
  to ask the delegate (a zero-timeout fastrtps wait) whether any parameter
  service or delegate subscription was ready every `ROSE_DELEGATE_POLL_MS`
  (20 ms). At camera rates that expired before every frame, so the fastrtps wait
  ran on nearly every ROSE wakeup: 60 µs on x86 and 100 µs on the Pi, growing
  with the number of delegate entities, and larger than the ROSE message's own
  path. It was first misread as rclcpp's wait-set cost (see the executor study
  below). Now every delegate subscription, service and client carries the
  delegate's own on-new callback, which writes one process-wide eventfd; the
  direct wait polls that descriptor beside the ROSE eventfds and enters the
  delegate only when it fires. The timer remains as a 1 s safety net.
  Publish-to-callback on the dma path with the SingleThreadedExecutor, medians,
  0 to 64 idle subscriptions: x86 (deep idle states off) 71–95 µs → 13–14 µs;
  Pi 171–253 µs → 88–97 µs idle and 254–409 µs → 129–144 µs under load, with
  the load tail (p99.9) down from 3–5 ms to 0.3–3 ms. The stage that remains
  on the Pi is the wake (31 µs) and the ioctls (publish 18, take 9).
- **On-new callbacks**, so rclcpp's `EventsExecutor` runs on ROSE:
  `rmw_subscription_set_on_new_message_callback` is served by the bridge thread,
  which already sits in epoll on every ROSE subscription eventfd; while a callback
  is set it reads the eventfd's count and calls back with it instead of triggering
  the guard condition. Service, client and delegate-subscription callbacks are
  forwarded to the delegate, and clearing one re-installs the wait path's.
- **rmw trace** (`ROSE_TRACE_FILE`): per-message timestamps around the publish
  ioctl, the wake and the take, keyed by the kernel sequence number, so
  publish-to-callback latency can be split into publish / wake / executor / take /
  dispatch. Off unless set.
- **Executor study** (figures/v1.3 in the bench workspace). What the trace first
  showed was a stage between the wake and the take taking 60–73 % of the path
  and growing with the subscription count; the EventsExecutor, which never calls
  `rmw_wait`, did not pay it. Raising `ROSE_DELEGATE_POLL_MS` showed that stage
  to be the delegate poll above, not rclcpp: rclcpp's own wait-set work is
  3–4 µs on x86 and 21–29 µs on the Pi from 0 to 64 subscriptions, and the
  EventsExecutor's thread hand-over costs 7 µs on x86 and 44 µs on the Pi. With
  the poll gone the two executors are within that of each other, and a kernel
  dispatcher has no latency case left to make; the study is closed.

### Kernel
- **Device fit at attach.** The first time a device without an IOMMU attaches to
  a slot exported from a node, the kernel records the device and, if the slot's
  pages are not one run inside the device's DMA mask, re-backs the slot with a
  run from the DMA API for that device (copying the contents and dropping the
  owner's PTEs); the node's later slots of 64 KB and up are allocated for that
  device from the start. On the Raspberry Pi this replaces `contig_kb`,
  `contig_cma`, `contig_max_order` and `contig_dma`, which stay as a manual
  override. An explicit "bind device fd" ioctl was tried first and dropped:
  resolving a V4L2 fd to its DMA device needs `video_devdata()`, which
  `symbol_get()` no longer serves for non-GPL exports since Linux 6.6.

## v1.2 (2026-09-22)

Measured on a real robot for the first time: a TurtleBot 3 (Raspberry Pi 4,
IMX219 camera through the `unicam` CSI-2 driver, `bcm2835-isp`). Everything
needed to get there is in the kernel module; the bench nodes and harness live in
the bench workspace outside this repository.

### Kernel
- **Contiguous slots from CMA (`contig_cma`).** The buddy allocator stops at
  4 MB; an 8 MP raw frame is 10 MB. With `contig_cma=1` a contiguous slot is one
  run from `dma_alloc_pages()` on the module's device, which on boards like the
  Pi draws from the CMA area placed inside every peripheral's DMA window. Runs are
  tracked per node and returned whole at teardown.
- **Recycled slots skip the contiguous populate.** Arena pages stay installed for
  the node's lifetime, so a range populated once is still one run; the populate
  used to allocate and zero a fresh 4 MB run on every ALLOC and throw it away.
  On the Pi this was 1.9 ms per frame; the dma cell is 0.31 ms without it.
- **Single run per slot, ZONE_DMA option.** The contiguous populate takes the
  smallest order that covers the slot (a 633-page frame was 512 + 121 pages, which
  dma-contig refuses) and `contig_dma=1` allocates from ZONE_DMA for devices with a
  narrow DMA mask and no IOMMU.

### Evaluation (README)
- The paper's camera sweep repeated on the IMX219 at four raw10 frame sizes
  (0.38 to 10.2 MB) against Agnocast, CycloneDDS+SHM, FastDDS, FastDDS/UDP and
  CycloneDDS: ROSE's dma path stays at about 0.3 ms at every size, the copy paths
  scale with the frame, the closest arm is 67x slower at 10 MB.
- A device pipeline, camera to hardware ISP to consumer, with the ISP reading a
  received message in place and writing the next message's slot: 8.0 ms end to end
  including the ISP's 6.3 ms, against 28 to 62 ms for the copy pipelines.
- README rebuilt around the paper's figures; design notes, helper scripts and the
  durability test package moved out of the tree.

## v1.1 (2026-09-22)

Everything the WiP paper (v1.0-paper) left open on the device side, plus the
audit that followed it. 29 commits, 69 files, about +5,200 / -1,200 lines.

### Correctness and safety
- **fd ownership enforced** on `DESTROY_NODE`, `UNSUBSCRIBE` and `RETURN_SLOT`: a
  foreign fd can no longer destroy another process's node or return its slots.
- **One message type per topic**, enforced in the kernel: every endpoint sends its
  type name and a hash of its introspection layout; a later endpoint that differs
  is refused with `EPROTO` naming the topic's type. Also refuses a C-typesupport
  (rclpy) endpoint against a C++ one, whose layout differs.
- **`ROSE_QUERY` and an ABI signature.** The module reports a hash of every ioctl
  command value and band constant plus its geometry and enabled features; the rmw
  refuses to start on a mismatch instead of misreading the arena.
- `publisher_gid` identifies the publishing node; `ROSE_TAKE_P2` failures are
  reported instead of swallowed; a duplicated subscription-registry insert and a
  16-byte-element vector copy bug fixed; `calloc` follows `malloc`'s threshold in
  the heap hook; `ROSE_SYSTEM_END` is the arena bound everywhere.

### Device DMA (the export axis)
- **`ROSE_PUBLISH_FENCED`**: publish a loaned slot when a `dma_fence` (sync_file)
  signals, from a kernel worker, with no application thread in the path; a fence
  that errors or times out drops the message and releases the slot.
- **Subscriber-side export** (`ROSE_DMABUF_READER`, `rose_export_taken_dmabuf`):
  a received message as a read-only dma-buf, wherever the publisher put it, so an
  accelerator consumes it in place. The kernel pins the payload until the device
  closes the fd.
- **Import path** (`rose_adopt_dmabuf`, `ROSE_P2_PUB_RELEASE_REFS`): a
  device-owned dma-buf becomes the payload of a loaned message without a copy.
- **`ROSE_SLOT_WATCH`**: an eventfd that fires once when a slot is reclaimed, so a
  device buffer ring can be requeued deterministically.
- **Contiguous slots** for videobuf2 dma-contig importers (`contig_kb`,
  `contig_max_order`), later completed by the CMA work above.

### QoS, capacity, graph
- Slot LUT widened to 32 bits (`arena_mb` valid from 1 to 3072), `KEEP_ALL`
  served as `KEEP_LAST` at the 1024 ring maximum, depth 0 mapped to 16, and a
  `lapped_total` counter for messages a lagging subscriber missed.
- QoS downgrades warned once per endpoint; `rmw_qos_profile_check_compatible`
  answers honestly; type names filled in.
- `ROSE_GET_TOPICS` merged into the delegate's graph view, so `ros2 topic list -t`
  and `ros2 topic info` see ROSE topics with their types and counts; graph queries
  answered through the delegate.

### Huge-page zone (`huge_mb`)
- Repeated large slots backed by 2 MB runs and mapped with one PMD per process,
  populated by a worker on the publisher's NUMA node. Measured: it removes the
  publisher's re-fault cost under TRANSIENT_LOCAL retention (fill 2.55 ms to
  0.42 ms per 3 MB frame) and start-up faults, and does not change end-to-end
  latency in the paper's experiments or in Autoware. Kept as a retention and
  warm-up mechanism.

### Housekeeping
- Comment pass over kernel, rmw, heap hook and tests: comments describe the code
  as it is; history and measurement figures moved to the README.
- `rmw_stubs.cpp` is a pure generated file; `make tests`, `make bench`,
  `make POISON=1` targets; kernel-level tests for ownership, `ROSE_QUERY`, type
  identity, fences (sw_sync), graph, reader export, slot watch, lapping, huge
  zone.
- Design notes written during this cycle (huge-page verdict, RDMA review, kernel
  dispatch proposal and reading list) were moved out of the tree with v1.1's
  README rebuild; they are kept alongside the bench workspace.

## v1.0-paper (2026-09-10)

The version measured in *Work-in-Progress: Extending ROS 2 Zero-Copy
Communication from Device Driver* (RTSS 2026, Brief Presentations): kernel-owned
node arenas with fixed virtual bands, page-bitmap slot allocation and a page to
slot LUT, per-topic publish rings, the hybrid rmw with the FastDDS delegate, the
`LD_PRELOAD` heap hook for unsized types, TRANSIENT_LOCAL retention as a page pin
with in-place-rewrite detection, and dma-buf export of a slot to a V4L2 device
with unbounded-payload loans and dma-buf cache maintenance.
