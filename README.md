# ROSE — Kernel-Owned Topic Runtime for ROS 2

ROSE moves the ROS 2 topic data plane into the kernel. A topic's messages live in
a kernel-owned arena that maps at the same virtual address in every process, so a
subscriber can read a publisher's message through a pointer — no serialization,
and for large payloads no copy at all.

The workload does not know. ROSE implements the existing `rmw` interface, so
unmodified ROS 2 applications run on it; nothing above `rmw` changes.

What separates it from other zero-copy transports is not the absence of copies —
it is that the kernel *owns* the memory. Ownership is what lets it decide message
lifetime independently of the publisher, expose only published messages instead of
a whole heap, revoke or instrument access through the page tables, and lend topic
pages to a device.

> Research code, under active development. It carries no performance claims: the
> measurements taken so far are not a proper evaluation, and this file will be
> rewritten around the paper once that exists.

## How it is put together

ROSE is a **hybrid rmw**. Topics named in `ROSE_TOPICS` use the kernel data plane;
everything else — all other topics, services, discovery, the node graph — is
delegated to `rmw_fastrtps_cpp`, loaded with `RTLD_LOCAL` so the two
implementations' identical symbol names do not collide. The interesting claim is
about bulk sensor traffic on a single host, and delegating the rest keeps the rest
working.

```
kernel/          rose_core.c, rose_ioctl.h (the kernel/userspace contract), Makefile
                 test_dmabuf.c — dma-buf export/import check
                 test_multirel.c — publisher/topic relationships beyond 1:1
heaphook/        rose_heaphook.c — LD_PRELOAD malloc interposer
rmw_rose_cpp/    the rmw implementation (a ROS 2 ament_cmake package)
  include/rmw_rose_cpp/rose_ioctl.h  -> symlink to ../../../kernel/rose_ioctl.h
scripts/         gen_stubs.py (regenerate rmw stubs from installed headers)
test/            rose_msgs (resizable blob message), rose_tl_test (durability)
```

`rose_ioctl.h` has ONE source of truth in `kernel/`; the rmw package and the heap
hook include that same file, so the three can never disagree on the ioctl contract
or the address-band layout.

**`kernel/`** owns the memory. Each node gets a 4 GB virtual band at a fixed
address (`ROSE_SYSTEM_BASE + id * ROSE_NODE_STRIDE`); a page-bitmap allocator
hands out payload slots inside it, pages arrive through a fault handler, and slot
lifetime is kernel business — reference counts, deferred reclaim, and fd-based
cleanup when a process dies.

Per-node rather than per-topic because the hooked allocator has to commit memory
at `malloc` time, before the topic is known; the node is the largest unit knowable
then.

**`heaphook/`** is an `LD_PRELOAD` interposer that routes allocations above
`ROSE_P2_SIZE_THRESHOLD` into the calling process's arena band. This is what makes
unsized types work: `sensor_msgs::msg::PointCloud2::data` is
`std::vector<uint8_t, std::allocator<uint8_t>>`, fixed at compile time by rosidl,
so the allocator cannot be replaced from above — the only place left to intervene
is `malloc`.

**`rmw_rose_cpp/`** is thin. Publish flattens a small message master into a slot
and records large payloads as absolute arena references, which the kernel pins;
take either rebuilds an owned message (one copy) or, on the loaned path, hands the
reader a pointer to a genuine C++ object living in the arena (no copy).

## Build

```sh
cd kernel && make
sudo rmmod rose_core 2>/dev/null; sudo insmod rose_core.ko
sudo chmod 666 /dev/rose
dmesg | grep "ROSE: loaded"

cd ../heaphook && make        # -> librose_heaphook.so
```

Expect `ROSE: loaded [/dev/rose] max_nodes=256 max_topics=1024
base=0x500000000000 stride=0x100000000 arena=256MB`. Reloading requires every
process holding `/dev/rose` to exit first, so stop the workload before `rmmod`.

Then the rmw package, from a colcon workspace whose `src/` contains or symlinks
`rmw_rose_cpp`. `RMW_IMPLEMENTATION` must **not** be set at build time —
`rmw_implementation_cmake` resolves it during configure and fails on unregistered
implementations; ROSE is loaded via `dlopen` at runtime instead.
`scripts/rebuild.sh` does this correctly.

```sh
colcon build --packages-select rmw_rose_cpp
```

Verified against Linux 6.8. Every kernel symbol an out-of-tree module uses is a
version dependency; the ones ROSE relies on, and the constraint each carries, are
listed at the top of `kernel/rose_core.c`.

## Run

```sh
export RMW_IMPLEMENTATION=rmw_rose_cpp
export ROSE_TOPICS=/your/big/topic:/another/one
export LD_PRELOAD=/path/to/librose_heaphook.so
export ROS_DISABLE_LOANED_MESSAGES=0   # zero-copy receive; read the caveat below
```

`ROSE_TOPICS` is a colon-separated list of fully qualified topic names. Anything
not listed goes to the delegate. `ROSE_ROUTE_DEBUG=1` prints every routing
decision, which is the fastest way to catch a name that does not match.

Module parameters, all with working defaults:

| parameter | default | meaning |
|---|---|---|
| `quarantine_mb` | 64 | freed payload held per node before reuse, so a reader holding a stale pointer keeps seeing consistent bytes. 0 disables. |
| `retain_mb` | 32 | payload retained per TRANSIENT_LOCAL topic for late joiners. 0 disables durability. |
| `pfn_map` | Y | map arena pages as pfns with write-notify. `N` selects the older page-backed path, which cannot enforce durability or export `dma-buf`. |
| `stale_detect` | N | encode a generation in payload addresses so a stale read faults instead of returning another message's bytes. **Experimental** — it also refuses some legitimate reads. |
| `retain_broken_total` | — | read-only counter: times a publisher overwrote a message it still owed a late joiner. |
| `retain_evicted_total` | — | read-only counter: retained messages released to stay within `retain_mb`. |
| `retain_refused_total` | — | read-only counter: retentions declined because a payload is already retained by too many messages. |

Read the counters at `/sys/module/rose_core/parameters/`. There is no other
statistics interface yet; behaviour is otherwise observed with `dmesg` and with
`bpftrace` on the ioctl boundary.

### Optional: hand topic memory to a device

`ROSE_EXPORT_DMABUF` wraps an allocated slot in a `dma-buf` and returns its fd.
Give that fd to a device — a V4L2 capture node in `V4L2_MEMORY_DMABUF` mode, a
GPU, an FPGA — and it DMAs straight into topic memory, which the publisher then
publishes as-is. `ROSE_IMPORT_DMABUF` is the mirror, for when the device owns the
allocation: its pages are attached into a window at the top of the node's band and
given an ordinary slot. The exported fd pins the slot, so the kernel will not
reclaim memory a device may still be writing.

Import needs the exporter's scatterlist to carry `struct page`s — udmabuf, the
dma-heap system heap, shmem-backed GEM, most videobuf2 planes. Device memory with
no `struct page` is refused with `-EOPNOTSUPP` rather than mapped wrongly.

## Verify

```sh
# 3 MB PointCloud2 round-trip: nested Header and its Time, the PointField
# sequence, the data vector, and both string representations. Expect fail=0.
ros2 run rose_pc_test pc_listener &
ros2 run rose_pc_test pc_talker

# TRANSIENT_LOCAL durability: a subscriber started after the publisher goes quiet
# must still receive the retained history, byte-exactly.
ros2 run rose_tl_test tl_talker --depth=5 --count=8 &
sleep 6
ros2 run rose_tl_test tl_listener --depth=10 --secs=5

# With --rewrite the publisher overwrites what it still owes the late joiner.
# The subscriber must then receive NOTHING rather than anything corrupt, and
# retain_broken_total must rise.
ros2 run rose_tl_test tl_talker --depth=5 --count=8 --rewrite &

# dma-buf export and import, both directions. Uses udmabuf as a foreign
# exporter, so no hardware is needed.
cd kernel && gcc -O2 -I. test_dmabuf.c -o test_dmabuf && sudo ./test_dmabuf

# Publisher/topic relationships beyond 1:1 — one publisher on many topics, many
# publishers on one topic, and a payload shared by messages on two topics.
gcc -O2 -I. test_multirel.c -o test_multirel && sudo ./test_multirel
```

`run_soak_1mb.sh` and `run_stress_poison.sh` exercise sustained publishing under
page reuse. If the rmw stub signatures drift from the installed distribution,
regenerate them against the real headers:

```sh
python3 scripts/gen_stubs.py /opt/ros/jazzy/include/rmw rmw_rose_cpp/src/rmw_stubs.cpp
```

## Caveats

Load-bearing for anyone running this.

- **Subscriber-side zero-copy is not the default.** The owned take path rebuilds
  the message, which copies the whole payload; only the loaned path hands back a
  pointer into the arena. That needs `ROS_DISABLE_LOANED_MESSAGES=0`, and see the
  next point for when it is safe.
- **Loaned take assumes the subscriber does not retain the message.** rclcpp
  returns the loan when the callback returns, which is why ROS 2 disables loans by
  default. A node that parks the message for later — Autoware's concatenate node
  does, until all its input clouds arrive — reads memory whose loan is already
  back. The quarantine bounds the window; it does not close it. Leave
  `ROS_DISABLE_LOANED_MESSAGES` unset for anything load-bearing.
- **QoS is depth and durability only.** RELIABLE is downgraded to best-effort and
  KEEP_ALL is unsupported, both silently.
- **Durability is a pin, and a publisher can break it.** Retention costs no copy
  because the pages simply are not reclaimed, but a publisher that rewrites a
  retained buffer in place destroys the snapshot. That is detected and counted
  (`retain_broken_total`), and the affected message is withheld rather than
  delivered corrupt — a late joiner gets fewer messages, never wrong ones.
- **No DDS bridge.** Every participant on a routed topic must run `rmw_rose_cpp`
  with the same `ROSE_TOPICS`; a plain DDS subscriber receives nothing. There is
  no per-endpoint coexistence.
- **No graph introspection on ROSE-native topics**, so `ros2 topic list` and
  `ros2 topic hz` do not see them.
- **Same host only.** Services, clients and remote transport stay with the
  delegate. Serialization is never supported on ROSE-native topics, by design.
- **Out-of-tree kernel module**, so kernel-version dependent.
