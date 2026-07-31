# ROSE — Kernel-Owned Topic Runtime for ROS 2

ROSE moves the ROS 2 topic data plane into the kernel. A topic's messages live
in a kernel-owned arena that maps at the same virtual address in every process,
so a subscriber can read a publisher's message through a pointer — no
serialization, and for large payloads no copy at all.

The workload does not know. ROSE implements the existing `rmw` interface, so
unmodified Autoware runs on it; nothing above `rmw` changes.

See `docs/ROSE_v2_Design.md` for the architecture,
`docs/ROSE_v2_Implementation_Manifest.md` for the function-by-function map, and
`docs/ROSE_Autoware_Baseline_Results.md` for measured results and the
configuration that produced them.

## Where it stands

Autoware's `logging_simulator` runs with the lidar pointcloud topics on the ROSE
data plane. Measured p50 latency:

| backend | 119 KB | 3 MB | 135 KB |
|---|---|---|---|
| cyclonedds | 216 µs | 3073 µs | 218 µs |
| fastrtps | 311 µs | 1870 µs | 307 µs |
| **ROSE, loaned take** | **212 µs** | **228 µs** | **221 µs** |

The point is the shape, not the ratio: 3 MB costs about what 119 KB costs, so
latency has stopped tracking payload size. Message counts match the DDS
baselines, so this is not bought with drops. Scope, caveats and reproduction
steps are in the results doc — read it before quoting a number.

## How it is put together

ROSE is a **hybrid rmw**. Topics named in `ROSE_TOPICS` use the kernel data
plane; everything else — the other several hundred topics, all services,
discovery, the node graph — is delegated to `rmw_fastrtps_cpp`, loaded with
`RTLD_LOCAL` so the two implementations' identical symbol names do not collide.
This is deliberate: the interesting claim is about bulk sensor traffic on a
single host, and delegating the rest keeps the rest working.

```
ROSE_TOPICS=/sensing/lidar/top/pointcloud_before_sync:/sensing/lidar/concatenated/pointcloud
```

Three pieces cooperate:

- **`kernel/`** owns the memory. Each node gets a 4 GB virtual band at a fixed
  address (`ROSE_SYSTEM_BASE + id * ROSE_NODE_STRIDE`); a page-bitmap allocator
  hands out payload slots inside it, and slot lifetime is kernel business —
  `ref_count`, deferred reclaim, and fd-based cleanup when a process dies.
  Because the kernel owns the pages rather than mapping a publisher's heap, it
  can also protect them, account them, and — future work — hand them to a DMA
  engine.
- **`heaphook/`** is an `LD_PRELOAD` interposer that routes allocations above
  `ROSE_P2_SIZE_THRESHOLD` into the calling process's arena band. This is what
  makes unsized types work: `sensor_msgs::msg::PointCloud2::data` is
  `std::vector<uint8_t, std::allocator<uint8_t>>`, fixed at compile time by
  rosidl, so the allocator cannot be replaced from above — the only place left
  to intervene is `malloc`.
- **`rmw_rose_cpp/`** is thin. Publish flattens a small message master into a
  slot and records large payloads as absolute arena references, which the kernel
  pins. Take either rebuilds an owned message (one copy) or, on the loaned path,
  hands the reader a pointer to a genuine C++ object living in the arena (no
  copy).

## Layout

```
kernel/          rose_core.c, rose_ioctl.h (the kernel/userspace contract), Makefile
heaphook/        rose_heaphook.c — LD_PRELOAD malloc interposer
rmw_rose_cpp/    the rmw implementation (a ROS 2 ament_cmake package)
  include/rmw_rose_cpp/rose_ioctl.h  -> symlink to ../../../kernel/rose_ioctl.h
scripts/         gen_stubs.py (regenerate rmw stubs from installed headers)
test/            message definitions for the test packages
docs/            design, implementation manifest, measured results
```

`rose_ioctl.h` has ONE source of truth in `kernel/`; the rmw package and the heap
hook both include that same file, so the three can never disagree on the ioctl
contract or on the address-band layout.

## Build and run

Kernel module:

```
cd kernel && make
sudo rmmod rose_core 2>/dev/null
sudo insmod rose_core.ko
sudo chmod 666 /dev/rose
dmesg | grep "ROSE: loaded"
```

Expect `ROSE: loaded [/dev/rose] max_nodes=256 max_topics=1024 base=0x500000000000 stride=0x100000000 arena=256MB`.
Reloading requires every process holding `/dev/rose` to exit first, so kill the
workload before `rmmod`.

Heap hook:

```
cd heaphook && make          # -> librose_heaphook.so
```

rmw package, from a colcon workspace whose `src/` contains or symlinks
`rmw_rose_cpp`, inside the ROS 2 environment:

```
colcon build --packages-select rmw_rose_cpp
```

Then point ROS 2 at it:

```
export RMW_IMPLEMENTATION=rmw_rose_cpp
export ROSE_TOPICS=/your/big/topic
export LD_PRELOAD=/path/to/librose_heaphook.so
export ROS_DISABLE_LOANED_MESSAGES=0     # zero-copy receive; only safe if the
                                         # subscriber does not retain messages
                                         # past its callback (see below)
```

If the rmw stub signatures drift from the installed distribution, regenerate
them against the real headers:

```
python3 scripts/gen_stubs.py /opt/ros/jazzy/include/rmw rmw_rose_cpp/src/rmw_stubs.cpp
```

`ROSE_ROUTE_DEBUG=1` prints every routing decision, which is the fastest way to
catch a topic name that does not match `ROSE_TOPICS`.

## Verifying

`rose_pc_test` publishes deterministic `PointCloud2` messages and verifies every
member on receipt — the nested `Header` (a message inside a message, with a
string), the `PointField` message sequence, and the multi-megabyte `data`
vector. It exercises both string representations, which matters: short strings
live inside the struct object and long ones do not.

```
ros2 run rose_pc_test pc_listener &
ros2 run rose_pc_test pc_talker
```

A clean run prints `PASS` lines with `fail=0`.

The module exposes no statistics interface yet, so behaviour is observed from
outside: `dmesg` for node/topic events, and `bpftrace` on the ioctl boundary for
data-plane rates and kernel time.

## Known limitations

These are load-bearing. Do not read the results without them.

- **Loaned take assumes the reader does not retain the message.** rclcpp returns
  the loan when the callback returns, which is why ROS 2 disables loans by
  default. A node that parks the message for later — Autoware's concatenate node
  does, until all its input clouds arrive — reads memory whose loan is already
  back. The page allocator is next-fit with a forward-moving hint, so freed pages
  are not reused until it wraps the arena, and nothing has broken; but that grace
  is an accident of the allocator, not a policy, and it shrinks as the arena
  fills.
- **QoS is History/Depth only.** `KEEP_ALL`, `RELIABLE` and `TRANSIENT_LOCAL` are
  fields in `struct rose_qos` with no behaviour, and `get_actual_qos` reports
  BEST_EFFORT/VOLATILE whatever was requested. This is invisible today only
  because the routed topics use `SensorDataQoS`, which is exactly what is
  implemented; routing a RELIABLE or TRANSIENT_LOCAL topic would silently
  downgrade it.
- **No graph introspection on ROSE-native topics**, so `ros2 topic list` and
  `ros2 topic hz` do not see them.
- **No DDS bridge.** Every participant on a routed topic must run
  `rmw_rose_cpp` with the same `ROSE_TOPICS`; a plain DDS subscriber receives
  nothing. There is no per-endpoint coexistence.
- **Same host only.** Remote transport stays with the delegate.
- **Serialization is never supported** on ROSE-native topics, by design.

## Roadmap toward 1.0

1. **Explicit bounded quarantine** for freed payload ranges, replacing the
   allocator's accidental grace period with a guaranteed, measurable one.
2. **Fault on reuse** — once a quarantined range is recycled, a stale reader
   should take a fault at a known address instead of silently reading another
   message's bytes. Owning the pages is what makes this possible; a library that
   maps a publisher's heap cannot do it.
3. **Copy-on-write retention** for `TRANSIENT_LOCAL`, so keeping history for
   late joiners costs only the pages actually overwritten.
4. **`dma-buf` export of arena pages**, so a sensor can DMA straight into topic
   memory and the driver's copy into the message disappears as well. The arena is
   currently `vmalloc_user`, which is virtually contiguous but physically
   scattered, so this needs a scatterlist and `dma_buf_ops` — bounded work, and
   the natural consequence of the kernel owning the pages.
