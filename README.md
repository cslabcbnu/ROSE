# ROSE — a kernel-owned topic runtime for ROS 2

ROSE moves the ROS 2 topic data plane into the Linux kernel. A topic's messages
live in kernel-owned memory that is mapped at the same virtual address in every
process, so a subscriber reads a publisher's message through a pointer, and a
device can DMA a frame straight into the message it will be published as. The
copy between the driver buffer and the ROS 2 message, which every user-space
zero-copy transport still pays, is absent.

![camera-to-subscriber data path in DDS, shared-memory transports and ROSE](figures/datapath.png)

ROSE implements the standard `rmw` interface. Unmodified ROS 2 applications run
on it; nothing above `rmw` changes.

> Research code. The design and the measurements below are described in
> *Work-in-Progress: Extending ROS 2 Zero-Copy Communication from Device Driver*
> (RTSS 2026, Brief Presentations track).

## What it does

- **Kernel-owned topic memory.** Each node gets a 4 GB virtual band at a fixed
  address. A page-bitmap allocator hands out message slots inside it, pages are
  faulted in on use, and slot lifetime (reference counts, deferred reclaim,
  cleanup when a process dies) is kernel business.
- **Zero-copy publish/subscribe on one host.** Publish records a slot reference
  in a per-topic ring; take hands the subscriber a pointer into the publisher's
  band (loaned take) or rebuilds an owned message (one copy).
- **Unsized message types.** An `LD_PRELOAD` heap hook routes large allocations
  (`std::vector` payloads such as `PointCloud2::data`) into the node's band, so
  variable-size messages are zero-copy without changing the message definitions.
- **Device DMA into and out of messages.** A slot can be exported as a dma-buf
  and queued to a V4L2 driver, GPU or FPGA (export path); a device-owned buffer
  can be adopted as a message payload (import path); a device completion fence
  can publish the message with no CPU in the loop (`ROSE_PUBLISH_FENCED`); and a
  subscriber can export a received message read-only so an accelerator consumes
  it where it lies.
- **Hybrid rmw.** Topics listed in `ROSE_TOPICS` use the kernel data plane.
  Everything else (other topics, services, discovery, the node graph) is
  delegated to `rmw_fastrtps_cpp`.
- **Safety at the pointer boundary.** One message type per topic, enforced by a
  layout hash; an ABI signature check between module and rmw at start-up;
  TRANSIENT_LOCAL retention implemented as a page pin, with in-place rewrites
  detected and withheld rather than delivered corrupt.

![ROSE architecture: node arena, publish ring, dma-buf export and import](figures/architecture.png)

## Requirements

- Linux 6.8 with kernel headers (`linux-headers-$(uname -r)`). Verified on
  x86-64 (Ubuntu 24.04) and arm64 (Raspberry Pi 4, Ubuntu 24.04, `6.8.0-raspi`).
  4 KB pages and a 48-bit user address space are required; the kernel symbols
  the module depends on are listed at the top of `kernel/rose_core.c`.
- ROS 2 Jazzy with `rmw_fastrtps_cpp` (the delegate).
- `gcc`, `make`, `colcon`.

## Install

Kernel module and heap hook:

```sh
cd kernel && make                 # -> rose_core.ko (and rose_dmatest.ko, an IOMMU probe)
sudo insmod rose_core.ko
sudo chmod 666 /dev/rose
dmesg | grep "ROSE: loaded"       # ROSE: loaded [/dev/rose] max_nodes=256 ... arena=256MB
cd ../heaphook && make            # -> librose_heaphook.so
```

The rmw package, from a colcon workspace whose `src/` contains or symlinks
`rmw_rose_cpp`. `RMW_IMPLEMENTATION` must not be set while building:
`rmw_implementation_cmake` resolves it at configure time and fails on
implementations it does not know; ROSE is loaded with `dlopen` at run time.

```sh
cd /path/to/ros2_ws
ln -s /path/to/ROSE/rmw_rose_cpp src/rmw_rose_cpp
env -u RMW_IMPLEMENTATION bash -c 'source /opt/ros/jazzy/setup.bash && colcon build --packages-select rmw_rose_cpp'
```

Check the module from user space without any ROS 2 process:

```sh
cd kernel && make tests
sudo ./test_query          # ABI signature and geometry agree with the header
sudo ./test_dmabuf         # dma-buf export and import (udmabuf stands in for a device)
sudo ./test_types          # a second message type on a topic is refused
sudo ./test_multirel ./test_owner ./test_graph ./test_watch ./test_reader_export
```

Reloading the module requires every process holding `/dev/rose` to exit first.

## Run

```sh
source /path/to/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_rose_cpp
export ROSE_TOPICS=/sensing/lidar/top/pointcloud:/sensing/camera/image_raw
export LD_PRELOAD=/path/to/ROSE/heaphook/librose_heaphook.so
export ROS_DISABLE_LOANED_MESSAGES=0      # zero-copy receive; see Caveats
ros2 run <your_package> <your_node>
```

| variable | default | meaning |
|---|---|---|
| `ROSE_TOPICS` | unset | colon-separated fully qualified topic names on the kernel data plane; everything else goes to the delegate |
| `ROSE_ROUTE_DEBUG` | unset | print one line per topic that is created but not in `ROSE_TOPICS` |
| `ROS_DISABLE_LOANED_MESSAGES` | 1 | set to 0 for the loaned (zero-copy) take; read by rclcpp, not by ROSE |
| `ROSE_SIZE_THRESHOLD` | 64 KiB | allocations at or above this size are routed into the band by the heap hook |

Module parameters that matter in practice (`/sys/module/rose_core/parameters/`):

| parameter | default | meaning |
|---|---|---|
| `arena_mb` | 256 | per-node payload area in MB (address space; pages are faulted in on use) |
| `quarantine_mb` | 1 | freed payload held before reuse, so a stale reader sees consistent bytes |
| `retain_mb` | 32 | payload retained per TRANSIENT_LOCAL topic for late joiners |
| `contig_kb`, `contig_max_order`, `contig_dma` | 0, 6, N | physically contiguous slots for dma-contig importers without an IOMMU (see below) |
| `huge_mb` | 64 | 2 MB-page zone per node for large repeated slots; 0 disables |
| `lapped_total`, `retain_broken_total`, `arena_kb_total` | read-only | messages a lagging subscriber missed, retained snapshots a publisher overwrote, kernel memory in arenas |

### Handing topic memory to a device

`ROSE_EXPORT_DMABUF` wraps a slot in a dma-buf. Queue that fd to a V4L2 capture
device in `V4L2_MEMORY_DMABUF` mode and the driver writes frames into topic
memory; publishing hands the slot over with no copy. `kernel/bench_v4l2.c` is the
complete example (both the copy path and the DMA path, against any `/dev/videoN`).

Drivers that use videobuf2 dma-contig (Raspberry Pi unicam, many CSI receivers)
need the whole buffer in one physical run, and devices without an IOMMU often
reach only part of memory. Load the module with

```sh
sudo insmod rose_core.ko contig_kb=2048 contig_max_order=10 contig_dma=1
```

so slots of 2 MB and above are backed by a single run allocated from ZONE_DMA.

From a node, four entry points cover the rest of the device story and are
resolved at run time so the node still runs on any other rmw:
`rose_export_loaned_dmabuf` (a loaned message's slot as a dma-buf for a device
to fill), `rose_attach_fence` (publish when the device's `sync_file` signals),
`rose_adopt_dmabuf` (a device-owned buffer becomes the payload of a loaned
message), `rose_export_taken_dmabuf` (a received message as a read-only dma-buf
for an accelerator). Because `rmw_implementation` loads the rmw with
`RTLD_LOCAL`, resolve them through
`dlopen("librmw_rose_cpp.so", RTLD_NOW | RTLD_NOLOAD)` and `dlsym` on that handle.

## Evaluation

Setup: Xeon E5-2696 v4 (2.2 GHz, 44 cores), 128 GB, Ubuntu 24.04, Linux 6.8,
ROS 2 Jazzy. Frames come from the `vivid` virtual camera through the V4L2 API at
30 fps; latency is measured from the driver returning the frame (`VIDIOC_DQBUF`)
to the subscriber callback. Every arm is the same binary with
`RMW_IMPLEMENTATION` changed, except Agnocast, which uses its own API. About
1,060 frames per configuration after warm-up. Figures are regenerated from the
paper's data.

### Where the time goes without ROSE

Share of end-to-end latency taken by the device-to-message copy (red), the
transport (borrow and publish) and delivery, for six transports. The copy the
zero-copy transports cannot remove is 70 to 95 percent of their total at 2160p.

![share of end-to-end latency per stage, 1080p and 2160p](figures/motivation_breakdown.png)

### End-to-end latency against frame size

One camera, one subscriber. Fixed-size `uint8[N]` messages (top) use DDS loans;
`sensor_msgs/Image` (bottom) is a variable-size type, which DDS and iceoryx2
cannot loan, so they run the copy path. ROSE stays at 85 to 96 µs from 0.6 MB
to 15.8 MB; the closest other arm at 2160p is 56x slower.

![latency vs frame size, fixed-size messages](figures/w4a_fixed.png)

![latency vs frame size, sensor_msgs/Image](figures/w4a_image.png)

### Topologies

1080p `sensor_msgs/Image`, eight endpoints: one camera to eight subscribers,
eight cameras to one subscriber, eight cameras on eight topics between one
publisher and one subscriber process. Boxes are the 10th to 90th percentile,
whiskers min and max, dots the median. ROSE medians are 123, 20 and 23 µs; the
fastest other arm is 5.5x, 58x and 107x slower.

![latency per topology](figures/w4d_topology.png)

### Breakdown with ROSE

The same stages as the motivation figure, in absolute microseconds, with ROSE
added. The device-to-message stage does not exist on ROSE's DMA path; what
remains is the cost of exporting the slot, 31 µs at 1080p and 51 µs at 2160p,
which does not scale with the frame because no bytes move.

![end-to-end latency breakdown including ROSE](figures/w6_breakdown.png)

### A real camera on a robot

Raspberry Pi 4 (TurtleBot 3, 4 GB, Ubuntu 24.04, `6.8.0-1048-raspi`), IMX219
over CSI-2 through the `unicam` driver, 1080p raw10 frames of 2.59 MB, 200
frames, `kernel/bench_v4l2` with `contig_kb=2048 contig_max_order=10 contig_dma=1`:

| path | e2e p50 | e2e p99 | max |
|---|---|---|---|
| driver buffer, copy into the message slot | 5,489 µs | 9,616 µs | 9,618 µs |
| driver DMA into the message slot (ROSE) | 15.3 µs | 34.5 µs | 82.3 µs |

## Caveats

- **Loaned take assumes the subscriber does not keep the message.** rclcpp
  returns the loan when the callback returns (which is why ROS 2 disables loans
  by default). A node that stores the message past the callback reads memory
  whose loan is already back. Leave `ROS_DISABLE_LOANED_MESSAGES` unset for
  such nodes; the owned take copies once and is always safe.
- **One message type per topic.** The first endpoint fixes the type; a later
  endpoint with a different layout is refused with `EPROTO`. This also refuses
  the Python CLI (`ros2 topic echo`) on a topic carrying a C++ type, because the
  C typesupport has a different layout.
- **QoS is depth and durability.** The ring is per topic and shared by its
  publishers (depth 1..1024). RELIABLE is served best-effort and KEEP_ALL as
  KEEP_LAST at the ring maximum; each downgrade is logged once per endpoint.
- **Same host, no DDS bridge.** Every participant on a routed topic must run
  `rmw_rose_cpp` with the same `ROSE_TOPICS`. Services, clients and remote
  transport go to the delegate.
- **Out-of-tree kernel module**, so kernel-version dependent.

## Repository layout

```
kernel/        rose_core.c, rose_ioctl.h (the kernel/userspace contract), Makefile
               test_*.c   ioctl-level checks (make tests)
               bench_*.c  device DMA benches (make bench): bench_v4l2 for any V4L2 device
               rose_dmatest*  a probe that maps a dma-buf through a PCIe device behind an IOMMU
heaphook/      rose_heaphook.c, the LD_PRELOAD interposer, and its standalone tests
rmw_rose_cpp/  the rmw implementation (ament_cmake package); rmw_stubs.cpp is generated
figures/       the evaluation figures above
```

`rose_ioctl.h` has one source of truth in `kernel/`; the rmw package and the heap
hook include that same file, and `ROSE_QUERY` verifies at start-up that the
loaded module was built from the same contract.
