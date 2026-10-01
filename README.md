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
  delegated to `rmw_fastrtps_cpp`, and the delegate is never called on a ROSE
  message's path: the executor blocks on ROSE's own descriptors, and delegate
  entities announce themselves through their own callbacks. Both rclcpp
  executors (wait-set and `EventsExecutor`) run on ROSE.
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
| `ROSE_DELEGATE_POLL_MS` | 1000 | safety interval at which a wait set with delegate entities asks the delegate anyway; normally they wake the wait themselves |
| `ROSE_TRACE_FILE` | unset | write per-message rmw timestamps (publish ioctl, wake, take) to `<file>.<pid>` for latency decomposition |
| `ROSE_TAKE_FOLD` | 1 | the previous slot's return and the eventfd drain ride on the TAKE ioctl; 0 keeps the read + TAKE + RETURN shape |
| `ROSE_ALLOC_BATCH` | 4 | slots of one size fetched per ALLOC_SLOTS_P2 and cached in the heap hook; 0 or 1 = one ALLOC per slot |
| `ROSE_FREE_DEFER` | 1 | the heap hook parks freed payloads and the next publish frees them in the kernel; 0 = one FREE_SLOT per free |
| `ROSE_WAIT_URING` | 0 | 1: the direct wait is one `io_uring_enter` that parks an asynchronous take per subscription in the kernel (`ROSE_URING_TAKE`); the publish that delivers the message completes it, so a reader spends one syscall per message and no ioctl |

Module parameters that matter in practice (`/sys/module/rose_core/parameters/`):

| parameter | default | meaning |
|---|---|---|
| `arena_mb` | 256 | per-node payload area in MB (address space; pages are faulted in on use) |
| `quarantine_mb` | 1 | freed payload held before reuse, so a stale reader sees consistent bytes |
| `retain_mb` | 32 | payload retained per TRANSIENT_LOCAL topic for late joiners |
| `contig_kb`, `contig_cma` | 0, N | physically contiguous slots for dma-contig importers without an IOMMU (see below); `contig_max_order` and `contig_dma` tune the buddy-allocator variant |
| `huge_mb` | 64 | 2 MB-page zone per node for large repeated slots; 0 disables |
| `lapped_total`, `retain_broken_total`, `arena_kb_total` | read-only | messages a lagging subscriber missed, retained snapshots a publisher overwrote, kernel memory in arenas |

### Handing topic memory to a device

`ROSE_EXPORT_DMABUF` wraps a slot in a dma-buf. Queue that fd to a V4L2 capture
device in `V4L2_MEMORY_DMABUF` mode and the driver writes frames into topic
memory; publishing hands the slot over with no copy. `kernel/bench_v4l2.c` is the
complete example (both the copy path and the DMA path, against any `/dev/videoN`).

Drivers that use videobuf2 dma-contig (Raspberry Pi unicam, many CSI receivers)
need the whole buffer in one physical run, and devices without an IOMMU often
reach only part of memory. ROSE handles this without configuration: when a
device attaches to an exported slot, the kernel checks whether the device has an
IOMMU, what its DMA mask is and whether the slot's pages are one run. If the
slot does not fit, it is re-backed on the spot with a run obtained through the
DMA API for that device (from the platform's CMA area on such boards), its
contents copied and the owner's mappings refreshed, and the node remembers the
device so its later slots of 64 KB and up are allocated to fit from the start.
`dmesg` reports both steps once per node. The module parameters `contig_kb`,
`contig_cma`, `contig_max_order` and `contig_dma` remain as a manual override
for a node that has not exported to a device yet.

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

The same sweep on a TurtleBot 3: Raspberry Pi 4 (4 GB, Ubuntu 24.04,
`6.8.0-1048-raspi`, four Cortex-A72), IMX219 camera over CSI-2 through the
`unicam` driver, raw10 Bayer frames at the sensor's four modes. The sweep was
taken with the module loaded as `contig_kb=256 contig_cma=1` (unicam is a
dma-contig driver, so a frame must be one physical run; the 10 MB frame needs
CMA); the attach-time device fit described above has since made those
parameters unnecessary and reproduces the dma cells with a bare `insmod`. 150
frames per run, three runs pooled, p50 (p99) in µs. Agnocast 2.3.5 was built for arm64 on the board;
iceoryx2 was not.

![latency vs frame size on the TurtleBot, fixed-size messages](figures/pi_w4a_fixed.png)

`uint8[N]` frames (every arm can loan):

| arm / mode | 640x480 (0.38 MB) | 1640x1232 (2.56 MB) | 1920x1080 (2.59 MB) | 3280x2464 (10.2 MB) |
|---|---|---|---|---|
| ROSE dma | 257 (342) | 265 (349) | 264 (354) | 275 (358) |
| ROSE loan | 949 (1,121) | 4,691 (5,202) | 4,768 (5,216) | 18,053 (18,593) |
| ROSE copy | 1,197 (1,491) | 8,245 (8,767) | 8,335 (8,938) | 31,602 (32,928) |
| Agnocast loan | 976 (1,111) | 5,461 (5,918) | 5,477 (5,976) | 21,263 (22,029) |
| CycloneDDS+SHM loan | 964 (1,203) | 4,802 (5,466) | 4,891 (5,501) | 18,331 (18,798) |
| FastDDS loan | 1,547 (1,880) | 7,736 (8,533) | 7,783 (8,485) | 28,832 (30,752) |
| FastDDS (UDP) loan | 1,989 (2,532) | 10,705 (11,915) | 10,645 (11,816) | 41,862 (44,904) |
| CycloneDDS copy | 3,295 (3,709) | 20,650 (22,147) | 21,090 (22,222) | 99,170 (102,999) |

![latency vs frame size on the TurtleBot, sensor_msgs/Image](figures/pi_w4a_image.png)

`sensor_msgs/Image` (the DDS arms cannot loan an unsized type):

| arm / mode | 640x480 (0.38 MB) | 1640x1232 (2.56 MB) | 1920x1080 (2.59 MB) | 3280x2464 (10.2 MB) |
|---|---|---|---|---|
| ROSE dma | 310 (389) | 319 (409) | 318 (439) | 319 (416) |
| ROSE loan | 1,101 (1,349) | 5,527 (6,154) | 5,628 (6,176) | 21,480 (22,305) |
| ROSE copy | 984 (1,140) | 6,004 (6,388) | 6,084 (6,431) | 23,109 (23,675) |
| Agnocast loan | 998 (1,149) | 5,434 (5,969) | 5,542 (6,155) | 21,340 (22,658) |
| FastDDS copy | 2,182 (2,645) | 11,629 (12,687) | 11,653 (12,643) | 43,676 (46,331) |
| FastDDS (UDP) copy | 2,633 (3,246) | 14,179 (15,546) | 14,767 (15,902) | 55,311 (58,259) |
| CycloneDDS+SHM copy | 2,867 (3,240) | 18,670 (19,437) | 18,623 (19,371) | 81,907 (84,685) |
| CycloneDDS copy | 3,189 (3,580) | 19,359 (20,820) | 19,507 (21,091) | 90,727 (98,150) |

The DMA path is flat at about 0.3 ms from 0.38 MB to 10 MB, and that 0.3 ms is
the rclcpp and rmw path on this CPU (the same frames measured with a raw ioctl
subscriber, `kernel/bench_v4l2`, arrive in 15 µs). Every copy path scales with
the frame, and more steeply than on x86, because V4L2 driver buffers are mapped
uncached on this SoC: the best copy-based arm is 66x slower at 10 MB and burns
28 percent of the CPU against 1 to 3 for ROSE. Agnocast's loan sits on top of
ROSE's loan at every size, as on x86: the two differ only in where the message
memory lives, and both still pay the copy out of the driver buffer that the dma
path does not. Frame integrity was verified with the harness's content hash
(`CHECK=1`): no mismatches.

### A device pipeline: camera, ISP, consumer

Same board. The camera's raw frame is published as a `sensor_msgs/Image`; a
second node hands it to the Pi's hardware ISP (`bcm2835-isp`, a V4L2 mem2mem
device) and publishes the processed 1080p YUYV frame (4.1 MB) as a fixed-size
message; a third node consumes it. Latency is camera `DQBUF` to the consumer's
callback, so it spans both hops and the ISP's own processing time (6.3 ms,
identical in every arm). 300 frames per run, three runs pooled, µs.

| pipeline | p50 | p99 | ISP node: hand-in / ISP / hand-out (median) |
|---|---|---|---|
| ROSE, dma-buf chain (camera DMAs into a slot, ISP reads it in place and writes the next slot) | 8,021 | 9,379 | 939 / 6,325 / 114 |
| ROSE, copies (driver buffer → message, message → ISP buffer, ISP buffer → message) | 28,229 | 29,645 | 1,931 / 6,510 / 13,209 |
| FastDDS, copies | 36,119 | 38,035 | 1,312 / 6,517 / 15,791 |
| CycloneDDS+SHM, copies | 38,206 | 40,248 | 1,366 / 6,527 / 10,628 |
| CycloneDDS, copies | 61,766 | 64,612 | 1,487 / 6,522 / 26,180 |

![camera to ISP to consumer latency breakdown](figures/pi_chain_breakdown.png)

Take the ISP out and the chain costs 1.7 ms end to end on ROSE against 22 to
55 ms on the copy pipelines. Of ROSE's 1.7 ms, about 0.9 ms is handing the
received message to the ISP (`rose_export_taken_dmabuf` plus the driver's
`QBUF`, which on this cache-incoherent SoC includes cleaning 2.6 MB of cache
for the device), and 0.1 ms is publishing the ISP's output slot. Handing the
ISP's 4 MB output out through a copy costs 10 to 26 ms on the other arms,
because the ISP's own buffers are mapped uncached and the transport copies the
frame again on publish. In the ROSE chain the CPU never reads or writes a pixel.

The camera and consumer nodes are the paper's bench nodes; the ISP node
(`isp_node`: subscriber-side export in, loaned export out) lives in the same
bench workspace, outside this repository.

### Where the remaining latency goes

With the copies gone, what is left between publish() and the callback on the
dma path is the rmw and the executor. `ROSE_TRACE_FILE` records, per message,
the publish ioctl, the wait's return and the take; with the callback's own
timestamp that splits the path into publish / wake / executor / take /
dispatch. Below, the subscriber carries 0 to 64 idle subscriptions and the
other cores are idle or under `stress-ng`, for rclcpp's wait-set executor
(solid) and its `EventsExecutor` (hatched); medians per stage, total p99.9 as a
tick or a number. x86 is measured with deep idle states off (their exit alone
is 40 µs); the Pi has none.

![publish to callback decomposed by stage, both executors, x86 and Pi](figures/executor_decomposition.png)

The first version of this measurement showed a stage between the wake and the
take taking 60 to 73 percent of the path and growing with the subscription
count, and the `EventsExecutor` not paying it. That stage was not rclcpp: it
was this rmw's wait path asking FastDDS, on a timer, whether a parameter
service had a request, which at camera rates happened on every wakeup. Since
v1.3 delegate entities wake the wait through their own callbacks and the
timer is a safety net, and the figure above is the result: 13 µs on x86 and
88 µs on the Pi with the wait-set executor, flat in the number of
subscriptions; rclcpp's own wait-set work is 3 to 5 µs on x86 and 23 to 29 µs
on the Pi, and the `EventsExecutor` adds a thread hand-over (7 and 44 µs)
instead. On the Pi the remaining stages are the wake (31 µs) and the two
ioctls (publish 18, take 9).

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
