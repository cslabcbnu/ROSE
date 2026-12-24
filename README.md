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

> Research code. The idea was first described in *Work-in-Progress: Extending
> ROS 2 Zero-Copy Communication from Device Driver* (RTSS 2026, Brief
> Presentations track). The design and the measurements below are those of the
> full-paper evaluation, on v1.4.1.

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
  it where it lies. `rose_cp210x.ko` does the same for a USB serial sensor: the
  host controller writes the device's bytes into a message slot.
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

![ROSE architecture: user-space components, the publish ring and the node arena](figures/architecture.png)

A loaned message is one slot: the message object and its data. On publish the
device driver is given the data part of the slot as a dma-buf and the device
writes into it; the slot is then recorded in the topic's publish ring. A
subscriber takes the ring entry and reads the slot through the publisher's
arena, which it maps at the same address.

![the loaned-message data path: DMA-based publication and zero-copy delivery](figures/pubsub_datapath.png)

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
cd kernel && make                 # -> rose_core.ko (and rose_dmatest.ko, rose_cp210x.ko)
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
sudo ./test_release        # references survive the exit of the process that held them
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

The figures and numbers in this section are those of the full-paper evaluation,
measured on v1.4.1.

| | Raspberry Pi 4 platform | x86 server platform |
|---|---|---|
| Machine | Raspberry Pi 4 Model B (rev. 1.5), 4 GB, in a TurtleBot 3 Waffle Pi | Intel Xeon E5-2696 v4, 44 logical cores |
| Kernel | Linux 6.8.0-1048-raspi | Linux 6.8 |
| Camera | Sony IMX219 over CSI-2 (V4L2, `unicam`) | V4L2 `vivid` virtual cameras |
| Frames | 640x480, 1640x1232, 1920x1080, 3280x2464 (0.38, 2.56, 2.59, 10.2 MB) | 1080p |
| Other sensors | LDS-03 lidar, GPS receiver (USB serial) | Autoware sample rosbag |

ROS 2 Jazzy throughout. ROSE is compared with Agnocast, SIM, iceoryx2, Cyclone
DDS with shared memory, Zenoh, Fast DDS (default and UDP only) and Cyclone DDS.
The rmw implementations run the same node binary with `RMW_IMPLEMENTATION`
changed; Agnocast and SIM use their own interfaces, so those two arms are not a
strictly equal API baseline. Every arm uses the same message types, best-effort
QoS and `SCHED_FIFO` priority 80. ROSE publishes and takes loaned messages.

Camera latency runs from the return of `VIDIOC_DQBUF` to entry into the
subscriber callback. Each configuration is 10 runs of 150 frames; the subscriber
records the first 110 and the first 32 are discarded as warm-up, which leaves
780 frames. Medians and their ratios are the same with 0, 10 or 32 frames
discarded.

### Where the time goes without ROSE

Share of end-to-end latency taken by the device-to-message copy, for eight
configurations on the Pi. The copy costs 3.7 to 4.8 ms at 1080p and 14.4 to
20.4 ms at 2464p. It is 98 and 99 percent of Agnocast's latency at the two
sizes and about 80 percent of SIM's; where its share is lower (49 to 54 percent
for iceoryx2 and Zenoh with shared memory, 21 to 25 for Cyclone DDS with shared
memory) that is because the rest of the path is slower, not because the copy is
cheaper.

![share of end-to-end latency taken by the device-to-message copy, eight configurations, 1080p and 2464p](figures/copy_share.png)

### End-to-end latency against frame size

One camera, one subscriber, on the Pi. Fixed-size `uint8[N]` messages and
`sensor_msgs/Image`. The frame grows 27-fold from 0.38 to 10.2 MB; ROSE's median
goes from 85 to 99 µs for fixed-size messages and from 104 to 119 µs for
`Image`. Agnocast, iceoryx2 and Cyclone DDS with shared memory grow 21 to
29-fold over the same range. At 2464p the fastest other configuration is
Agnocast at about 19 ms, roughly 160 times ROSE.

![end-to-end latency against frame size, fixed-size messages](figures/latency_fixed.png)

![end-to-end latency against frame size, sensor_msgs/Image](figures/latency_image.png)

Upper percentiles at 2464p, in ms (10 runs of 78 frames each):

| | fixed-size p99 | fixed-size max | `Image` p99 | `Image` max |
|---|---|---|---|---|
| ROSE | 0.211 | 0.273 | 0.234 | 0.299 |
| Agnocast | 24.651 | 28.471 | 22.006 | 28.206 |
| SIM | 23.468 | 26.733 | 23.131 | 27.025 |
| iceoryx2 | 18.505 | 22.828 | 34.323 | 43.937 |
| Cyclone DDS + SHM | 21.497 | 25.635 | 85.513 | 88.898 |
| Zenoh (SHM) | 37.066 | 43.773 | 37.746 | 39.591 |
| Fast DDS | 31.453 | 38.491 | 44.307 | 52.416 |
| Fast DDS (UDP) | 51.940 | 77.621 | 60.694 | 78.867 |
| Cyclone DDS | 110.007 | 127.329 | 97.552 | 104.494 |

These are measured maxima, not analytical worst-case bounds.

### Breakdown of one hop

1080p `sensor_msgs/Image`, split into message preparation (from `DQBUF` until
the message is ready to publish), transport (loan and publish) and delivery
(publish to callback). Preparation is where the other configurations pay the
device-to-message copy: 3.7 to 4.8 ms. Agnocast's transport and delivery
together are about 0.1 ms, so nearly all of its 4.9 ms is preparation. On ROSE
the device writes into the slot, preparation (exporting the buffer and filling
in the header) takes 38 µs and the three stage medians sum to 109 µs.

![single-hop latency breakdown, 1080p sensor_msgs/Image](figures/hop_breakdown.png)

### More subscribers, publishers and topics

One 1080p camera topic on the Pi with 1 to 8 subscriber processes. Every ROSE
subscriber reads the same slot, so no bytes are copied per subscriber; the
median goes from 92 to 285 µs for fixed-size messages and from 107 to 318 µs
for `Image` as eight processes share four cores. At eight subscribers ROSE is
about 18 and 16 times below the fastest other configuration. The gap to
Agnocast stays at about 4.8 ms at every subscriber count, which is the
device-to-message copy: it is paid once per frame, not once per subscriber.

![latency by subscriber count, fixed-size messages](figures/fanout_fixed.png)

![latency by subscriber count, sensor_msgs/Image](figures/fanout_image.png)

Three topologies with `sensor_msgs/Image`: one publisher to eight subscribers on
the Pi's camera, and eight publishers to one subscriber and eight topics between
one publisher and one subscriber process on the x86 server with `vivid` cameras
(eight IMX219 cameras cannot be attached to one Pi). ROSE's medians are about
320, 70 and 65 µs, which is 17, 17 and 30 times below the fastest other
configuration.

![latency for the 1:8, 8:1 and 8-topics topologies](figures/topology.png)

### Small sensors and an application

The TurtleBot's LDS-03 lidar and GPS receiver are USB serial devices. Their
messages are small: a `LaserScan` is about 3.7 KB and a `NavSatFix` about 150
bytes. Latency runs from the last byte of a scan or sentence being read to the
subscriber callback, parsing included. ROSE runs on its USB DMA path
(`rose_cp210x.ko`: the host controller writes the bytes into an exported slot)
and has the lowest median in both cases, 91 µs for the lidar and 151 µs for the
GPS, against 117 and 176 µs for Agnocast and 432 and 513 µs for Zenoh. With
messages this small the copy is a small part of the path, and the difference
comes from the publish and delivery path itself. On the plain loaned path
without the driver ROSE measures 94 to 99 and 149 to 160 µs.

![device-to-subscriber latency for the LDS-03 lidar and the GPS receiver](figures/serial_sensors.png)

Autoware 1.8.0's sensing pipeline on the x86 server, replaying the Autoware
sample rosbag at real-time speed. Five point-cloud topics are on ROSE and
everything else is delegated to Fast DDS; there is no device, so no DMA. Publish
to callback for the 3.1 MB top-lidar `PointCloud2`: ROSE 87 µs (p99 about
129 µs), Agnocast 93 µs, SIM 747 µs, Fast DDS 1,153 µs, Zenoh 1,366 µs and
Cyclone DDS 2,047 µs. ROSE and Agnocast are level here, which is the point: with
no device-to-message copy in the measured interval the two zero-copy paths cost
the same, so the gap in the camera experiments is the copy.

![publish-to-callback latency for the top-lidar PointCloud2 in Autoware](figures/autoware.png)

### Executors

Publish to callback on the Pi (1080p at 15 fps, 10 runs per point) while idle
ROSE subscriptions are added to the subscriber's wait set. Three paths: the
wait-set executor as ROSE first implemented it, asking the delegate rmw on every
wake-up; the wait-set executor since v1.3, which asks the delegate only when the
delegate has something; and rclcpp's `EventsExecutor`. With no idle
subscriptions the first is 170 µs and the second 84 µs. The wait-set path costs
more as subscriptions are added, because the wait set is rebuilt and polled each
time; the `EventsExecutor` keeps its descriptors registered and stays at 105 to
106 µs, so it is the faster one from about 10 idle subscriptions. ROSE runs on
both, unmodified.

![publish-to-callback latency against the number of idle subscriptions, three executor paths](figures/executor.png)

### A device pipeline: camera, ISP, consumer

Not part of the full paper; measured on v1.2 on the same board. The camera's raw
frame is published as a `sensor_msgs/Image`; a second node hands it to the Pi's
hardware ISP (`bcm2835-isp`, a V4L2 mem2mem device) and publishes the processed
1080p YUYV frame (4.1 MB) as a fixed-size message; a third node consumes it.
Latency is camera `DQBUF` to the consumer's callback, so it spans both hops and
the ISP's own processing time (6.3 ms, identical in every arm). 300 frames per
run, three runs pooled, µs.

| pipeline | p50 | p99 | ISP node: hand-in / ISP / hand-out (median) |
|---|---|---|---|
| ROSE, dma-buf chain (camera DMAs into a slot, ISP reads it in place and writes the next slot) | 8,021 | 9,379 | 939 / 6,325 / 114 |
| ROSE, copies (driver buffer → message, message → ISP buffer, ISP buffer → message) | 28,229 | 29,645 | 1,931 / 6,510 / 13,209 |
| FastDDS, copies | 36,119 | 38,035 | 1,312 / 6,517 / 15,791 |
| CycloneDDS+SHM, copies | 38,206 | 40,248 | 1,366 / 6,527 / 10,628 |
| CycloneDDS, copies | 61,766 | 64,612 | 1,487 / 6,522 / 26,180 |

![camera to ISP to consumer latency breakdown](figures/pi_chain_breakdown.png)

Take the ISP out and the chain costs 1.7 ms end to end on ROSE against 22 to
55 ms on the copy pipelines. In the ROSE chain the CPU never reads or writes a
pixel: the subscriber hands the received message to the ISP with
`rose_export_taken_dmabuf`, and the ISP writes its output into the next slot.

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
               rose_cp210x.*  a CP210x USB-UART driver that receives into ROSE slots; rcp_test.c
heaphook/      rose_heaphook.c, the LD_PRELOAD interposer, and its standalone tests
rmw_rose_cpp/  the rmw implementation (ament_cmake package); rmw_stubs.cpp is generated
figures/       the evaluation figures above
```

`rose_ioctl.h` has one source of truth in `kernel/`; the rmw package and the heap
hook include that same file, and `ROSE_QUERY` verifies at start-up that the
loaded module was built from the same contract.


<!-- the below is for license. Dont modify it. Heeseung -->
## License

ROSE is **source-available** under the [PolyForm Noncommercial License 1.0.0](LICENSE),
except for the Linux kernel modules, which are GPL-2.0 as the kernel requires:

| Component | License |
|---|---|
| `rmw_rose_cpp/`, `heaphook/`, userspace tools and tests in `kernel/`, scripts | [PolyForm Noncommercial 1.0.0](LICENSE) |
| Kernel modules: `kernel/rose_core.c`, `rose_cp210x.c`, `rose_dmatest.c` | [GPL-2.0](LICENSES/GPL-2.0.txt) |
| Kernel/userspace headers: `kernel/rose_ioctl.h`, `rose_cp210x.h`, `rose_dmatest.h` | GPL-2.0 WITH [Linux-syscall-note](LICENSES/Linux-syscall-note.txt) |

Each source file states its license in its `SPDX-License-Identifier` line.
Releases up to and including v1.4.1 were published under Apache-2.0 (userspace) and GPL-2.0 (kernel) and remain available under those terms.

For the PolyForm-licensed components:

| Use | License |
|---|---|
| Personal projects, hobby, study | ✅ Free |
| Research, education, nonprofits, government institutions | ✅ Free |
| Use at or for a for-profit company (including internal tools) | 💼 Commercial license |
| Products, services, or SaaS that earn revenue | 💼 Commercial license |
| Client or freelance work | 💼 Commercial license |

For commercial use, see [COMMERCIAL.md](COMMERCIAL.md). Pricing is negotiated case by case.
Not sure which applies? Check the [License FAQ](LICENSE-FAQ.md) or email **heesn.jo@gmail.com**.

> Free for personal, research, educational, and non-profit use; a separate license is required for commercial use. Inquiries: heesn.jo@gmail.com
> 개인·연구·교육·비영리 용도는 무료이고, 상업적 이용은 별도 라이선스가 필요합니다. 문의: heesn.jo@gmail.com

### Contributing

Contributions are welcome! Please read [CONTRIBUTING.md](CONTRIBUTING.md). A one-time [CLA](CLA.md) signature is required.

---

Required Notice: Copyright (c) 2026 Heeseung Jo, AngryOvO (heesn.jo@gmail.com)








