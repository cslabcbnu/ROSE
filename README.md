# ROSE

**A kernel-level ROS 2 middleware that removes the copy between a device and a message.**

ROSE moves the ROS 2 topic data plane into the Linux kernel. A topic's messages
live in kernel-owned memory that is mapped at the same virtual address in every
process, so a subscriber reads a publisher's message through a pointer, and a
device can DMA a frame straight into the message it will be published as. The
copy between the device buffer and the ROS 2 message, which every user-space
zero-copy transport still pays, is absent.

![camera-to-subscriber data path in DDS, shared-memory transports and ROSE](figures/datapath.png)

ROSE implements the standard `rmw` interface: unmodified ROS 2 applications run
on it, and nothing above `rmw` changes.

## Features

- **Zero-copy publish/subscribe on one host.** Publish records a reference in a
  per-topic ring in the kernel; a subscriber reads the message in place.
- **Device DMA into messages.** A message slot can be handed to a V4L2 driver,
  GPU or FPGA as a dma-buf, or a device buffer imported as a message, so sensor
  data reaches subscribers without a CPU copy. See [docs/device-dma.md](docs/device-dma.md).
- **Unsized message types.** An `LD_PRELOAD` heap hook places `std::vector`
  payloads (such as `PointCloud2::data`) in topic memory, with no change to the
  message definitions.
- **Per-topic opt-in.** Topics listed in `ROSE_TOPICS` use the kernel data
  plane; other topics, services and discovery go to `rmw_fastrtps_cpp`.
- **Kernel-managed lifetime.** Reference counts, reclaim and cleanup after a
  process dies are done by the kernel, and a topic carries one message type,
  checked by a layout hash.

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

## Usage

```sh
source /path/to/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_rose_cpp
export ROSE_TOPICS=/sensing/lidar/top/pointcloud:/sensing/camera/image_raw
export LD_PRELOAD=/path/to/ROSE/heaphook/librose_heaphook.so
export ROS_DISABLE_LOANED_MESSAGES=0      # zero-copy receive; see Limitations
ros2 run <your_package> <your_node>
```

`ROSE_TOPICS` is a colon-separated list of fully qualified topic names. All
environment variables and module parameters are in
[docs/configuration.md](docs/configuration.md).

## Limitations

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

## Documentation

| | |
|---|---|
| [docs/configuration.md](docs/configuration.md) | environment variables and module parameters |
| [docs/device-dma.md](docs/device-dma.md) | exporting message memory to a device and importing device buffers |
| [CHANGELOG.md](CHANGELOG.md) | what changed in each release |

## Repository layout

```
kernel/        rose_core.c (the module), rose_ioctl.h (the kernel/userspace contract),
               rose_cp210x.* (a USB-UART driver that receives into message slots),
               test_*.c and bench_*.c (make tests, make bench)
heaphook/      the LD_PRELOAD heap hook
rmw_rose_cpp/  the rmw implementation (ament_cmake package)
docs/          configuration and device DMA
```

## Publication

ROSE was first described in *Work-in-Progress: Extending ROS 2 Zero-Copy
Communication from Device Driver* (RTSS 2026, Brief Presentations track).
Measurements of v1.4.1 against other ROS 2 middleware are in the
[README of that release](https://github.com/cslabcbnu/ROSE/blob/4472065/README.md#evaluation).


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








