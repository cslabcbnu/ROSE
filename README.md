# ROSE — Kernel-Owned Topic Runtime for ROS 2

ROSE replaces the DDS data plane of ROS 2 with a kernel shared-memory IPC.
Each topic is materialized as a kernel-owned virtual memory region (Topic
Runtime); the rmw layer is a thin wrapper that talks to the kernel over ioctls.

See `docs/ROSE_v2_Design.md` for architecture and `docs/ROSE_v2_Implementation_Manifest.md`
for the function-by-function build map.

## Layout

```
kernel/          rose_core.c, rose_ioctl.h (the kernel/userspace contract), Makefile
rmw_rose_cpp/    the rmw implementation (a ROS 2 ament_cmake package)
  include/rmw_rose_cpp/rose_ioctl.h  -> symlink to ../../../kernel/rose_ioctl.h
scripts/         gen_stubs.py (regenerate rmw stubs from installed headers)
docs/            design + implementation manifest
```

`rose_ioctl.h` has ONE source of truth in `kernel/`; the rmw package symlinks to
it so the kernel and userspace can never disagree on the ioctl contract.

## Build & load the kernel module

```
cd kernel
make
sudo rmmod rose_core 2>/dev/null
sudo insmod rose_core.ko
sudo chmod 666 /dev/rose
sudo dmesg | grep "ROSE: loaded"
```

Expect: `ROSE: loaded [/dev/rose] ... base=0x550000000000 stride=0x40000000`.

## Build the rmw package

Build inside the ROS 2 environment (e.g. the Autoware container) with the
workspace mounted, from a writable directory:

```
# in a colcon workspace whose src/ contains (or symlinks) rmw_rose_cpp
colcon build --packages-select rmw_rose_cpp
```

If the rmw stub signatures ever drift from the installed distribution,
regenerate them against the real headers:

```
python3 scripts/gen_stubs.py /opt/ros/jazzy/include/rmw rmw_rose_cpp/src/rmw_stubs.cpp
```

## Phase-1 scope

Kernel Topic Runtime (arena + ring + ref_count + fd-based cleanup), pub/sub
data plane with introspection flatten (1-copy, zero-serialization), History+Depth
QoS. Not yet: LD_PRELOAD zero-copy, MMU-paging arena, reliable/durable QoS,
services. The validation gate is unmodified talker/listener on std_msgs/String.
