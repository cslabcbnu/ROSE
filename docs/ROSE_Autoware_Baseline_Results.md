# Autoware PointCloud Latency — measured baseline (pre-1.0)

This is the state of ROSE at the commit that introduced this file. It is the
reference point the COW and DMA work (ROSE 1.0) will be compared against, so
the configuration is recorded in as much detail as the numbers.

## What runs

Autoware `logging_simulator` on `rmw_rose_cpp`, with the five lidar pointcloud
topics carried by the ROSE kernel data plane and every other topic, all
services, discovery and graph delegated to `rmw_fastrtps_cpp`.

```
ROSE_TOPICS=/sensing/lidar/{top,left,right,rear}/pointcloud_before_sync
           :/sensing/lidar/concatenated/pointcloud
```

Scope limits that matter when reading the numbers:

- sensing + localization only (`perception:=false planning:=false
  control:=false rviz:=false`)
- the source is `ros2 bag play` of `sample-rosbag` at `-r 0.2`, not real
  sensor hardware — there is no DMA path in this measurement
- one run per condition, no repeats
- graph introspection is not implemented on ROSE-native topics, so
  `ros2 topic list/hz` does not work and `duplicated_node_checker` stays STALE

## Latency (p50 µs, `aw_latency_probe`)

| backend | right 119 KB | top 3 MB | left 135 KB | concat msgs |
|---|---|---|---|---|
| cyclonedds | 216 | 3073 | 218 | 299 |
| fastrtps | 311 | 1870 | 307 | 281 |
| rmw_rose, pure delegation | 311 | 1868 | 292 | 280 |
| ROSE data plane, owned take | 266 | 1671 | 263 | 290 |
| **ROSE data plane, loaned take** | **212** | **228** | **221** | **293** |

Rows 3 and 4 are the clean A/B: same rmw, only the routing differs. Row 5
additionally sets `ROS_DISABLE_LOANED_MESSAGES=0`.

Message counts are at parity with the DDS baselines throughout (291–299 per
topic against 284–299), so the latency numbers are not bought with drops.

The result worth pointing at is not the ratio, it is that the loaned path
delivers 3 MB in 228 µs and 119 KB in 212 µs — latency stopped tracking payload
size, which is what zero-copy is supposed to look like.

## Kernel time per 20 s of pipeline

Measured on the ioctl boundary with bpftrace, before and after the size
threshold moved from 1 KB to 64 KB and the take path stopped routing its
restore buffers into the arena:

| ioctl | before | after |
|---|---|---|
| ALLOC_SLOT_P2 | 37 074 calls / 159 ms | 1 564 / 5.8 ms |
| FREE_SLOT | 37 084 / 40 ms | 1 564 / 4.4 ms |
| PUBLISH_P2 | 124 / 1.3 ms | 161 / 1.7 ms |
| TAKE_P2 | 248 / 1.5 ms | 322 / 1.8 ms |
| RETURN_SLOT_P2 | 248 / 0.8 ms | 322 / 1.1 ms |
| TOPIC_COUNTS | — | 161 / 0.17 ms |
| **total** | **~203 ms** | **~15 ms** |

Before the change, 98 % of ROSE's kernel time was spent on allocations that had
nothing to do with pointclouds: arena routing is a process-global gate, so one
ROSE publisher in a component container sent every allocation above 1 KB in that
process — TF buffers, diagnostics, executor internals, the DDS receive path of
the delegated topics — through the kernel.

## Reproducing

```
cd kernel && make && sudo rmmod rose_core; sudo insmod rose_core.ko
sudo chmod 666 /dev/rose
colcon build --packages-select rmw_rose_cpp     # in a workspace linking this package

cd /root/aw_bench
ENV_FILE=/root/aw_bench/env_rose.sh        bash run_experiment_rose.sh rose_owned
ENV_FILE=/root/aw_bench/env_rose_loaned.sh bash run_experiment_rose.sh rose_loaned
ENV_FILE=/root/aw_bench/env_fastdds.sh     bash run_experiment_rose.sh fastrtps
ENV_FILE=/root/aw_bench/env.sh             bash run_experiment_rose.sh cyclonedds
```

Autoware itself is unmodified, and must stay that way: the claim being measured
is that an unmodified workload gets zero-copy, so patching the workload would
void it.

## Known gaps at this baseline

1. **Loaned take is unsafe for nodes that retain the message.** rclcpp returns
   the loan when the callback returns, and the concatenate node parks its input
   clouds in `topic_to_cloud_map_` until all three arrive. Nothing has bitten
   because the page allocator is next-fit with a forward-moving hint, so freed
   pages are not reused until it wraps the arena — roughly 85 allocations, about
   8.5 s at 10 Hz for 3 MB payloads. That grace is an accident of the allocator,
   not a policy, and it disappears when the arena is near full. Turning it into
   an explicit bounded quarantine is the first ROSE 1.0 item.
2. **QoS is depth only.** KEEP_ALL, RELIABLE and TRANSIENT_LOCAL are fields in
   `struct rose_qos` with no behaviour, and `get_actual_qos` reports
   BEST_EFFORT/VOLATILE regardless of the request. The gap is invisible today
   only because the five routed topics all use `SensorDataQoS`, which is exactly
   what ROSE implements. Widening `ROSE_TOPICS` to a RELIABLE or
   TRANSIENT_LOCAL topic would silently downgrade it.
3. **No graph introspection and no statistics interface.** Everything above was
   measured with bpftrace because the module exposes no counters.
4. **No DDS bridge.** Every participant on a routed topic must run
   `rmw_rose_cpp` with the same `ROSE_TOPICS`; there is no per-endpoint
   coexistence with plain DDS subscribers.
