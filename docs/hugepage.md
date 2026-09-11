# Huge-page zone: design, measurements, verdict

Status: implemented on branch `abi-and-export` (commits `bba9470`, `9bd2b73`),
enabled by default (`huge_mb=64`). Measured 2026-09-10/11 on the two-socket
Xeon E5-2696 v4 host, Linux 6.8.0-90, worktree module, paper userspace.

## 1. Summary

The zone backs large, repeatedly allocated slots with 2 MB pages and maps them
with one PMD per process instead of 512 PTEs. It is a module-only change; no
mainline kernel code is touched.

What it buys, measured:

- The publisher's page-mapping cost disappears wherever mappings are torn down
  per message. The only such path in ROSE today is TRANSIENT_LOCAL retention,
  which write-protects every published slot: the 3 MB fill drops from 2,550 to
  415 us and `publish()` from 48 to 19 us.
- Process-level counters on the test pair improve (talker minor faults -83%,
  dTLB store misses -87%, task clock -30%), because they include start-up and
  the first lap of the ring.

What it does not buy, measured:

- Publish-to-callback latency is unchanged in the paper's W4a cells (dma
  paths +-1 us), in the topology cells (within their bimodal spread), and in
  Autoware's pointcloud pipeline (top lidar p50 1,364 vs 1,329 vs 1,349 us for
  huge_mb 0 / 64 / 256).
- Steady-state CPU of a CPU-writing publisher (Autoware's pointcloud
  container) is unchanged.

The reason is structural: ROSE never zaps a slot's mappings on free (only on
retention write-protect), a volatile topic's working set is depth x size, so
after the first lap neither publisher nor subscriber faults again, and the
remaining translation cost of streaming through a large buffer is small on
x86. The huge zone is therefore a retention/warm-up feature, not a latency
feature, and should be presented as such.

## 2. Motivation

The starting question was whether the hot/cold-page idea (keep frequently
touched pages in faster memory) has a counterpart for a kernel-owned topic
runtime on a single node without NUMA or CXL. Copy elimination means every
consumer touches the producer's pages directly; the cost of *reaching* those
pages (page faults, TLB misses, page walks) is the part of the memory path a
kernel module can shape. Two candidates were considered: pre-mapping payloads
with 2 MB pages, and prefetching into cache. The first was implemented because
it needs no per-workload policy and can be done entirely within the module.

## 3. Design

### 3.1 Layout

Each node's band already has one payload area managed by a page bitmap. The
zone is carved from the top of that area: `huge_zone_start` (in pages) divides
the 4 KB zone below from the huge zone above, so the existing slot LUT,
quarantine and retention logic apply unchanged. The zone is address space only
until populated.

### 3.2 Population

A node's zone is populated by an unbound workqueue item after the node has made
`huge_after` allocations of at least `huge_min_kb` (default 4 and 2 MB). The
worker allocates order-9 runs with `alloc_pages_node()` on the NUMA node
recorded from the publisher's context, `split_page()`s them so the existing
per-page reference handling keeps working, and stores the head of each 2 MB
chunk in `n->hmap`. Nothing high-order ever happens on the publish path, which
is what made the older `contig_kb` attempt cost 4x.

### 3.3 Allocation

A large allocation (>= `huge_min_kb`) first tries the zone: size rounded up to
2 MB, `bitmap_find_next_zero_area()` with a 512-page alignment mask. If the
zone is unpopulated or full the slot takes 4 KB pages and
`huge_fallback_total` is incremented. Small allocations are limited to the
4 KB zone (`limit = huge_zone_start`). `payload_start` is PMD-aligned so the
virtual and physical 2 MB boundaries coincide.

### 3.4 Fault path

The regular fault handler (not `huge_fault`: the THP check excludes PFNMAP
vmas, so `huge_fault` is never called) checks whether the page lies in a
populated zone, the vma is `VM_PFNMAP`, and `*vmf->pmd` is none. If so it maps
the chunk with `vmf_insert_pfn_pmd()` and counts `huge_faults_total`. A write
fault into a slot that is currently retained (`retain_pins != 0`) takes the
4 KB path instead, because a PMD has no `pfn_mkwrite` notification: without
this guard the publisher spun on a read-only PMD (the infinite-fault loop found
during bring-up).

Retention write-protect uses `zap_vma_ptes()`, which tears down a huge PMD as
well; the next write then re-faults the 2 MB chunk in one go. That is the
entire mechanism behind the TRANSIENT_LOCAL gain.

### 3.5 Parameters and counters

| parameter | default | meaning |
|---|---|---|
| `huge_mb` | 64 | zone size per node in MB, 0 disables; needs an even `arena_mb` |
| `huge_min_kb` | 2048 | slots at least this large are zone candidates |
| `huge_after` | 4 | large allocations before a node's zone is populated |
| `huge_slots_total` | ro | slots served from a zone |
| `huge_fallback_total` | ro | large slots that took 4 KB pages (zone unpopulated or full) |
| `huge_faults_total` | ro | faults answered with one PMD |
| `huge_kb_total` | ro | memory populated into zones |

`ROSE_FEAT_HUGE` is reported through `ROSE_QUERY`. `kernel/tests/test_huge`
covers allocation placement, PMD faults (delta-based, the counters are
module-wide) and the retention guard.

## 4. Measurements

All runs use the worktree module; only `huge_mb` (and once `huge_min_kb`)
differ between arms. Userspace is the paper's `rose_ws` rmw and heap hook
unless stated.

### 4.1 Process counters, test pair (`huge_bench.sh`)

3 MB PointCloud2, TRANSIENT_LOCAL depth 5, 30 messages at 10 Hz, `perf stat`
over the whole process including start-up, one run each after a warm-up:

| process | pages | minor faults | dTLB load / store misses | task clock |
|---|---|---|---|---|
| talker | 4 KB | 48,081 | 310 k / 450 k | 204 ms |
| talker | 2 MB | 8,197 | 180 k / 58 k | 141 ms |
| listener, owned take | 4 KB | 9,625 | 397 k / 159 k | 183 ms |
| listener, owned take | 2 MB | 4,263 | 262 k / 94 k | 173 ms |
| listener, loaned take | 4 KB | 7,326 | 301 k / 31 k | 159 ms |
| listener, loaned take | 2 MB | 2,727 | 263 k / 33 k | 160 ms |

26 of 30 slots came from the zone (the first four went to 4 KB pages while the
worker populated it, one fell back). 64 PMD mappings replaced about
26 x 768 x 2 PTE faults.

Trap found here: the first version allocated the zone in the worker's context
and landed on the remote socket; huge-backed slots then came out *slower* than
4 KB pages faulted locally. Fixed by recording the publisher's NUMA node.

### 4.2 Where the time goes, test pair (`lat_bench.sh`)

`lat_talker`/`lat_listener`, 3 MB, 20 Hz, 80 messages, first 5 skipped, both
processes pinned to one NUMA node, p50 in us:

| QoS | pages | fill | publish() | publish -> callback, owned | publish -> callback, loaned |
|---|---|---|---|---|---|
| volatile | 4 KB | 430 | 10 | 674 | 238 |
| volatile | 2 MB | 378 | 10 | 633 | 256 |
| TRANSIENT_LOCAL | 4 KB | 2,550 | 48 | 666 | 198 |
| TRANSIENT_LOCAL | 2 MB | 415 | 19 | 670 | 306 |

Volatile rows agree because neither configuration faults after warm-up.
TRANSIENT_LOCAL re-faults every frame (768 PTEs vs 2 PMDs), hence 2.6 ms ->
0.43 ms per frame on the publisher. Publish-to-callback does not move in either
QoS: the stamp is taken after the fill, and the remaining path has no page
walks to remove.

### 4.3 Paper experiment W4a (`paper_bench.sh`)

Camera -> topic, publish -> callback, 3 repeats pooled (654 samples per cell),
us:

| cell | huge 0 p50 / p99 | huge 64 p50 / p99 | paper (w4a2) p50 |
|---|---|---|---|
| fixed / dma 1080p | 85.2 / 130.5 | 86.2 / 131.9 | 89.8 |
| fixed / dma 2160p | 84.8 / 150.4 | 78.6 / 132.9 | 86.2 |
| image / dma 1080p | 88.7 / 136.2 | 89.4 / 142.4 | 92.3 |
| image / dma 2160p | 95.8 / 148.5 | 91.2 / 137.8 | 96.1 |
| image / loan 1080p | 874 / 1,119 | 866 / 1,081 | - |
| image / loan 2160p | 5,548 / 6,010 | 4,968 / 5,715 | - |

The dma cells are within noise: the device writes the payload, the CPU never
touches it. The loan/2160p cell, where the publisher fills a 16.6 MB frame on
the CPU, improves 10% at p50 and 5% at p99; 1080p by about 1%.

### 4.4 Paper experiment W4d, topologies (`w4d_sweep.sh`)

rose:dma, N=8, 1080p Image, 5 repeats pooled, us. (An earlier tabulation
showed a 670 us fan-in p99 for the 64 arm; that was the resource-sample
`*_res.csv` files being read as latencies and is excluded here.)

| topology | huge 0 p50 / p99 / p99.9 | huge 64 p50 / p99 / p99.9 | paper (w4d5) |
|---|---|---|---|
| fan-out | 125.9 / 182.5 / 213.9 | 130.6 / 182.7 / 203.4 | 123.8 / 172.0 / 188.6 |
| fan-in | 63.1 / 104.1 / 150.8 | 63.8 / 103.7 / 125.6 | 65.8 / 105.3 / 124.5 |
| topics | 63.0 / 103.8 / 125.4 | 81.8 / 115.7 / 135.7 | 66.9 / 104.7 / 123.2 |

fan-in and topics are bimodal per repeat (p50 lands near 20 or near 65-80 us
depending on thread placement); the topics difference is five high-mode
repeats against three, not a huge-page effect. Module counters after the 64
arm: 21,865 zone slots, 9,219 fallbacks (42%), 4.3 GB populated across the
topology nodes. A 64 MB zone is too small for 16.6 MB frames and 8-way
topologies, and the per-node populate cost adds up.

### 4.5 Autoware, logging_simulator on the sample rosbag (`run_aw.sh`)

Existing `/root/aw_bench` harness: `env_rose.sh` (paper rmw, paper heap hook,
`ROSE_TOPICS` = the four `pointcloud_before_sync` topics and the concatenated
cloud), `aw_latency_probe` measuring PublishedTime -> probe callback with the
owned take, bag at 0.2x, about 295 messages per topic, one run per arm.

| topic | huge 0 p50 / p99 | huge 64 p50 / p99 | huge 256, `huge_min_kb=64` p50 / p99 |
|---|---|---|---|
| top (3.0 MB) | 1,364 / 2,869 | 1,329 / 2,249 | 1,349 / 2,770 |
| left (131 KB) | 237 / 482 | 232 / 404 | 218 / 358 |
| right (116 KB) | 253 / 870 | 236 / 668 | 222 / 440 |

Per-process deltas over the bag:

| | huge 0 | huge 64 | huge 256 |
|---|---|---|---|
| top preprocessing container, minor faults | 138 k | 151 k | 145 k |
| top preprocessing container, CPU ticks | 1,633 | 1,645 | 1,604 |
| probe, minor faults | 14.2 k | 7.4 k | 6.4 k |
| probe, CPU ticks | 224 | 228 | 222 |
| zone slots / fallbacks / PMD faults | 0 / 0 / 0 | 3,514 / 2 / 48 | 11,147 / 8 / 89 |

No meaningful change. The top-lidar p50 is within 2% across arms and the p99
moves both ways. The side-lidar improvement in the third arm is a single run
and smaller than the run-to-run spread seen against the August runs of the
same configuration (side p50 440-450 us then). The probe's faults halve but
total only 14 k over the whole run, about 48 per 3 MB message against 768
pages per message: the ring's slots fault once and are reused with their PTEs
in place. The publisher container's faults do not come from payload
first-touch (they do not move with the zone) and its CPU is flat.

Side observation: with `huge_mb=0` the top-lidar p50 was 1,364 us against
2,160 us in the 2026-08-01 run of the same userspace on the paper module. That
is a module or host-state difference unrelated to this feature and has not
been isolated.

## 5. Interpretation

- **Mappings persist across slot reuse.** The only `zap_vma_ptes()` in the
  module is retention's write-protect. A volatile topic's working set is
  depth x size; every page in it faults once per process and never again, so
  the 4 KB path has no per-message fault cost to remove.
- **The dma paths have no CPU writes.** The paper's headline cells measure a
  device-written payload; translation cost is not on that path at all.
- **Sequential streaming is not TLB-bound on x86.** Filling or reading a 3-16
  MB buffer in order keeps page-table entries cache-resident and the walker
  busy but cheap; the loan/2160p cell's 10% is about the ceiling.
- **The stamp is taken after the fill.** Even where the fill does improve, the
  publish-to-callback metric does not see it. The Autoware probe uses
  Autoware's PublishedTime, which has the same property.

Where the zone pays, then, is any path that maps fresh pages per message:
TRANSIENT_LOCAL retention (measured, 6x on the fill), a new subscriber joining,
process start, a ring that grows or is not yet reused. These are real but
bounded costs.

## 6. Recommendation

- Present the zone as a retention/warm-up mechanism with the section 4.1-4.2
  numbers, and state that end-to-end latency in the paper's experiments and in
  Autoware is unchanged (sections 4.3-4.5). Do not claim a latency win.
- Consider `huge_mb=0` as the shipped default. The feature has no measured
  regression, but it populates 64 MB per active node (4.3 GB in the 8-way
  topology run) for a gain that only TRANSIENT_LOCAL large-message topics
  collect. `huge_mb=64` remains the right setting for those.
- Remove `contig_kb`; the zone subsumes it.
- If retention becomes a first-class path (for example `ROSE_LOAN_HOLD` for
  Autoware's concatenate node), revisit: that is exactly the workload where
  the zone earns its cost, and the experiment to run is a TRANSIENT_LOCAL
  large-message topic with several subscribers, measuring publisher fill and
  CPU rather than publish-to-callback.

## 7. Artifacts

- Kernel: `kernel/rose_core.c` (zone allocator, populate worker, PMD fault
  branch), `kernel/rose_ioctl.h` (`ROSE_FEAT_HUGE`), `kernel/tests/test_huge.c`.
- Results: `/root/rose_ws/bench/exp6_sensor/results/hugecmp_0_0911_160404`,
  `hugecmp_64_0911_161510` (W4a, W4d);
  `/root/aw_bench/results/20260911_164031_aw_huge0`,
  `20260911_164438_aw_huge64`, `20260911_164845_aw_huge256_min64` (Autoware,
  with `proc_start/end.tsv` snapshots and module counters).
- README "Measurements / Huge-page zone" carries the 4.1-4.2 tables.
