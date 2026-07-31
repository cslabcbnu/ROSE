# ROSE — Kernel-Owned Topic Runtime for ROS 2

ROSE moves the ROS 2 topic data plane into the kernel. A topic's messages live in
a kernel-owned arena that maps at the same virtual address in every process, so a
subscriber can read a publisher's message through a pointer — no serialization,
and for large payloads no copy at all.

The workload does not know. ROSE implements the existing `rmw` interface, so
unmodified Autoware runs on it; nothing above `rmw` changes.

**The contribution is not that copies are gone.** Iceoryx and Agnocast already do
zero-copy. It is that moving *ownership* of topic memory into the kernel makes a
class of guarantees enforceable that a userspace library can only hope for — see
[Differentiation](#differentiation).

---

## Status

| # | Feature | State | Gate |
|---|---|---|---|
| — | Node-owned kernel arena, same-vaddr mapping | working | `rose_pc_test` |
| — | Zero-copy publish (heap hook builds messages in the arena) | working | same |
| — | Loaned take (zero copies on the subscriber side) | working | 3 MB p50 252 µs |
| — | Hybrid rmw (non-ROSE traffic delegated to fastrtps) | working | full Autoware run |
| — | fd-based cleanup (kernel reclaims when a process dies) | working | `rose_release_owner` |
| 3 | Lazy arena allocation | done | 29 GB → 3.1 GB |
| 1 | Explicit payload quarantine (`quarantine_mb`) | done | within noise |
| 2a | Fault-managed arena | done | 3 MB max 5230 → 486 µs |
| 2b | Generation-encoded addresses (stale-read detection) | **off by default** | demonstrated; false positives unresolved |
| 4 | TRANSIENT_LOCAL retention + violation detection | done | `rose_tl_test` |
| 5 | `dma-buf` export + import | done | `kernel/test_dmabuf.c` |

14 ioctls. Six module parameters: `stale_detect`, `quarantine_mb`, `retain_mb`,
`pfn_map`, and the read-only counters `retain_broken_total`,
`retain_evicted_total`.

---

## Measured results

Autoware `logging_simulator` with the five lidar pointcloud topics on the ROSE
data plane. **11 runs in one session**, p50 µs over pooled samples, message counts
at parity (283–299 per topic):

| backend | right 118 KB | top 3 MB | left 134 KB |
|---|---|---|---|
| cyclonedds | 242.2 | 3169.5 | 265.1 |
| fastrtps | 346.2 | 1978.7 | 324.5 |
| ROSE owned take | 446.2 | 2231.0 | 466.3 |
| **ROSE loaned take** | **243.4** | **252.2** | **231.0** |

The point is the shape, not the ratio: 3 MB costs about what 118 KB costs, so
latency has stopped tracking payload size. **The tail says it more strongly** —
on the 3 MB topic:

| | p90 | p99 | max |
|---|---|---|---|
| ROSE loaned | 344.5 | 397.4 | 1002.6 |
| fastrtps | 2337.0 | 5581.3 | 13035.0 |
| cyclonedds | 6436.9 | 8801.1 | 10143.7 |

ROSE's *worst* 3 MB sample out of 884 (1003 µs) is below both DDS backends'
*medians*.

Other figures: memory 29 GB → 3.1 GB (item 3); 3 MB max latency 5230 → 486 µs
(item 2a); kernel time 203 ms → 15 ms per 20 s of pipeline after the arena size
threshold moved from 1 KB to 64 KB. Before that, 98 % of ROSE's kernel time went
to allocations that had nothing to do with pointclouds — arena routing is a
process-global gate, so one ROSE publisher in a component container sent every
allocation above 1 KB in that process through the kernel.

### The cost of items 4 and 5

Items 4 and 5 changed the arena fault path from page-backed insertion to pfn
insertion into a `VM_PFNMAP` vma. Measured by same-session A/B through the
`pfn_map` parameter (`N` restores the pre-1.0 path):

| config | topic | pfn | page-backed | ratio |
|---|---|---|---|---|
| loaned | right 118 KB | 243.4 | 225.4 | 1.080 |
| loaned | **top 3 MB** | **252.2** | **231.3** | **1.090** |
| loaned | left 134 KB | 231.0 | 226.1 | 1.022 |
| owned | right 118 KB | 446.2 | 395.3 | 1.129 |
| owned | top 3 MB | 2231.0 | 2178.2 | 1.024 |
| owned | left 134 KB | 466.3 | 421.1 | 1.107 |

**Retention enforcement and `dma-buf` cost 2–13 % p50, ~9 % on the headline
path.** Worth paying: pfn mapping is what makes `.pfn_mkwrite` usable, and without
that a TRANSIENT_LOCAL guarantee cannot be enforced at all. `pfn_map=N` recovers
the few percent for a deployment that needs neither capability.

The cost is *not* proportional to payload size — the 3 MB topic is the least
affected in owned mode (1.024). That is consistent with a per-fault cost
(`vmf_insert_pfn` does a PAT memtype lookup per page) amortized over the arena's
pages rather than charged per message. It also means huge-page backing would more
than pay it back: 3 MB would take 2 faults instead of 768.

### Never compare latency across sessions

Every condition sits above its pre-1.0 value, including ones ROSE cannot touch —
`fastrtps` and `cyclonedds` moved 1.03–1.11× without any ROSE change. The ROSE
owned path moved 1.3–1.7×, which looked like a regression and **is not**: running
the pre-1.0 fault path (`pfn_map=N`) in the same session reproduces it
(395/2178/421 against a recorded 266/1671/263). The old code is just as "slow"
here as the new code.

The owned path amplifies environmental drift because it is dominated by a 3 MB
`memcpy` plus four ioctls per message, so it tracks memory bandwidth and syscall
cost directly, while the DDS backends' own stacks mask the same drift. Uptime at
measurement was 12 days.

**So: always run a DDS arm in the same session as a control, and quote numbers
only within a session.**

### Scope limits that matter when reading the numbers

- sensing + localization only (`perception:=false planning:=false control:=false
  rviz:=false`)
- source is `ros2 bag play` of `sample-rosbag` at `-r 0.2`, not real sensor
  hardware — **there is no DMA path in this measurement**
- graph introspection is not implemented on ROSE-native topics, so
  `ros2 topic list/hz` does not work and `duplicated_node_checker` stays STALE
- Autoware itself is unmodified and must stay that way: the claim being measured
  is that an *unmodified* workload gets zero-copy, so patching the workload would
  void it

---

## Differentiation

Putting the contribution in the hooking mechanism or the copy count is weak:
`LD_PRELOAD` is the same trick Agnocast uses, and zero-copy itself is not new.
The defensible argument is three layers of consequence from one decision.

### Layer 1 — memory ownership

| | owner | exposed to subscribers |
|---|---|---|
| DDS | middleware and application own separately | n/a (hence serialize + copy) |
| Agnocast | the publisher's userspace heap | the publisher's **whole heap** |
| **ROSE** | **the kernel** (per-node arena) | that node's arena, published slots only |

DDS pays for copies not because it is slow but because ownership is split.
Agnocast removes the copy by unifying ownership *into the publisher* — at the
price of exposing its entire heap and tying the memory's lifetime to the publisher
process. ROSE moves ownership to a third party, and gets copy removal and
isolation together.

### Layer 2 — lifetime and reclaim authority

Reclaim is the kernel's decision. **Four independent barriers** must all be zero
before pages go back (`rose_try_reclaim`):

```
ref_count      subscribers currently holding a loan
unrecv_subs    subscribers that have not taken it yet
retain_pins    TRANSIENT_LOCAL snapshots still owed to a late joiner   (item 4)
dmabuf_pins    device exports still open                              (item 5)
```

A publisher's `free()` with any of these outstanding cannot reclaim; the slot
becomes `ZOMBIE`. **The publisher lets go and the kernel keeps it.**

- Agnocast: the publisher manages lifetime centrally as single writer — a
  bottleneck, and in-flight messages are at risk if it dies.
- DDS: no such problem, because everyone has their own copy. That copy is the cost.
- ROSE: the arena is kernel-owned, so it survives the publisher process and is
  cleaned up when the fd closes. TRANSIENT_LOCAL history surviving publisher exit
  is something **neither DDS nor Agnocast provides** — a DDS TRANSIENT_LOCAL
  history dies with its participant.

### Layer 3 — page-table ownership

Item 2a's move from `remap_vmalloc_range()` (all PTEs installed at mmap time) to
fault management is what makes this layer possible. Controlling page tables
enables things a userspace library **cannot** do, in principle. Three instances:

**(a) A stale read becomes a fault instead of a silent wrong answer** — item 2b

Payload addresses encode a generation; the fault handler compares the faulting
address's generation against the page's current one and refuses on mismatch:

```
ROSE: stale arena read refused [node=1 page=65365 want_gen=0 cur_gen=1]
[ros2run]: Bus error
```

Neither Agnocast nor DDS can do this — userspace has no way to instrument or
revoke access, so a late reader silently gets whatever message occupies the
address now. That is the difference between wrong data and a fault at a known
address, and only the second is debuggable.

**Currently off by default** (`stale_detect=N`): the mechanism works but also
refuses reads that are still legitimate. State it precisely — implemented and
demonstrated, disabled pending a false-positive diagnosis.

**(b) A QoS violation is detected and reported** — item 4

TRANSIENT_LOCAL retention is a **pin, not a copy**. The message already sits in
kernel-owned pages at a fixed vaddr, so keeping it for a late joiner only means
refusing to reclaim it. DDS pays a serialize-into-history-cache copy for the same
guarantee.

What a pin cannot stop is the publisher rewriting the range in place. So the range
is write-protected in the publisher's own mapping when it becomes retained
(`zap_vma_ptes`), and the first write traps into `.pfn_mkwrite`. On a trap the
kernel **drops the guarantee and says so**:

```
ROSE: retention broken by in-place rewrite [node=0 slot=6 master=5 page=2307 comm=tl_talker pid=1593586]
```

`rose_tl_test --rewrite` gives `retained_received=0 fail=0` with
`retain_broken_total=5` — five guarantees dropped, zero corrupt bytes delivered.
DDS does not have the problem (it has a copy, which is the cost); Agnocast has no
way to watch a publisher's heap, so a violation passes silently.

> **Why literal page COW cannot work here — a design finding**
>
> An arena payload is **self-referential**: the `std::vector`/`std::string`
> internals inside it hold absolute virtual addresses pointing back into their own
> range. So one vaddr carries exactly one valid content per address space. Giving
> the writer a fresh physical page leaves readers of that vaddr unable to see
> later messages; moving the snapshot elsewhere invalidates every internal pointer
> it contains. Generation aliasing does not escape it either — page tables are
> per-process, so one vaddr cannot resolve two ways for a single reader.
>
> That leaves two honest options: never reuse the virtual range while retained
> (the pin), or copy with pointer fixup. ROSE takes the pin and detects the case
> that would need the copy.

**(c) Devices join the data path** — item 5

`dma-buf`, both directions. **Export** wraps an arena slot in an fd, so a V4L2
capture node in `V4L2_MEMORY_DMABUF` mode has the hardware DMA straight into topic
memory. **Import** attaches a device-owned buffer (its own pool, a GPU heap, a CMA
carve-out) into a 512 MB window at the top of the node's 4 GB band, so it appears
at a ROSE vaddr and gets an ordinary slot descriptor. Either way there is no copy,
and the device driver does not have to know ROSE exists.

Three properties make it possible, all from kernel ownership:

1. the pages have a stable physical identity, so they can be mapped for a device;
2. their lifetime is the kernel's to extend, so an exported fd pins the slot and
   reclaim waits for the device **exactly as it waits for a subscriber**;
3. they already live at a fixed vaddr in every participating process, so what the
   device wrote is publishable as-is.

A library mapping a publisher's heap has none of them: that memory belongs to a
userspace allocator that can move or free it at will, so it cannot be lent to a
device or promised to stay put.

Verified with `udmabuf` as a genuine foreign exporter, so no hardware is needed to
exercise the real path.

### Unmodified application API — and what it costs

ROSE implements `rmw` as-is, so unmodified Autoware runs. Agnocast introduces its
own smart pointer and **changes the application API**.

This favours ROSE, but honestly it is a trade-off. rclcpp returns the loan when
the subscription callback returns, while Autoware's concatenate node parks each
input cloud until all three arrive. The loaned path is therefore a race in
principle; ring depth and the quarantine only bound the window. Agnocast avoids
this *precisely by* changing the API. ROSE inherits the limitation by staying
rmw-compatible.

Worth writing up rather than hiding: that the rmw loan contract cannot express
retention intent is a defect in the interface, and kernel ownership is what makes
it at least **bounded and measurable** (`quarantine_mb`).

### Three-way comparison

| aspect | DDS (cyclone/fastrtps) | Agnocast | ROSE |
|---|---|---|---|
| memory ownership | middleware / app split | publisher heap | **kernel (node arena)** |
| exposure | n/a | whole publisher heap | published slots only |
| large-payload copies | serialize + copy | none | none |
| message metadata | middleware-internal | external smart pointer | in the slot descriptor |
| reclaim authority | private copies | publisher (central bottleneck) | **kernel, publisher-independent** |
| publisher death | irrelevant | in-flight messages at risk | kernel preserves the arena |
| TRANSIENT_LOCAL | serialized history cache | not offered | **pin, zero copies** |
| QoS violation detection | n/a | impossible (no mechanism) | **`retain_broken_total`** |
| stale read | silent wrong answer | silent wrong answer | **SIGBUS** (2b, off by default) |
| device DMA | impossible | impossible | **dma-buf export/import** |
| application API | unmodified | **must change** | unmodified |
| loan-retention hazard | none | solved via API | **inherited (bounded)** |
| fragmentation | n/a | avoided by oversizing the heap | page bitmap + fault management |
| hooking | none | LD_PRELOAD | LD_PRELOAD (**not a differentiator**) |
| remote / network | supported | unsupported | unsupported |

### Agnocast numbers: what may and may not be quoted

**Agnocast's latency has never been measured in this environment.** The arm is
configured and runs at the same scope as the Agnocast paper, but our probe is a
plain rclcpp subscriber, so it receives through the agnocast↔ROS 2 bridge (the
paper puts that at 0.25–0.50 ms per 1 MB). Every Agnocast number produced here so
far measured something else.

**Do not put the paper's 16 % average / 25 % worst-case figures in the same chart
as ROSE's.** Those are end-to-end response time measured with CARET; ROSE's
headline is per-hop transport latency. Different metrics.

Consequently the argument above deliberately does not rest on beating Agnocast on
latency. Layer 3 is a difference in *capability*, and it holds whether or not
Agnocast can be measured here.

---

## Architecture

ROSE is a **hybrid rmw**. Topics named in `ROSE_TOPICS` use the kernel data plane;
everything else — the other several hundred topics, all services, discovery, the
node graph — is delegated to `rmw_fastrtps_cpp`, loaded with `RTLD_LOCAL` so the
two implementations' identical symbol names do not collide. This is deliberate:
the interesting claim is about bulk sensor traffic on a single host, and delegating
the rest keeps the rest working.

```
ROSE_TOPICS=/sensing/lidar/top/pointcloud_before_sync:/sensing/lidar/concatenated/pointcloud
```

```
kernel/          rose_core.c, rose_ioctl.h (the kernel/userspace contract), Makefile
                 test_dmabuf.c — standalone dma-buf export/import check
heaphook/        rose_heaphook.c — LD_PRELOAD malloc interposer
rmw_rose_cpp/    the rmw implementation (a ROS 2 ament_cmake package)
  include/rmw_rose_cpp/rose_ioctl.h  -> symlink to ../../../kernel/rose_ioctl.h
scripts/         gen_stubs.py (regenerate rmw stubs from installed headers)
test/            rose_msgs (resizable blob message), rose_tl_test (item 4 gate)
```

`rose_ioctl.h` has ONE source of truth in `kernel/`; the rmw package and the heap
hook both include that same file, so the three can never disagree on the ioctl
contract or the address-band layout.

**`kernel/`** owns the memory. Each node gets a 4 GB virtual band at a fixed
address (`ROSE_SYSTEM_BASE + id * ROSE_NODE_STRIDE`); a page-bitmap allocator
hands out payload slots inside it, and slot lifetime is kernel business.

*Why per-node and not per-topic* (the design originally said per-topic): the
hooked allocator has to commit memory at `malloc` time, before the topic is known.
The largest unit knowable at that point is the node.

Layout inside a band: metadata, then a page→slot LUT (one `u16` per payload page,
so the free hook can turn a pointer back into a slot in O(1)), then the payload
area, and the top 512 MB reserved for imported `dma-buf`s. The band is 4 GB
against a ~256 MB arena; that surplus address space is what pays for
generation-encoded addresses and the import window.

Slot lifecycle: `FREE → BORROWED` (alloc) `→ COMMITTED` (publish) `→ ZOMBIE`
(freed while still referenced) `→ FREE`.

Freed payload ranges go into a per-node quarantine FIFO and keep their pages
marked, so a reader still holding a pointer keeps seeing consistent bytes; the
oldest are released when `quarantine_mb` (default 64) is exceeded. This replaced an
accident — the allocator is next-fit with a forward-moving hint, so freed pages
already went unreused until the hint wrapped the arena, about 85 allocations for
3 MB payloads. Depending on that was wrong three ways: a side effect of the search
order rather than a policy, unmeasurable, and it collapses to zero exactly when
the arena is full. An allocation short of memory trims the quarantine and retries,
so the grace window is never a reason to fail an allocation.

**`heaphook/`** is an `LD_PRELOAD` interposer that routes allocations above
`ROSE_P2_SIZE_THRESHOLD` into the calling process's arena band. This is what makes
unsized types work: `sensor_msgs::msg::PointCloud2::data` is
`std::vector<uint8_t, std::allocator<uint8_t>>`, fixed at compile time by rosidl,
so the allocator cannot be replaced from above — the only place left to intervene
is `malloc`.

Note the band the hook pins (the process's first node) is usually *not* the band an
endpoint belongs to (possibly its tenth), so an endpoint has to map both. Mapping
only its own starts cleanly and then moves no data at all.

**`rmw_rose_cpp/`** is thin. Publish flattens a small message master into a slot
and records large payloads as absolute arena references, which the kernel pins;
take either rebuilds an owned message (one copy) or, on the loaned path, hands the
reader a pointer to a genuine C++ object living in the arena (no copy).

---

## Implementation findings worth not re-learning

**`.page_mkwrite` cannot be used on `vmalloc` pages.** It requires the page to have
an `address_space`, and `vmalloc` pages have `folio->mapping == NULL`, so
`do_page_mkwrite()` takes its `!folio->mapping -> retry` branch and **the fault
repeats forever** — observed as a publisher spinning in-kernel, unkillable by
`pkill`, having published nothing. `.pfn_mkwrite` is the same hook for `VM_PFNMAP`
with no such requirement.

**Retention covers the referenced slots, not just the master.** A `PointCloud2`'s
3 MB `data` vector is its own arena allocation, so pinning only the master retains
a message whose payload has already been reclaimed.

**Ask staleness positively.** "Does this slot still hold *this* message?" (state,
seq, topic) rather than "is it flagged as damaged" — because once retention breaks
the pins are gone, so the publisher's `free()` can recycle the slot and reset the
flag while the ring entry still names it. Checking the flag alone delivered corrupt
bytes to a late joiner; checking identity does not.

**Revocation alone cannot detect a stale reader** (item 2b's original plan): the
range is legitimately in use by a new message, so the fault handler has to
re-insert the page and the late reader silently gets the new bytes. Keeping
physical pages recycled while *virtual* addresses advance is what can work.

**Negative result — the unconditional eventfd re-arm was not the owned-path cost.**
`rmw` drains the wakeup eventfd completely on take, so a backlog is otherwise
drained one message per publish; the take path was given an unconditional re-arm to
fix that for late joiners. Suspecting it of the owned-path elevation, it was gated
to retained topics only — and nothing changed (442.5/2301.8/469.6 gated against
437–466/2101–2307/451–500 ungated). The gate was kept anyway, because an extra
wakeup per take on every volatile topic buys nothing. Recorded so the hypothesis is
not retried.

### Kernel API surface

An out-of-tree module's every symbol is a version dependency. Verified against
6.8; the full list and its constraints are at the top of `kernel/rose_core.c`. Two
APIs were deliberately **not** used:

- `vmf_insert_mixed()` with `pfn_t` / `<linux/pfn_t.h>` — `pfn_t` has been removed
  upstream, so this would stop compiling outright;
- `zap_page_range_single()` — internal mm API, signature changes without notice.

Avoiding both is why the arena vma is `VM_PFNMAP` rather than `VM_MIXEDMAP`: that
combination allows `vmf_insert_pfn()` and `zap_vma_ptes()`, which are
driver-facing and long-stable. `eventfd_signal()`'s 6.8 argument change goes
through a version-guarded wrapper.

`rose_ioctl.h` uses `<linux/types.h>` rather than hand-rolled typedefs for its
userspace types. The local `__u64` was an `unsigned long` where the kernel's is
`unsigned long long` — same width, so the ABI matched, but it collided with any
other UAPI header in the same translation unit, which is exactly what a `dma-buf`
user includes.

---

## Limitations

Load-bearing. Do not read the results without them.

1. **Item 2b is off by default.** Generation-encoded stale detection also refuses
   legitimate reads. Two hypotheses tested and rejected: a too-short grace window
   (raising `quarantine_mb` to 200, nearly the whole payload area, changes
   nothing) and a stale `free()` reclaiming a live slot (validating the generation
   in `rose_virt_to_arena_off` is a real fix and is kept, but the failure is
   unchanged). The signature is deterministic — same page, same generations, once
   per run — which points at a boundary condition around the first wrap rather
   than a race. Next diagnostic: log `current->comm`/`pid` in `rose_vm_fault()` to
   separate a publisher fault from a subscriber fault; the two remaining
   explanations need opposite fixes.
2. **QoS is depth + durability only.** RELIABLE is still downgraded to
   best-effort; KEEP_ALL is unsupported. Invisible today only because the five
   routed topics all use `SensorDataQoS`.
3. **The loaned path's retention race** is bounded, not solved.
4. **`dma-buf` import requires `struct page`s** in the exporter's scatterlist
   (udmabuf, dma-heap system heap, shmem-backed GEM, most videobuf2 planes).
   Discrete VRAM with no `struct page` returns `-EOPNOTSUPP` — refused explicitly
   rather than mapped wrongly.
5. **No DDS bridge.** Every participant on a routed topic must run `rmw_rose_cpp`
   with the same `ROSE_TOPICS`; a plain DDS subscriber receives nothing. There is
   no per-endpoint coexistence.
6. **No graph introspection on ROSE-native topics**, and no statistics interface
   beyond the module parameters — behaviour is observed with `dmesg` and with
   `bpftrace` on the ioctl boundary.
7. **Same host only.** Services, clients and remote transport stay with the
   delegate. Serialization is never supported on ROSE-native topics, by design.
8. **`LD_PRELOAD` hooking is not a differentiator** — Agnocast does the same.
   Putting the contribution there makes it overlap.
9. **Out-of-tree kernel module**, so kernel-version dependent. See above.

---

## Build and run

```sh
cd kernel && make
sudo rmmod rose_core 2>/dev/null; sudo insmod rose_core.ko   # pfn_map=N for the A/B arm
sudo chmod 666 /dev/rose
dmesg | grep "ROSE: loaded"

cd ../heaphook && make        # -> librose_heaphook.so
```

Expect `ROSE: loaded [/dev/rose] max_nodes=256 max_topics=1024 base=0x500000000000
stride=0x100000000 arena=256MB`. Reloading requires every process holding
`/dev/rose` to exit first, so kill the workload before `rmmod`.

The rmw package, from a colcon workspace whose `src/` contains or symlinks
`rmw_rose_cpp`. `RMW_IMPLEMENTATION` must **not** be set at build time —
`rmw_implementation_cmake` resolves it during configure and fails on unregistered
implementations; ROSE is loaded via `dlopen` at runtime instead. `scripts/rebuild.sh`
does this correctly.

```sh
colcon build --packages-select rmw_rose_cpp
```

Then point ROS 2 at it:

```sh
export RMW_IMPLEMENTATION=rmw_rose_cpp
export ROSE_TOPICS=/your/big/topic
export LD_PRELOAD=/path/to/librose_heaphook.so
export ROS_DISABLE_LOANED_MESSAGES=0   # zero-copy receive; only safe if the
                                       # subscriber does not retain messages past
                                       # its callback (see Limitations 3)
```

`ROSE_ROUTE_DEBUG=1` prints every routing decision, which is the fastest way to
catch a topic name that does not match `ROSE_TOPICS`. If the rmw stub signatures
drift from the installed distribution:

```sh
python3 scripts/gen_stubs.py /opt/ros/jazzy/include/rmw rmw_rose_cpp/src/rmw_stubs.cpp
```

Verified configuration (the defaults): `stale_detect=N`, `quarantine_mb=64`,
`retain_mb=32`, `pfn_map=Y`.

### Gates

Every change is gated on all of these before any number is believed.

| gate | checks |
|---|---|
| `rose_pc_test` | every member of a 3 MB `PointCloud2` — the nested `Header` (a message inside a message, with a string) and its `Time`, the `PointField` message sequence, the data vector, and both string representations (short strings live inside the struct, long ones do not). Expect `fail=0`. |
| `rose_tl_test` | a late joiner started after the publisher goes quiet receives the retained history byte-exactly: `retained_received=5 fail=0` |
| `rose_tl_test --rewrite` | an in-place rewrite delivers *nothing* rather than anything corrupt: `retained_received=0 fail=0`, `retain_broken_total=5` |
| `kernel/test_dmabuf.c` | export and import, both directions, `fail=0`. `gcc -O2 -I. test_dmabuf.c -o test_dmabuf && sudo ./test_dmabuf` |
| Autoware run | message-count parity with the DDS baselines |

```sh
ros2 run rose_pc_test pc_listener &
ros2 run rose_pc_test pc_talker

ros2 run rose_tl_test tl_talker --depth=5 --count=8 &   # add --rewrite for the
sleep 6                                                 # violation case
ros2 run rose_tl_test tl_listener --depth=10 --secs=5
```

### Autoware benchmark

```sh
cd /root/aw_bench
ENV_FILE=env_rose_loaned.sh bash run_experiment_rose.sh rose_loaned   # x3
ENV_FILE=env_rose.sh        bash run_experiment_rose.sh rose_owned    # x3
ENV_FILE=env_fastdds.sh     bash run_experiment_rose.sh fastrtps      # same-session control
ENV_FILE=env.sh             bash run_experiment_rose.sh cyclonedds    # same-session control
```

Results land in `/root/aw_bench/results/<ts>_<cond>/`. `probe_stats.sh` reports a
single run; the tables above pool raw `probe.tsv` samples across runs. Two
environment gates, both documented in `env_rose_loaned.sh`: ROS 2 needs
`ROS_DISABLE_LOANED_MESSAGES=0` (rcl forces loans off otherwise), and the loaned
config is the one carrying the retention race — use `env_rose.sh` for anything
load-bearing.

---

## Next

- **Huge-page / folio arena backing.** THP cannot help here — the arena is a
  chardev-backed `VM_PFNMAP` mapping, so `khugepaged` never touches it, which means
  page size is a decision only the kernel module can make. Expected: 3 MB goes from
  768 faults to 2, and TLB entries from 768 to 2 per message on both sides, paying
  back the ~9 % measured above. Single-digit % on p50 for sequential access
  (hardware prefetchers hide much of the page walk), larger on the tail and much
  larger for random access. The cost is a real refactor: the backing store moves
  from `vmalloc` to a compound-page pool, which touches `dma-buf` export
  (`vmalloc_to_page`), the retention zap granularity, and sub-2 MB slots need a
  threshold-based two-pool arena. Fits the design's phase-2 paging swap point.
- **Item 2b diagnosis** (Limitations 1).
- **An Agnocast-native probe** so the comparison arm becomes measurable. One exists
  but hangs: mixing rclcpp entities with agnocast subscriptions in one node stalls
  the agnocast executor, which their own `warn_if_mixed_callback_groups()` hints
  at. It needs splitting into two processes.
