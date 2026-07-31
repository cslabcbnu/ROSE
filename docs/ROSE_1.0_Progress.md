# ROSE 1.0 — progress and handoff

Five items were planned for 1.0. Three are done and measured, one is implemented
but disabled pending a diagnosis, and two are not started. Everything below was
measured on the Autoware `logging_simulator` pointcloud workload described in
`ROSE_Autoware_Baseline_Results.md`; the harness and caveats are the same.

| # | Item | State |
|---|---|---|
| 3 | Lazy arena allocation | done |
| 1 | Explicit payload quarantine | done |
| 2a | Fault-managed arena | done |
| 2b | Generation-encoded addresses (stale-read detection) | implemented, **default off**, see below |
| 4 | Copy-on-write retention for TRANSIENT_LOCAL | not started |
| 5 | `dma-buf` export so sensors DMA into topic memory | not started |

## 3 — Lazy arena allocation

`ROSE_CREATE_NODE` used to allocate `ROSE_ARENA_SIZE` immediately, and every rmw
node reaches that ioctl whether or not any of its topics is routed to ROSE. An
rclcpp component container creates ~10 nodes and one run reached node id 113, so
116 arenas were committed:

| | before | after |
|---|---|---|
| nodes created | 116 | 117 |
| arenas actually allocated | 116 | **12** |
| committed | ~29 GB | **~3.1 GB** |

Most of it was unusable in principle anyway: the heap hook pins one arena band
per process, so the other nodes' arenas could never be allocated from.

Allocation now happens in `rose_ensure_node_arena()`, triggered by
`ROSE_MAP_NODE` (the normal path) or `ROSE_ALLOC_SLOT_P2` (defensive). On the rmw
side `rmw_create_node` no longer maps the band; the first ROSE-native publisher
or subscription does, via `rose_ensure_endpoint_bands_mapped()`.

**A latent bug surfaced here.** That helper maps *two* bands: the node's own, and
the one the heap hook pinned. They are usually different — the hook pins the
first node created in the process, and the endpoint may belong to the tenth.
Mapping only the node's own band starts cleanly and then moves no data at all,
because the hook hands out pointers into a band nobody mapped. Mapping every
node at creation had been hiding this.

## 1 — Explicit payload quarantine

Freed payload ranges go into a per-node FIFO and keep their pages marked in the
bitmap; the oldest are released when the byte budget (`quarantine_mb`, default
64) is exceeded. `quarantine_mb=0` restores the old behaviour.

This replaces an accident. The allocator is next-fit with a forward-moving hint,
so freed pages already went unreused until the hint wrapped the arena — about 85
allocations for 3 MB payloads, ~8.5 s at 10 Hz. That is what has been masking the
loaned-take retention hazard (rclcpp returns the loan when the callback returns,
while Autoware's concatenate node keeps its input clouds until all three
arrive). Depending on it was wrong three ways: a side effect of the search order
rather than a policy, unmeasurable, and it collapses to zero exactly when the
arena is full — under load, when it matters most.

Observed at teardown, converging on the budget as intended:

```
quarantine at release [id=18 held=19 ranges  66654208 B budget=64MB]
quarantine at release [id=11 held=421 ranges 66912256 B budget=64MB]
quarantine at release [id=2  held=53 ranges  67014656 B budget=64MB]
```

Latency cost is within run-to-run noise: 3 MB p50 235 µs against 228 µs before.
Allocation never fails because of the quarantine — a short allocation trims it
and retries, logging `quarantine cut short by arena pressure` when that happens
(it did not happen in any Autoware run).

## 2a — Fault-managed arena

`remap_vmalloc_range()` installed every PTE for the whole arena at mmap time,
which left the kernel no say in the mapping afterwards. The arena now has
`vm_ops.fault` and pages arrive on first touch.

This is the groundwork items 2b, 4 and 5 all need — revoking a range, preserving
a snapshot while the publisher writes, and handing pages to a device all require
controlling the page tables. It is also what the design doc's phase-2 "MMU
paging arena" refers to.

It improved the tail on its own:

| | eager mapping | fault-managed |
|---|---|---|
| top 3 MB p50 | 235 µs | 223 µs |
| top 3 MB **max** | 5230 µs | **486 µs** |

Installing 256 MB of PTEs at mmap time was a visible latency spike; spreading it
over first-touch faults removed it.

## 2b — Generation-encoded addresses (disabled)

The original plan was to revoke the mapping when the quarantine recycles a
range, so a late reader faults. **That does not work**: the range is legitimately
in use by a new message, so the fault handler has to re-insert the page and the
late reader silently gets the new bytes. Revocation alone cannot distinguish a
stale reader from a legitimate one — which is precisely the information the loan
protocol failed to provide.

What can work is to keep recycling *physical* pages while *virtual* addresses
advance:

```
virt_off = payload_off + gen * payload_size + arena_relative_off
```

`pgen[]` holds the current generation per payload page; the fault handler
computes the generation from the faulting address and refuses with SIGBUS if it
does not match. The band is 4 GB against a ~250 MB payload area, so ~16
generations fit — roughly 1300 messages at 3 MB, ~130 s at 10 Hz.

It has a nice property: **no userspace change**. The heap hook and rmw only ever
compute `node_base + payload_off`, so widening that offset's range from 256 MB to
4 GB is invisible to them. `ROSE_MAP_NODE` now advertises the whole band, which
costs virtual address space only because pages arrive through the fault handler.

The mechanism demonstrably fires — a stale read is refused and logged instead of
returning another message's bytes:

```
ROSE: stale arena read refused [node=1 page=65365 want_gen=0 cur_gen=1]
[ros2run]: Bus error
```

But it also refuses reads that are still legitimate: `pc_listener` takes SIGBUS
during an ordinary run. Hypotheses tested and rejected:

- **too-short grace window** — raising `quarantine_mb` to 200, nearly the whole
  payload area, changes nothing;
- **a stale `free()` reclaiming a live slot** — `rose_virt_to_arena_off()` now
  validates the generation instead of merely stripping it. That is a real
  correctness fix and is kept, but the failure is unchanged.

The signature is deterministic: the same page (65365 of 65503, near the end of
the arena), the same generations, exactly once per run. A race would move
around. That points either at a boundary condition around the first wrap, or at a
reader legitimately more than one arena pass behind — which `pc_listener` can be,
since its `verify()` compares all 3 MB and the talker publishes at 10 Hz.

**Next diagnostic:** the log does not say which side faulted. Adding
`current->comm`/`pid` to the message in `rose_vm_fault()` separates "publisher
wrote to a recycled page" from "subscriber fell behind", and those need opposite
fixes.

Gated behind `stale_detect` (default off). With it off the virtual offset equals
the arena offset and behaviour is exactly what it was before generations existed.

## Verification used throughout

`rose_pc_test` checks every member of a 3 MB `PointCloud2` — nested `Header` with
its `Time` and string, the `PointField` message sequence, and the data vector —
and exercises both string representations. Every change above was gated on a
clean run of it (`fail=0`) plus an Autoware run at message-count parity, before
any latency number was believed.

Current defaults are the verified configuration: `stale_detect=N`,
`quarantine_mb=64`.
