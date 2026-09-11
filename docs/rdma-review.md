# Inter-host ROSE over RDMA: feature review before a decision

Status: review only, no implementation. Written 2026-09-11 against the
`abi-and-export` branch. The purpose is to decide whether, and in what shape,
ROSE's same-host zero-copy should extend across hosts, and what that costs.

## 1. What ROSE already has that RDMA can use

| ROSE property | What it gives an RDMA design |
|---|---|
| Fixed per-node virtual bands (`ROSE_SYSTEM_BASE + id * 4 GB`), identical in every process | A message's absolute pointers are valid on any host that assigns the same node id. RDMA WRITE to the same virtual address on the peer needs no pointer relocation, which is the thing DDS serialises to avoid. |
| Kernel-owned slots with `dma-buf` export (publisher and now subscriber side) | `ibv_reg_dmabuf_mr()` registers a dma-buf as an RDMA memory region without pinning through `get_user_pages`. A taken message can be registered for sending; a receive arena can be registered for the peer to write into. |
| Slot lifetime by reference counts, pins, quarantine | The receiving host's copy is an ordinary slot with its own lifetime. No distributed reference counting: the wire hop is a copy, so the two hosts' lifetimes decouple. |
| `ROSE_PUBLISH_FENCED` | An RDMA completion is an event, not a fence, but the same shape: publish the receive slot when the completion arrives, from a worker, with no application thread in the path. |
| `ROSE_SLOT_WATCH` | The sender needs to know when the receiver has consumed a slot to reuse its own; the receiver needs to know when its slot is free to hand the sender another credit. Both are this signal. |
| `ROSE_QUERY` ABI signature and feature bits | Two hosts must agree on the header; the signature is what they exchange first. |
| One type per topic (`layout_hash`) | The peer's endpoint carries the same hash, so a layout mismatch between hosts is refused the same way as within one. |

## 2. RDMA features that matter, and how each maps

Verbs available in rdma-core 50 on this host (`/usr/include/infiniband/verbs.h`):
`ibv_reg_dmabuf_mr`, `IBV_WR_RDMA_WRITE_WITH_IMM`, memory windows
(`ibv_alloc_mw`), on-demand paging (`IBV_ACCESS_ON_DEMAND`). `rdma_cma.h`
(librdmacm-dev) is not installed; only the runtime library is.

- **Memory registration once per band, not per message.** Registration costs
  tens of microseconds and pins pages; doing it per publish would erase the
  gain. Register the receive ring (a range of the receiver's arena) once and
  the sender's outgoing slots by dma-buf as they are taken. Memory windows can
  narrow the rkey the peer holds to the receive ring only.
- **RDMA WRITE WITH IMMEDIATE.** The sender writes the payload into the
  receiver's slot and the 32-bit immediate carries the receive-ring index (or
  sequence). The receiver posts receive work requests only to catch the
  immediates; no data goes through them. One completion per message, no
  scatter/gather assembly, no checksums in software.
- **Reliable Connected (RC) queue pairs.** In-order, retransmitted by the NIC.
  This is where ROSE's `reliability` QoS field, so far never read by the
  kernel, acquires a meaning: RC for RELIABLE, UD (unreliable datagram) for
  BEST_EFFORT is possible but UD caps messages at the MTU, so RC for both and
  credit-based back-pressure is the realistic shape.
- **Credits.** The receiver owns a ring of N slots and grants N credits. A
  credit returns when the receive slot goes FREE (`SLOT_WATCH`). The sender
  must not write without a credit. This is exactly the buffer-ring rule the
  import path now enforces locally.
- **Completion handling.** A completion queue drained by a per-host bridge
  thread, or by a small kernel helper. The user-space bridge is the pragmatic
  first cut: it owns the QPs, the credits and the "remote publisher" role, and
  publishes received slots into the local topic with `PUBLISH_P2` (or a
  kernel-side completion-driven publish later, the fenced-publish shape).

## 3. Sketch of the design

```
host A (publisher side)                      host B (subscriber side)
--------------------------------             --------------------------------
app publishes into slot S (any path)         bridge registers receive ring R
bridge takes S as a subscriber               (part of node band X) once; sends
  -> rose_export_taken_dmabuf                rkey + credits to A
  -> ibv_reg_dmabuf_mr (cached per slot)
credit available? RDMA WRITE_WITH_IMM        NIC writes payload into R[k] at the
  from S to B's address of R[k]              same virtual address A used
completion -> return S's loan                immediate k -> bridge publishes R[k]
                                             (PUBLISH_P2, refs none, RELEASE)
                                             local subscribers read in place
                                             R[k] FREE (SLOT_WATCH) -> credit back
```

Node ids: the message master carries absolute pointers into A's band; for
them to be valid on B, B must reserve A's node id for the mirrored band (X =
A's id) and map it read-only for local subscribers. So node ids become a
cluster-wide namespace: partition the 256 ids by host (e.g. 64 per host for 4
hosts) at configuration time. Nothing in the kernel needs to change for that;
`CREATE_NODE` would take a requested id range.

Control plane: keep DDS discovery (the delegate already gives every node a
twin) and add a small side channel for `QUERY` signature exchange, QP
connection parameters, rkeys and credits. Zenoh or a raw TCP socket both do;
this is not the interesting part.

## 4. What it needs

- **Hardware.** Two hosts with RoCE v2 NICs (ConnectX-4 or newer, Intel E810
  with iRDMA) on the same switch. This host has four 1 GbE ports (Intel 82571
  and I350) and no RDMA device. Soft-RoCE (`rdma_rxe`, present for this
  kernel) runs the whole software stack over ordinary Ethernet and is enough to
  develop and functionally test everything above, including
  `ibv_reg_dmabuf_mr` against ROSE exports; it is not enough to measure
  anything, since it is a CPU copy in disguise.
- **Software.** rdma-core is installed; `librdmacm-dev` and `ibverbs-utils`
  are not (`apt install librdmacm-dev ibverbs-utils` when the time comes).
- **Kernel.** Nothing new for the data path. `ibv_reg_dmabuf_mr` needs the
  exporter to support `dma_buf_pin`/`unpin` or a dynamic attachment; ROSE's
  exporter implements `map_dma_buf` with a static scatterlist, which the mlx5
  driver accepts (it pins), and rxe does not use dma-buf registration at all -
  so the rxe development path would register the mapped band with
  `ibv_reg_mr` instead and switch to dma-buf on real hardware.
- **rmw/bridge.** A per-host bridge process (or thread inside the rmw) using
  the two subscriber/publisher entry points that now exist; the kernel does not
  need to know about RDMA.

## 5. Open questions to settle before implementing

1. **Who mirrors which band.** Reserving remote node ids on every host keeps
   pointers valid but spends 4 GB of address space per remote node; a fleet
   of 4 hosts × 64 nodes is fine, 256 × 256 is not. Decide the partition scheme
   and whether mirrored bands are per remote node or per remote topic.
2. **Retention across hosts.** TRANSIENT_LOCAL on A pins A's slots; a late
   joiner on B needs B's bridge to replay from its own ring, which means the
   bridge keeps the last D received slots pinned - the same policy, one hop
   later. Decide whether the bridge implements retention or declares it
   host-local.
3. **Security of the rkey.** An rkey grants the peer write access to the
   receive ring. Memory windows bound it to the ring; the ring must be a
   dedicated band region so a misbehaving peer cannot reach other topics.
4. **Types with references.** A message whose payload lives in a referenced
   slot (the hooked-malloc path) is two ranges, not one: the master and the
   payload. Either the bridge sends both (two WRITEs, one immediate) or it
   sends only loaned/flattened images. The loanable image already exists per
   slot; sending it alone is simplest.
5. **Measurement plan.** p50/p99 latency vs message size against CycloneDDS
   UDP and against iceoryx2 + Zenoh, CPU per message on both hosts, and the
   fan-out case (one wire transfer, N local subscribers) which is where the
   design should win outright.

## 6. Recommendation

Do the functional prototype now on Soft-RoCE, since every ROSE-side piece it
needs exists on this branch and the kernel needs no change: a bridge that
mirrors one topic between two `rdma_rxe` devices on this machine (two network
namespaces or the two idle ports) will settle questions 1, 2 and 4 with code
rather than argument. Defer the performance claim, and the decision to make
inter-host a headline of the full paper, until two RoCE-capable hosts are
available; without them the claim cannot be measured, and the same-host device
chain (sensor → slot → accelerator, no CPU copies, fenced) is already a
complete story on its own.

A UDP-based variant (DMA into or out of socket buffers) is not worth building:
the cost of a large UDP message is fragmentation, per-packet processing and
reassembly, not the payload copy, and no amount of DMA into socket buffers
removes any of that. If commodity NICs must be served, AF_XDP with a UMEM over
the ROSE arena is the fallback that actually bypasses the stack.
