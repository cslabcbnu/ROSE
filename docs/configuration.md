# Configuration

## Environment variables

Read by `rmw_rose_cpp` and the heap hook when a node starts.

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

## Module parameters

Given to `insmod rose_core.ko name=value`; the current values are in
`/sys/module/rose_core/parameters/`.

| parameter | default | meaning |
|---|---|---|
| `arena_mb` | 256 | per-node payload area in MB (address space; pages are faulted in on use) |
| `quarantine_mb` | 1 | freed payload held before reuse, so a stale reader sees consistent bytes |
| `retain_mb` | 32 | payload retained per TRANSIENT_LOCAL topic for late joiners |
| `contig_kb`, `contig_cma` | 0, N | physically contiguous slots for dma-contig importers without an IOMMU (see below); `contig_max_order` and `contig_dma` tune the buddy-allocator variant |
| `huge_mb` | 64 | 2 MB-page zone per node for large repeated slots; 0 disables |
| `lapped_total`, `retain_broken_total`, `arena_kb_total` | read-only | messages a lagging subscriber missed, retained snapshots a publisher overwrote, kernel memory in arenas |
