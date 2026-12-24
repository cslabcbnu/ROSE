# Handing topic memory to a device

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
`contig_cma`, `contig_max_order` and `contig_dma` (see [configuration.md](configuration.md)) remain as a manual override
for a node that has not exported to a device yet.

From a node, four entry points cover the rest of the device story and are
resolved at run time so the node still runs on any other rmw:
`rose_export_loaned_dmabuf` (a loaned message's slot as a dma-buf for a device
to fill), `rose_attach_fence` (publish when the device's `sync_file` signals),
`rose_adopt_dmabuf` (imports a device buffer as the payload of a loaned
message), `rose_export_taken_dmabuf` (a received message as a read-only dma-buf
for an accelerator). Because `rmw_implementation` loads the rmw with
`RTLD_LOCAL`, resolve them through
`dlopen("librmw_rose_cpp.so", RTLD_NOW | RTLD_NOLOAD)` and `dlsym` on that handle.
