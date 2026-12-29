# ROSE Vine — the inter-host path (work in progress)

ROSE Vine extends the ROSE topic data plane across hosts: every host runs ROSE,
and a kernel component on each host links their arenas so a message published on
one host is read on another through the same pointer, without serialization.

**Status: step 1 of the plan (mirror arenas) is implemented in `kernel/` and
tested without a network. Nothing crosses a wire yet, and `rmw_rose_cpp/` is
unchanged.** This directory also holds the measurement harness, the layout
checker and the baseline numbers the design rests on.

- Branch `rose-vine`, on `main` at v1.4.1, the code the full paper was measured
  on. That includes the lifetime fixes ("references survive process exit"),
  which Vine's slot lifetime builds on.

## Design in one paragraph

The publisher and the subscriber only ever talk to the kernel's topic table; only
the kernel knows a message crosses a host boundary. On the sending host a kernel
subscriber of the publish ring pins the slot and hands its pages to the NIC. On
the receiving host the kernel places the bytes in a *Mirror Arena* at the same
virtual address as on the sender, then registers the entry in the local publish
ring, so local subscribers take it exactly like a local message. Each host owns
its own copy and its lifetime; no reference counts cross the network.

Assumptions: every communicating host runs ROSE, hosts trust each other, and
message layouts match (checked when a subscription is requested). Services,
parameters and non-ROSE topics stay on the Fast DDS delegate.

## Step 1: mirror arenas (implemented)

A mirror arena is the receiving host's copy of a band that belongs to a node on
another host, at the same virtual address. In the kernel it is a node whose id
was chosen by the caller instead of by `CREATE_NODE`, so TAKE, RETURN,
MAP_NODE, mmap, reclaim and the teardown after the owner's exit apply to it
unchanged. What is new:

- `host_id` and `host_nodes` (module parameters) divide the band region between
  hosts: host h owns ids `[h*host_nodes, (h+1)*host_nodes)`. Local nodes are
  created inside that range only. The defaults give one host every band, which
  is the behaviour before Vine.
- `ROSE_MIRROR_CREATE` creates the mirror of a remote band, given the profile
  of the host that owns it (below). It refuses a band of this host.
- `ROSE_MIRROR_PUT` places a message (its slot and the slots it points into) at
  the addresses it had on the sender, registers it in a local topic's ring and
  releases it to the subscribers. If a local reader still holds a page of an
  earlier message at one of those addresses, nothing is placed and the call
  fails with `EADDRINUSE` (`mirror_conflict_total` counts these).
- A mirror has no allocator, no quarantine and no huge zone: where a message
  goes and when its address is reused are the sender's decisions.

`ROSE_MIRROR_PUT` takes the bytes from the caller, which is what a test needs;
the receive path of step 2 uses the same kernel functions underneath.

`kernel/test_mirror.c` checks placement at the sender's address, pointers
inside a message, the conflict rule, and that the copy's lifetime is the
receiver's (return, lapping, a reader's exit, no subscriber, the owner's exit).
Run it in a throw-away VM, not on a host that has ROSE loaded for other work:

```
cd kernel && make && cd ..
vine/vm/run_vm.sh      # regression tests with defaults, then the mirror tests
```

### Host profiles: which hosts can exchange messages

A message crosses hosts as the bytes it has in memory, so nothing is converted
on the way, and two hosts can exchange ROSE messages only if those bytes and
their addresses mean the same on both. `ROSE_VINE_PROFILE` returns what that
depends on for this host: byte order, pointer width, page size (slots are whole
pages), where the band region and a band's payload area are, the arena size,
how bands are divided between hosts, and the ROSE interface version.
`ROSE_MIRROR_CREATE` compares the remote host's profile with its own and
refuses with `EPROTO` if any field differs; the kernel log names the field.

The target is 64-bit Linux hosts of either architecture: an x86-64 machine and
an aarch64 one agree on all of it when they run the same ROSE with the same
`arena_mb` and `host_nodes`. A 32-bit or big-endian host, or one with another
page size, is refused rather than served wrongly. The layout of a message type
is a separate question, decided by the compiler and the C++ library and checked
per topic through its layout hash.

Until there is a network path, two machines are checked against each other by
handing each the other's profile:

```
# on machine B (module loaded with host_id=1 host_nodes=32)
sudo kernel/test_mirror --dump b.profile
# on machine A, in the VM as host 0
vine/vm/run_vm.sh --pair b.profile a.profile
# back on B
sudo kernel/test_mirror --remote a.profile
```

## Step 2: links between hosts (implemented, over TCP and UDP)

A link carries the messages of the topics the other host has asked for (step
3) from one host to another, in one direction. `kernel/rose_vine.c`; the wire format is in
`kernel/rose_vine_wire.h`.

```
host A                                         host B
publisher --PUBLISH--> topic ring              topic ring --TAKE--> subscriber
                          |  (kernel thread reads it          ^
                          v   as a subscriber)                | registered here
                       sending end  == TCP or UDP ==>  receiving end
                                                       places the message in the
                                                       mirror of its band, at the
                                                       address it had on A
```

- Sending host: `ROSE_VINE_CONNECT` (peer address, TCP or UDP), then
  `ROSE_VINE_EXPORT` per topic to advertise (or every topic, with
  `ROSE_VINE_F_ALL`). Receiving host: `ROSE_VINE_LISTEN`.
  `ROSE_VINE_STATUS` reports state and counters. The fd owns the link; closing
  it ends the link and drops what it held.
- The two ends exchange profiles first (HELLO) and carry nothing if they
  differ. Topics are announced by name, type and layout hash (TOPIC) and go
  through the receiving host's ordinary type check; a topic that clashes is
  refused, the others are unaffected.
- A message is its master slot plus the slots it points into, each sent with
  the band-relative address it had on the sender (DATA). The receiving end
  creates the band's mirror when its first message arrives.
- The publish ring is the link's queue. A link slower than the publisher does
  not slow the publisher: the ring laps the link and it continues with the
  newest message.
- A message that arrived over a link is not sent on.

Three layers, of which only the last differs between transports: the wire
messages, what each end does with them, and how bytes move (`struct
rose_vine_xport`: a stream or datagrams). TCP delivers every message it
accepts, in order. UDP sends a message as fragments of at most one Ethernet
frame and resends nothing: a message with a lost fragment is dropped
(`rx_incomplete`). A transport of our own is a later question; this step is
about whether the structure works.

Checked with `kernel/test_vine.c` (a publisher and a subscriber that know
nothing of the network; the subscriber verifies address, bytes, order and the
pointer inside each message):

```
vine/vm/run_pair.sh                      # two VMs on a virtual cable: 5 cases each over TCP and UDP
ARENA_B=128 vine/vm/run_pair.sh          # a host built differently: both links refused, the field named
PEER_SSH="ssh pi" PEER_IP=10.77.1.2 PEER_DIR=vine_kernel \
  vine/vm/run_peer.sh eno2 10.77.1.3     # a VM on a real NIC and a real second machine, both directions at once
```

Between this x86-64 host (VM on the NIC) and a Raspberry Pi 4 over a direct
cable, all cases pass in both directions on both transports: every message at
the sender's address with the sender's bytes, pointers valid, in order; held
messages unchanged while messages for their addresses were dropped. Also
checked between two VMs: a receiver killed and replaced under a running
sender, a sender killed in the middle of large messages, and a publisher far
faster than the link. The VM runs say that the path works, not how fast it is.

Limits of this step:
- Both ends copy (pages to socket, socket to pages). Sending page references
  needs the slot held until the network stack lets go of the pages.
- A band is mirrored by one receiving link, and a receiving link serves one
  sending host: one link per pair of hosts and direction, carrying all topics.
- The peer is given by address; there is no discovery. IPv4 only.
- Nothing authenticates the peer: hosts are assumed to trust each other.
- Messages in imported device buffers are not sent.
- A receive thread per link places messages; it is woken per datagram on UDP.
- Sequence numbers on the receiving host are its own ring's.
- rmw_rose_cpp does not use links yet; only the kernel-level test does.

Limits of step 1: the band region still has 256 bands in total
(`ROSE_MAX_NODES`), so `host_nodes` times the number of hosts is at most 256;
sequence numbers are the local ring's, not the sender's.

## Step 3: advertise and request, reference sends, real nodes (implemented)

What the two figures show and step 2 left out.

**Advertise, request, renew.** Nothing is sent for a topic until the other host
asks for it.

1. The sending end looks once a second for topics that have a local publisher
   (all of them with `ROSE_VINE_F_ALL`, or the ones named by `VINE_EXPORT`) and
   advertises each: name, type, layout hash, QoS.
2. The receiving end checks its own subscribers. With one, it registers as the
   topic's publisher here and sends a request (layout hash, depth, host number);
   with none it says so once and sends nothing more.
3. The sending end checks the layout hash and subscribes to the topic in the
   kernel, like a local subscriber.
4. A change is acted on at once: a new local publisher makes the sending end
   advertise immediately, and a new local subscriber makes the receiving end
   tell the other host ("my subscribers changed"), which advertises immediately
   and gets the request back. The sending end is woken by what arrives on its
   socket. The periodic advertisement remains as the fallback, and as what
   renews a request while a subscriber remains.
   A request not renewed for 3.5 s lapses and the sending end unsubscribes; a
   link that fails ends all of its requests.

**Sends by reference.** The sending end hands the network stack the arena pages
themselves (`MSG_SPLICE_PAGES`), not a copy. A sent message stays held, as a
subscriber holds a message it has taken, until the stack will not read its
pages again: on a stream when the other host has acknowledged its last byte, on
datagrams when nothing the socket was given is still with the stack or the
device. `vine_zerocopy=0` goes back to copying.

**Several messages per datagram.** A UDP datagram is filled with whatever is
waiting and fits (1472 bytes); it is sent when nothing more is waiting, never
held back to wait for more.

**A buffer referenced by many messages.** A publisher that keeps its message
object publishes the same data buffer again (a point cloud's vector). Each
message names that slot; the receiving end writes it again in place instead of
treating it as an address in use, which is what readers on the sending host
see too.

**Nodes need no change.** `kernel/rose_vine` holds a host's links
(`rose_vine --listen --peer IP`, `--udp` or `--tcp`); ROS 2 nodes on
`rmw_rose_cpp` publish and subscribe as they do locally.

### Checked on the two real machines, no VM

x86-64 server (44 cores, 6.8.0-90) and Raspberry Pi 4 (aarch64, 6.8.0-1048)
on a direct cable, the same module build loaded on both
(`arena_mb=256 host_nodes=32`, `host_id` 0 and 1). `vine/run_hosts.sh` runs the
first two rows.

| Check | Result |
|---|---|
| Ten link cases, both directions at once (TCP and UDP: 64 B, pointer to a 64 KB slot, 4 KB, 4 MB / 1 MB, subscriber holding 8) | 20 of 20: every message at the sender's address, intact, in order; nothing left held |
| Sequence with `rose_vine` holding the links: no subscriber / late subscriber that leaves / other direction / 20,000 x 64 B burst | no subscriber: advertised, 0 sent. Late subscriber: sending starts within a second and stops after it leaves. Burst over UDP: about three messages per datagram |
| ROS 2 nodes (`np_pub`, `np_sub` on `rmw_rose_cpp`, not rebuilt): Array64 at 1 kHz, Array4k at 500 Hz, Array64k at 100 Hz, Array1m and PointCloud2 1 MB at 20 Hz; both directions; UDP and TCP | 20 of 20 runs. The links carried 5,100 of 5,100 messages each way with no drops; the subscriber (KeepLast 1) saw all of them except 6 to 13 of 3,000 at 1 kHz |

Kernel logs on both machines: no warnings. Regression (`vm/run_vm.sh`): no
failures.

A subscriber started on the Pi while the server publishes at 200 Hz gets its
first message 10 to 14 ms after subscribing (UDP and TCP, two runs each).

Per message at 1 kHz, 64 B and 4 KB, counted on each host as for the other
middlewares (`netpath_bench/anat`, the benchmark's own pacing excluded):

| Side | | Fast DDS UDP | Vine (UDP, TCP) |
|---|---|---|---|
| Publisher | threads woken in the process | 1.6 to 2.2 | 0 |
| | system calls | 6.4 to 12.1 | 2 (two ioctls) |
| | kernel link thread woken | none | 1 |
| Subscriber | threads woken in the process | 2.3 to 2.4 | 2 |
| | system calls | 5.2 to 5.9 | 2.5 to 3 |
| | kernel link thread woken | none | 1 (2 for 4 KB over UDP on the server) |

So the subscriber side wakes more threads in total than Fast DDS: the two in the
process are what local ROSE does today, and the link thread is added to them.
CPU time of the link threads was not measured.

No CDR: over 400 messages the publisher and subscriber made 0 calls to the
type's `cdr_serialize` / `cdr_deserialize` (Fast DDS: 400 to 800). What remains
with the ordinary `publish(msg)` and callback API is one copy on each side
(`build_loanable` into the slot, `copy_loanable` out of it); loaned messages
remove those.

Latency against the other middlewares, same harness and nodes as the page of
earlier measurements (`netpath_bench/twohost/run_all_vine.sh`, results in
`out/vine`): at 16 KB to 4 MB the median is 5 to 30% below Fast DDS, Cyclone DDS
and Zenoh and within about 10% of a bare TCP socket; at 4 KB and below all are
within 0.1 ms of each other, and a 64 B message published on the Pi is slowest
on Vine (0.38 ms against 0.25 to 0.32). Two things this run found:

- **1 MB and larger were not delivered at all with the default module
  parameters.** The sender reuses the address of a freed slot of that size at
  once (`quarantine_mb=1`), the subscriber on the other host still holds the
  previous message until its next take, so every following message is refused
  as an address conflict and the next take never comes. The large sizes were
  measured with `quarantine_mb=32` on both hosts. That is a setting, not a fix.
- The link sent the whole slot of a message, which for a slot from the huge
  zone is rounded up to 2 MB (4.1 MB for a 2 MB message). It now sends the
  message's own slot up to the message's end.

UDP has no retransmission: 4 MB to the Pi arrived 78 to 81% of the time.

### Two hand-offs fewer for a small message

Stage times taken on both hosts (`netpath_bench/vstage`) showed that a
64 B message spent about half of its 0.3 to 0.4 ms waiting for a woken thread
to run: publisher to the link's sending thread, packet to the link's receiving
thread, receiving thread to the subscriber. The first two are now avoided:

- `vine_inline_tx_kb` (default 16): a publish of up to this size sends on the
  link from the publisher's own context when the link is free.
- `vine_inline_rx` (default on): arriving data wakes the topic's subscribers
  from the socket callback, and the first take places it (`rose_vine_pump`) and
  then takes it. Placing it in the callback itself is not possible with the
  module's sleeping locks. The receiving thread still handles what no take picks
  up within a few milliseconds and stream messages that have not arrived whole.

Median latency on the two real machines, both off and both on, one run each
with tracing on (ms): 64 B 0.27 to 0.36 became 0.24 to 0.33; 4 KB 0.33 to 0.44
became 0.26 to 0.40. The sending host's share fell from 80 to 110 us to 53 to
65 us. What is left on the receiving host is mostly the subscriber itself
getting from its wake-up to its take (80 to 100 us), which this does not touch.

Known cost: a large message arriving in datagrams wakes the subscriber once per
datagram.

Found on the way, outside Vine: on the server (rclcpp 28.1.23) a subscriber
with loaned messages enabled (`ROS_DISABLE_LOANED_MESSAGES=0`) and a
`ConstSharedPtr` callback never returns its loans, locally as well; the Pi
(rclcpp 28.1.16) does. Across hosts that shows as address conflicts once the
publisher reuses addresses, so the server's subscribers ran with loans off.

Not done: the sender's sequence number is carried on the wire but the
receiving ring numbers messages itself; speed has not been measured; a topic
keeps its type for as long as the module is loaded.

## Layout

| Path | What |
|---|---|
| `bench/scripts/` | Harness: two network namespaces over veth, perf-based CPU breakdown per message (`run_all.sh`, `run_one.sh`, `classify.py`) |
| `bench/npbench/` | ROS 2 publisher/subscriber used by the harness (ament package) |
| `bench/raw/rawnet.c` | Socket baselines: TCP, UDP in 1400-byte datagrams, UDP with GSO/GRO |
| `tools/layout/` | Dumps message layouts through the introspection typesupport; outputs from x86-64 and aarch64 |
| `baseline/` | Measured results the design refers to |
| `vm/run_vm.sh` | Boots a VM on the host's kernel and runs the kernel-level tests in it |

The harness scripts find their own directory: `bench/` is the root (`NP_ROOT`
overrides it), `bench/scripts/build.sh` builds `npbench` into `bench/ws`, and
results go to `bench/out`. The sections below name further scripts as
`netpath_bench/...`: that is the authors' measurement directory on the test
machines, of which `bench/` is the part kept here; the two-host scripts and
the result files are not in this repository.

## What has been measured

Single run per configuration, two namespaces on one x86 host joined by veth
(MTU 1500), RELIABLE. CPU time is publisher plus subscriber, per 6.2 MB message.
Full data: `baseline/netpath_veth_2026-11-27.json`.

| Configuration | Latency p50 | CPU per message |
|---|---|---|
| TCP, one `writev` (baseline) | 3.2 ms | 5.5 ms |
| UDP with GSO/GRO (baseline) | 3.8 ms | 6.9 ms |
| Zenoh (rmw_zenoh, direct peers) | 9.2 ms | 16.1 ms |
| Fast DDS, TCP (`LARGE_DATA`) | 10.8 ms | 18.6 ms |
| Fast DDS, UDP | 20.6 ms | 27.2 ms |
| Cyclone DDS, UDP | 24.7 ms | 36.1 ms |
| UDP, 1400-byte datagrams (baseline) | 34.2 ms | 55.2 ms |

Three things follow. Per-packet stack traversal is the largest cost (57 % of Fast
DDS UDP), so the path must batch. Once batched, about 60 % of what remains is
copying and allocation, which is what Vine removes. Wire time is untouched
(6.2 MB takes about 50 ms at 1 Gb/s), so the gain shows in CPU time, publish
call time and small messages rather than in large-message latency on slow links.

Layouts: 16 common message types have identical size, alignment and member
offsets on x86-64 and aarch64 (`tools/layout/out_*.txt`), and both hosts run a
48-bit user address space, so a memory image can cross these architectures.

Not yet measured: a real NIC, zero-copy transmit, loss.

## Plan

0. Baselines on a real NIC (UDP GSO/GRO, `MSG_ZEROCOPY`, CPU profile).
1. Mirror Arena at a fixed address, with kernel-level test programs and no ROS
   nodes: layout check, address-conflict handling, receiver-side lifetime.
2. Kernel-to-kernel transfer: static peer, one topic, page-reference transmit,
   copy on receive.
3. Integration with ROSE: kernel subscriber, one dispatcher per topic, publish
   ring on the receiver.
4. Several topics and hosts: fragment reassembly, resource bounds, scheduling.
5. Discovery and failure handling: advertisement, subscribe-request lease, boot
   epoch, graph.
6. Evaluation.

## Decisions taken

- Sender is a kernel subscriber of the ring; existing take, pin, lap and return
  paths are reused.
- One replica per receiving host, owned by that host's kernel.
- Same virtual address on every host (per-host band ranges). The band base
  leaves room for at most 12,288 bands of 4 GiB below the top of user space.
- Generation-encoded addresses reduce address reuse; a receiver-side conflict
  check guarantees correctness and drops the incoming message on conflict.
- A slot is returned when the network stack has dropped its last reference to
  the pages, not when the send call returns.
- Reassembly is keyed by (host, boot epoch, publisher, sequence) with a fragment
  bitmap and a bound on messages in progress.
- The wire header is its own versioned format, not `struct rose_pubentry`.
- Entries carry their origin host; a sender forwards only locally published
  entries.
- Cross-architecture operation (x86-64 and aarch64) is required.

## Open

- Transport details: batch size against the blocking it causes for small
  messages (a 64 KB batch holds a 1 Gb/s link for about 0.5 ms).
- Where receive processing runs (packet context or a worker).
- Host numbering, domain separation, advertisement scope.
- RELIABLE topics, and loss on wireless links.
- Access-driven transfer (fetch payload pages when the subscriber touches them)
  and device-to-device paths across hosts, as candidates for differentiation.

## Development environment

The paper-version `rose_core` is loaded on the x86 measurement host, which also
runs other services. Check in VMs first; for a run on the real machines, swap
the module in and put the paper version back afterwards
(`insmod kernel/rose_core.ko arena_mb=1024 huge_mb=64` from `main`). KVM, QEMU and libvirt are
installed and no virtual machines are defined yet; two VMs are the intended
place for kernel work, with the x86 host and the Raspberry Pi for measurements.

## Prior work to read first

ROS-SF (serialization-free ROS messages across machines), the iceoryx2 tunnel
(same relay structure in user space), Skyway and Naos (serialization-free object
transfer), KECho and TIPC (in-kernel publish/subscribe and messaging), Homa
(kernel message transport), Cornflakes (scatter-gather transmit).

## The last sent message is kept: large messages with the default reuse delay

With the module's default `quarantine_mb=1`, no message of 1 MB or more got
across. The publisher's allocator hands a freed range of that size out again at
once; a subscriber on the other host holds a message until its next take; and
what arrives at an address that is still held is refused. So every message
after the first was refused, and the take that would have let go never came.

The sending end now keeps the message it sent last on each topic, as a reader
that has not returned it, until it has taken the next one (`vine_keep_last`,
on by default). The next one was allocated while the last was still kept, so
two messages in a row never share an address, whatever their size. The cost is
one message of memory per topic on the sending host. A subscriber that is two
or more messages behind can still be refused one message; nothing stalls.

Also: while a message is arriving in pieces, its pieces wake the link's
receive thread, not the readers (they were woken once per packet).

Checked with default `quarantine_mb` on both hosts (x86 server and Raspberry
Pi, real cable, 10 Hz, one run each): Array and PointCloud2 of 1, 2 and 4 MB,
both directions, TCP and UDP links: 24 runs, conflicts 0, delivery 100% on TCP
and on UDP except 4 MB towards the Pi (78% and 91%: no retransmission on UDP).
PointCloud2 4 MB to the Pi over TCP: 39.9 ms median (51.4 ms before the
change to how pieces wake readers). Two VMs: 1 MB x60 and 4 MB x40 all
delivered; regression 50 PASS.

## One publisher, several subscribers on the other host

x86 publishes one topic; 1, 2, 4, 8 subscriber processes on the Pi (real cable,
default module parameters, one run each, 8 s window). Same programs and
procedure as the earlier runs of the other middlewares
(`netpath_bench/twohost/run_all_fan_vine.sh`, results in
`out/fan_vine`). Vine's CPU includes the link's kernel threads.

PointCloud2 1 MB at 10 Hz, 8 subscribers:

| | bytes on the wire per message | delivery (worst subscriber) | latency p50 | Pi CPU per message |
|---|---|---|---|---|
| Fast DDS UDP | - | 0% | - | - |
| Fast DDS TCP | 12.0 MB | 73% | 96-105 ms | 417 ms |
| Cyclone DDS UDP | 1.6 MB | 49% | 26-30 ms | 123 ms |
| Zenoh TCP | 8.9 MB | 100% | 60-78 ms | 297 ms |
| Vine UDP | 1.16 MB | 100% | 18-19 ms | 52 ms |
| Vine TCP | 1.11 MB | 100% | 16-17 ms | 51 ms |

The message crosses the cable once whatever the number of subscribers (1.11 MB
at 1, 2, 4 and 8), and latency goes from 11 ms (one subscriber) to 17 ms
(eight). The Pi's CPU still grows with subscribers (17 -> 51 ms per message):
each subscriber copies the message out on take.

PointCloud2 4 MB, 8 subscribers, TCP link: 100% delivered, 73-76 ms, but the Pi
spends 400 ms of CPU per message (eight 4 MB copies at 10 Hz); at 4
subscribers 48 ms and 105 ms. Array 1 KB at 1000 Hz, 8 subscribers: 0.28-0.51 ms
and 99.1-99.5% delivered, against 0.48-0.59 ms for Cyclone DDS UDP, the best of
the others.

## Several topics, several subscribers each (M:N)

M topics (one publisher process each) on one host, S subscriber processes per
topic on the other, both directions; Array 1 KB at 100 Hz (4x1, 16x1, 4x4, 8x4)
and PointCloud2 1 MB at 10 Hz (4x1, 4x4); real cable, default module
parameters, one run each (`netpath_bench/twohost/run_all_mn.sh`, results
in `out/mn`, Vine after the change below in `out/mn2`).

The first run showed a defect. A receiving link woke its readers directly when
data arrived, and what arrives is not known to be for a topic until it is read:
readers of every topic of the link were woken, 32 wake-ups a message with 8
topics of 4 readers. Towards the Pi, 1 KB went from 0.31 ms (4x1) to 0.86 ms
(16x1) and 1.63 ms (8x4), and the TCP link delivered 85% at 8x4. Now only a
link carrying one topic wakes its readers; with more, the thread reads and
wakes the topic's readers.

After the change, median latency in ms (delivery 100% unless given), with the
best of Fast DDS UDP/TCP, Cyclone DDS UDP and Zenoh TCP that delivered 99%:

| | x86 -> Pi: best other | Vine UDP | Vine TCP | Pi -> x86: best other | Vine UDP | Vine TCP |
|---|---|---|---|---|---|---|
| 1 KB 4x1 | 0.37 | 0.31 | 0.33 | 0.46 | 0.39 | 0.38 |
| 1 KB 16x1 | 0.39 | 0.35 | 0.35 | 0.44 | 0.34 | 0.35 |
| 1 KB 4x4 | 0.72 | 0.41 | 0.50 | 0.50 | 0.35 | 0.38 |
| 1 KB 8x4 | 0.94 | 0.45 | 0.56 | 0.52 | 0.36 | 0.39 |
| 1 MB 4x1 | 31.9 | 24.2 (98%) | 21.4 | 11.0 | 12.1 | 11.1 |
| 1 MB 4x4 | none | 25.1 (98%) | 22.9 | 18.8 | 11.7 | 11.0 |

1 MB 4x4 towards the Pi: no other configuration delivered 99% (Fast DDS UDP
0%, TCP 48%, Cyclone DDS UDP 44%, Zenoh 60%). CPU of the receiving Pi per
message at 1 KB 8x4: 1.4-1.6 ms against 2.8-3.1 ms for the others.

## Four fixes after a code review (2026-12-28)

A review of the link code pointed at six places; all six are in the code as
described. Four are fixed here, each checked in two VMs
(`vine/vm/run_pair.sh`, the `cases/` fragments), then run between the server
and the Pi.

| What was wrong | Fix | Check |
|---|---|---|
| A referenced segment that is the slot an earlier message left (a publisher refilling one buffer) was written in place as fragments arrived. A lost fragment left the earlier message part old, part new until the next whole message | On datagram links such a segment is collected beside the arena and copied in when the message is whole: one more copy of that segment (`vine_stage_shared`: 0 never, 1 datagram links, 2 every link) | `cases/reuse_*.sh`, every 397th fragment dropped: readings left torn 33 -> 0 |
| The inline-send decision looked at the message alone: 256 B with 256 KB behind a pointer left from the publisher's context | It counts the referenced slots too | same case: sent inline 24 of 24 -> 0 |
| A receiving link counted every topic it ever carried, so after a second topic it never woke readers directly again | It counts the topics somebody reads now | `cases/topics_*.sh`: messages placed by their reader after the second topic's reader left, 0 -> 1190 of 1200 |
| A datagram message arriving after a newer one of its topic was registered after it | The link remembers the last sequence registered per topic and drops what is older (`stale` in the closing log line) | no reordering test: only that nothing is dropped wrongly (stale 0 in every run) |

Not fixed, because they are policy and want measuring first: any take places
what a one-topic link has received, whatever topic the take is for
(`rose_vine_pump`, up to 64 messages a link); a link advertises at most 64 topics.

Between the server and the Pi (PointCloud 1 MB and 4 MB, Array 4 MB and 4 KB,
both links, both directions, one run each, `out/vine4` against `out/vine3`):
medians within 0.4 ms below 1 MB and within 4 ms at 4 MB, no kernel warning.
The staging did not run there (staged 0 KB): the benchmark's point cloud does
not arrive as a reused slot, so the reused-buffer path is exercised by
`test_vine` only. UDP delivery of 4 MB towards the Pi was 76 % and 40 % where it
had been 91 % and 78 %: all of it fragments the Pi never read (incomplete), and
it moves that much between single runs.

With a stream link the segment is still written in place while the message
arrives (tens of milliseconds for 4 MB, against the moment the publisher's own
write takes on the sending host); `vine_stage_shared=2` trades a copy for that.
A publisher that refills a buffer while the stack still reads the previous
message's pages (zero-copy send) can also send a mix; nothing here prevents it.

## Large messages on a UDP link: runs of datagrams per send and per read (2026-12-29)

A UDP link sent each datagram with a send call of its own and read each with a read of its own: about 750 trips
through the network stack on either side for 1 MB. Now the fragments of a message of four or more fragments are made
one size (1024 bytes of payload, a size that divides a page) and handed to the stack up to 56 at a time (UDP GSO);
the receiving socket takes runs of datagrams in one read (UDP GRO). The wire format is unchanged and the two ends
need not agree: a run arrives as ordinary datagrams. Module parameters `vine_udp_gso`, `vine_udp_gro` (both on),
`vine_udp_sndbuf_kb` (0 = system default; 4096 made no difference below).

- The bytes of such a message are copied once on the way out; a socket buffer cannot reference that many pieces.
- Smaller fragments: about 3 % more bytes on the wire.
- A device that cannot take such a send (no checksum offload or no scatter-gather) is found out before sending and
  gets one datagram per send as before.

Server (x86) and Raspberry Pi 4 over the direct cable, PointCloud2, 10 Hz, one publisher and one subscriber, single
runs. CPU is per message, the benchmark processes plus the link threads plus interrupt time.

| | | delivered | median ms | p99 ms | publisher host CPU ms | subscriber host CPU ms |
|---|---|---|---|---|---|---|
| x86 to Pi, 1 MB | UDP before | 100 % | 14.4 | 16.5 | 10.9 | 20.4 |
| | UDP now | 100 % | 11.8 | 12.1 | 1.4 | 16.1 |
| | TCP | 100 % | 11.2 | 13.1 | 0.6 | 17.0 |
| x86 to Pi, 4 MB | UDP before | 72 % | 45.4 | 48.2 | 40.6 | 66.0 |
| | UDP now | 100 % | 42.3 | 43.3 | 3.8 | 61.8 |
| | TCP | 100 % | 39.9 | 51.0 | 5.4 | 63.9 |
| Pi to x86, 1 MB | UDP before | 100 % | 12.0 | 22.6 | 16.9 | 7.5 |
| | UDP now | 100 % | 12.0 | 12.4 | 9.8 | 3.6 |
| | TCP | 100 % | 11.8 | 12.9 | 10.4 | 4.0 |
| Pi to x86, 4 MB | UDP before | 100 % | 42.3 | 55.5 | 39.5 | 19.9 |
| | UDP now | 100 % | 42.1 | 44.0 | 12.6 | 11.1 |
| | TCP | 100 % | 40.1 | 41.5 | 15.1 | 13.0 |

Four 1 MB topics at once, x86 to Pi: 86 % delivered before (72 % on the worst topic), 98 % now. Array 64 KB x 4 topics:
unchanged but for the x86 publisher's CPU (0.77 to 0.21 ms). Kernel logs clean on both hosts.

Between VMs the gap to TCP stays (1 MB: 7.8 ms against 1.6 ms): a virtio NIC carries a TCP segment of 64 KB whole and
has no such thing for UDP, so the guest cuts the run into packets itself. That is a property of the virtual link.

Checked with the two-VM cases (their NIC has no checksum offload: the fallback), and with `test_vine` between two
VMs whose NIC has it: 1 MB, 4 MB, 256 B + 64 KB and + 1 MB referenced, 100 000 B: nothing corrupt, nothing lost.

