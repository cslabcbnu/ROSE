# ROSE Vine changelog

ROSE Vine is the path between hosts, developed on the branch `rose-vine` on top of ROSE v1.4.1.
Versions are tags `vine-0.N` on that branch. Nothing here has been released or used in a paper;
measurements are single runs unless a section of `README.md` says otherwise.

## vine-0.6 (2026-12-29) - large messages on a UDP link in runs of datagrams
- A UDP link sent and read one datagram per call: about 750 trips through the network stack on each side for
  1 MB. Fragments of a message of four or more are now one size and go up to 56 per send call (UDP GSO); the
  receiving socket takes runs in one read (UDP GRO). Wire format unchanged. `vine_udp_gso`, `vine_udp_gro`,
  `vine_udp_sndbuf_kb`.
- x86 to Raspberry Pi, 4 MB: 72 % to 100 % delivered, publisher CPU 40.6 to 3.8 ms per message. On the real
  link UDP is now within 1-2 ms of TCP.
- First measurements with more than two hosts: twelve VMs, one publishing host and 1 to 11 subscribing hosts.
  Per-host cost is lower than the other middlewares' at every count, but the gap does not widen with the
  number of hosts: a link sends to each host in turn.

## vine-0.5 (2026-12-28) - fixes after a code review; licence lines; no machine paths
- A referenced buffer that a publisher reuses is no longer left half-written when a message over UDP is given
  up: such segments are put together aside and copied in when whole (`vine_stage_shared`).
- The decision to send from the publisher's context counts the referenced slots, not the message body alone.
- A link goes back to waking readers directly when it is down to one topic with a reader.
- A UDP message older than the last one registered for its topic is dropped.
- Vine files carry licence lines (kernel GPL-2.0, tools and scripts PolyForm Noncommercial); tracked scripts
  hold no machine-specific paths; compiled programs are no longer tracked.
- Figures of the measurements (`vine/figures`).

## vine-0.4 (2026-12-28) - the short path for small messages; several subscribers and topics
- A message of up to 16 KB is sent from the publisher's context, and arriving data is placed by the first take:
  two thread hand-offs fewer per message (`vine_inline_tx_kb`, `vine_inline_rx`).
- A sending link keeps each topic's last sent message, so its addresses are not reused while a reader on the
  other host still holds it (`vine_keep_last`). Before this no message of 1 MB or more was delivered with the
  default reuse delay.
- With several topics on a link only the readers of the arriving message's topic are woken.
- Measured between the x86 server and the Raspberry Pi: one to eight subscribers on the other host, and
  several topics with several subscribers each.

## vine-0.3 (2026-12-24) - topics found at run time; ROS 2 nodes over a link
- A topic is sent only after the other host asks for it: sending ends advertise topics that have a publisher,
  receiving ends request those they have subscribers for; requests lapse unless renewed. A new publisher or
  subscriber is advertised or requested at once.
- Sends hand the arena's pages to the network stack instead of copying (`vine_zerocopy`).
- A UDP datagram carries as many waiting small messages as fit.
- `rose_vine`: the tool that holds a host's links, so unmodified ROS 2 nodes on `rmw_rose_cpp` talk across hosts.
- First runs on the two real machines, and the comparison with Fast DDS, Cyclone DDS and Zenoh.

## vine-0.2 (2026-12-23) - links between hosts over TCP and UDP
- Host profiles (byte order, word size, page size, layout rules): two hosts exchange messages only if their
  profiles match. The x86 server and the 64-bit ARM Raspberry Pi do.
- A link carries topics one way between two hosts. The sending end is a kernel thread that reads the topics'
  rings as a subscriber; the receiving end places each message in the mirror of the band it came from.
  TCP sends a message whole; UDP sends frame-sized fragments and retransmits nothing.
- Fixed-width little-endian wire format (`rose_vine_wire.h`).

## vine-0.1 (2026-12-04) - mirror arenas
- A mirror arena is the local copy of a band owned by a node on another host, at the same virtual address,
  so a message with internal pointers is valid on the receiving host without serialization.
- `host_id` / `host_nodes` divide the band region between hosts.
- A message is placed at the sender's addresses, registered in a local ring and released to local subscribers
  through the ordinary take path. A page a local reader still holds is a conflict: the message is dropped.

## Not done yet
- Links to several hosts are served in turn (planned: in parallel on TCP links, one multicast send on UDP links).
- Hosts are named by address by hand; no discovery of hosts; one sending host per listening port.
- The ROS graph (node and topic lists) is not carried between hosts; `rmw_rose_cpp` still leans on Fast DDS for it.
- 64 topics per link. A take on any topic may do a one-topic link's receive work.
- Reliable delivery exists only as TCP; a UDP message with a lost fragment is lost whole.
