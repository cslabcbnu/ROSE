/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2026 Heeseung Jo, AngryOvO */
/* rose_vine_wire.h : what two ROSE hosts send each other.
 *
 * The same wire messages travel on every transport. On a stream (TCP) they
 * follow one another; a datagram (UDP) holds one or more whole wire messages.
 * All fields are little-endian and laid out by hand (no padding the compiler
 * could choose), so the format does not depend on who built the module. The
 * message payload itself is the exception by design: it is the sender's
 * memory image, which is why the hosts compare profiles before anything else.
 *
 *   [ rose_vine_whdr ][ type header, hdr_len bytes ][ body, body_len bytes ]
 */
#ifndef ROSE_VINE_WIRE_H
#define ROSE_VINE_WIRE_H

#include <linux/types.h>

#define ROSE_VINE_WIRE_MAGIC    0x314e5652u   /* "RVN1" */
#define ROSE_VINE_WIRE_VERSION  2

enum {
	ROSE_VINE_W_HELLO = 1,   /* type header: struct rose_vine_profile */
	ROSE_VINE_W_TOPIC = 2,   /* type header: struct rose_vine_wtopic */
	ROSE_VINE_W_DATA  = 3,   /* type header: struct rose_vine_wdata + segment table; body: payload bytes */
	ROSE_VINE_W_REQUEST = 4, /* type header: struct rose_vine_wreq; travels against the data */
	ROSE_VINE_W_CHANGED = 5, /* type header: one reserved __le32; against the data: "my subscribers changed, advertise now" */
};

struct rose_vine_whdr {
	__le32 magic;
	__u8   version;
	__u8   type;
	__le16 hdr_len;     /* of the type header that follows */
	__le32 body_len;    /* of the body after it */
	__le32 boot;        /* sender's boot epoch: a restart of the other host is a new peer */
};                          /* 16 bytes */

/* The advertisement: "I have a publisher on this topic; my number for it is
 * topic_ref." Nothing is sent for the topic until the other host asks for it.
 * Repeated periodically: it is how a host that started late, or lost the first
 * one, learns the topic, and each repeat is the occasion for the other host to
 * renew its request. */
struct rose_vine_wtopic {
	__le32 topic_ref;
	__le32 qos_history;
	__le32 qos_depth;
	__le32 qos_reliability;
	__le32 qos_durability;
	__le32 _pad;
	__le64 layout_hash;
	char   name[128];
	char   type_name[128];
};                          /* 288 bytes */

/* The request, from the host with subscribers to the host that advertised:
 * "send me topic_ref" (want 1) or "stop" (want 0). It carries the layout the
 * subscribers expect, so the sending host checks it before a byte is sent. A
 * request lasts a few seconds and is renewed at every advertisement: a host
 * that goes away without saying so stops being sent to. */
struct rose_vine_wreq {
	__le32 topic_ref;
	__le32 want;
	__le32 depth;       /* the requesting host's ring depth for the topic */
	__le32 host_id;
	__le64 layout_hash;
};                          /* 24 bytes */

/* One message, or one fragment of one. A message is its master segment plus
 * the segments it points into; each has the band-relative address it had on
 * the sender and its size. The body is payload bytes starting at byte seg_off
 * of segment seg_idx and, if longer than what is left of that segment,
 * continuing at the start of the next. A stream sends a message as one wire
 * message (frag_cnt 1, the body is every segment in order); a datagram
 * transport sends frag_cnt of them, each within one segment, in any order. */
struct rose_vine_wdata {
	__le32 topic_ref;
	__le32 node_id;     /* the band the message lives in on the sender */
	__le32 msg_seq;     /* its sequence number in the sender's ring */
	__le16 seg_count;
	__le16 seg_idx;
	__le64 msg_size;
	__le32 frag_idx;
	__le32 frag_cnt;
	__le64 seg_off;
	/* then seg_count × struct rose_vine_wseg */
};                          /* 40 bytes */

struct rose_vine_wseg {
	__le64 virt_off;
	__le64 size;
};                          /* 16 bytes */

#endif
