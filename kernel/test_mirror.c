// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* ROSE Vine, step 1: mirror arenas, without a network and without ROS.
 *
 * One process plays three parts through three fds: the receive path (creates
 * the mirror of a remote band and places messages in it with MIRROR_PUT), and
 * two local subscribers. What is checked:
 *   - a message is readable at the address it had on the sender, pointers
 *     inside it included, with no rewriting;
 *   - the receiver owns the copy's lifetime: pages come back when the last
 *     local reader returns the message, when it laps, when the reader dies,
 *     and at once when nobody subscribes;
 *   - an incoming message whose address a local reader still holds is dropped
 *     (EADDRINUSE), never placed over the bytes being read;
 *   - the mirror outlives the fd that created it for as long as a reader
 *     holds one of its messages.
 *
 * Needs the module loaded with room for another host's bands, e.g.
 *   insmod rose_core.ko host_nodes=32
 * Build with `make tests`, run with sudo.
 *
 *   test_mirror                      the "remote" host is made up: this host's profile under another host number
 *   test_mirror --dump FILE          write this host's profile to FILE and stop
 *   test_mirror --remote FILE        mirror a band of the host whose profile is in FILE (written by --dump there)
 *
 * The last two are how two real machines are checked against each other
 * before there is a network path: each mirrors the other from its profile. */
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include "rose_ioctl.h"

static int fails;
#define CHECK(cond, msg) do { if (cond) printf("  [PASS] %s\n", msg); \
	else { printf("  [FAIL] %s (errno=%d %s)\n", msg, errno, strerror(errno)); fails++; } } while (0)

static unsigned long param(const char *name)
{
	char path[128];
	unsigned long v = 0;
	FILE *f;

	snprintf(path, sizeof(path), "/sys/module/rose_core/parameters/%s", name);
	f = fopen(path, "r");
	if (f) { if (fscanf(f, "%lu", &v) != 1) v = 0; fclose(f); }
	return v;
}

static void show(const char *who, const struct rose_vine_profile *p)
{
	printf("  %s: host %u of %u-band hosts, %u-bit, %s-endian, page %u, abi %08x, arena %llu MB, payload at +%llu (%llu bytes)\n",
	       who, p->host_id, p->host_nodes, p->word_bits,
	       p->byte_order == ROSE_VINE_BYTE_ORDER ? "same" : "other", p->page_size, p->abi,
	       (unsigned long long)(p->arena_bytes >> 20), (unsigned long long)p->payload_off,
	       (unsigned long long)p->payload_size);
}

static void fill(uint8_t *b, size_t n, uint8_t seed)
{
	size_t i;

	for (i = 0; i < n; i++)
		b[i] = (uint8_t)(seed + i * 7);
}

static int put1(int fd, uint32_t node, uint32_t topic, uint64_t off, const void *data, uint64_t size)
{
	struct rose_mirror_put m;

	memset(&m, 0, sizeof(m));
	m.node_id = node; m.topic_id = topic; m.seg_count = 1; m.msg_size = size;
	m.seg[0].virt_off = off; m.seg[0].size = size; m.seg[0].data = (uintptr_t)data;
	return ioctl(fd, ROSE_MIRROR_PUT, &m);
}

static int take(int fd, uint32_t topic, uint32_t sub, struct rose_p2_take *tk)
{
	memset(tk, 0, sizeof(*tk));
	tk->topic_id = topic; tk->sub_id = sub;
	if (ioctl(fd, ROSE_TAKE_P2, tk))
		return -1;
	return tk->taken ? 1 : 0;
}

static int give_back(int fd, const struct rose_p2_take *tk)
{
	struct rose_p2_return rt = { tk->src_node_id, tk->slot_id };

	return ioctl(fd, ROSE_RETURN_SLOT_P2, &rt);
}

int main(int argc, char **argv)
{
	const long PG = getpagesize();
	unsigned long host_id = param("host_id"), host_nodes = param("host_nodes");
	unsigned long local_lo = host_id * host_nodes, local_hi = local_lo + host_nodes;
	int fm, fs, fs2, real_remote = 0;
	struct rose_vine_profile lp, rp;
	struct rose_mirror_create mc, bad;
	struct rose_node_info ni, ni2;
	struct rose_topic_info si, si2, nt;
	struct rose_p2_map_node mn;
	struct rose_p2_take tk, tk2;
	struct rose_p2_alloc al;
	uint32_t MID;
	uint64_t base, P;       /* band base, payload offset */
	static uint8_t buf[5000], buf2[5000], big[10000];
	unsigned long c0;
	int i, r;

	fm = open("/dev/rose", O_RDWR); fs = open("/dev/rose", O_RDWR); fs2 = open("/dev/rose", O_RDWR);
	if (fm < 0 || fs < 0 || fs2 < 0) { perror("open /dev/rose"); return 1; }
	if (ioctl(fm, ROSE_VINE_PROFILE, &lp)) { perror("VINE_PROFILE"); return 1; }

	if (argc == 3 && !strcmp(argv[1], "--dump")) {
		FILE *o = fopen(argv[2], "wb");

		if (!o || fwrite(&lp, sizeof(lp), 1, o) != 1) { perror(argv[2]); return 1; }
		fclose(o);
		show("this host", &lp);
		return 0;
	}
	if (host_nodes >= ROSE_MAX_NODES) {
		printf("  [SKIP] this host owns every band (host_nodes=%lu); load with e.g. host_nodes=32\n", host_nodes);
		printf("summary: fail=0 (skipped)\n");
		return 0;
	}
	if (argc == 3 && !strcmp(argv[1], "--remote")) {
		FILE *in = fopen(argv[2], "rb");

		/* the bytes of the other machine's struct, as it wrote them: reading
		 * them into ours is itself part of what is being checked */
		if (!in || fread(&rp, sizeof(rp), 1, in) != 1) { perror(argv[2]); return 1; }
		fclose(in);
		real_remote = 1;
	} else {
		rp = lp;                                   /* a made-up neighbour: the next host over */
		rp.host_id = (uint32_t)((host_id + 1) % (ROSE_MAX_NODES / host_nodes));
	}
	show("this host  ", &lp);
	show(real_remote ? "remote host" : "made-up remote", &rp);
	/* node 8 of the remote host */
	MID = (uint32_t)(rp.host_id * host_nodes + 8);
	base = ROSE_NODE_BASE_VADDR(MID);

	printf("mirror of band %u (host %lu) on host %lu, which owns [%lu, %lu)\n",
	       MID, MID / host_nodes, host_id, local_lo, local_hi);

	/* ── creating the mirror ── */
	CHECK(lp.version == ROSE_VINE_PROFILE_VERSION && lp.byte_order == ROSE_VINE_BYTE_ORDER && lp.word_bits == 64 &&
	      lp.page_size == (uint32_t)PG && lp.host_id == host_id && lp.host_nodes == host_nodes &&
	      lp.payload_off > 0 && (lp.payload_off % PG) == 0 && lp.payload_off + lp.payload_size == lp.arena_bytes,
	      "this host reports its profile");
	if (real_remote)
		CHECK(rp.host_id != lp.host_id, "the two hosts have different host numbers");
	memset(&mc, 0, sizeof(mc)); mc.node_id = MID; mc.remote = rp; strcpy(mc.name, "mirror_test");
	CHECK(ioctl(fm, ROSE_MIRROR_CREATE, &mc) == 0,
	      real_remote ? "the remote host's profile is accepted: its band is mirrored here" : "mirror created for a remote band");
	P = rp.payload_off;     /* offsets below are the sender's, taken from the sender's profile */
	bad = mc;
	CHECK(ioctl(fm, ROSE_MIRROR_CREATE, &bad) == -1 && errno == EEXIST, "a band has one mirror: second create is EEXIST");
	bad = mc; bad.node_id = (uint32_t)local_lo;
	CHECK(ioctl(fm, ROSE_MIRROR_CREATE, &bad) == -1 && errno == EINVAL, "this host's own band cannot be mirrored");
	/* each of these describes a host whose memory image would not mean the same here */
#define REFUSED(change, what) do { bad = mc; bad.node_id = MID + 1; change; \
	CHECK(ioctl(fm, ROSE_MIRROR_CREATE, &bad) == -1 && errno == EPROTO, what); } while (0)
	REFUSED(bad.remote.arena_bytes += 1 << 20, "refused: another arena size");
	REFUSED(bad.remote.payload_off += PG, "refused: the payload area starts elsewhere");
	REFUSED(bad.remote.page_size = 16384, "refused: another page size");
	REFUSED(bad.remote.byte_order = __builtin_bswap32(ROSE_VINE_BYTE_ORDER), "refused: the other byte order");
	REFUSED(bad.remote.word_bits = 32, "refused: a 32-bit host");
	REFUSED(bad.remote.host_nodes = host_nodes * 2, "refused: bands divided differently");
	REFUSED(bad.remote.abi ^= 1, "refused: another ROSE interface version");
	REFUSED(bad.remote.version += 1, "refused: another profile version");
#undef REFUSED
	bad = mc; bad.node_id = MID + 1; bad.remote.host_id = (uint32_t)host_id;
	CHECK(ioctl(fm, ROSE_MIRROR_CREATE, &bad) == -1 && errno == EINVAL, "a profile with this host's own number is not a remote");
	bad = mc; bad.node_id = (uint32_t)((MID + host_nodes) % ROSE_MAX_NODES);
	if (!(bad.node_id >= local_lo && bad.node_id < local_hi))
		CHECK(ioctl(fm, ROSE_MIRROR_CREATE, &bad) == -1 && errno == EINVAL, "a band has to belong to the host the profile describes");
	memset(&al, 0, sizeof(al)); al.node_id = MID; al.size = 4096;
	CHECK(ioctl(fm, ROSE_ALLOC_SLOT_P2, &al) == -1 && errno == EPERM, "the local allocator does not run in a mirror");

	/* ── a local subscriber ── */
	memset(&ni, 0, sizeof(ni)); strcpy(ni.name, "mirror_sub");
	if (ioctl(fs, ROSE_CREATE_NODE, &ni)) { perror("CREATE_NODE"); return 1; }
	CHECK(ni.node_id >= (int)local_lo && ni.node_id < (int)local_hi, "local nodes get ids from this host's range");
	memset(&si, 0, sizeof(si));
	strcpy(si.topic_name, "/mirror_test"); si.node_id = ni.node_id; si.eventfd = -1;
	si.qos.history = ROSE_HISTORY_KEEP_LAST; si.qos.depth = 4;
	if (ioctl(fs, ROSE_SUBSCRIBE, &si)) { perror("SUBSCRIBE"); return 1; }

	/* the subscriber maps the remote band where the sender had it */
	memset(&mn, 0, sizeof(mn)); mn.node_id = MID;
	if (ioctl(fs, ROSE_MAP_NODE, &mn)) { perror("MAP_NODE"); return 1; }
	CHECK(mn.vaddr == base, "MAP_NODE places the mirror at the sender's band address");
	if (mmap((void *)(uintptr_t)mn.vaddr, mn.size, PROT_READ, MAP_SHARED | MAP_FIXED_NOREPLACE,
		 fs, (off_t)MID * PG) == MAP_FAILED) { perror("mmap"); return 1; }

	/* ── one message, read in place ── */
	fill(buf, sizeof(buf), 11);
	CHECK(put1(fm, MID, si.topic_id, P + 3 * PG, buf, sizeof(buf)) == 0, "message placed at the sender's address");
	r = take(fs, si.topic_id, si.sub_id, &tk);
	CHECK(r == 1 && tk.src_node_id == MID, "subscriber takes it from the mirror node");
	CHECK(r == 1 && tk.vaddr == base + P + 3 * PG, "the address handed to the reader is the sender's");
	CHECK(r == 1 && tk.msg_size == sizeof(buf), "size preserved");
	CHECK(r == 1 && memcmp((void *)(uintptr_t)tk.vaddr, buf, sizeof(buf)) == 0, "bytes read through that address match");
	CHECK(r == 1 && ((uint8_t *)(uintptr_t)tk.vaddr)[sizeof(buf)] == 0, "the rest of the last page is zero");

	/* ── address conflict: the sender reuses the address while the reader holds it ── */
	c0 = param("mirror_conflict_total");
	fill(buf2, sizeof(buf2), 99);
	CHECK(put1(fm, MID, si.topic_id, P + 3 * PG, buf2, sizeof(buf2)) == -1 && errno == EADDRINUSE,
	      "a message for an address still being read is dropped (EADDRINUSE)");
	CHECK(param("mirror_conflict_total") == c0 + 1, "and counted in mirror_conflict_total");
	CHECK(memcmp((void *)(uintptr_t)tk.vaddr, buf, sizeof(buf)) == 0, "the reader's bytes are untouched");
	CHECK(put1(fm, MID, si.topic_id, P + 4 * PG, buf2, sizeof(buf2)) == -1 && errno == EADDRINUSE,
	      "a partial overlap is a conflict too");
	CHECK(give_back(fs, &tk) == 0, "reader returns the message");
	CHECK(put1(fm, MID, si.topic_id, P + 3 * PG, buf2, sizeof(buf2)) == 0, "the address is reusable as soon as it is returned (no quarantine in a mirror)");
	r = take(fs, si.topic_id, si.sub_id, &tk);
	CHECK(r == 1 && memcmp((void *)(uintptr_t)tk.vaddr, buf2, sizeof(buf2)) == 0, "and now holds the new message");
	give_back(fs, &tk);

	/* ── pointers: a message that points into another slot ── */
	{
		struct { uint64_t ptr, len, magic; } hdr;
		struct rose_mirror_put m;
		uint64_t offA = P + 10 * PG, offB = P + 20 * PG;

		fill(big, sizeof(big), 5);
		hdr.ptr = base + offB; hdr.len = sizeof(big); hdr.magic = 0x524f5345u;   /* what a vector's data pointer looks like */
		memset(&m, 0, sizeof(m));
		m.node_id = MID; m.topic_id = si.topic_id; m.seg_count = 2; m.msg_size = sizeof(hdr);
		m.seg[0].virt_off = offA; m.seg[0].size = sizeof(hdr); m.seg[0].data = (uintptr_t)&hdr;
		m.seg[1].virt_off = offB; m.seg[1].size = sizeof(big); m.seg[1].data = (uintptr_t)big;
		CHECK(ioctl(fm, ROSE_MIRROR_PUT, &m) == 0, "message with a referenced slot placed");
		r = take(fs, si.topic_id, si.sub_id, &tk);
		if (r == 1) {
			const uint64_t *h = (const uint64_t *)(uintptr_t)tk.vaddr;

			CHECK(h[0] == base + offB && h[2] == 0x524f5345u, "the pointer inside the message arrived unmodified");
			CHECK(memcmp((void *)(uintptr_t)h[0], big, sizeof(big)) == 0, "and following it reaches the referenced data");
		} else {
			CHECK(0, "take of the two-slot message");
		}
		m.seg[0].data = (uintptr_t)&hdr; m.seg[1].data = (uintptr_t)big;
		CHECK(ioctl(fm, ROSE_MIRROR_PUT, &m) == -1 && errno == EADDRINUSE, "both slots are held while the reader has the message");
		give_back(fs, &tk);
		CHECK(ioctl(fm, ROSE_MIRROR_PUT, &m) == 0, "both come back with one return");
		if (take(fs, si.topic_id, si.sub_id, &tk) == 1) give_back(fs, &tk);

		m.seg[1].virt_off = offA;       /* the two segments on top of each other */
		CHECK(ioctl(fm, ROSE_MIRROR_PUT, &m) == -1 && errno == EINVAL, "overlapping segments in one message are refused");
		m.seg[1].virt_off = offB + 1;
		CHECK(ioctl(fm, ROSE_MIRROR_PUT, &m) == -1 && errno == EINVAL, "an unaligned address is refused");
	}

	/* ── nobody subscribes: nothing is kept ── */
	memset(&nt, 0, sizeof(nt));
	strcpy(nt.topic_name, "/mirror_test_nosub"); nt.node_id = (int)MID; nt.eventfd = -1;
	nt.qos.history = ROSE_HISTORY_KEEP_LAST; nt.qos.depth = 4;
	CHECK(ioctl(fm, ROSE_CREATE_TOPIC, &nt) == 0, "the mirror's owner can stand in as the topic's publisher");
	r = put1(fm, MID, nt.topic_id, P + 30 * PG, buf, sizeof(buf));
	r |= put1(fm, MID, nt.topic_id, P + 30 * PG, buf2, sizeof(buf2));
	r |= put1(fm, MID, nt.topic_id, P + 30 * PG, buf, sizeof(buf));
	CHECK(r == 0, "with no subscriber a message is freed at once: the same address three times in a row");

	/* ── lapped: the ring is the only thing keeping an untaken message ── */
	{
		static uint8_t m6[7][64];
		int ok = 1, got = 0;

		for (i = 0; i < 6; i++) {
			fill(m6[i], 64, (uint8_t)(100 + i));
			ok &= put1(fm, MID, si.topic_id, P + (40 + i) * PG, m6[i], 64) == 0;
		}
		CHECK(ok, "six messages into a depth-4 ring, none taken");
		fill(m6[6], 64, 106);
		CHECK(put1(fm, MID, si.topic_id, P + 40 * PG, m6[6], 64) == 0, "the oldest was lapped, so its address is free again");
		CHECK(put1(fm, MID, si.topic_id, P + 43 * PG, m6[6], 64) == -1 && errno == EADDRINUSE, "one still in the ring is not");
		/* ring now holds messages 3, 4, 5 and the one re-placed at slot 40 */
		while (take(fs, si.topic_id, si.sub_id, &tk) == 1) {
			int want = got < 3 ? got + 3 : 6;
			uint64_t at = got < 3 ? P + (43 + got) * PG : P + 40 * PG;

			if (tk.vaddr != base + at || memcmp((void *)(uintptr_t)tk.vaddr, m6[want], 64)) ok = 0;
			give_back(fs, &tk);
			got++;
		}
		CHECK(got == 4 && ok, "the four newest arrive in order, each at its own address");
	}

	/* ── a reader dies holding a message ── */
	memset(&ni2, 0, sizeof(ni2)); strcpy(ni2.name, "mirror_sub2");
	if (ioctl(fs2, ROSE_CREATE_NODE, &ni2)) { perror("CREATE_NODE 2"); return 1; }
	si2 = si; si2.node_id = ni2.node_id;
	if (ioctl(fs2, ROSE_SUBSCRIBE, &si2)) { perror("SUBSCRIBE 2"); return 1; }
	CHECK(put1(fm, MID, si.topic_id, P + 50 * PG, buf, sizeof(buf)) == 0, "message for two subscribers");
	r = take(fs, si.topic_id, si.sub_id, &tk); if (r == 1) give_back(fs, &tk);
	r = take(fs2, si2.topic_id, si2.sub_id, &tk2);
	CHECK(r == 1, "second subscriber takes and keeps it");
	CHECK(put1(fm, MID, si.topic_id, P + 50 * PG, buf2, sizeof(buf2)) == -1 && errno == EADDRINUSE, "held by the second subscriber: conflict");
	close(fs2);
	CHECK(put1(fm, MID, si.topic_id, P + 50 * PG, buf2, sizeof(buf2)) == 0, "the subscriber's exit released it");
	if (take(fs, si.topic_id, si.sub_id, &tk) == 1) give_back(fs, &tk);

	/* ── the receive path goes away while a reader holds a message ── */
	fill(buf, sizeof(buf), 77);
	CHECK(put1(fm, MID, si.topic_id, P + 60 * PG, buf, sizeof(buf)) == 0, "one more message");
	r = take(fs, si.topic_id, si.sub_id, &tk);
	close(fm);
	CHECK(r == 1 && memcmp((void *)(uintptr_t)tk.vaddr, buf, sizeof(buf)) == 0, "the mirror's owner is gone; the held message is still readable");
	give_back(fs, &tk);
	fm = open("/dev/rose", O_RDWR);
	r = -1;
	for (i = 0; i < 100 && r; i++) {        /* the teardown runs from a work item */
		memset(&mc, 0, sizeof(mc)); mc.node_id = MID; mc.remote = rp;
		r = ioctl(fm, ROSE_MIRROR_CREATE, &mc);
		if (r) usleep(10000);
	}
	CHECK(r == 0, "after the last return the band can be mirrored again");

	printf("  (mirror_put_total %lu, mirror_conflict_total %lu)\n", param("mirror_put_total"), param("mirror_conflict_total"));
	close(fm); close(fs);
	printf("summary: fail=%d\n", fails);
	return fails ? 1 : 0;
}
