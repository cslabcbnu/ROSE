// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* rose_vine_tool.c : bring up this host's Vine links and keep them up.
 *
 *   rose_vine [--udp|--tcp] [--port N] [--listen] [--join GROUP] [--if ADDR]
 *             [--peer IP[:PORT]]... [--topic NAME]... [--every S]
 *
 * --listen     receive from other hosts on the port (one sending host)
 * --peer       send to that host: advertise every topic that has a publisher
 *              here, or only the --topic ones if any are given
 *
 * Group links (UDP): one send reaches every host that asked.
 * --peer GROUP send to a multicast group (239.x.x.x) instead of one host
 * --join GROUP with --listen: receive what the sending host sends to the group
 * --if ADDR    this host's address on the network the group is on; without
 *              it the routing table chooses the interface
 *
 * Programs on this host need nothing: a publisher's topic is advertised, and
 * sent to a host once a program there subscribes to it. The links live as long
 * as this process; it prints their state every S seconds (default 5, 0 = only
 * at exit, and on SIGUSR1) and ends on SIGINT or SIGTERM.
 *
 * Two hosts, both directions:
 *   A$ rose_vine --listen --peer B          B$ rose_vine --listen --peer A
 * One host to many, its messages sent once:
 *   A$ rose_vine --peer 239.77.1.1 --if A   B,C,..$ rose_vine --listen --join 239.77.1.1 --if <own address> */
#include <arpa/inet.h>
#include <fcntl.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include "rose_ioctl.h"

#define MAX_LINKS 16

static volatile sig_atomic_t g_stop, g_show;
static void on_sig(int s) { if (s == SIGUSR1) g_show = 1; else g_stop = 1; }

static void show(int fd, const char *what)
{
	static const char *stn[] = { "idle", "up", "refused" };
	struct rose_vine_status s;

	if (ioctl(fd, ROSE_VINE_STATUS, &s))
		return;
	if (s.role == 1)
		printf("  to %-21s %-7s host %u  advertised %u, asked for %u | sent %llu msgs, %llu bytes, in %llu sends (%llu pieces), skipped %llu, held %u\n",
		       what, s.state < 3 ? stn[s.state] : "?", s.peer.host_id, s.exports, s.requested,
		       (unsigned long long)s.tx_msgs, (unsigned long long)s.tx_bytes,
		       (unsigned long long)s.tx_sends, (unsigned long long)s.tx_records,
		       (unsigned long long)s.tx_skipped, s.held);
	else
		printf("  from %-19s %-7s host %u  asked for %u | received %llu msgs, %llu bytes | dropped: conflict %llu, incomplete %llu, refused %llu, bad %llu\n",
		       what, s.state < 3 ? stn[s.state] : "?", s.peer.host_id, s.requested,
		       (unsigned long long)s.rx_msgs, (unsigned long long)s.rx_bytes,
		       (unsigned long long)s.rx_conflict, (unsigned long long)s.rx_incomplete,
		       (unsigned long long)s.rx_refused, (unsigned long long)s.rx_bad);
}

int main(int argc, char **argv)
{
	const char *peers[MAX_LINKS], *topics[32], *join = NULL, *ifa = NULL;
	uint32_t local = 0;
	char label[MAX_LINKS][64];
	int fds[MAX_LINKS], n = 0, np = 0, nt = 0, listen_on = 0, port = 7400, every = 5, i, k;
	uint32_t proto = ROSE_VINE_UDP;
	struct rose_vine_endpoint ep;

	for (i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "--udp")) proto = ROSE_VINE_UDP;
		else if (!strcmp(argv[i], "--tcp")) proto = ROSE_VINE_TCP;
		else if (!strcmp(argv[i], "--listen")) listen_on = 1;
		else if (!strcmp(argv[i], "--port") && i + 1 < argc) port = atoi(argv[++i]);
		else if (!strcmp(argv[i], "--every") && i + 1 < argc) every = atoi(argv[++i]);
		else if (!strcmp(argv[i], "--join") && i + 1 < argc) join = argv[++i];
		else if (!strcmp(argv[i], "--if") && i + 1 < argc) ifa = argv[++i];
		else if (!strcmp(argv[i], "--peer") && i + 1 < argc && np < MAX_LINKS - 1) peers[np++] = argv[++i];
		else if (!strcmp(argv[i], "--topic") && i + 1 < argc && nt < 32) topics[nt++] = argv[++i];
		else {
			fprintf(stderr, "usage: %s [--udp|--tcp] [--port N] [--listen] [--join GROUP] [--if ADDR] [--peer IP[:PORT]]... [--topic NAME]... [--every S]\n", argv[0]);
			return 2;
		}
	}
	if (!listen_on && !np) { fprintf(stderr, "nothing to do: give --listen and/or --peer\n"); return 2; }
	if (ifa && inet_pton(AF_INET, ifa, &local) != 1) { fprintf(stderr, "bad address %s\n", ifa); return 2; }
	if (join && (!listen_on || proto != ROSE_VINE_UDP)) { fprintf(stderr, "--join goes with --listen, over udp\n"); return 2; }
	setvbuf(stdout, NULL, _IOLBF, 0);
	signal(SIGINT, on_sig); signal(SIGTERM, on_sig); signal(SIGUSR1, on_sig);

	if (listen_on) {
		memset(&ep, 0, sizeof(ep)); ep.proto = proto; ep.port = (uint16_t)port;
		if (join) {
			if (inet_pton(AF_INET, join, &ep.addr) != 1 || (ntohl(ep.addr) >> 28) != 14) { fprintf(stderr, "not a group address: %s\n", join); return 2; }
			ep.local = local;
		}
		fds[n] = open("/dev/rose", O_RDWR);
		if (fds[n] < 0 || ioctl(fds[n], ROSE_VINE_LISTEN, &ep)) { perror("listen"); return 1; }
		if (join) snprintf(label[n], sizeof(label[n]), "(group %.40s:%d)", join, port);
		else snprintf(label[n], sizeof(label[n]), "(port %d)", port);
		n++;
	}
	for (i = 0; i < np; i++) {
		char ip[64];
		const char *c = strchr(peers[i], ':');
		int pport = c ? atoi(c + 1) : port;

		snprintf(ip, sizeof(ip), "%.*s", c ? (int)(c - peers[i]) : 63, peers[i]);
		memset(&ep, 0, sizeof(ep)); ep.proto = proto; ep.port = (uint16_t)pport;
		ep.flags = nt ? 0 : ROSE_VINE_F_ALL;
		if (inet_pton(AF_INET, ip, &ep.addr) != 1) { fprintf(stderr, "bad address %s\n", peers[i]); return 2; }
		if ((ntohl(ep.addr) >> 28) == 14) {
			if (proto != ROSE_VINE_UDP) { fprintf(stderr, "a group (%s) is for udp\n", ip); return 2; }
			ep.local = local;
		}
		fds[n] = open("/dev/rose", O_RDWR);
		if (fds[n] < 0 || ioctl(fds[n], ROSE_VINE_CONNECT, &ep)) { perror("connect"); return 1; }
		for (k = 0; k < nt; k++) {
			struct rose_vine_export ex;

			memset(&ex, 0, sizeof(ex));
			snprintf(ex.topic_name, sizeof(ex.topic_name), "%s", topics[k]);
			if (ioctl(fds[n], ROSE_VINE_EXPORT, &ex)) { perror("export"); return 1; }
		}
		snprintf(label[n], sizeof(label[n]), "%.40s:%d", ip, pport);
		n++;
	}
	printf("rose_vine: %d link(s) over %s\n", n, proto == ROSE_VINE_TCP ? "tcp" : "udp");
	for (k = 0; !g_stop; k++) {
		sleep(1);
		if ((every && k % every == every - 1) || g_show) {
			g_show = 0;
			for (i = 0; i < n; i++) show(fds[i], label[i]);
		}
	}
	printf("rose_vine: closing\n");
	for (i = 0; i < n; i++) { show(fds[i], label[i]); close(fds[i]); }
	return 0;
}
