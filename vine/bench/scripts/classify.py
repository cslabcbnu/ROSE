#!/usr/bin/env python3
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
"""Classify perf samples of one run into cost categories; emit JSON."""
import sys, re, json, os, statistics
TSC_HZ = 2.2e9   # ref-cycles tick at the TSC rate on this Xeon E5-2696 v4

SER = re.compile(r'eprosima::fastcdr::|cdr_serialize|cdr_deserialize|rosidl_typesupport_fastrtps|'
                 r'TypeSupport::(de)?serialize|(de)?serializeROSmessage|rmw_cyclonedds_cpp::|cycdeser|cycser|'
                 r'serdata_rmw|serdata_from|serdata_to|ddsi_serdata|dds_stream_|get_serialized_size|max_serialized_size')
K_COPY = re.compile(r'rep_movs|copy_user|_copy_from_iter|_copy_to_iter|copy_from_user|copy_to_user|memcpy|'
                    r'csum_partial|csum_and_copy|skb_copy|copy_page_to_iter|copy_page_from_iter|copyin|copyout|memmove')
K_FAULT = re.compile(r'page_fault|handle_mm_fault|do_user_addr_fault|clear_page|alloc_pages|folio_|do_anonymous|'
                     r'zap_|unmap_|do_mmap|__x64_sys_m(un)?map|__x64_sys_brk|madvise|mm_populate|lru_|release_pages|free_unref|tlb_')
K_SCHED = re.compile(r'schedule|try_to_wake_up|futex|ep_poll|do_epoll|finish_task_switch|pick_next|__wake_up|'
                     r'autoremove_wake|enqueue_task|dequeue_task|ttwu_|psi_|switch_to|do_nanosleep|hrtimer|'
                     r'poll_schedule|do_sys_poll|do_select|eventfd|update_curr|sched_|newidle|load_balance|cpuidle|do_idle')
K_NET = re.compile(r'sock|udp|tcp_|ip_|inet|net_rx|napi|veth|dev_|netif|skb|nf_|process_backlog|sk_|'
                   r'qdisc|fib_|dst_|neigh|eth_|recvmsg|sendmsg|sendto|recvfrom|kmem_cache|kmalloc|kfree|loopback|softirq')
MEMCPY = re.compile(r'memmove|memcpy')
MEMSET = re.compile(r'memset')
ALLOC = re.compile(r'malloc|_int_free|cfree|operator new|operator delete|realloc|calloc|sysmalloc|munmap|mmap')
MW_DSO = re.compile(r'iox2-tunnel|iceoryx2|libzenoh|libfastrtps|libfastdds|libddsc|librmw_|libfastcdr|rmw_dds_common')

CATS = ['serialize', 'user_copy', 'mw_logic', 'alloc_zero', 'kernel_copy', 'kernel_net_tx', 'kernel_net_rx', 'sched', 'syscall', 'app_other']
K_RX = re.compile(r'net_rx_action|process_backlog|__netif_receive_skb|recvmsg|recvfrom|sock_read|tcp_recv|udp_recv|sock_recv')

def strip_args(sym):
    i = sym.find('(')
    return sym if i <= 0 else sym[:i]

def classify(frames):
    # frames: list of (sym, dso), leaf first
    leaf, ldso = frames[0]
    kern = [(s, d) for s, d in frames if d.startswith('[')]
    user = [(strip_args(s), d) for s, d in frames if not d.startswith('[')]
    if ldso.startswith('['):
        ks = ' '.join(s for s, _ in kern)
        if K_COPY.search(leaf): return 'kernel_copy'
        if K_FAULT.search(ks): return 'alloc_zero'
        if K_NET.search(ks) and not re.search(r'^(schedule|__schedule|finish_task_switch|try_to_wake_up|ttwu_|enqueue_|dequeue_|pick_next|update_curr|psi_)', leaf):
            return 'kernel_net_rx' if K_RX.search(ks) else 'kernel_net_tx'
        if K_SCHED.search(ks): return 'sched'
        if K_NET.search(ks): return 'kernel_net_rx' if K_RX.search(ks) else 'kernel_net_tx'
        return 'syscall'
    us = ' '.join(s for s, _ in user)
    lname = strip_args(leaf)
    if SER.search(us): return 'serialize'
    # Cyclone: internal symbols are stripped; the rmw layer does the (de)serialization,
    # libddsc does the transport buffering. A @plt leaf lives in the calling library.
    near = [d for _, d in frames[:2] if not d.startswith('[') and 'libc.so' not in d]
    if near and 'librmw_cyclonedds_cpp' in near[0]: return 'serialize'
    if MEMSET.search(lname): return 'alloc_zero'
    if MEMCPY.search(lname): return 'user_copy'
    if ALLOC.search(lname): return 'alloc_zero'
    if MW_DSO.search(ldso) or any(MW_DSO.search(d) for _, d in user[:3]): return 'mw_logic'
    return 'app_other'

def main(run):
    pids = open(f'{run}/pids').read().split()
    pubs, subs = {pids[0]}, {pids[1]}
    extras = set()
    if os.path.exists(f'{run}/pids_extra'):
        ex = open(f'{run}/pids_extra').read().split()
        pubs.add(ex[0]); subs.add(ex[1]); extras = set(ex)
    ws, we = int(open(f'{run}/win_start').read()), int(open(f'{run}/win_end').read())
    t0 = [int(l.split(',')[1]) for l in open(f'{run}/pub.csv').read().split('\n')[1:] if l]
    pubdur = [int(l.split(',')[2]) for l in open(f'{run}/pub.csv').read().split('\n')[1:] if l]
    lat = {int(l.split(',')[0]): int(l.split(',')[1]) for l in open(f'{run}/sub.csv').read().split('\n')[1:] if l}
    idx = [i for i, t in enumerate(t0) if ws <= t < we]
    n = len(idx)
    acc = {side: {c: 0.0 for c in CATS + ['_excluded']} for side in ('pub', 'sub', 'softirq')}
    DISC = re.compile(r'discover|toml|ProcessMonitor|process_state|list_services|Tracker|dynamic_storage|static_storage|NodeState|dead_node|cleanup')
    transport = {'udp': 0, 'tcp': 0, 'shm': 0}
    cur = None; frames = []
    def flush():
        if cur is None or not frames: return
        comm, pid, period = cur
        ks = ' '.join(s for s, d in frames if d.startswith('['))
        if pid in pubs: side = 'pub'
        elif pid in subs: side = 'sub'
        elif 'net_rx_action' in ks or 'process_backlog' in ks: side = 'softirq'
        else: return
        # a relay process's periodic service-discovery scan is not per-message work: keep it in the
        # denominator (so shares stay right) but report it separately
        cat = '_excluded' if (pid in extras and DISC.search(' '.join(s for s, _ in frames))) else classify(frames)
        acc[side][cat] += period / TSC_HZ
        if 'udp_sendmsg' in ks or 'udp_recvmsg' in ks: transport['udp'] += 1
        if 'tcp_sendmsg' in ks or 'tcp_recvmsg' in ks: transport['tcp'] += 1
        if any('SharedMem' in s for s, _ in frames): transport['shm'] += 1
    hdr = re.compile(r'^(.+?)\s+(\d+)/(\d+)\s+\[(\d+)\]\s+(\d+)')
    for line in open(f'{run}/perf.txt', errors='replace'):
        if not line.strip(): continue
        if not line[0].isspace():
            flush(); frames = []
            m = hdr.match(line)
            cur = (m.group(1), m.group(2), int(m.group(5))) if m else None
        else:
            m = re.match(r'^\s+[0-9a-f]+\s+(.*)\s+\((.*)\)\s*$', line)
            if m: frames.append((m.group(1), m.group(2)))
    flush()
    def stat(f):
        d = {}
        for l in open(f):
            p = l.strip().split(',')
            if len(p) > 2 and p[0] and p[0][0].isdigit(): d[p[2]] = float(p[0])
        return d
    sp, ss = stat(f'{run}/stat_pub.csv'), stat(f'{run}/stat_sub.csv')
    lats = sorted(lat[i] for i in idx if i in lat)
    pd = sorted(pubdur[i] for i in idx)
    q = lambda a, p: a[min(len(a) - 1, int(len(a) * p))] / 1e6 if a else None
    # perf record / perf stat ran for WIN seconds inside the [ws, we) bracket
    WIN = 8.0
    n_eff = n * WIN / ((we - ws) / 1e9)
    cpu = {}
    for side, st in (('pub', sp), ('sub', ss)):
        tot_s = sum(acc[side].values())
        task_ms = st.get('cpu-clock', 0.0)          # msec of task CPU time over WIN
        # totals from the task clock, category shares from the samples
        cpu[side] = {c: (acc[side][c] / tot_s) * task_ms / n_eff if tot_s else 0.0 for c in CATS}
    cpu['softirq'] = {c: 1e3 * acc['softirq'][c] / n_eff for c in CATS}
    excluded_ms = sum((acc[sd]['_excluded'] / (sum(acc[sd].values()) or 1)) * st.get('cpu-clock', 0.0) / n_eff for sd, st in (('pub', sp), ('sub', ss)))
    res = {
        'run': os.path.basename(run), 'msgs_in_window': n_eff, 'received_in_window': len(lats),
        'sent_in_bracket': n,
        'lat_ms': {'p50': q(lats, .5), 'p99': q(lats, .99), 'min': q(lats, 0)},
        'publish_call_ms': {'p50': q(pd, .5), 'p99': q(pd, .99)},
        'cpu_ms_per_msg': cpu,
        'sampled_vs_taskclock': {side: (1e3 * sum(acc[side].values()) / (st.get('cpu-clock', 0.0) or 1)) for side, st in (('pub', sp), ('sub', ss))},
        'syscalls_per_msg': {'pub': sp.get('raw_syscalls:sys_enter', 0) / n_eff, 'sub': ss.get('raw_syscalls:sys_enter', 0) / n_eff},
        'ctxsw_per_msg': {'pub': sp.get('context-switches', 0) / n_eff, 'sub': ss.get('context-switches', 0) / n_eff},
        'transport_samples': transport,
        'excluded_discovery_ms_per_msg': excluded_ms,
    }
    json.dump(res, open(f'{run}/result.json', 'w'), indent=1)
    tot = {side: sum(v.values()) for side, v in res['cpu_ms_per_msg'].items()}
    print(f"{res['run']:28s} n={n_eff:7.0f} rx={len(lats):5d} lat p50={res['lat_ms']['p50']} pubcall={res['publish_call_ms']['p50']} "
          f"cpu/msg pub={tot.get('pub',0):.3f} sub={tot.get('sub',0):.3f} sirq={tot.get('softirq',0):.3f} "
          f"sys/msg={res['syscalls_per_msg'].get('pub',0):.0f}/{res['syscalls_per_msg'].get('sub',0):.0f} tr={transport}")

if __name__ == '__main__':
    for r in sys.argv[1:]: main(r.rstrip('/'))
