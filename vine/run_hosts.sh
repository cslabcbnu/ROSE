#!/bin/bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# run_hosts.sh : Vine links between this machine and a second real machine, no VM. Both must have the
# Vine build of rose_core loaded with ranges of their own (this one host_id=0, the other host_id=1,
# same host_nodes and arena_mb), and kernel/test_vine and kernel/rose_vine built.
#
#   PEER_SSH="ssh pi" PEER_IP=10.77.1.2 PEER_DIR=/root/vine_kernel vine/run_hosts.sh 10.77.1.1 [cases|flow] [udp|tcp]
#
# cases  the ten link cases of vm/run_pair.sh, in both directions at once (each program opens its own link)
# flow   the advertise/request sequence with rose_vine holding the links and programs that know nothing
#        of them: no subscriber, a late subscriber that leaves again, the other direction, a burst
set -e
ME=${1:?usage: run_hosts.sh MY_IP [cases|flow] [udp|tcp]}; WHAT=${2:-cases}; PROTO=${3:-udp}
: "${PEER_SSH:?set PEER_SSH}" "${PEER_IP:?set PEER_IP}" "${PEER_DIR:?set PEER_DIR}"
K=$(cd "$(dirname "$0")/../kernel" && pwd); L=$(mktemp -d /tmp/rose_hosts.XXXXXX); GAP=${GAP:-4}
trap 'rm -rf "$L"' EXIT
CASES=${CASES:-"tcp /x/tcp_small 300 64 300 0 0
tcp /x/tcp_pointer 100 256 100 65536 0
tcp /x/tcp_4k 200 4096 200 0 0
tcp /x/tcp_large 30 4194304 10 0 0
tcp /x/tcp_hold 400 4096 200 0 8
udp /x/udp_small 300 64 300 0 0
udp /x/udp_pointer 100 256 100 65536 0
udp /x/udp_4k 200 4096 200 0 0
udp /x/udp_large 30 1048576 10 0 0
udp /x/udp_hold 400 4096 200 0 8"}
side_cases() {   # <dir of binaries> <my recv port base> <my send port base> <other ip> <suffix I receive> <suffix I send> <log dir> <start delay>
  local T=$1 rb=$2 sb=$3 ip=$4 rs=$5 ss=$6 D=$7 n=0 R="mkdir -p $7; rm -f $7/r*.log" S="sleep $8"
  while read -r proto topic count size hz ref hold; do
    [ -n "$proto" ] || continue; n=$((n + 1))
    expect=$count; [ "$hold" != 0 ] && expect=$((count * 2))
    R="$R
$T/test_vine recv $proto $((rb + n)) $topic$rs $expect 600 $hold > $D/r$(printf %02d $n).log 2>&1 &"
    S="$S
$T/test_vine send $proto $ip $((sb + n)) $topic$ss $count $size $hz $ref; sleep $GAP"
  done <<< "$CASES"
  printf '%s\n%s\nwait\ncat %s/r*.log\n' "$R" "$S" "$D"
}
side_flow() {    # <dir of binaries> <other ip> <A|B> <epoch both sides count from>
  local T=$1 ip=$2 who=$3 t0=$4
  cat <<FLOW
at() { while [ "\$(date +%s)" -lt \$(($t0 + \$1)) ]; do sleep 0.2; done; }
$T/rose_vine --$PROTO --listen --peer $ip --every 0 > /tmp/rose_vine_$who.log 2>&1 & VP=\$!
FLOW
  if [ $who = A ]; then cat <<FLOW
at 4;  echo "STEP 1: publish /s/nosub; nobody on the other host subscribes"
VINE_PUB_DELAY=0 $T/test_vine pub /s/nosub 200 4096 100
kill -USR1 \$VP; sleep 1.5; echo "  links after step 1:"; tail -2 /tmp/rose_vine_$who.log
at 10; echo "STEP 2: publish /s/late for 15 s; the other host subscribes from second 15 to 20"
VINE_PUB_DELAY=0 $T/test_vine pub /s/late 3000 4096 200
kill -USR1 \$VP; sleep 1.5; echo "  links after step 2:"; tail -2 /tmp/rose_vine_$who.log
at 31; echo "STEP 3: subscribe to /s/back, published on the other host"
$T/test_vine sub /s/back 200 20
at 46; echo "STEP 4: publish 20000 x 64 bytes as fast as it goes"
VINE_PUB_DELAY=2 $T/test_vine pub /s/burst 20000 64 100000
sleep 4; kill -INT \$VP; wait \$VP; echo "  links at the end:"; tail -2 /tmp/rose_vine_$who.log
FLOW
  else cat <<FLOW
at 15; $T/test_vine sub /s/late 100000 5
at 33; echo "STEP 3: publish /s/back"
VINE_PUB_DELAY=2 $T/test_vine pub /s/back 200 4096 100
at 44; $T/test_vine sub /s/burst 20000 14
sleep 3; kill -INT \$VP; wait \$VP; echo "  links at the end:"; tail -2 /tmp/rose_vine_$who.log
FLOW
  fi
}
LOG='dmesg | grep -iE "BUG:|WARNING:|Oops|Call trace|refcount_t|ROSE: (vine .*(refused|lapsed|asked)|remote host refused|type clash)" | tail -12 | cut -c1-150'
if [ "$WHAT" = cases ]; then
  side_cases $PEER_DIR 7100 7000 $ME _to1 _to0 /tmp/rose_hosts_peer 12 > $L/peer.sh
  side_cases $K 7000 7100 $PEER_IP _to0 _to1 $L/logs 8 > $L/me.sh
else
  # the two clocks need not agree: the other host counts from the same moment on its own clock
  OFF=$(( $($PEER_SSH "date +%s") - $(date +%s) )); T0=$(( $(date +%s) + 4 ))
  side_flow $PEER_DIR $ME B $((T0 + OFF)) > $L/peer.sh
  side_flow $K $PEER_IP A $T0 > $L/me.sh
fi
{ echo "echo '##### the other host ('\$(uname -m), \$(uname -r)')'"; cat $L/peer.sh; echo "echo '##### the other host, kernel log'; $LOG"; } | $PEER_SSH "cat > /tmp/rose_hosts_peer.sh"
$PEER_SSH "dmesg -C; nohup bash /tmp/rose_hosts_peer.sh > /tmp/rose_hosts_peer.out 2>&1 &"
dmesg -C
echo "##### this host ($(uname -m), $(uname -r))"; bash $L/me.sh
echo "##### this host, kernel log"; eval "$LOG"
for i in $(seq 90); do $PEER_SSH "pgrep -f \"bash /tmp/rose_hosts_peer[.]sh\" >/dev/null" || break; sleep 2; done
$PEER_SSH "cat /tmp/rose_hosts_peer.out"
