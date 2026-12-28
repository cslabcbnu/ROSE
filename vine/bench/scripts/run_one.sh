#!/bin/bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# run_one.sh <config> <size> <hz> [window_s=8]
cfg=$1; size=$2; hz=$3; win=${4:-8}
B=${NP_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}; export NP_ROOT=$B; out=$B/out/runs/${cfg}_${size}; rm -rf $out; mkdir -p $out
total=$(( win + 7 )); count=$(python3 -c "print(int($hz*$total))")
PUBC=2-5; SUBC=8-11
extraA=""; extraB=""
if [[ $cfg == iox2_tunnel ]]; then
  export NP_MINIMAL_NODE=1
  ip netns exec npB unshare -m $B/scripts/iox_side.sh B $SUBC $out $B/ws/install/npbench/lib/npbench/np_sub $count 1 $out/sub.csv >$out/sub.log 2>&1 &
  sleep 1
  NP_FIXED_WAIT_S=3 IOX_TUNNEL_DELAY_S=1 ip netns exec npA unshare -m $B/scripts/iox_side.sh A $PUBC $out $B/ws/install/npbench/lib/npbench/np_pub $size $hz $count 1 $out/pub.csv >$out/pub.log 2>&1 &
  pubname=np_pub; subname=np_sub
elif [[ $cfg == raw_* ]]; then
  proto=${cfg#raw_}
  ip netns exec npB taskset -c $SUBC $B/raw/rawnet $proto sub 10.77.0.2 $count $out/sub.csv >$out/sub.log 2>&1 &
  sleep 0.5
  ip netns exec npA taskset -c $PUBC $B/raw/rawnet $proto pub 10.77.0.2 $size $hz $count $out/pub.csv >$out/pub.log 2>&1 &
  pubname=rawnet; subname=rawnet
else
  if [[ $cfg == zenoh* ]]; then
    ip netns exec npB bash -c ". $B/scripts/env.sh $cfg B; exec taskset -c 12-13 /opt/ros/jazzy/lib/rmw_zenoh_cpp/rmw_zenohd" >$out/router.log 2>&1 &
    routerpid=$!; sleep 2
  fi
  ip netns exec npB bash -c ". $B/scripts/env.sh $cfg B; exec taskset -c $SUBC $B/ws/install/npbench/lib/npbench/np_sub $count 1 $out/sub.csv" >$out/sub.log 2>&1 &
  sleep 1
  ip netns exec npA bash -c ". $B/scripts/env.sh $cfg A; exec taskset -c $PUBC $B/ws/install/npbench/lib/npbench/np_pub $size $hz $count 1 $out/pub.csv" >$out/pub.log 2>&1 &
  pubname=np_pub; subname=np_sub
fi
sleep 4.5
pubpid=$(pgrep -n -x $pubname -r R,S 2>/dev/null | tail -1)
# pick pids by cpu affinity: pub is pinned to 2-5, sub to 8-11
pubpid=""; subpid=""
for p in $(pgrep -x $pubname; pgrep -x $subname); do a=$(taskset -cp $p 2>/dev/null | awk '{print $NF}'); [ "$a" = "$PUBC" ] && pubpid=$p; [ "$a" = "$SUBC" ] && subpid=$p; done
if [[ $cfg == iox2_tunnel ]]; then
  pubpid=$(cat $out/node_A.pid); subpid=$(cat $out/node_B.pid)
  extraA=$(cat $out/tunnel_A.pid); extraB=$(cat $out/tunnel_B.pid)
  echo "$extraA $extraB" > $out/pids_extra
fi
echo "$pubpid $subpid" > $out/pids
python3 -c "import time;print(time.monotonic_ns())" > $out/win_start
perf stat -p ${pubpid}${extraA:+,$extraA} -e raw_syscalls:sys_enter,context-switches,cpu-clock -x, -o $out/stat_pub.csv -- sleep $win &
perf stat -p ${subpid}${extraB:+,$extraB} -e raw_syscalls:sys_enter,context-switches,cpu-clock -x, -o $out/stat_sub.csv -- sleep $win &
perf record -a -C $PUBC,$SUBC -e ref-cycles -c 1000003 --call-graph lbr -o $out/perf.data -- sleep $win >/dev/null 2>&1
python3 -c "import time;print(time.monotonic_ns())" > $out/win_end
if [ -n "$routerpid" ]; then
  wait $(pgrep -x $pubname) $(pgrep -x $subname) 2>/dev/null
  while pgrep -x $pubname >/dev/null || pgrep -x $subname >/dev/null; do sleep 0.5; done
  for r in $(pgrep -x rmw_zenohd); do ps -o cputimes= -p $r >> $out/router_cpu_s; kill $r; done
fi
wait
perf script -i $out/perf.data -F comm,pid,tid,cpu,period,ip,sym,dso 2>/dev/null > $out/perf.txt
rm -f $out/perf.data
echo "$cfg $size: recv $(($(wc -l <$out/sub.csv)-1))/$count  samples $(grep -cv -e '^\s' -e '^$' $out/perf.txt)"
