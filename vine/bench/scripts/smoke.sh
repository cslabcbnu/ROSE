#!/bin/bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# smoke.sh <config> <size>: 20 msgs at 10 Hz, print latency + which sockets carry data
NP_ROOT=${NP_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}; export NP_ROOT
cfg=$1; size=$2; out=$NP_ROOT/out/smoke; mkdir -p $out; rm -f $out/*.csv
ip netns exec npB bash -c ". $NP_ROOT/scripts/env.sh $cfg B; exec ros2 run npbench np_sub 20 1 $out/sub.csv" >$out/sub.log 2>&1 &
sleep 1
ip netns exec npA bash -c ". $NP_ROOT/scripts/env.sh $cfg A; exec ros2 run npbench np_pub $size 10 20 1 $out/pub.csv" >$out/pub.log 2>&1 &
sleep 4
echo "[$cfg] sockets in npB:"; ip netns exec npB ss -tunH 2>/dev/null | awk '{print $1,$2,$5,$6}' | sort | uniq -c | head -12
wait
echo "[$cfg] received: $(($(wc -l <$out/sub.csv)-1)) / 20   median lat ms: $(tail -n +2 $out/sub.csv | cut -d, -f2 | sort -n | awk '{a[NR]=$1} END{printf "%.3f", a[int((NR+1)/2)]/1e6}')"
tail -2 $out/pub.log $out/sub.log | grep -v '^$' | head -6
