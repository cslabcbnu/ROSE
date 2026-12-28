#!/bin/bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
cd "$(dirname "${BASH_SOURCE[0]}")"
for spec in "1000 1000" "65536 500" "1000000 50" "6220800 10"; do
  set -- $spec
  for cfg in raw_tcp raw_udpgso raw_udp fastdds_udp fastdds_tcp cyclone_udp cyclone_tcp zenoh_tcp; do
    ./run_one.sh $cfg $1 $2 8
    sleep 1
  done
done
./classify.py ../out/runs/*/
