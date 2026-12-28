#!/bin/bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# iox_side.sh <A|B> <cores> <outdir> <cmd...>
# Runs inside "ip netns exec <ns> unshare -m": private /dev/shm and /tmp/iceoryx2, one tunnel, then the command.
side=$1; cores=$2; out=$3; shift 3
mount -t tmpfs -o size=4g tmpfs /dev/shm
mkdir -p /tmp/iceoryx2 && mount -t tmpfs tmpfs /tmp/iceoryx2
source /opt/ros/jazzy/setup.bash; NP_ROOT=${NP_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}
source ${IOX2_WS:-$HOME/iox2_ws}/install/local_setup.bash; source $NP_ROOT/ws/install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_iceoryx2_cxx ROS_DOMAIN_ID=77
# The node goes first: it must create its iceoryx2 service (with the rmw's QoS attributes) before
# the tunnel mirrors the remote one, or rmw_iceoryx2 refuses to attach to it.
taskset -c $cores "$@" &
np=$!; echo $np > $out/node_$side.pid
sleep ${IOX_TUNNEL_DELAY_S:-2}
taskset -c $cores ${IOX2_TARGET:-$NP_ROOT/iox2_target}/release/iox2-tunnel-zenoh -z $NP_ROOT/scripts/zenoh_tun_$side.json5 ${IOX_TUNNEL_FLAGS:---poll 100 --reactive-backend --listener ros2://topics/np/image} -s ros2://topics/np/image > $out/tunnel_$side.log 2>&1 &
tp=$!; echo $tp > $out/tunnel_$side.pid
wait $np; rc=$?
kill $tp 2>/dev/null; wait $tp 2>/dev/null
exit $rc
