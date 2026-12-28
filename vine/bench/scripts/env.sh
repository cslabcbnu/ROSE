# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# usage: . env.sh <config> <side A|B>
source /opt/ros/jazzy/setup.bash
NP_ROOT=${NP_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}
source $NP_ROOT/ws/install/setup.bash
export ROS_DOMAIN_ID=77
unset ZENOH_SESSION_CONFIG_URI ZENOH_ROUTER_CONFIG_URI ROS_LOCALHOST_ONLY ROSE_TOPICS CYCLONEDDS_URI FASTDDS_BUILTIN_TRANSPORTS FASTRTPS_DEFAULT_PROFILES_FILE
PEER=10.77.0.2; [ "$2" = "B" ] && PEER=10.77.0.1
case "$1" in
  fastdds_udp) export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ;;
  fastdds_tcp) export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA ;;
  cyclone_udp) export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ;;
  cyclone_tcp) export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Transport>tcp</Transport></General><TCP><Port>7410</Port></TCP><Discovery><ParticipantIndex>none</ParticipantIndex><Peers><Peer address=\"$PEER:7410\"/></Peers></Discovery></Domain></CycloneDDS>" ;;
  zenoh_tcp) export RMW_IMPLEMENTATION=rmw_zenoh_cpp ZENOH_SESSION_CONFIG_URI=$NP_ROOT/scripts/zenoh_session_$2.json5 ;;
esac
