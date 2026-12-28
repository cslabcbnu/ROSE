#!/bin/bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# two namespaces joined by a veth pair, MTU 1500
ip netns del npA 2>/dev/null; ip netns del npB 2>/dev/null
set -e
ip netns add npA; ip netns add npB
ip link add vA netns npA type veth peer name vB netns npB
ip -n npA addr add 10.77.0.1/24 dev vA; ip -n npB addr add 10.77.0.2/24 dev vB
ip -n npA link set vA mtu 1500 up; ip -n npB link set vB mtu 1500 up
ip -n npA link set lo up; ip -n npB link set lo up
ip -n npA route add 224.0.0.0/4 dev vA; ip -n npB route add 224.0.0.0/4 dev vB
ip netns exec npA ping -c1 -W1 10.77.0.2 | tail -2
