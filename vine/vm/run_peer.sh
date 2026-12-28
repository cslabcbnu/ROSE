#!/bin/bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# run_peer.sh : one throw-away VM as ROSE host 0, attached to a real NIC of this machine, exchanging topics over
# Vine links with a real second machine (host 1) reached by ssh. Checks both directions at once.
#
#   PEER_SSH="ssh pi" PEER_IP=10.77.1.2 PEER_DIR=/root/vine_kernel vine/vm/run_peer.sh eno2 10.77.1.3
#
# The VM gets its own MAC address on the NIC (macvtap), so its packets go straight onto the cable, not through
# this machine's network stack. Nothing ROSE is loaded on this machine. On the peer, PEER_DIR must hold
# rose_core.ko and test_vine built there from the same sources; the module is loaded for the run and unloaded after.
#
# CASES: one per line, "proto topic count size hz refsize hold". Each is run in both directions.
# This checks that the path works between the two machines. The VM is not a place to measure speed.
set -e
NIC=${1:?usage: run_peer.sh NIC VM_IP}; VMIP=${2:?usage: run_peer.sh NIC VM_IP}
: "${PEER_SSH:?set PEER_SSH}" "${PEER_IP:?set PEER_IP}" "${PEER_DIR:?set PEER_DIR}"
HERE=$(cd "$(dirname "$0")" && pwd); K=$HERE/../../kernel; KVER=${KVER:-$(uname -r)}
W=$(mktemp -d /tmp/rose_peer.XXXXXX); TAP=rosevm$$; MAC=52:54:00:$(printf '%02x:%02x:%02x' $((RANDOM%256)) $((RANDOM%256)) $((RANDOM%256)))
trap 'ip link del $TAP 2>/dev/null; rm -rf "$W"' EXIT
[ "$(modinfo -F vermagic $K/rose_core.ko | cut -d' ' -f1)" = "$KVER" ] || { echo "rose_core.ko is not built for $KVER: run make in kernel/ first"; exit 1; }
ARENA=${ARENA:-256}; PEER_ARENA=${PEER_ARENA:-$ARENA}; GAP=${GAP:-4}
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
# what each side runs: receivers for the other side's topics first, then its own sends, one case at a time
side() {   # side <test_vine path> <my recv port base> <my send port base> <other ip> <topic suffix of what I receive> <of what I send> <log dir>
  local T=$1 rb=$2 sb=$3 ip=$4 rs=$5 ss=$6 L=$7 n=0 R="" S="sleep ${START:-12}"
  while read -r proto topic count size hz ref hold; do
    [ -n "$proto" ] || continue; n=$((n + 1))
    expect=$count; [ "$hold" != 0 ] && expect=$((count * 2))
    R="$R
$T recv $proto $((rb + n)) $topic$rs $expect 600 $hold > $L/r$(printf %02d $n).log 2>&1 &"
    S="$S
$T send $proto $ip $((sb + n)) $topic$ss $count $size $hz $ref; sleep $GAP"
  done <<< "$CASES"
  printf '%s\n%s\nwait\ncat %s/r*.log\n' "$R" "$S" "$L"
}
# ── the peer (host 1)
$PEER_SSH "cat > $PEER_DIR/peer_run.sh" <<PEER
#!/bin/bash
cd $PEER_DIR; mkdir -p plog; rm -f plog/*
lsmod | grep -q '^rose_core' && { echo "PEER: a ROSE module is already loaded, not touching it"; exit 1; }
insmod rose_core.ko arena_mb=$PEER_ARENA host_id=1 host_nodes=32 || exit 1
echo "##### host 1 (\$(uname -m), \$(uname -r))"
$(side ./test_vine 7100 7000 $VMIP _to1 _to0 plog)
echo "##### host 1 kernel log"
dmesg | grep -iE "BUG:|WARNING:|Oops|Call trace|refcount|ROSE: (vine .*(refused|up)|remote host refused|type clash)" | tail -30 | cut -c1-170
rmmod rose_core && echo "module unloaded cleanly" || echo "RMMOD FAILED"
PEER
$PEER_SSH "chmod +x $PEER_DIR/peer_run.sh; dmesg -C 2>/dev/null; nohup $PEER_DIR/peer_run.sh > $PEER_DIR/peer.out 2>&1 &"
# ── this side (host 0), in the VM
modprobe macvtap
ip link add link $NIC name $TAP address $MAC type macvtap mode bridge; ip link set $TAP up
gcc -O2 -Wall -static -I$K $K/test_vine.c -o $W/test_vine
R=$W/root; mkdir -p $R/{bin,proc,sys,dev,t,log}
cp "$(command -v busybox)" $R/bin/busybox; cp $K/rose_core.ko $R/; cp $W/test_vine $R/t/
cat > $R/init <<INIT
#!/bin/busybox sh
/bin/busybox --install -s /bin
mount -t proc none /proc; mount -t sysfs none /sys; mount -t devtmpfs none /dev
ifconfig lo 127.0.0.1 up; ifconfig eth0 $VMIP netmask 255.255.255.0 up
insmod /rose_core.ko arena_mb=$ARENA host_nodes=32 || { echo "INSMOD FAILED"; poweroff -f; }
echo "##### host 0 (\$(uname -m), \$(uname -r)), peer reachable: \$(ping -c 1 -W 2 $PEER_IP >/dev/null 2>&1 && echo yes || echo NO)"
$(START=${START:-12}; START=$((START - 4)) side /t/test_vine 7000 7100 $PEER_IP _to0 _to1 /log)
echo "##### host 0 kernel log"
dmesg | grep -iE "BUG:|WARNING:|Oops|Call Trace|refcount|ROSE: (vine .*(refused|up)|remote host refused|type clash)" | tail -30 | cut -c1-170
rmmod rose_core && echo "module unloaded cleanly" || echo "RMMOD FAILED"
echo "##### VM_DONE"
poweroff -f
INIT
chmod +x $R/init; (cd $R && find . | cpio -o -H newc 2>/dev/null | gzip -1 > $W/initrd.gz)
timeout ${VM_TIMEOUT:-400} qemu-system-x86_64 -enable-kvm -cpu host -m 2G -smp 4 -nographic -no-reboot \
  -kernel /boot/vmlinuz-$KVER -initrd $W/initrd.gz -append "console=ttyS0 quiet panic=-1 loglevel=4" \
  -netdev tap,id=n0,fd=3 -device virtio-net-pci,netdev=n0,mac=$MAC 3<>/dev/tap$(cat /sys/class/net/$TAP/ifindex) 2>&1 \
  | tr -d '\r' | sed -n '/#####/,$p'
# the peer finishes on its own; give it a moment and show what it saw
for i in $(seq 60); do $PEER_SSH "pgrep -x peer_run.sh >/dev/null" || break; sleep 2; done
$PEER_SSH "cat $PEER_DIR/peer.out"
