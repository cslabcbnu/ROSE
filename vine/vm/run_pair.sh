#!/bin/bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# run_pair.sh : two throw-away VMs joined by a virtual cable, one topic per case sent from host 0 to host 1 over a
# Vine link, checked on arrival by kernel/test_vine. Nothing is loaded on this machine.
#
#   vine/vm/run_pair.sh                 # the standard cases over TCP and UDP
#   ARENA_B=128 vine/vm/run_pair.sh     # the receiving host built differently: the link must be refused
#   CASES="tcp /t 100 4096 100 0 0" vine/vm/run_pair.sh     # proto topic count size hz refsize hold (one per line)
#   SCRIPT_A=a.sh SCRIPT_B=b.sh vine/vm/run_pair.sh          # run these shell fragments on host 0 and host 1 instead
#   SCRIPT_A=vine/vm/cases/reuse_send.sh SCRIPT_B=vine/vm/cases/reuse_recv.sh vine/vm/run_pair.sh   # reused buffer, lost fragments
#                                                            # (test_vine is /t/test_vine, the other host 10.9.0.x)
#
# Each case has a link of its own here, and every sending process gets the same band, so a case must be over on the
# receiving host before the next starts: a band is mirrored by one link. (Between two real hosts one link carries all
# topics.)
#
# This checks that the path works, not how fast it is: a virtual cable says nothing about a NIC.
set -e
HERE=$(cd "$(dirname "$0")" && pwd); K=$HERE/../../kernel; KVER=${KVER:-$(uname -r)}
W=$(mktemp -d /tmp/rose_pair.XXXXXX); trap 'kill $PB 2>/dev/null; rm -rf "$W"' EXIT
[ "$(modinfo -F vermagic $K/rose_core.ko | cut -d' ' -f1)" = "$KVER" ] || { echo "rose_core.ko is not built for $KVER: run make in kernel/ first"; exit 1; }
ARENA_A=${ARENA_A:-256}; ARENA_B=${ARENA_B:-256}; LINKPORT=$((20000 + RANDOM % 20000)); SECS=${SECS:-75}
CASES=${CASES:-"tcp /v/tcp_small 300 64 300 0 0
tcp /v/tcp_pointer 100 256 100 65536 0
tcp /v/tcp_4k 200 4096 200 0 0
tcp /v/tcp_large 30 4194304 15 0 0
tcp /v/tcp_hold 400 4096 200 0 8
udp /v/udp_small 300 64 300 0 0
udp /v/udp_pointer 100 256 100 65536 0
udp /v/udp_4k 200 4096 200 0 0
udp /v/udp_large 30 1048576 15 0 0
udp /v/udp_hold 400 4096 200 0 8"}
gcc -O2 -Wall -static -I$K $K/test_vine.c -o $W/test_vine
gcc -O2 -Wall -static -I$K $K/rose_vine_tool.c -o $W/rose_vine
mk() {   # mk <name> <host_id> <arena_mb> <ip> <script body>
  local R=$W/$1; mkdir -p $R/{bin,proc,sys,dev,t}
  cp "$(command -v busybox)" $R/bin/busybox; cp $K/rose_core.ko $R/; cp $W/test_vine $W/rose_vine $R/t/
  { cat <<INIT
#!/bin/busybox sh
/bin/busybox --install -s /bin
mount -t proc none /proc; mount -t sysfs none /sys; mount -t devtmpfs none /dev
ifconfig lo 127.0.0.1 up; ifconfig eth0 $4 netmask 255.255.255.0 up
insmod /rose_core.ko arena_mb=$3 host_id=$2 host_nodes=32 || { echo "INSMOD FAILED"; poweroff -f; }
INIT
    echo "$5"
    cat <<'INIT'
echo "##### kernel log"
dmesg | grep -iE "BUG|WARNING|Oops|RIP:|Call Trace|general protection|refcount|ROSE: (vine|remote host refused|type clash)" | grep -v "link opened" | cut -c1-170 | head -40
rmmod rose_core && echo "module unloaded cleanly" || echo "RMMOD FAILED"
echo "##### VM_DONE"
poweroff -f
INIT
  } > $R/init; chmod +x $R/init
  (cd $R && find . | cpio -o -H newc 2>/dev/null | gzip -1 > $W/$1.gz)
}
RB="echo '##### host 1 (receiving)'"; SA="echo '##### host 0 (sending)'; sleep 3"; port=7000
while read -r proto topic count size hz ref hold; do
  [ -n "$proto" ] || continue; port=$((port + 1))
  expect=$count; [ "$hold" != 0 ] && expect=$((count * 2))    # a holding receiver runs to its deadline
  RB="$RB
/t/test_vine recv $proto $port $topic $expect $SECS $hold > /r$port.log 2>&1 &"
  SA="$SA
/t/test_vine send $proto 10.9.0.2 $port $topic $count $size $hz $ref; sleep 4"
done <<< "$CASES"
RB="$RB
wait
cat /r*.log"
[ -n "$SCRIPT_A" ] && SA="echo '##### host 0'; $(cat "$SCRIPT_A")"
[ -n "$SCRIPT_B" ] && RB="echo '##### host 1'; $(cat "$SCRIPT_B")"
mk b 1 $ARENA_B 10.9.0.2 "$RB"; mk a 0 $ARENA_A 10.9.0.1 "$SA"
vm() { timeout ${VM_TIMEOUT:-240} qemu-system-x86_64 -enable-kvm -cpu host -m 2G -smp 4 -nographic -no-reboot \
  -kernel /boot/vmlinuz-$KVER -initrd $W/$1.gz -append "console=ttyS0 quiet panic=-1 loglevel=4" \
  -netdev socket,id=n0,$2 -device virtio-net-pci,netdev=n0,mac=52:54:00:00:00:0$3 2>&1 | tr -d '\r' | sed -n '/#####/,$p'; }
vm b listen=127.0.0.1:$LINKPORT 2 > $W/b.out & PB=$!
sleep 1
vm a connect=127.0.0.1:$LINKPORT 1 > $W/a.out
wait $PB || true
cat $W/a.out; cat $W/b.out
