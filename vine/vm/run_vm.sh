#!/bin/bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# run_vm.sh : boot a throw-away VM on this host's kernel, load the rose_core.ko built in ../../kernel and run the
# kernel-level tests in it. Nothing is loaded on the host. Needs qemu-system-x86_64, /dev/kvm and a static busybox.
#
#   vine/vm/run_vm.sh            # regression tests with default parameters, then the mirror tests with host_nodes=32
#   vine/vm/run_vm.sh --pair REMOTE.profile OUT.profile
#                                # be host 0 next to a real machine: mirror a band of the host whose profile is in
#                                # REMOTE.profile (written there by `test_mirror --dump`) and write this VM's own
#                                # profile to OUT.profile, for the other machine to do the same with
#
# The VM has no disk and no network: an initramfs with busybox, the module and the statically linked tests.
set -e
HERE=$(cd "$(dirname "$0")" && pwd); K=$HERE/../../kernel; KVER=${KVER:-$(uname -r)}
W=$(mktemp -d /tmp/rose_vm.XXXXXX); trap 'rm -rf "$W"' EXIT
REG="test_multirel test_owner test_graph test_watch test_release test_types test_query test_lapped test_fence"
VINE="test_mirror"
[ "$(modinfo -F vermagic $K/rose_core.ko | cut -d' ' -f1)" = "$KVER" ] || { echo "rose_core.ko is not built for $KVER: run make in kernel/ first"; exit 1; }
PAIR_IN=; PAIR_OUT=
if [ "$1" = "--pair" ]; then PAIR_IN=$2; PAIR_OUT=$3; [ -s "$PAIR_IN" ] && [ -n "$PAIR_OUT" ] || { echo "usage: $0 --pair REMOTE.profile OUT.profile"; exit 1; }; fi
mkdir -p $W/root/{bin,proc,sys,dev,t}
cp "$(command -v busybox)" $W/root/bin/busybox
cp $K/rose_core.ko $W/root/
for t in $REG $VINE; do gcc -O2 -Wall -static -I$K $K/$t.c -o $W/root/t/$t; done
if [ -n "$PAIR_IN" ]; then
cp "$PAIR_IN" $W/root/remote.profile
cat > $W/root/init <<INIT
#!/bin/busybox sh
/bin/busybox --install -s /bin
mount -t proc none /proc; mount -t sysfs none /sys; mount -t devtmpfs none /dev
echo "##### host_id=0 host_nodes=32: mirror a band of the real remote host"
insmod /rose_core.ko arena_mb=${ARENA_MB:-256} host_nodes=32 || { echo "INSMOD FAILED"; poweroff -f; }
/t/test_mirror --dump /own.profile >/dev/null && echo "PROFILE_HEX \$(od -An -v -tx1 /own.profile | tr -d ' \n')"
/t/test_mirror --remote /remote.profile
echo "##### kernel log"
dmesg | grep -iE "BUG|WARNING|Oops|RIP:|Call Trace|general protection|refcount|ROSE: remote host refused|rose.*(fail|error)" | head -20
echo "##### VM_DONE"
poweroff -f
INIT
else
cat > $W/root/init <<INIT
#!/bin/busybox sh
/bin/busybox --install -s /bin
mount -t proc none /proc; mount -t sysfs none /sys; mount -t devtmpfs none /dev
run() { echo "=== \$1"; /t/\$1 2>&1 | grep -vE "^\s+\[PASS\]" ; }
echo "##### default parameters: regression"
insmod /rose_core.ko arena_mb=256 || { echo "INSMOD FAILED"; poweroff -f; }
for t in $REG; do run \$t; done
rmmod rose_core || echo "RMMOD FAILED"
echo "##### host_id=0 host_nodes=32: regression and mirror tests"
insmod /rose_core.ko arena_mb=256 host_nodes=32 || { echo "INSMOD FAILED"; poweroff -f; }
for t in $REG; do run \$t; done
echo "=== test_mirror (full output)"; /t/test_mirror
rmmod rose_core || echo "RMMOD FAILED"
echo "##### host_id=3 host_nodes=32: mirror tests from another host's point of view"
insmod /rose_core.ko arena_mb=256 host_id=3 host_nodes=32 || { echo "INSMOD FAILED"; poweroff -f; }
run test_mirror; run test_lapped
rmmod rose_core || echo "RMMOD FAILED"
echo "##### kernel log (warnings and errors)"
dmesg | grep -iE "BUG|WARNING|Oops|RIP:|Call Trace|general protection|refcount|rose.*(fail|error)" | head -20
echo "##### VM_DONE"
poweroff -f
INIT
fi
chmod +x $W/root/init
(cd $W/root && find . | cpio -o -H newc 2>/dev/null | gzip -1 > $W/initrd.gz)
timeout ${VM_TIMEOUT:-180} qemu-system-x86_64 -enable-kvm -cpu host -m 2G -smp 4 -nographic -no-reboot \
  -kernel /boot/vmlinuz-$KVER -initrd $W/initrd.gz -append "console=ttyS0 quiet panic=-1 loglevel=4" 2>&1 | tr -d '\r' | sed -n '/#####/,$p' > $W/out.txt
grep -v "^PROFILE_HEX " $W/out.txt
if [ -n "$PAIR_OUT" ]; then grep "^PROFILE_HEX " $W/out.txt | cut -d' ' -f2 | xxd -r -p > "$PAIR_OUT"; fi
