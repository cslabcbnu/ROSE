#!/bin/bash
# run_vm.sh : boot a throw-away VM on this host's kernel, load the rose_core.ko built in ../../kernel and run the
# kernel-level tests in it. Nothing is loaded on the host. Needs qemu-system-x86_64, /dev/kvm and a static busybox.
#
#   vine/vm/run_vm.sh            # regression tests with default parameters, then the mirror tests with host_nodes=32
#
# The VM has no disk and no network: an initramfs with busybox, the module and the statically linked tests.
set -e
HERE=$(cd "$(dirname "$0")" && pwd); K=$HERE/../../kernel; KVER=${KVER:-$(uname -r)}
W=$(mktemp -d /tmp/rose_vm.XXXXXX); trap 'rm -rf "$W"' EXIT
REG="test_multirel test_owner test_graph test_watch test_release test_types test_query test_lapped test_fence"
VINE="test_mirror"
[ "$(modinfo -F vermagic $K/rose_core.ko | cut -d' ' -f1)" = "$KVER" ] || { echo "rose_core.ko is not built for $KVER: run make in kernel/ first"; exit 1; }
mkdir -p $W/root/{bin,proc,sys,dev,t}
cp "$(command -v busybox)" $W/root/bin/busybox
cp $K/rose_core.ko $W/root/
for t in $REG $VINE; do gcc -O2 -Wall -static -I$K $K/$t.c -o $W/root/t/$t; done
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
chmod +x $W/root/init
(cd $W/root && find . | cpio -o -H newc 2>/dev/null | gzip -1 > $W/initrd.gz)
timeout ${VM_TIMEOUT:-180} qemu-system-x86_64 -enable-kvm -cpu host -m 2G -smp 4 -nographic -no-reboot \
  -kernel /boot/vmlinuz-$KVER -initrd $W/initrd.gz -append "console=ttyS0 quiet panic=-1 loglevel=4" 2>&1 | tr -d '\r' | sed -n '/#####/,$p'
