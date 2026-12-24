#!/usr/bin/env bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# ROSE pinning stress: sustained publish under page reuse, poison build.
# Runs for a fixed message budget at the talker's natural rate; if the talker
# publishes too slowly for a stress test, remove/shrink its sleep and rebuild.
# A pinning hole = listener reads 0x5A-patterned garbage on a received message.
set -euo pipefail

### ── adjust these (or set ROSE_WS / ROSE_ROOT / ROSE_KDIR / ROSE_HEAPHOOK) ──
WS=${ROSE_WS:-/root/rose_ws}
ROOT=${ROSE_ROOT:-$(cd "$(dirname "$0")" && pwd)}
KDIR=${ROSE_KDIR:-$ROOT/kernel}
KMOD=$KDIR/rose_core.ko
HEAPHOOK=${ROSE_HEAPHOOK:-}            # empty = auto-find
TARGET_MSGS=2000
PINS_PER_MSG=1
TIMEOUT_S=300
TALKER_CMD="ros2 run rose_test blob_talker"
LISTENER_CMD="ros2 run rose_test blob_listener"
OK_PAT='\[OK\]'
FAIL_PAT='FAIL|MISMATCH|CORRUPT'       # matched case-insensitively; keep identical in run_soak_1mb.sh
### ──────────────────────────────────────────────────────────────

# The test loses its teeth on a non-poison module, so build one here.
echo "building rose_core.ko with POISON=1"
make -C "$KDIR" POISON=1 >/dev/null

if [ -z "$HEAPHOOK" ]; then
    HEAPHOOK=$(find "$WS/install" "$ROOT" -name 'librose_heaphook.so' 2>/dev/null | head -1)
fi
[ -f "${HEAPHOOK:-}" ] || { echo "ERROR: librose_heaphook.so not found"; exit 1; }
echo "heaphook: $HEAPHOOK"

OUT=/tmp/rose_stress_$(date +%H%M%S)
mkdir -p "$OUT"

pkill -f blob_talker 2>/dev/null || true
pkill -f blob_listener 2>/dev/null || true
sleep 1
sudo rmmod rose_core 2>/dev/null || true
sudo insmod "$KMOD"
sudo sh -c 'echo "module rose_core +p" > /sys/kernel/debug/dynamic_debug/control'
sudo dmesg -C

cd "$WS"
set +u; source install/setup.bash; set -u
export RMW_IMPLEMENTATION=rmw_rose_cpp

pin_count() {
    sudo dmesg | grep -c "ROSE: pin" || true
}

LD_PRELOAD="$HEAPHOOK" $LISTENER_CMD > "$OUT/listener.log" 2>&1 &
LPID=$!
sleep 2

LD_PRELOAD="$HEAPHOOK" $TALKER_CMD > "$OUT/talker.log" 2>&1 &
TPID=$!
trap 'kill $TPID $LPID 2>/dev/null || true' EXIT

TARGET_PINS=$((TARGET_MSGS * PINS_PER_MSG))
START=$(date +%s)
LAST=0
echo "watching for $TARGET_PINS pin logs (timeout ${TIMEOUT_S}s)..."
while :; do
    PINS=$(pin_count)
    ELAPSED=$(( $(date +%s) - START ))
    RATE=$(( (PINS - LAST) / 2 ))
    echo "  t=${ELAPSED}s pins=$PINS (~${RATE}/s)"
    LAST=$PINS
    [ "$PINS" -ge "$TARGET_PINS" ] && break
    if [ "$ELAPSED" -ge "$TIMEOUT_S" ]; then
        echo "TIMEOUT at $PINS pins — for a real stress run, shrink the talker's sleep"
        break
    fi
    kill -0 $TPID 2>/dev/null || { echo "talker exited early"; break; }
    sleep 2
done

kill $TPID 2>/dev/null || true
sleep 2
kill $LPID 2>/dev/null || true
wait $TPID $LPID 2>/dev/null || true
sudo dmesg > "$OUT/dmesg.log"

### ── report ──
OKS=$(grep -cE "$OK_PAT" "$OUT/listener.log" || true)
FAILS=$(grep -ciE "$FAIL_PAT" "$OUT/listener.log" || true)
OOM=$(grep -c "arena OOM" "$OUT/dmesg.log" || true)
PINS=$(grep -c "ROSE: pin" "$OUT/dmesg.log" || true)

echo "── stress result ($OUT) ──"
echo "pins: $PINS   listener OK: $OKS   fails: $FAILS   arena OOM: $OOM"
echo "NOTE: ring laps drop messages at high rate — dropped seqs are normal;"
echo "      only corruption on *received* messages is a failure."
if [ "$FAILS" -gt 0 ]; then
    echo "── failing lines ──"
    grep -niE "$FAIL_PAT" "$OUT/listener.log" | head -20
    echo "── correlate: grep -E 'pin|OOM' $OUT/dmesg.log ──"
    echo "FAIL: pinning hole under reuse"
elif [ "$OOM" -gt 0 ]; then
    echo "── OOM inuse trend (monotonic rise = leak, transient = in-flight burst) ──"
    grep "arena OOM" "$OUT/dmesg.log" | tail -10
    echo "CHECK: OOM occurred — inspect inuse trend above"
else
    echo "PASS: pinning held under page reuse"
fi