#!/usr/bin/env bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# ROSE soak test: 1MB payloads for more messages than one arena holds, so the
# page allocator wraps and reuses freed pages while the listener verifies bytes.
# Talker is not assumed to terminate: both nodes run in background and the
# script watches dmesg pin count until TARGET_MSGS is reached, then stops them.
# Pass: zero "arena OOM", zero integrity failures, OKs well past one arena lap.
set -euo pipefail

### ── adjust these (or set ROSE_WS / ROSE_ROOT / ROSE_KDIR / ROSE_HEAPHOOK) ──
WS=${ROSE_WS:-/root/rose_ws}
ROOT=${ROSE_ROOT:-$(cd "$(dirname "$0")" && pwd)}
KDIR=${ROSE_KDIR:-$ROOT/kernel}
KMOD=$KDIR/rose_core.ko
HEAPHOOK=${ROSE_HEAPHOOK:-}            # empty = auto-find below
TARGET_MSGS=600                        # must exceed one arena lap; checked against arena_mb below
PINS_PER_MSG=1                         # pin log lines per publish (1MB blob = 1 ARENA_REF)
TIMEOUT_S=400
TALKER_CMD="ros2 run rose_test blob_talker"
LISTENER_CMD="ros2 run rose_test blob_listener"
OK_PAT='\[OK\]'
FAIL_PAT='FAIL|MISMATCH|CORRUPT'       # matched case-insensitively; keep identical in run_stress_poison.sh
### ──────────────────────────────────────────────────────────────

if [ -z "$HEAPHOOK" ]; then
    HEAPHOOK=$(find "$WS/install" "$ROOT" -name 'librose_heaphook.so' 2>/dev/null | head -1)
fi
[ -f "${HEAPHOOK:-}" ] || { echo "ERROR: librose_heaphook.so not found"; exit 1; }
echo "heaphook: $HEAPHOOK"

OUT=/tmp/rose_soak_$(date +%H%M%S)
mkdir -p "$OUT"

# clean slate: stale nodes, fresh module, empty dmesg
pkill -f blob_talker 2>/dev/null || true
pkill -f blob_listener 2>/dev/null || true
sleep 1
sudo rmmod rose_core 2>/dev/null || true
sudo insmod "$KMOD"
# ABI guard: the module now loaded must be the .ko on disk (rmmod above fails
# silently while a process still holds /dev/rose, leaving an older build in).
WANT=$(modinfo -F srcversion "$KMOD")
HAVE=$(cat /sys/module/rose_core/srcversion)
[ "$WANT" = "$HAVE" ] || { echo "ERROR: loaded rose_core srcversion $HAVE != $KMOD ($WANT); old module still in?"; exit 1; }
# One arena lap is arena_mb payloads of 1 MB (fewer while quarantine_mb holds
# freed pages back); the soak only means something past that.
ARENA_MB=$(cat /sys/module/rose_core/parameters/arena_mb)
echo "arena_mb=$ARENA_MB -> about $ARENA_MB msgs per lap; TARGET_MSGS=$TARGET_MSGS"
[ "$TARGET_MSGS" -gt "$ARENA_MB" ] || echo "WARNING: TARGET_MSGS does not reach one arena lap"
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
sleep 2   # subscribe must land before first publish

LD_PRELOAD="$HEAPHOOK" $TALKER_CMD > "$OUT/talker.log" 2>&1 &
TPID=$!
trap 'kill $TPID $LPID 2>/dev/null || true' EXIT

TARGET_PINS=$((TARGET_MSGS * PINS_PER_MSG))
START=$(date +%s)
echo "watching for $TARGET_PINS pin logs (timeout ${TIMEOUT_S}s)..."
while :; do
    PINS=$(pin_count)
    ELAPSED=$(( $(date +%s) - START ))
    echo "  t=${ELAPSED}s pins=$PINS"
    [ "$PINS" -ge "$TARGET_PINS" ] && break
    if [ "$ELAPSED" -ge "$TIMEOUT_S" ]; then
        echo "TIMEOUT: only $PINS pins after ${TIMEOUT_S}s — check logs in $OUT"
        break
    fi
    # early abort if talker died on its own (e.g. -ENOMEM)
    kill -0 $TPID 2>/dev/null || { echo "talker exited early"; break; }
    sleep 2
done

kill $TPID 2>/dev/null || true
sleep 2   # let listener drain
kill $LPID 2>/dev/null || true
wait $TPID $LPID 2>/dev/null || true
sudo dmesg > "$OUT/dmesg.log"

### ── report ──
OOM=$(grep -c "arena OOM" "$OUT/dmesg.log" || true)
OKS=$(grep -cE "$OK_PAT" "$OUT/listener.log" || true)
FAILS=$(grep -ciE "$FAIL_PAT" "$OUT/listener.log" || true)
PINS=$(grep -c "ROSE: pin" "$OUT/dmesg.log" || true)

echo "── soak result ($OUT) ──"
echo "pin logs    : $PINS   (target $TARGET_PINS)"
echo "arena OOM   : $OOM    (must be 0)"
echo "listener OK : $OKS    fails: $FAILS"
echo "── last 3 OK lines (evidence of post-wrap integrity) ──"
grep -E "$OK_PAT" "$OUT/listener.log" | tail -3
if [ "$OOM" -eq 0 ] && [ "$FAILS" -eq 0 ] && [ "$PINS" -ge "$TARGET_PINS" ]; then
    echo "PASS"
else
    echo "CHECK LOGS: $OUT"
fi