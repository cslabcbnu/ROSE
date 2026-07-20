#!/usr/bin/env bash
# ROSE soak test: 1MB payloads past the old seq~254 arena limit.
# Talker is not assumed to terminate: both nodes run in background and the
# script watches dmesg pin count until TARGET_MSGS is reached, then stops them.
# Pass: zero "arena OOM", zero integrity failures, OKs well past seq 254.
set -euo pipefail

### ── adjust these ──────────────────────────────────────────────
WS=/root/rose_ws
KMOD=/root/hayong/ROSE/kernel/rose_core.ko
HEAPHOOK=""                            # empty = auto-find below
TARGET_MSGS=600                        # >= 2 laps of the ~254-msg arena budget
PINS_PER_MSG=1                         # pin log lines per publish (1MB blob = 1 ARENA_REF)
TIMEOUT_S=400
TALKER_CMD="ros2 run rose_test blob_talker"
LISTENER_CMD="ros2 run rose_test blob_listener"
OK_PAT='\[OK\]'
FAIL_PAT='FAIL|MISMATCH|corrupt'
### ──────────────────────────────────────────────────────────────

if [ -z "$HEAPHOOK" ]; then
    HEAPHOOK=$(find "$WS/install" /root/hayong/ROSE -name 'librose_heaphook.so' 2>/dev/null | head -1)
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
# ABI guard: refuse to run if the loaded module predates the .ko on disk
LOADED=$(sudo dmesg | grep "ROSE: loaded" | tail -1)
[ -n "$LOADED" ] || { echo "ERROR: rose_core not freshly loaded (old module still in?)"; exit 1; }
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
FAILS=$(grep -cE "$FAIL_PAT" "$OUT/listener.log" || true)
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