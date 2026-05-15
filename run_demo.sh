#!/usr/bin/env bash
# Launch SITL in background, wait for it to come up, run follow_me.py for 90 s.
set -e
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"

source ~/venv-ardupilot/bin/activate

SITL_LOG=/tmp/sitl_demo.log
SITL_PID_FILE=/tmp/sitl_demo.pid

cleanup() {
    echo ""
    echo "=== Shutting down SITL ==="
    if [[ -f "$SITL_PID_FILE" ]]; then
        PGID=$(cat "$SITL_PID_FILE")
        kill -- -"$PGID" 2>/dev/null || true
        rm -f "$SITL_PID_FILE"
    fi
    # Belt-and-suspenders: kill any lingering arducopter processes
    pkill -f "arducopter" 2>/dev/null || true
    pkill -f "sim_vehicle" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "=== Starting ArduCopter SITL in background ==="
echo "    Log: $SITL_LOG"
setsid python3 Tools/autotest/sim_vehicle.py \
    -v ArduCopter -f quad --no-mavproxy --no-rebuild \
    > "$SITL_LOG" 2>&1 &
SITL_BGPID=$!
# Store process group so we can kill the whole tree
echo "$SITL_BGPID" > "$SITL_PID_FILE"

echo "    SITL PID: $SITL_BGPID"
echo ""
echo "=== Waiting for SITL to initialise (TCP 5760)… ==="

# Wait up to 60 s for port 5760 to open
MAX_WAIT=60
for i in $(seq 1 $MAX_WAIT); do
    if python3 -c "
import socket, sys
s = socket.socket()
s.settimeout(1)
try:
    s.connect(('127.0.0.1', 5760))
    s.close()
    sys.exit(0)
except Exception:
    sys.exit(1)
" 2>/dev/null; then
        echo "    SITL is up after ${i}s"
        break
    fi
    echo "    [${i}/${MAX_WAIT}] waiting…"
    sleep 1
done

# Extra settle time — home location and GPS need a few more seconds
echo "    Allowing GPS to settle (10 s)…"
sleep 10

echo ""
echo "=== Running follow_me.py for 90 seconds ==="
echo ""
timeout 90 python3 follow_me.py || true

echo ""
echo "=== Demo complete ==="
echo "=== Last 20 lines of SITL log ==="
tail -20 "$SITL_LOG"
