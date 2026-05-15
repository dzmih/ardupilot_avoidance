#!/usr/bin/env bash
# Start ArduCopter SITL without MAVProxy so DroneKit can connect on TCP 5760.
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"

source ~/venv-ardupilot/bin/activate

echo "=== Starting ArduCopter SITL (no MAVProxy) ==="
echo "    DroneKit connection: tcp:127.0.0.1:5760"
echo "    Press Ctrl-C to stop SITL"
echo ""

python3 Tools/autotest/sim_vehicle.py \
    -v ArduCopter \
    -f quad \
    --no-mavproxy \
    --no-rebuild 2>&1
