#!/usr/bin/env python3
"""
Self-contained demo runner:
  1. Launches ArduCopter SITL as a subprocess
  2. Waits for TCP 5760 to be ready
  3. Runs the follow-me logic inline (same process, so we keep the child alive)
  4. Cleans up on exit
"""

import os, sys, subprocess, socket, time, signal, math, atexit, logging

# ── DroneKit Python 3.10+ compatibility patch ──────────────────────────────
import collections, collections.abc
for _n in ("Callable","Mapping","MutableMapping","MutableSequence",
           "Sequence","MutableSet","Iterable","Iterator"):
    if not hasattr(collections, _n):
        setattr(collections, _n, getattr(collections.abc, _n))

from dronekit import connect, VehicleMode, LocationGlobalRelative

logging.basicConfig(level=logging.WARNING)   # suppress DroneKit noise

# ── Paths ──────────────────────────────────────────────────────────────────
HOME_DIR     = os.path.expanduser("~")
ARDUPILOT    = os.path.join(HOME_DIR, "ardupilot")
BINARY       = os.path.join(ARDUPILOT, "build/sitl/bin/arducopter")
DEFAULTS     = os.path.join(ARDUPILOT, "Tools/autotest/default_params/copter.parm")
SITL_LOG     = "/tmp/sitl_demo.log"
CONNECTION   = "tcp:127.0.0.1:5760"

# ── Follow-me config ────────────────────────────────────────────────────────
TAKEOFF_ALT     = 10.0   # m
OBSTACLES       = [      # (north_m, east_m, radius_m)
    ( 15,  10, 5),
    ( -5,  20, 4),
    ( 25, -10, 6),
]
TARGET_RADIUS   = 30     # m  — circle radius
TARGET_OMEGA    = 0.08   # rad/s
AVOID_MARGIN    = 4.0    # m extra clearance beyond radius
GOTO_AIRSPEED   = 3.0    # m/s
LOOP_DT         = 0.5    # s  — control period
DEMO_DURATION   = 75     # s  — how long to run the follow-me loop

# ── Subprocess management ───────────────────────────────────────────────────
_sitl_proc = None

def _kill_sitl():
    global _sitl_proc
    if _sitl_proc and _sitl_proc.poll() is None:
        print("\n[launcher] Terminating SITL …")
        _sitl_proc.terminate()
        try:
            _sitl_proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            _sitl_proc.kill()

atexit.register(_kill_sitl)
signal.signal(signal.SIGINT,  lambda *_: sys.exit(0))
signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

def start_sitl():
    global _sitl_proc
    cmd = [
        BINARY,
        "--model", "+",
        "--speedup", "1",
        "--slave", "0",
        "--defaults", DEFAULTS,
        "--sim-address=127.0.0.1",
        "-I0",
    ]
    print(f"[launcher] Starting SITL: {' '.join(cmd)}")
    log_fh = open(SITL_LOG, "w")
    _sitl_proc = subprocess.Popen(cmd, stdout=log_fh, stderr=log_fh,
                                  cwd=ARDUPILOT,
                                  preexec_fn=os.setsid)
    return _sitl_proc

def wait_for_port(host, port, timeout=60):
    print(f"[launcher] Waiting for {host}:{port} …", end="", flush=True)
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            s = socket.create_connection((host, port), timeout=1)
            s.close()
            print(f" up ({time.time():.0f}s)")
            return True
        except OSError:
            print(".", end="", flush=True)
            time.sleep(1)
    print(" TIMEOUT")
    return False

# ── Coordinate helpers ──────────────────────────────────────────────────────
def _ne_to_ll(rlat, rlon, n, e):
    dlat = n / 111_320.0
    dlon = e / (111_320.0 * math.cos(math.radians(rlat)))
    return rlat + dlat, rlon + dlon

def _ll_to_ne(rlat, rlon, lat, lon):
    n = (lat - rlat) * 111_320.0
    e = (lon - rlon) * 111_320.0 * math.cos(math.radians(rlat))
    return n, e

# ── Obstacle avoidance ──────────────────────────────────────────────────────
def _seg_pt_dist(ax, ay, bx, by, px, py):
    dx, dy = bx-ax, by-ay
    t = (dx*(px-ax) + dy*(py-ay)) / (dx*dx + dy*dy + 1e-9)
    t = max(0.0, min(1.0, t))
    return math.hypot(px-(ax+t*dx), py-(ay+t*dy))

def avoid(cur_n, cur_e, tgt_n, tgt_e):
    worst, worst_pen = None, 0.0
    for (on, oe, orad) in OBSTACLES:
        needed = orad + AVOID_MARGIN
        seg_d  = _seg_pt_dist(cur_n, cur_e, tgt_n, tgt_e, on, oe)
        pen    = needed - seg_d
        if pen > worst_pen:
            worst_pen, worst = pen, (on, oe, needed)

    if worst is None:
        return tgt_n, tgt_e, False

    on, oe, needed = worst
    dx, dy   = tgt_n-cur_n, tgt_e-cur_e
    path_len = math.hypot(dx, dy) + 1e-9
    ux, uy   = dx/path_len, dy/path_len
    p1, p2   = (-uy, ux), (uy, -ux)
    mid_n, mid_e = (cur_n+tgt_n)/2, (cur_e+tgt_e)/2
    d1 = math.hypot(mid_n+p1[0]*needed-on, mid_e+p1[1]*needed-oe)
    d2 = math.hypot(mid_n+p2[0]*needed-on, mid_e+p2[1]*needed-oe)
    perp = p1 if d1>d2 else p2
    return mid_n+perp[0]*needed, mid_e+perp[1]*needed, True

# ── Drone helpers ───────────────────────────────────────────────────────────
def arm_and_takeoff(v, alt):
    print("[drone] Waiting for armable …")
    while not v.is_armable:
        time.sleep(0.5)
    v.mode = VehicleMode("GUIDED")
    while v.mode.name != "GUIDED":
        time.sleep(0.2)
    v.armed = True
    while not v.armed:
        time.sleep(0.5)
    print(f"[drone] Armed — taking off to {alt} m")
    v.simple_takeoff(alt)
    while True:
        a = v.location.global_relative_frame.alt
        sys.stdout.write(f"\r[drone]   alt = {a:5.1f} m")
        sys.stdout.flush()
        if a >= alt * 0.95:
            print(f"\r[drone]   alt = {a:5.1f} m  ✓ target reached")
            break
        time.sleep(0.5)

# ── Main ────────────────────────────────────────────────────────────────────
def main():
    # 1. Start SITL
    start_sitl()
    if not wait_for_port("127.0.0.1", 5760, timeout=30):
        print("[launcher] SITL did not come up — aborting")
        sys.exit(1)

    print("[launcher] GPS settle: 12 s …")
    time.sleep(12)

    # 2. Connect DroneKit
    print(f"[drone] Connecting to {CONNECTION} …")
    v = connect(CONNECTION, wait_ready=True, timeout=90)

    cmds = v.commands
    cmds.download()
    cmds.wait_ready()
    t_wait = time.time()
    while v.home_location is None:
        if time.time() - t_wait > 30:
            print("[drone] WARNING: home not set after 30 s, using GPS fix")
            break
        time.sleep(0.5)

    home = v.home_location or v.location.global_frame
    print(f"[drone] Home: {home.lat:.6f}, {home.lon:.6f}")

    print("[drone] Obstacles (local frame):")
    for i,(on,oe,orad) in enumerate(OBSTACLES):
        olat, olon = _ne_to_ll(home.lat, home.lon, on, oe)
        print(f"  [{i}] {on:+.0f}N {oe:+.0f}E  r={orad}m  ({olat:.6f},{olon:.6f})")

    # 3. Arm and take off
    arm_and_takeoff(v, TAKEOFF_ALT)

    # 4. Follow-me loop
    print(f"\n{'─'*72}")
    print(f" t(s)   mode    target(N,E)         goto(N,E)            dist    alt")
    print(f"{'─'*72}")

    t0 = time.time()
    iters = 0
    avoid_count = 0

    try:
        while True:
            elapsed = time.time() - t0
            if elapsed > DEMO_DURATION:
                break

            angle = TARGET_OMEGA * elapsed
            tgt_n = TARGET_RADIUS * math.cos(angle)
            tgt_e = TARGET_RADIUS * math.sin(angle)

            cur = v.location.global_relative_frame
            cur_n, cur_e = _ll_to_ne(home.lat, home.lon, cur.lat, cur.lon)

            gt_n, gt_e, avoided = avoid(cur_n, cur_e, tgt_n, tgt_e)
            dist = math.hypot(cur_n-tgt_n, cur_e-tgt_e)
            mode_str = "AVOID " if avoided else "FOLLOW"
            if avoided:
                avoid_count += 1

            print(
                f"{elapsed:6.1f}s  {mode_str}  "
                f"({tgt_n:+6.1f},{tgt_e:+6.1f})  "
                f"({gt_n:+6.1f},{gt_e:+6.1f})  "
                f"{dist:5.1f}m  {cur.alt:5.1f}m"
            )

            glat, glon = _ne_to_ll(home.lat, home.lon, gt_n, gt_e)
            v.simple_goto(LocationGlobalRelative(glat, glon, TAKEOFF_ALT),
                          airspeed=GOTO_AIRSPEED)
            iters += 1
            time.sleep(LOOP_DT)

    except KeyboardInterrupt:
        pass

    print(f"\n{'─'*72}")
    print(f"[done] {iters} iterations, {avoid_count} avoidance activations")
    print("[drone] Returning to launch …")
    v.mode = VehicleMode("RTL")
    time.sleep(3)
    v.close()

if __name__ == "__main__":
    main()
