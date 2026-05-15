#!/usr/bin/env python3
"""
Follow-me drone with basic obstacle avoidance using DroneKit + SITL.

Target moves in a circle around home; hardcoded obstacles trigger perpendicular
detours when the direct path to the target passes through them.
"""

# DroneKit uses collections.Callable which was removed in Python 3.10+
import collections, collections.abc
for _name in ("Callable", "Mapping", "MutableMapping", "MutableSequence",
              "Sequence", "MutableSet", "Iterable", "Iterator"):
    if not hasattr(collections, _name):
        setattr(collections, _name, getattr(collections.abc, _name))

import math
import time
from dronekit import connect, VehicleMode, LocationGlobalRelative

# ── Config ────────────────────────────────────────────────────────────────────

CONNECTION     = "udp:127.0.0.1:14551"
TAKEOFF_ALT    = 10.0   # metres

# Simulated obstacles in local frame: (north_m, east_m, radius_m)
OBSTACLES = [
    ( 15,  10, 5),   # NE of home
    ( -5,  20, 4),   # E  of home
    ( 25, -10, 6),   # NW of home
]

TARGET_RADIUS_M = 30    # circle radius the target traces
TARGET_OMEGA    = 0.08  # rad/s  (~79 s per lap)
AVOIDANCE_MARGIN = 4.0  # extra clearance beyond obstacle radius (m)
GOTO_AIRSPEED    = 3.0  # m/s
LOOP_HZ          = 2    # control loop rate

# ── Coordinate helpers (flat-earth, fine for <500 m) ─────────────────────────

def _ne_to_ll(ref_lat, ref_lon, north, east):
    dlat = north / 111_320.0
    dlon = east  / (111_320.0 * math.cos(math.radians(ref_lat)))
    return ref_lat + dlat, ref_lon + dlon

def _ll_to_ne(ref_lat, ref_lon, lat, lon):
    north = (lat - ref_lat) * 111_320.0
    east  = (lon - ref_lon) * 111_320.0 * math.cos(math.radians(ref_lat))
    return north, east

def _dist_m(lat1, lon1, lat2, lon2):
    n, e = _ll_to_ne(lat1, lon1, lat2, lon2)
    return math.hypot(n, e)

# ── Obstacle avoidance ────────────────────────────────────────────────────────

def _seg_point_dist(ax, ay, bx, by, px, py):
    """Distance from point P to segment AB."""
    dx, dy = bx - ax, by - ay
    t = (dx * (px - ax) + dy * (py - ay)) / (dx*dx + dy*dy + 1e-9)
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (ax + t*dx), py - (ay + t*dy))

def avoid(cur_n, cur_e, tgt_n, tgt_e):
    """
    Return (goto_n, goto_e, avoided_flag).
    If any obstacle blocks the direct path, return a perpendicular detour
    waypoint computed at the midpoint of the drone→target segment.
    """
    worst, worst_pen = None, 0.0
    for (on, oe, orad) in OBSTACLES:
        needed  = orad + AVOIDANCE_MARGIN
        seg_d   = _seg_point_dist(cur_n, cur_e, tgt_n, tgt_e, on, oe)
        pen     = needed - seg_d
        if pen > worst_pen:
            worst_pen, worst = pen, (on, oe, orad, needed)

    if worst is None:
        return tgt_n, tgt_e, False

    on, oe, orad, needed = worst
    dx, dy   = tgt_n - cur_n, tgt_e - cur_e
    path_len = math.hypot(dx, dy)
    if path_len < 0.1:
        return tgt_n, tgt_e, False

    # Unit perpendicular vectors
    ux, uy = dx / path_len, dy / path_len
    p1 = (-uy,  ux)
    p2 = ( uy, -ux)

    mid_n = (cur_n + tgt_n) / 2
    mid_e = (cur_e + tgt_e) / 2

    # Pick the side that moves away from the obstacle
    d1 = math.hypot(mid_n + p1[0]*needed - on, mid_e + p1[1]*needed - oe)
    d2 = math.hypot(mid_n + p2[0]*needed - on, mid_e + p2[1]*needed - oe)
    perp = p1 if d1 > d2 else p2

    det_n = mid_n + perp[0] * needed
    det_e = mid_e + perp[1] * needed
    return det_n, det_e, True

# ── Vehicle helpers ───────────────────────────────────────────────────────────

def arm_and_takeoff(v, alt):
    print("Waiting for armable state…")
    while not v.is_armable:
        time.sleep(0.5)

    v.mode = VehicleMode("GUIDED")
    while v.mode.name != "GUIDED":
        time.sleep(0.2)

    v.armed = True
    while not v.armed:
        time.sleep(0.5)

    print(f"Arming OK — taking off to {alt} m")
    v.simple_takeoff(alt)
    while True:
        cur_alt = v.location.global_relative_frame.alt
        print(f"  alt = {cur_alt:.1f} m")
        if cur_alt >= alt * 0.95:
            print("Target altitude reached.")
            break
        time.sleep(0.5)

# ── Main ──────────────────────────────────────────────────────────────────────

def main():
    print(f"Connecting to SITL at {CONNECTION} …")
    v = connect(CONNECTION, wait_ready=True, timeout=60)

    # Ensure home location is populated
    cmds = v.commands
    cmds.download()
    cmds.wait_ready()
    while v.home_location is None:
        time.sleep(0.5)
    home = v.home_location
    print(f"Home: {home.lat:.6f}, {home.lon:.6f}")

    # Print obstacle positions for reference
    print("Obstacles (local frame):")
    for i, (on, oe, orad) in enumerate(OBSTACLES):
        olat, olon = _ne_to_ll(home.lat, home.lon, on, oe)
        print(f"  [{i}] {on:+.0f}m N  {oe:+.0f}m E  r={orad}m  "
              f"({olat:.6f}, {olon:.6f})")

    arm_and_takeoff(v, TAKEOFF_ALT)

    print("\n── Follow-me loop (Ctrl-C to stop) ──")
    t0   = time.time()
    dt   = 1.0 / LOOP_HZ
    iter_count = 0

    try:
        while True:
            t = time.time() - t0
            angle = TARGET_OMEGA * t

            # Simulated target on a circle around home
            tgt_n = TARGET_RADIUS_M * math.cos(angle)
            tgt_e = TARGET_RADIUS_M * math.sin(angle)

            cur = v.location.global_relative_frame
            cur_n, cur_e = _ll_to_ne(home.lat, home.lon, cur.lat, cur.lon)

            goto_n, goto_e, avoided = avoid(cur_n, cur_e, tgt_n, tgt_e)

            dist = math.hypot(cur_n - tgt_n, cur_e - tgt_e)
            status = "AVOID " if avoided else "FOLLOW"

            print(
                f"[{t:7.1f}s] {status} | "
                f"target=({tgt_n:+6.1f}N {tgt_e:+6.1f}E) | "
                f"goto=({goto_n:+6.1f}N {goto_e:+6.1f}E) | "
                f"dist={dist:5.1f}m alt={cur.alt:5.1f}m"
            )

            goto_lat, goto_lon = _ne_to_ll(home.lat, home.lon, goto_n, goto_e)
            v.simple_goto(
                LocationGlobalRelative(goto_lat, goto_lon, TAKEOFF_ALT),
                airspeed=GOTO_AIRSPEED,
            )

            iter_count += 1
            time.sleep(dt)

    except KeyboardInterrupt:
        print(f"\n{iter_count} control iterations completed. Returning to launch…")
        v.mode = VehicleMode("RTL")
        time.sleep(3)

    v.close()
    print("Session closed.")

if __name__ == "__main__":
    main()
