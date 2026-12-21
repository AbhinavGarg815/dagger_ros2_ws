#!/usr/bin/env python3
"""The map of this drive tied from the operator's arrow on the satellite photo (map_tie.place_fit,
owner 2026-12-19). NO ROS.

    python3 tools/test_place_fit.py
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src", "dagger_bringup"))
from dagger_bringup.map_tie import carry_fit, place_fit, to_latlon  # noqa: E402


def metres(a, b):
    return math.hypot((a[0] - b[0]) * 111320, (a[1] - b[1]) * 111320 * math.cos(math.radians(a[0])))


def main():
    lat, lon = 30.7258635, 76.8734686
    heading = 100.0                                   # the arrow: clockwise from north
    yaw_enu = math.radians(90.0 - heading)
    pose = (12.0, -4.0, math.radians(35))             # where SLAM has the rover on the map
    fit = place_fit(lat, lon, yaw_enu, pose, 3.0)
    checks = [("the rover's spot on the map is where the arrow stands",
               metres(to_latlon(fit, *pose[:2]), (lat, lon)) < 1e-3)]
    ahead = to_latlon(fit, pose[0] + 10 * math.cos(pose[2]), pose[1] + 10 * math.sin(pose[2]))
    north_m = (ahead[0] - lat) * 111320
    east_m = (ahead[1] - lon) * 111320 * math.cos(math.radians(lat))
    bearing = math.degrees(math.atan2(east_m, north_m)) % 360.0
    checks.append(("10 m ahead of the rover on the map is 10 m the arrow's way on the Earth",
                   abs(metres(ahead, (lat, lon)) - 10.0) < 0.05 and abs(bearing - heading) < 0.1))
    checks.append(("its error is the one claimed for a tap", fit["rms"] == 3.0))
    # carry_fit is place_fit from the old map: unchanged by the refactor
    old = {"lat0": 26.7480, "lon0": 75.8553, "rot": math.radians(20), "tx": 3.0, "ty": -2.0, "rms": 0.12}
    new = carry_fit(old, (12.0, 5.0, math.radians(30)), (0.0, 0.0, 0.0))
    checks.append(("carried over a restart: same spot, same way, old error + 0.5 m",
                   metres(to_latlon(old, 12.0, 5.0), to_latlon(new, 0.0, 0.0)) < 1e-3
                   and abs(new["rot"] - math.radians(50)) < 1e-9 and abs(new["rms"] - 0.62) < 1e-9))
    for what, ok in checks:
        print(("ok    " if ok else "FAIL  ") + what)
    bad = [c for c in checks if not c[1]]
    print("all passed" if not bad else f"{len(bad)} FAILED")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
