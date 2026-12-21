#!/usr/bin/env python3
"""Every map kept (owner, 2026-12-21): when the map of this drive is saved by itself, and under which
name (map_store.autosave_due, MapStore.auto_name). NO ROS.

    python3 tools/test_map_autosave.py
"""
import os
import sys
import tempfile
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src", "dagger_bringup"))
from dagger_bringup.map_store import MapStore, autosave_due  # noqa: E402

FIRST, PERIOD = 30.0, 300.0


def due(now, last_try, version, saved):
    return autosave_due(now, 0.0, last_try, version, saved, FIRST, PERIOD)


def main():
    checks = [
        ("nothing drawn yet: not saved", not due(100.0, None, 0, None)),
        ("drawn, but only 10 s old: not yet", not due(10.0, None, 1, None)),
        ("30 s after it started: saved, even standing still", due(30.0, None, 1, None)),
        ("the first try failed: not again for 5 min", not due(60.0, 30.0, 1, None)),
        ("... then again", due(331.0, 30.0, 1, None)),
        ("saved, unchanged since: never again", not due(10_000.0, 30.0, 1, 1)),
        ("changed, but saved 2 min ago: wait", not due(150.0, 30.0, 5, 1)),
        ("changed and 5 min since: saved", due(330.0, 30.0, 5, 1)),
        ("period 0: never by itself", not autosave_due(1e6, 0.0, None, 9, None, FIRST, 0.0)),
    ]
    with tempfile.TemporaryDirectory() as d:
        store = MapStore(d)
        t = time.mktime((2026, 12, 21, 11, 40, 0, 0, 0, -1))
        first = store.auto_name(t)
        checks.append(("named for when the drive began", first == "Drive 21 Dec 11h40"))
        checks.append(("a plain file name (MapStore.safe_name keeps it)", store.safe_name(first) == first))
        for ext in (".yaml", ".pgm"):
            open(os.path.join(d, first + ext), "w").write("x")
        checks.append(("the same minute again: ' 2'", store.auto_name(t) == "Drive 21 Dec 11h40 2"))
    for what, ok in checks:
        print(("ok    " if ok else "FAIL  ") + what)
    bad = [c for c in checks if not c[1]]
    print("all passed" if not bad else f"{len(bad)} FAILED")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
