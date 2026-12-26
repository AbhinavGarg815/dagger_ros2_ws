"""Saved routes, the recorder, and the route arithmetic. NO ROS, NO SOCKETS.

Routes are made in the app by driving (Phase 3, docs/proposals/phase3-routes.md
in DaggerGCS): while the operator drives with the sticks, the Recorder keeps a
point every `record_point_spacing_m` (and at sharp turns); Save puts them in the
RouteStore, one JSON file per route, so a route survives a gateway restart.
Missions also come planned on the app's map (SaveRoute) or from the autopilot,
as QGroundControl left it (ImportMission: mission_waypoints below).

Points are WGS-84 (lat, lon). Turning them into Nav2 goals is route_executor's
job (ROS); everything here is tested offline by test/test_routes.py.
"""
import json
import math
import os
import time
import uuid

from . import api_pb2 as pb

A, E2 = 6378137.0, 6.69437999014e-3  # WGS-84, as tools/gps_goal.py


def ll_to_en(lat, lon, lat0, lon0):
    """East/North metres of (lat, lon) relative to (lat0, lon0) (tools/gps_goal.py)."""
    p = math.radians(lat0)
    s = 1 - E2 * math.sin(p) ** 2
    m = A * (1 - E2) / s ** 1.5
    n = A / math.sqrt(s)
    return math.radians(lon - lon0) * n * math.cos(p), math.radians(lat - lat0) * m


def en_to_ll(east, north, lat0, lon0):
    """ll_to_en backwards: (lat, lon) east/north metres from (lat0, lon0)."""
    p = math.radians(lat0)
    s = 1 - E2 * math.sin(p) ** 2
    m = A * (1 - E2) / s ** 1.5
    n = A / math.sqrt(s)
    return lat0 + math.degrees(north / m), lon0 + math.degrees(east / (n * math.cos(p)))


def distance_m(a, b):
    e, n = ll_to_en(b[0], b[1], a[0], a[1])
    return math.hypot(e, n)


def path_length(points, dist=distance_m):
    """Along the points: lat/lon (distance_m), or pass math.dist for (x, y) in metres."""
    return sum(dist(a, b) for a, b in zip(points, points[1:]))


# MAVLink mission items (MAV_CMD / MAV_FRAME) that ImportMission keeps: a
# waypoint with a position. Speed changes, loiters, return-to-launch and the
# rest are left out; Nav2 drives between the positions as for any route.
MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_SPLINE_WAYPOINT = 82
POSITION_COMMANDS = (MAV_CMD_NAV_WAYPOINT, MAV_CMD_NAV_SPLINE_WAYPOINT)
GLOBAL_FRAMES = (0, 3, 5, 6, 10, 11)   # GLOBAL, GLOBAL_RELATIVE_ALT, their _INT and _TERRAIN forms


def mission_waypoints(items):
    """The positions to drive, in order, from the autopilot's mission.

    `items` are (frame, command, lat, lon) in the order of MAVROS'
    /mavros/mission/waypoints. ArduPilot keeps its home point as item 0: left
    out. So is everything that is not a waypoint with a position. The fake
    rover in DaggerGCS uses the same rule.
    """
    return [(lat, lon) for frame, command, lat, lon in list(items)[1:]
            if command in POSITION_COMMANDS and frame in GLOBAL_FRAMES
            and math.isfinite(lat) and math.isfinite(lon) and (lat, lon) != (0.0, 0.0)]


# Return to Home (DaggerGCS docs/proposals/operating-modes.md, owner 2026-10-13):
# back along the rover's own trail.
TRAIL_STEP_M = 1.0          # the trail keeps a point every metre driven
HOME_POINT_SPACING_M = 3.0  # the way home: a point every 3 m of trail
LOOP_CUT_M = 2.0            # where the trail comes back this close, the loop is skipped


class Trail:
    """Where the rover has been since home, a point every TRAIL_STEP_M -- in lat/lon,
    and in odom too (Step D3): the way home with no GPS is driven on odometry."""

    def __init__(self, home, home_odom=None):
        self.home = tuple(home)
        self.points = [self.home]
        self.home_odom = tuple(home_odom) if home_odom is not None else None
        self.odom = [self.home_odom] if self.home_odom is not None else []

    def add(self, lat, lon):
        if distance_m(self.points[-1], (lat, lon)) >= TRAIL_STEP_M:
            self.points.append((lat, lon))

    def add_odom(self, x, y):
        if not self.odom:
            self.home_odom = (x, y)          # home set with no odometry yet: its first point
            self.odom = [self.home_odom]
        elif math.dist(self.odom[-1], (x, y)) >= TRAIL_STEP_M:
            self.odom.append((x, y))

    def reset(self):
        """Home again: the trail starts over."""
        self.points = [self.home]
        self.odom = [self.home_odom] if self.home_odom is not None else []


def home_path(trail, here, dist=distance_m):
    """The way home: from `here` back along `trail` (oldest first, trail[0] = home),
    loops skipped, a point every HOME_POINT_SPACING_M, ending exactly at home.
    dist: distance_m for lat/lon, math.dist for odom (x, y)."""
    back = [tuple(here)] + list(reversed(trail))
    out, i = [back[0]], 0
    while i < len(back) - 1:
        # jump to the last trail point that comes back near this one (a loop), else the next
        near = [k for k in range(i + 2, len(back)) if dist(back[k], back[i]) < LOOP_CUT_M]
        i = near[-1] if near else i + 1
        if i == len(back) - 1 or dist(back[i], out[-1]) >= HOME_POINT_SPACING_M:
            out.append(back[i])
    return out[1:] or [tuple(trail[0])]


WAY_LOOK_AHEAD = 40     # Go to a place: how many trail points ahead a straight cut is looked for


def way_to_place(been, here, target, seen, step_m=0.5):
    """Go to a place on a map, seen or not (owner, 2026-12-19): a target where the rover has not been
    is driven to straight -- Nav2 plans it from the live scan (the global costmap keeps no map and
    takes unknown as free) and plans again every second as the rover sees more; a target it has
    seen, the way through what it has seen (way_to)."""
    if not seen(*target):
        return [tuple(target)]
    return way_to(been, here, target, seen, step_m)


def way_to(been, here, target, seen, step_m=0.5):
    """Go to a place on a map (owner, 2026-11-17): straight to `target` when the whole line is
    where the rover has seen (seen(x, y)); else along where it has been (`been`, oldest first),
    from the point of it nearest the rover to the one nearest the target, then to the target --
    each leg cut as far ahead as a straight line stays in what was seen, so no leg crosses the
    unseen. Ends exactly at the target. Map (x, y) throughout."""
    here, target = tuple(here), tuple(target)

    def clear(p, q):
        n = max(1, int(math.dist(p, q) / step_m))
        return all(seen(p[0] + (q[0] - p[0]) * k / n, p[1] + (q[1] - p[1]) * k / n) for k in range(n + 1))

    if not been or clear(here, target):
        return [target]
    a = min(range(len(been)), key=lambda k: math.dist(been[k], here))
    b = min(range(len(been)), key=lambda k: math.dist(been[k], target))
    pts = [tuple(p) for p in (been[a:b + 1] if a <= b else reversed(been[b:a + 1]))] + [target]
    out, cur, i = [], here, 0
    while i < len(pts):
        # the furthest point ahead with a clear line from here; the next one when none is clear
        j = next((k for k in range(min(len(pts) - 1, i + WAY_LOOK_AHEAD), i - 1, -1) if clear(cur, pts[k])), i)
        out.append(pts[j])
        cur, i = pts[j], j + 1
    return out


# The waypoint check: OccupancyGrid values from a Nav2 costmap. 100 lethal, 99
# inscribed (the rover's footprint would touch something): Theta* refuses a goal
# there ("Either of the start or goal pose are an obstacle!", 2026-10-13).
BLOCKED_COST = 99
NUDGE_M = 1.0


def clear_spot(cost_at, cx, cy, radius_cells):
    """The nearest cell to (cx, cy), within radius_cells, whose cost is known and
    under BLOCKED_COST -- or None. cost_at(x, y) gives -1 outside the grid / unknown.
    (cx, cy) itself counts when clear."""
    c = cost_at(cx, cy)
    if 0 <= c < BLOCKED_COST or c < 0:
        return cx, cy
    best = None
    for dy in range(-radius_cells, radius_cells + 1):
        for dx in range(-radius_cells, radius_cells + 1):
            d2 = dx * dx + dy * dy
            if d2 > radius_cells * radius_cells or (best is not None and d2 >= best[0]):
                continue
            v = cost_at(cx + dx, cy + dy)
            if 0 <= v < BLOCKED_COST:
                best = (d2, cx + dx, cy + dy)
    return None if best is None else (best[1], best[2])


class HomeStore:
    """Home kept across restarts (owner, 2026-10-23): one small JSON file, written atomically.
    A missing or damaged file is no home, never fatal."""

    def __init__(self, path):
        self.path = os.path.expanduser(path)

    def load(self):
        try:
            with open(self.path, encoding="utf-8") as f:
                d = json.load(f)
            lat, lon = float(d["lat"]), float(d["lon"])
        except (OSError, ValueError, KeyError, TypeError):
            return None
        return (lat, lon) if math.isfinite(lat) and math.isfinite(lon) else None

    def load_map(self):
        """Home on a saved map (indoors, Step D2+): (map name, x, y on the map), or None."""
        try:
            with open(self.path, encoding="utf-8") as f:
                d = json.load(f)
            name, x, y = str(d["map"]), float(d["x"]), float(d["y"])
        except (OSError, ValueError, KeyError, TypeError):
            return None
        return (name, x, y) if name and math.isfinite(x) and math.isfinite(y) else None

    def save(self, lat, lon):
        self._write({"lat": lat, "lon": lon, "saved_ms": wall_ms()})

    def save_map(self, name, x, y):
        self._write({"map": name, "x": x, "y": y, "saved_ms": wall_ms()})

    def _write(self, d):
        os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(d, f)
        os.replace(tmp, self.path)


class MapTrail:
    """Where the rover has been on one saved map, (x, y) on it, a point every TRAIL_STEP_M
    (Step D2+, home indoors): recorded while it is found on the map in use, so the way home
    can be driven on the map. points[0] is home when home is on this map."""

    MAX_POINTS = 3000

    def __init__(self, name, start=None):
        self.name = name
        self.points = [tuple(start)] if start is not None else []

    def add(self, x, y):
        if not self.points or math.dist(self.points[-1], (x, y)) >= TRAIL_STEP_M:
            self.points.append((x, y))
            if len(self.points) > self.MAX_POINTS:      # keep where it started (home), drop the oldest after
                del self.points[1]


def wall_ms():
    return int(time.time() * 1000)


def map_to_odom(slam, odom):
    """Where the map lies in odom, from the rover's pose in both at the same moment:
    slam = (x, y, yaw) on the map, odom = (x, y, yaw) in odom. Returns (tx, ty, th)
    with p_odom = R(th) * p_map + (tx, ty) -- a map mission's goals go to Nav2 in odom
    this way (Step D1), so neither the GPS error nor the GPS map frame moves them."""
    th = odom[2] - slam[2]
    c, s = math.cos(th), math.sin(th)
    return odom[0] - (c * slam[0] - s * slam[1]), odom[1] - (s * slam[0] + c * slam[1]), th


def apply(t, x, y):
    """p_odom for a map point, given map_to_odom's (tx, ty, th)."""
    c, s = math.cos(t[2]), math.sin(t[2])
    return t[0] + c * x - s * y, t[1] + s * x + c * y


def odom_to_map(t, x, y):
    """apply() backwards: a point in odom on the map, given map_to_odom's (tx, ty, th)."""
    c, s = math.cos(t[2]), math.sin(t[2])
    dx, dy = x - t[0], y - t[1]
    return c * dx + s * dy, -s * dx + c * dy


# The rover's plan as the app draws it (owner, 2026-10-23: the planned path instead of straight
# lines): Nav2's /plan, a point every few centimetres, cut to its corners.
PLAN_TOL_M = 0.1
PLAN_MAX_POINTS = 200


def simplify(points, tol_m=PLAN_TOL_M, max_points=PLAN_MAX_POINTS):
    """The corners of a path of (x, y) metres: every point dropped is within `tol_m` of what is
    kept (Douglas-Peucker); both ends kept; at most `max_points` (then the first ones and the end)."""
    pts = list(points)
    if len(pts) <= 2:
        return pts
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        a, b = stack.pop()
        far, at = -1.0, None
        for k in range(a + 1, b):
            d = _seg_dist(pts[k], pts[a], pts[b])
            if d > far:
                far, at = d, k
        if at is not None and far > tol_m:
            keep[at] = True
            stack += [(a, at), (at, b)]
    out = [p for p, k in zip(pts, keep) if k]
    return out if len(out) <= max_points else out[:max_points - 1] + [out[-1]]


def ll_to_odom(points, snap):
    """GPS points as odom (x, y), with GPS lost (Step D3), from the last good moment:
    snap = ((lat, lon) of the fix, (x, y) of the autopilot's local position -- the GPS
    map frame, where tools/gps_goal.py puts lat/lon goals -- and map->odom as
    (tx, ty, th), p_odom = R(th) * p_map + t). Odom does not jump when GPS goes, so
    the goals stay where they were; they drift with odometry (~1 % of distance)."""
    (lat0, lon0), (lx, ly), t = snap
    out = []
    for lat, lon in points:
        de, dn = ll_to_en(lat, lon, lat0, lon0)
        out.append(apply(t, lx + de, ly + dn))
    return out


def odom_to_ll(x, y, snap):
    """ll_to_odom backwards, for one point: where the rover is, worked out from odom."""
    (lat0, lon0), (lx, ly), (tx, ty, th) = snap
    c, s = math.cos(th), math.sin(th)
    dx, dy = x - tx, y - ty
    mx, my = c * dx + s * dy, -s * dx + c * dy       # R(th)^T (p_odom - t)
    return en_to_ll(mx - lx, my - ly, lat0, lon0)


class Route:
    """A saved route: points (lat, lon) in driving order. A map mission (Step D1)
    also has the map it belongs to and its points ON that map (x, y), which are
    what is driven; its lat/lon are for drawing and progress. On a map that is not
    placed (Step D2) there is no lat/lon: `pic`, the points in metres on the map's
    picture, is what the app draws, and `points` is empty."""

    def __init__(self, rid, name, points, created_ms, map_name="", xy=None, pic=None, headings=None):
        self.id, self.name, self.points, self.created_ms = rid, name, list(points), created_ms
        self.map_name, self.xy = map_name, [tuple(p) for p in xy] if xy else None
        self.pic = [tuple(p) for p in pic] if pic else None
        # The way to face at each point (owner, 2026-12-23): degrees clockwise from north -- on a map
        # that is not placed, from its picture's up -- or None: no turn there. None: none at all.
        self.headings = list(headings) if headings and any(h is not None for h in headings) else None

    def heading(self, i):
        return self.headings[i] if self.headings and i < len(self.headings) else None

    def summary(self):
        if self.pic:
            r = pb.RouteSummary(id=self.id, name=self.name, created_at_ms=self.created_ms,
                                length_m=round(path_length(self.pic, math.dist), 2), map_name=self.map_name)
            for i, (x, y) in enumerate(self.pic):
                w = r.waypoints.add(map_x_m=x, map_y_m=y)
                if self.heading(i) is not None:
                    w.heading_deg = self.heading(i)
            return r
        r = pb.RouteSummary(id=self.id, name=self.name, length_m=round(path_length(self.points), 2),
                            created_at_ms=self.created_ms, map_name=self.map_name)
        for i, (lat, lon) in enumerate(self.points):
            w = r.waypoints.add(latitude_deg=lat, longitude_deg=lon)
            if self.heading(i) is not None:
                w.heading_deg = self.heading(i)
        return r

    def to_json(self):
        d = {"id": self.id, "name": self.name, "created_ms": self.created_ms,
             "points": [[lat, lon] for lat, lon in self.points]}
        if self.map_name:
            d["map"], d["xy"] = self.map_name, [[x, y] for x, y in self.xy]
        if self.pic:
            d["pic"] = [[x, y] for x, y in self.pic]
        if self.headings:
            d["headings"] = self.headings
        return d

    @staticmethod
    def from_json(d):
        return Route(d["id"], d["name"], [tuple(p) for p in d["points"]], int(d["created_ms"]),
                     d.get("map", ""), d.get("xy"), d.get("pic"), d.get("headings"))


class RouteStore:
    """The saved routes, one JSON file each in `folder`. Writes are atomic
    (temp file + rename), so a power cut never leaves half a route."""

    def __init__(self, folder):
        self.folder = os.path.expanduser(folder)
        os.makedirs(self.folder, exist_ok=True)
        self.routes = {}
        for f in sorted(os.listdir(self.folder)):
            if f.endswith(".json"):
                try:
                    with open(os.path.join(self.folder, f), encoding="utf-8") as fh:
                        r = Route.from_json(json.load(fh))
                    self.routes[r.id] = r
                except (OSError, ValueError, KeyError):
                    pass                     # a damaged file is skipped, never fatal

    def all(self):
        return sorted(self.routes.values(), key=lambda r: (r.created_ms, r.id))

    def get(self, rid):
        return self.routes.get(rid)

    def name_taken(self, name):
        return any(r.name == name for r in self.routes.values())

    def suggested_name(self):
        n = len(self.routes) + 1
        while self.name_taken(f"Route {n}"):
            n += 1
        return f"Route {n}"

    def save(self, name, points, map_name="", xy=None, pic=None, headings=None):
        r = Route(f"r-{uuid.uuid4().hex[:8]}", name, points, wall_ms(), map_name, xy, pic, headings)
        path = os.path.join(self.folder, r.id + ".json")
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(r.to_json(), fh)
        os.replace(tmp, path)
        self.routes[r.id] = r
        return r

    def delete(self, rid):
        """Remove a route and its file for good. False when there is no such route."""
        if self.routes.pop(rid, None) is None:
            return False
        try:
            os.remove(os.path.join(self.folder, rid + ".json"))
        except FileNotFoundError:
            pass
        return True


class Recorder:
    """Keeps a point every `spacing_m` of driving, and at sharp turns (a turn of
    more than TURN_DEG once at least TURN_MIN_M from the last point)."""

    TURN_DEG = 30.0
    TURN_MIN_M = 0.5

    def __init__(self, spacing_m):
        self.spacing_m = spacing_m
        self.points = []
        self.here = None

    def add(self, lat, lon):
        p = (lat, lon)
        self.here = p
        if not self.points:
            self.points.append(p)
            return
        d = distance_m(self.points[-1], p)
        if d >= self.spacing_m or (d >= self.TURN_MIN_M and len(self.points) >= 2
                                   and self._turn_deg(p) > self.TURN_DEG):
            self.points.append(p)

    def _turn_deg(self, p):
        a, b = self.points[-2], self.points[-1]
        e1, n1 = ll_to_en(b[0], b[1], a[0], a[1])
        e2, n2 = ll_to_en(p[0], p[1], b[0], b[1])
        d = math.degrees(math.atan2(e2, n2) - math.atan2(e1, n1))
        return abs((d + 180.0) % 360.0 - 180.0)

    def length_m(self):
        pts = self.points + ([self.here] if self.here and self.here != self.points[-1] else [])
        return path_length(pts) if len(pts) >= 2 else 0.0


def progress(points, target, here, start_total_m, dist=distance_m):
    """(fraction 0..1, metres remaining) with the rover at `here` driving to
    points[target]. `start_total_m`: the whole drive as it stood at the start
    (rover to the first point, plus the route). A map mission passes its (x, y) on
    the map, the rover's SLAM pose and dist=math.dist."""
    if here is None or not points:
        return 0.0, 0.0
    left = dist(here, points[target]) + path_length(points[target:], dist)
    frac = 1.0 - left / start_total_m if start_total_m > 0 else 0.0
    return max(0.0, min(1.0, frac)), left


# A window must not end at a point its own path passes before: Nav2's controller judges
# "arrived" against the path's END, and the goal checker (StickyGoalChecker) keeps a goal
# position once it has been within 0.4 m of it. A mission 10 m out then back to 5 m drove
# past the 5 m point on its way out, turned to its heading and "finished" there (owner,
# 2026-10-23). Such a point starts the next window instead, after the one before is reached.
PASSED_CLEAR_M = 1.5

# A window must not run THROUGH a point where the route turns back: Nav2 drops a point it
# passes through only within 0.7 m of it (RemovePassedGoals), and until then its path runs
# out to the point and back again. Stopped 1.2 m short of the 10 m point after "Carry on",
# the rover turned right, then left, then right on the spot: each new plan put "back" on the
# other side (owner, 2026-10-23). Such a point ends its window, so the goal checker says when
# it is reached; the next window then starts from where the rover stands, one turn to make.
TURN_BACK_DEG = 120.0


def _turn_deg(a, b, c):
    """How far the way a -> b -> c turns at b, in degrees (0 straight on, 180 straight back);
    0 when a -> b is too short to have a direction."""
    ux, uy, vx, vy = b[0] - a[0], b[1] - a[1], c[0] - b[0], c[1] - b[1]
    if math.hypot(ux, uy) < 0.3 or math.hypot(vx, vy) < 1e-6:
        return 0.0
    return abs(math.degrees(math.atan2(ux * vy - uy * vx, ux * vx + uy * vy)))


# A point beyond the window (Nav2 plans only inside its 40 m rolling costmap, +-20 m round the
# rover) is aimed at in steps (owner, 2026-10-23): a 24 m leg on Map 5 was refused, "Goal
# Coordinates were outside map bounds", and the mission paused with "can't find a way".
STONE_BACK_M = 3.0


def cut_at_heading(start, end, yaws):
    """End a window at the first point in points[start:end] with a way to face (owner, 2026-12-23):
    Nav2 turns only at a goal's end, so the rover stops there, turns, and the next window goes on."""
    if yaws:
        for i in range(start, end):
            if i < len(yaws) and yaws[i] is not None:
                return i + 1
    return end


def stepping_stones(here, goal, reach_m, back_m=STONE_BACK_M):
    """Where to aim instead of `goal` when it is beyond `reach_m` of `here` (both (x, y) metres in
    one frame): points on the straight line, `reach_m` along, then nearer by `back_m` each (the
    next is tried when one is on an obstacle). None when the goal is within reach."""
    d = math.dist(here, goal)
    if d <= reach_m:
        return None
    out, r = [], reach_m
    while r > 0.5:
        k = r / d
        out.append((here[0] + k * (goal[0] - here[0]), here[1] + k * (goal[1] - here[1])))
        r -= back_m
    return out


def _seg_dist(p, a, b):
    """Distance from p to the segment a-b (plane, metres)."""
    ax, ay = b[0] - a[0], b[1] - a[1]
    L = ax * ax + ay * ay
    k = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L))
    return math.hypot(p[0] - a[0] - k * ax, p[1] - a[1] - k * ay)


def window(points, start, here, max_m, dist=None, clear_m=PASSED_CLEAR_M, turn_back_deg=TURN_BACK_DEG):
    """Indices points[start:end] to send to Nav2 now: consecutive points from
    `start` while each is within `max_m` of the rover — the global costmap is a
    rolling window (40 m: ~18 m to a goal, tools/gps_goal.py). Always at least
    one point, so a far first point is still tried (Nav2 says if it cannot).
    The window also stops before a point that lies within `clear_m` of the path to
    it (rover -> points[start] -> ...): it would be "reached" on the way (see above),
    and after a point where the way turns back by more than `turn_back_deg` (see above)."""
    end = start + 1
    metric = dist is math.dist            # map missions and odometry: (x, y) metres
    dist = dist or distance_m             # lat/lon; map missions pass math.dist (metres)
    if metric:
        xy = lambda p: (p[0], p[1])  # noqa: E731
    else:
        xy = lambda p: ll_to_en(p[0], p[1], here[0], here[1])  # noqa: E731
    path = [xy(here), xy(points[start])]
    while end < len(points) and dist(here, points[end]) <= max_m:
        q = xy(points[end])
        if any(_seg_dist(q, a, b) < clear_m for a, b in zip(path, path[1:])):
            break
        if _turn_deg(path[-2], path[-1], q) > turn_back_deg:
            break
        path.append(q)
        end += 1
    return start, end
