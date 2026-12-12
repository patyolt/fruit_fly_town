#!/usr/bin/env python3
"""Writes scenes/four_rivers_village.json: the four rivers showcase with a half-size lake and a village.

    python3 scripts/make_four_rivers_village.py

Reads scenes/four_rivers.json and keeps its towers, fruit, flies, trees and settings (fps).
Adds "terrain_options": {"lake_scale": 0.5}, a "village" (fft::Village entries) and its
"roads", and sets the water for the smaller lake: the lake fountain's ring of jets closer in and
slower (lake_jet_ring 0.8, lake_jet_ring_speed 0.85), finer water (smoothing radius 0.3 m,
epsilon scaled with 1/h^2, steps of 1/120 s) and spray. The pine trees are asserted to stand
clear of the village. 18 s of water-only pre-roll, then 45 s of story (PREROLL, FRAMES); a light drifter by the market (BAZAAR_FLY) and the soft
super fruit thrown in at 20 s over a stone hut into the lake (SUPER_FRUIT, check_super).

The village is a promenade: a ring path 4.5 m outside the shore with four foot bridges, a market
square with a hall, a well and two stalls on the east shore, houses and huts in a loose ring with
their doors to the water, a short tower to the south, lanes to the two east towers and down to
the meadow, and a meadow street between the two rows of meadow towers with a spur square to the
facing wall of each. The scene's roads are its whole road system (lake_render adds no automatic
tower network then).

Sites were picked on the terrain's flat ground (height range across a footprint mostly below
0.6 m, nothing on water, mud or rock). Every constraint that can be checked analytically is
asserted (tower, river, shore and fruit-corridor clearances, spacing between buildings, level pads
away from the towers, every building and tower reached by a road, roads clear of buildings and
beside the towers, lanes ending on a road or at a tower wall, bridges square over the channels);
a violation stops the script. Deterministic: the yaw jitter comes from a seeded random.Random.
Pure Python (no numpy).
"""
import json
import math
import os
import random

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
S = 0.5   # terrain_options.lake_scale

# --- catalogue: footprint (x = front/back depth, y = width) of the kinds and variants used
FOOTPRINT = {
    ("crow_step_cottage", 0): (7.4, 8.2), ("crow_step_cottage", 1): (7.4, 8.2),
    ("half_timbered_house", 0): (7.9, 9.1), ("half_timbered_house", 1): (7.9, 9.1), ("half_timbered_house", 2): (7.9, 10.1),
    ("stone_hut", 0): (5.5, 5.5), ("stone_hut", 2): (6.4, 6.4),
    ("short_tower", 0): (10.8, 10.1), ("market_hall", 0): (10.2, 12.6),
    ("well", 0): (2.0, 2.1), ("market_stall", 0): (2.2, 3.0), ("lamp_post", 0): (1.5, 0.4),
}
BUILDINGS = ("crow_step_cottage", "half_timbered_house", "stone_hut", "short_tower", "market_hall")
HOUSES = ("crow_step_cottage", "half_timbered_house")


def footprint(e):
    k = e["kind"]
    if k == "fence":
        return (0.1, float(e["parameter"]))
    if k == "foot_bridge":
        return (e["parameter"] + 2.4, 2.6)
    return FOOTPRINT[(k, e.get("variant", 0) if k in ("crow_step_cottage", "half_timbered_house", "stone_hut") else 0)]


# --- the world
TOWERS = [(-60, -38), (-33, -36), (-8, -40), (-45, -62), (-20, -63), (59, -12), (70, 16)]
TOWER_CLEAR = 22.0
PAD_TOWER_CLEAR = 15.0      # level pads fade out within 12-15 m of a tower centre
LAMP_TOWER_CLEAR = 17.0     # a lamp's pad reaches 1.8 m from its centre
FRUIT_P0 = (-46.0, 38.6)
_fd = math.hypot(33.6, -15.9)
FRUIT_DIR = (33.6 / _fd, -15.9 / _fd)
FRUIT_HALF = 2.5            # 5 m wide corridor
RIVERS = {  # upstream direction u, channel half-width (west: the outlet below the waterfall)
    "west": ((-1.0, 0.0), 4.0),
    "north": ((-0.2, 0.9798), 3.0),
    "northeast": ((0.64, 0.7684), 3.0),
    "southeast": ((0.76, -0.6499), 3.0),
}
MOUTH_T = {"west": 21.8, "north": 15.5, "northeast": 17.3, "southeast": 17.9}   # at lake_scale 0.5
WEST_POOL_T, WEST_POOL_R = 65.0, 8.0   # plunge pool; rocky gorge for t > 56

# The super fruit: a soft ball (radius 1 m) thrown in at 20 s from 30 m above the low hills north
# of the lake. It bounces on the north-west shore (its first rebound arc over a stone hut, the
# second impact beyond it, the third on the promenade), hops into the lake and is every fly's
# target from the moment it appears (docs/FLIES.md). Start and velocity were tuned in runs
# without water (village_review/SUPER_FRUIT_TEST); SUPER_TRACK is the ground track measured there
# (start, the centre at the three impacts, where it lands in the lake) and SUPER_ARC the first
# rebound (centre height at impact 1, then the apex: m along the track from impact 1, height).
SUPER_MATERIAL = {"type": "DEFORMABLE", "density": 700.0, "youngs_modulus": 1.0e6, "poisson_ratio": 0.3,
                  "damping": 0.0, "friction": 0.5}
SUPER_FRUIT = {"id": "super-fruit", "kind": "fruit", "shape": "sphere", "material": "super_fruit_flesh",
               "radius": 1.0, "position": [-17.44, 67.48, 31.7], "velocity": [-0.489, -13.991, -8.0],
               "spawn_time": 20.0, "super": True}   # 20 s after the flies start (+ PREROLL below)
SUPER_TRACK = [(-17.44, 67.48), (-18.3, 42.8), (-15.4, 25.2), (-13.9, 14.9), (-12.7, 7.3)]
SUPER_ARC = (2.6, 9.0, 10.5)
SUPER_HUT = (-17.9, 33.8, -80.0)   # stone hut (variant 0) under the first rebound: x, y, yaw
SUPER_HUT_BASE, HUT_HEIGHT = 0.77, 3.7   # its level pad's height (measured), roof top above it
BALL_CLEAR = 2.5    # m from the ball's surface to every other entry, trees and the hut's walls
# A light drifter (it eats the stall fruit and only nudges the stalls; 150 kg pushed a stall's roof
# 0.2 m) by the south-east foot bridge, in sight of the market stalls' fruit
BAZAAR_FLY = {"id": "fly-bazaar", "kind": "fly", "fly_type": "drifter", "shape": "sphere", "radius": 0.2,
              "mass": 44, "position": [19.5, -8.5, 3.0]}
# The story starts PREROLL seconds into the run: until then only the water moves (it needs about
# 3 s to settle from its start block; the rest is footage for an opening camera wander through
# the town). The flies wait in place until PREROLL (settings.fly_start_time), the rolling apple
# appears then (spawn_time), the super fruit 20 s
# later; story second s is run second s + PREROLL.
PREROLL = 18.0
STORY = 45.0        # s: the super fruit is eaten at about 37 s, the grown fly gets 8 s
FRAMES = int(round((PREROLL + STORY) * 30)) + 1


def bend(t):
    return 1.5 * math.sin((t - 42) * 0.075)


def river_pt(name, t):
    (ux, uy), _ = RIVERS[name]
    b = bend(t)
    return (t * ux - b * uy, t * uy + b * ux)


def river_tangent(name, t):
    (ux, uy), _ = RIVERS[name]
    db = 1.5 * 0.075 * math.cos((t - 42) * 0.075)
    tx, ty = ux - db * uy, uy + db * ux
    n = math.hypot(tx, ty)
    return (tx / n, ty / n)


def river_halfwidth(name, t):
    if name == "west" and t > WEST_POOL_T - 9:
        return WEST_POOL_R
    return RIVERS[name][1]


def channel_gap(x, y):
    """Smallest distance from (x, y) to any river channel edge outside the lake (negative inside)."""
    best = 1e9
    for name in RIVERS:
        (ux, uy), _ = RIVERS[name]
        t0 = max(MOUTH_T[name] - 2, x * ux + y * uy - 14)
        t1 = min(110.0, x * ux + y * uy + 14)
        t = t0
        while t <= t1:
            px, py = river_pt(name, t)
            d = math.hypot(x - px, y - py) - river_halfwidth(name, t)
            best = min(best, d)
            t += 0.25
    return best


def ellipse_e(x, y):
    th = math.atan2(y, x)
    return math.hypot(x / (40 * S), y / (28 * S)) * (1 + .018 * math.sin(3 * th) + .012 * math.cos(5 * th))


SHORE = []
for _k in range(720):
    _th = 2 * math.pi * _k / 720
    _r = 1 / (math.hypot(math.cos(_th) / (40 * S), math.sin(_th) / (28 * S))
              * (1 + .018 * math.sin(3 * _th) + .012 * math.cos(5 * _th)))
    SHORE.append((_r * math.cos(_th), _r * math.sin(_th)))


def shore_gap(x, y):
    """Distance from (x, y) to the lake shore, negative inside the lake."""
    d = min(math.hypot(x - px, y - py) for px, py in SHORE)
    return -d if ellipse_e(x, y) < 1 else d


def nearest_shore(x, y):
    return min(SHORE, key=lambda p: math.hypot(x - p[0], y - p[1]))


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    ll = dx * dx + dy * dy
    t = 0 if ll == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / ll))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def fruit_corridor():
    """Segment of the fruit's path from up the hill to where it reaches the lake shore."""
    x0, y0 = FRUIT_P0[0] - 30 * FRUIT_DIR[0], FRUIT_P0[1] - 30 * FRUIT_DIR[1]
    # it ends where it reaches the water: entering the lake, or (if the line only grazes the lake)
    # where it passes closest to the shore
    t, best = 0.0, (1e9, 0.0)
    while t < 150:
        e = ellipse_e(FRUIT_P0[0] + t * FRUIT_DIR[0], FRUIT_P0[1] + t * FRUIT_DIR[1])
        if e < best[0]:
            best = (e, t)
        if e <= 1:
            break
        t += 0.1
    t = best[1]
    return (x0, y0), (FRUIT_P0[0] + t * FRUIT_DIR[0], FRUIT_P0[1] + t * FRUIT_DIR[1])


# --- geometry of entries
def corners(x, y, yaw_deg, fx, fy):
    c, s_ = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    hx, hy = fx / 2, fy / 2
    return [(x + c * lx - s_ * ly, y + s_ * lx + c * ly) for lx, ly in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]


def boundary(poly, step=0.5):
    pts = []
    for k in range(len(poly)):
        (ax, ay), (bx, by) = poly[k], poly[(k + 1) % len(poly)]
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        pts += [(ax + (bx - ax) * i / n, ay + (by - ay) * i / n) for i in range(n)]
    return pts


def point_in_poly(p, poly):
    x, y = p
    inside = False
    for k in range(len(poly)):
        (ax, ay), (bx, by) = poly[k], poly[(k + 1) % len(poly)]
        if (ay > y) != (by > y) and x < (bx - ax) * (y - ay) / (by - ay) + ax:
            inside = not inside
    return inside


def poly_gap(p, q):
    """Clear distance between two convex polygons (0 if they overlap)."""
    if any(point_in_poly(v, q) for v in p) or any(point_in_poly(v, p) for v in q):
        return 0.0
    best = 1e9
    for k in range(len(p)):
        a, b = p[k], p[(k + 1) % len(p)]
        for v in q:
            best = min(best, seg_dist(v[0], v[1], a[0], a[1], b[0], b[1]))
    for k in range(len(q)):
        a, b = q[k], q[(k + 1) % len(q)]
        for v in p:
            best = min(best, seg_dist(v[0], v[1], a[0], a[1], b[0], b[1]))
    return best


def polyline_gap(poly, pts):
    """Distance from a polygon to a polyline (0 if they intersect)."""
    if any(point_in_poly(v, poly) for v in pts):
        return 0.0
    best = 1e9
    for a, b in zip(pts[:-1], pts[1:]):
        for v in poly:
            best = min(best, seg_dist(v[0], v[1], a[0], a[1], b[0], b[1]))
        for k in range(len(poly)):
            c, d = poly[k], poly[(k + 1) % len(poly)]
            for v in (a, b):
                best = min(best, seg_dist(v[0], v[1], c[0], c[1], d[0], d[1]))
            # crossing segments
            if _cross(a, b, c, d):
                return 0.0
    return best


def _cross(a, b, c, d):
    def o(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return o(a, b, c) * o(a, b, d) < 0 and o(c, d, a) * o(c, d, b) < 0


def bearing(ax, ay, bx, by):
    return math.degrees(math.atan2(by - ay, bx - ax))


def front(e, off=0.0):
    """Middle of an entry's front (local +x) side, moved `off` metres out along its facing."""
    fx, _ = footprint(e)
    x, y = e["position"]
    c, s_ = math.cos(math.radians(e["yaw_degrees"])), math.sin(math.radians(e["yaw_degrees"]))
    return (x + c * (fx / 2 + off), y + s_ * (fx / 2 + off))


def along_front(e, off, toward, ext=0.0):
    """Two points `off` m in front of entry e, level with its two front corners (`ext` m beyond
    them), ordered so that the second is nearer `toward` (a lane running along the front)."""
    _, fy = footprint(e)
    c, s_ = math.cos(math.radians(e["yaw_degrees"])), math.sin(math.radians(e["yaw_degrees"]))
    fx_, fy_ = front(e, off)
    h = fy / 2 + ext
    pts = [(fx_ - s_ * h, fy_ + c * h), (fx_ + s_ * h, fy_ - c * h)]
    pts.sort(key=lambda p: -math.hypot(p[0] - toward[0], p[1] - toward[1]))
    return pts


def chaikin(pts, rounds=1):
    """Corner cutting (Chaikin): rounder bends, same end points, straight runs keep their line."""
    for _ in range(rounds):
        out = [pts[0]]
        for (ax, ay), (bx, by) in zip(pts[:-1], pts[1:]):
            out += [(.75 * ax + .25 * bx, .75 * ay + .25 * by), (.25 * ax + .75 * bx, .25 * ay + .75 * by)]
        pts = out[:1] + out[2:-1] + [pts[-1]]
    return pts


def polyline_dist(px, py, pts):
    return min(seg_dist(px, py, a[0], a[1], b[0], b[1]) for a, b in zip(pts[:-1], pts[1:]))


def nearest_point(px, py, pts):
    """Nearest point to (px, py) on the polyline pts."""
    best = (1e9, None)
    for (ax, ay), (bx, by) in zip(pts[:-1], pts[1:]):
        dx, dy = bx - ax, by - ay
        ll = dx * dx + dy * dy
        t = 0 if ll == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / ll))
        q = (ax + t * dx, ay + t * dy)
        d = math.hypot(px - q[0], py - q[1])
        if d < best[0]:
            best = (d, q)
    return best[1]


def pad_rect(e):
    """The level pad's rectangle (SceneIO villagePads: footprint plus 1 m for buildings, 0.75 m
    for props; 0.1 m spare for the measured parts)."""
    fx, fy = footprint(e)
    m = 1.0 if e["kind"] in BUILDINGS else 0.85
    return corners(e["position"][0], e["position"][1], e["yaw_degrees"], fx + 2 * m, fy + 2 * m)


# Meadow roads: a street between the two rows of meadow towers and a short spur square to the
# facing wall of each.
TOWER_YAW = {(-60, -38): 8.0, (-33, -36): -6.0, (-8, -40): 13.0, (-45, -62): -12.0, (-20, -63): 4.0,
             (59, -12): -9.0, (70, 16): 15.0}   # degrees, as in TowerTown
TOWER_SIZE = (10.8, 10.1)     # roof boards 10.8 m along the local x, walls 10.08 m square
STREET_W, SPUR_W = 3.8, 2.8
SPUR_END = 5.8                # m from the tower centre: the pavement meets the wall
STREET_GRASS = 2.5            # m of grass between the street's edge and any tower
STREET = [(-63.5, -48.4), (-52.0, -49.6), (-40.0, -50.8), (-28.0, -50.4), (-16.0, -51.4)]


def tower_poly(t):
    return corners(t[0], t[1], TOWER_YAW[t], *TOWER_SIZE)


def spur(t, street, side):
    """A spur from the street square to the middle of tower t's wall facing it (`side` -1: the
    tower's south wall, +1: north), ending SPUR_END m from the centre: (street point, wall end)."""
    c, s_ = math.cos(math.radians(TOWER_YAW[t])), math.sin(math.radians(TOWER_YAW[t]))
    nx, ny = -side * s_, side * c   # local -y (south) or +y (north) wall normal
    end = (t[0] + nx * SPUR_END, t[1] + ny * SPUR_END)
    d = SPUR_END
    while polyline_dist(t[0] + nx * d, t[1] + ny * d, street) > 0.02 and d < 40:
        d += 0.01
    return [(t[0] + nx * d, t[1] + ny * d), end]


def on_street(street, p, inset=0.0):
    """Where a lane coming from p meets the street: the nearest point of its centreline, moved
    `inset` m back towards p (a narrower road's end cap kept on a wider road)."""
    q = nearest_point(p[0], p[1], street)
    d = math.hypot(p[0] - q[0], p[1] - q[1])
    k = min(inset, d) / d if d > 0 else 0
    return (q[0] + (p[0] - q[0]) * k, q[1] + (p[1] - q[1]) * k)


# --- the village builder
class Village:
    def __init__(self):
        self.rng = random.Random("village-promenade-0.50")
        self.entries = []   # scene entries (dicts) in order
        self.meta = []      # per entry: {"poly", "yard", "on_square"}
        self.roads = []
        self.road_owner = []  # per road: the entry a door path belongs to, else None
        self.joins = []       # (road, point) that must end on another road or at a tower wall
        self.street = None    # index of the meadow street
        self.fruit_toggle = 0

    # entries ------------------------------------------------------------------------------
    def add(self, kind, x, y, yaw=0.0, variant=None, parameter=None, fruit=0, on_square=False, jitter=0.0):
        if jitter:
            yaw += self.rng.uniform(-jitter, jitter)
        e = {"kind": kind}
        if variant is not None:
            e["variant"] = variant
        e["position"] = [round(x, 2), round(y, 2)]
        e["yaw_degrees"] = round(((yaw + 180) % 360) - 180, 1)
        if parameter is not None:
            e["parameter"] = parameter
        if fruit:
            e["fruit"] = fruit
        fx, fy = footprint(e)
        self.entries.append(e)
        self.meta.append({"poly": corners(x, y, e["yaw_degrees"], fx, fy), "yard": None, "on_square": on_square})
        return e

    def garden(self, e, depth, width, side, shift):
        """Three fence runs around a yard of `depth` x `width` m beside the house: square off its
        side wall ("left" +y / "right" -y), the yard running from the back corner `width` m
        towards the front, moved `shift` m to the front."""
        fx, fy = footprint(e)
        x, y = e["position"]
        yaw = e["yaw_degrees"]
        c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))

        def loc(lx, ly):
            return x + c * lx - s_ * ly, y + s_ * lx + c * ly
        k = 1 if side == "left" else -1
        wall = k * (fy / 2 + 0.3)
        out = wall + k * depth
        lx0, lx1 = -fx / 2 + shift, -fx / 2 + shift + width
        for lx in (lx0, lx1):    # runs square off the side wall
            px, py = loc(lx, (wall + out) / 2)
            self.add("fence", px, py, yaw, parameter=round(depth, 1))
        px, py = loc((lx0 + lx1) / 2, out)
        self.add("fence", px, py, yaw + 90, parameter=round(width, 1))
        self.meta[self.entries.index(e)]["yard"] = [loc(lx0, wall), loc(lx0, out), loc(lx1, out), loc(lx1, wall)]

    def road(self, pts, width, owner=None):
        self.roads.append({"points": [[round(px, 2), round(py, 2)] for px, py in pts], "width": width})
        self.road_owner.append(owner)
        return pts

    def road_edge_gap(self, px, py):
        """Distance from (px, py) to the nearest road's edge (negative on a road)."""
        return min(polyline_dist(px, py, r["points"]) - r["width"] / 2 for r in self.roads)

    def door_path(self, i, width=2.4):
        """A footpath from the middle of entry i's front to the nearest road (its centreline), unless
        the front already touches pavement. It leaves the door straight out; when the road lies off
        to the side it bends once, 3 m out."""
        e = self.entries[i]
        if self.road_edge_gap(*front(e)) <= 1.5:
            return None
        start = front(e, 0.25 + width / 2)
        pts = [start]

        def join(p):   # on the nearest road: its centreline, or 1 m inside the edge of a wide one
            r = min(self.roads, key=lambda r: polyline_dist(p[0], p[1], r["points"]) - r["width"] / 2)
            q = nearest_point(p[0], p[1], r["points"])
            d = math.hypot(p[0] - q[0], p[1] - q[1])
            k = min(d, max(0.0, r["width"] / 2 - 1.0)) / d if d > 0 else 0
            return (q[0] + (p[0] - q[0]) * k, q[1] + (p[1] - q[1]) * k)
        end = join(start)
        ang = abs((bearing(start[0], start[1], end[0], end[1]) - e["yaw_degrees"] + 180) % 360 - 180)
        if ang > 35:
            mid = front(e, 3.0)
            end = join(mid)
            pts.append(mid)
        return self.road(pts + [end], width, owner=i)

    def bridge(self, river, t, flip=False):
        """Foot bridge square across `river` at centreline parameter t. Returns the two approach
        points (on the dry banks just beyond the abutments) for the road polyline, in crossing order."""
        cx, cy = river_pt(river, t)
        tx, ty = river_tangent(river, t)
        nx, ny = -ty, tx
        if flip:
            nx, ny = -nx, -ny
        span = 13 if river == "west" else 10
        self.add("foot_bridge", cx, cy, math.degrees(math.atan2(ny, nx)), parameter=span)
        self.meta[-1]["bridge"] = (river, t)
        h = span / 2 + 1.2 + 0.8
        return [(cx - h * nx, cy - h * ny), (cx + h * nx, cy + h * ny)]

    def lamps(self, pts, width, side, spacing=15.0, start=4.0, end=3.0, skip=(), water=2.5):
        """Lamp posts along a road polyline about every `spacing` m (never closer), on `side` (+1
        left, -1 right of the direction of travel), arm towards the road. A spot is passed over
        (and the next free one taken) when it is on another road, by the water, against an entry
        or rejected by one of the `skip` callables (x, y) -> True."""
        off = width / 2 + 1.3
        lens = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:])]
        total = sum(lens)
        d, last = start, None
        while d <= total - end:
            k, acc = 0, 0.0
            while acc + lens[k] < d:
                acc += lens[k]
                k += 1
            (ax, ay), (bx, by) = pts[k], pts[k + 1]
            ux, uy = (bx - ax) / lens[k], (by - ay) / lens[k]
            px, py = ax + ux * (d - acc), ay + uy * (d - acc)
            lx, ly = px - side * uy * off, py + side * ux * off
            if (last is None or d - last >= spacing) and self._lamp_ok(lx, ly, skip, water):
                self.add("lamp_post", lx, ly, bearing(lx, ly, px, py))
                last = d
            d += 0.5

    def _lamp_ok(self, x, y, skip, water):
        if any(f(x, y) for f in skip):
            return False
        if channel_gap(x, y) < water or shore_gap(x, y) < water:
            return False
        # its level pad (1.5 x 0.95 m half sizes) must stay 15 m from the tower centres
        if min(math.hypot(x - tx, y - ty) for tx, ty in TOWERS) < LAMP_TOWER_CLEAR:
            return False
        for r in self.roads:
            p = r["points"]
            if min(seg_dist(x, y, p[i][0], p[i][1], p[i + 1][0], p[i + 1][1]) for i in range(len(p) - 1)) < r["width"] / 2 + 1.1:
                return False
        box = corners(x, y, 0, 1.6, 1.6)
        for m in self.meta:
            if poly_gap(box, m["poly"]) < 1.2 or (m["yard"] and poly_gap(box, m["yard"]) < 0.5):
                return False
        return True

    def square(self, cx, cy, along_deg, length, width):
        """A paved square: a short wide road, `length` along `along_deg`, `width` across."""
        ux, uy = math.cos(math.radians(along_deg)), math.sin(math.radians(along_deg))
        h = (length - width) / 2 if length > width else 0.01
        self.road([(cx - ux * h, cy - uy * h), (cx + ux * h, cy + uy * h)], width)

    def meadow_roads(self, east):
        """Add the meadow street (through STREET, then ending on another road at `east`) and the
        five spurs; returns the street's points."""
        street = chaikin(STREET + [(-9.0, -52.4), (-3.2, -53.8), east], 2)
        self.road(street, STREET_W)
        self.street = len(self.roads) - 1
        self.joins.append((self.street, len(street) - 1))
        for t in TOWERS:
            if t[0] < 0:
                self.road(spur(t, street, -1 if t[1] > -50 else 1), SPUR_W)
                self.joins += [(len(self.roads) - 1, 0), (len(self.roads) - 1, 1)]
        return street

    # checks ------------------------------------------------------------------------------
    def check(self):
        fail = []
        stats = {"tower": 1e9, "shore": 1e9, "river": 1e9, "between": 1e9, "corridor": 1e9}
        c0, c1 = fruit_corridor()
        for i, (e, m) in enumerate(zip(self.entries, self.meta)):
            k = e["kind"]
            x, y = e["position"]
            tag = "%d %s (%.1f, %.1f)" % (i, k, x, y)
            pts = boundary(m["poly"])
            if m["yard"]:   # a yard's fences are props: their pads keep 3.5 m from the water
                yg = min(min(channel_gap(px, py), shore_gap(px, py)) for px, py in boundary(m["yard"]))
                if yg < 3.5:
                    fail.append(tag + ": yard %.1f m from the water" % yg)
                pts += boundary(m["yard"])
            if k == "foot_bridge":
                river, t = m["bridge"]
                span = e["parameter"]
                if not 8 <= span <= 14:
                    fail.append(tag + ": span %g outside 8-14" % span)
                if span < 2 * river_halfwidth(river, t) + 2:
                    fail.append(tag + ": span %g too short for the channel" % span)
                continue
            own = boundary(m["poly"]) if k in BUILDINGS else pts
            cg = min(channel_gap(px, py) for px, py in own)
            sg = min(shore_gap(px, py) for px, py in own)
            fg = min(seg_dist(px, py, c0[0], c0[1], c1[0], c1[1]) for px, py in pts)
            stats["corridor"] = min(stats["corridor"], fg)
            if fg < FRUIT_HALF:
                fail.append(tag + ": in the fruit corridor (%.1f m)" % fg)
            if k in BUILDINGS:
                td = min(math.hypot(x - tx, y - ty) for tx, ty in TOWERS)
                stats["tower"] = min(stats["tower"], td)
                stats["river"] = min(stats["river"], cg)
                stats["shore"] = min(stats["shore"], sg)
                if td < TOWER_CLEAR:
                    fail.append(tag + ": %.1f m from a tower" % td)
                if cg < 5:
                    fail.append(tag + ": %.1f m from a river channel" % cg)
                if sg < 5:
                    fail.append(tag + ": %.1f m from the shore" % sg)
                if x < -55 and abs(y) < 22:
                    fail.append(tag + ": in the waterfall gorge")
            else:
                if cg < 1.5 or sg < 1.5:
                    fail.append(tag + ": prop on the water's edge (river %.1f, shore %.1f)" % (cg, sg))
                # the whole level pad 15 m from the tower centres, else it cannot be level
                td = min(math.hypot(px - tx, py - ty) for px, py in boundary(pad_rect(e), 0.25) for tx, ty in TOWERS)
                if td < PAD_TOWER_CLEAR:
                    fail.append(tag + ": level pad %.1f m from a tower centre" % td)
                if k == "fence" and e["parameter"] > 8:
                    fail.append(tag + ": fence longer than 8 m")
        # buildings vs buildings (footprints, and yards)
        idx = [i for i, e in enumerate(self.entries) if e["kind"] in BUILDINGS]
        for p in range(len(idx)):
            for q in range(p + 1, len(idx)):
                i, j = idx[p], idx[q]
                g = poly_gap(self.meta[i]["poly"], self.meta[j]["poly"])
                stats["between"] = min(stats["between"], g)
                if g < 7.0:
                    fail.append("buildings %d and %d only %.1f m apart" % (i, j, g))
                for a, b in ((i, j), (j, i)):
                    if self.meta[a]["yard"] and poly_gap(self.meta[a]["yard"], self.meta[b]["poly"]) < 2.5:
                        fail.append("yard of %d against building %d" % (a, b))
        # props vs buildings / props
        props = [i for i, e in enumerate(self.entries) if e["kind"] not in BUILDINGS]
        for i in props:
            if self.entries[i]["kind"] == "fence":
                continue
            for j in idx + props:
                if j == i or self.entries[j]["kind"] == "fence":
                    continue
                if j in props and j < i:
                    continue
                g = poly_gap(self.meta[i]["poly"], self.meta[j]["poly"])
                if g < 1.0:
                    fail.append("prop %d too close to %d (%.1f m)" % (i, j, g))
        # roads clear of buildings (except the hall/stalls/well standing on their square, and a
        # door path at its own door)
        for r, owner in zip(self.roads, self.road_owner):
            pts = [tuple(p) for p in r["points"]]
            for i, (e, m) in enumerate(zip(self.entries, self.meta)):
                if m["on_square"] or e["kind"] == "foot_bridge":
                    continue
                g = polyline_gap(m["poly"], pts) - r["width"] / 2
                need = 0.15 if e["kind"] in ("lamp_post", "fence") or i == owner else 1.0
                if m["yard"] and polyline_gap(m["yard"], pts) - r["width"] / 2 < 0.15:
                    fail.append("road %s.. runs through the yard of entry %d" % (pts[0], i))
                if g < need:
                    fail.append("road %s.. runs into entry %d %s (%.1f m)" % (pts[0], i, e["kind"], g))
        # roads cross water only on a bridge
        bridges = [(e["position"], footprint(e)[0] / 2) for e in self.entries if e["kind"] == "foot_bridge"]
        for r in self.roads:
            pts = r["points"]
            for (ax, ay), (bx, by) in zip(pts[:-1], pts[1:]):
                n = max(1, int(math.hypot(bx - ax, by - ay) / 0.5))
                for k in range(n + 1):
                    px, py = ax + (bx - ax) * k / n, ay + (by - ay) * k / n
                    if channel_gap(px, py) < 0.5 and not any(math.hypot(px - q[0], py - q[1]) < h for q, h in bridges):
                        fail.append("road crosses a river at (%.1f, %.1f) without a bridge" % (px, py))
                        break
                    if shore_gap(px, py) < 0.3 and not any(math.hypot(px - q[0], py - q[1]) < h for q, h in bridges):
                        fail.append("road runs into the lake at (%.1f, %.1f)" % (px, py))
                        break
        # every building reached by pavement: a road's edge within 1.5 m of the middle of its front
        for i, e in enumerate(self.entries):
            if e["kind"] in BUILDINGS:
                g = self.road_edge_gap(*front(e))
                if g > 1.5:
                    fail.append("%d %s (%.1f, %.1f): front %.1f m from the nearest pavement" % (i, e["kind"], e["position"][0], e["position"][1], g))
        for a, b in self.joins:   # lanes that must end on another road or at a tower wall
            r = self.roads[a]["points"][b]
            on_road = min([polyline_dist(r[0], r[1], q["points"]) - q["width"] / 2
                           for k, q in enumerate(self.roads) if k != a] + [1e9])
            at_wall = min(math.hypot(r[0] - tx, r[1] - ty) for tx, ty in TOWERS)
            if on_road > 0 and not 5.0 <= at_wall <= 6.5:
                fail.append("road %d ends at (%.1f, %.1f): %.2f m off the nearest road, %.1f m from a tower centre" % (a, r[0], r[1], on_road, at_wall))
        # towers beside the roads: no centreline within (half tower footprint + half road width)
        # of a tower centre, except a road ending at the tower's wall (5.0-6.5 m from the centre,
        # a meadow tower: its last segment square to that wall)
        half = max(TOWER_SIZE) / 2
        for k, r in enumerate(self.roads):
            pts = [tuple(p) for p in r["points"]]
            for t in TOWERS:
                d = polyline_dist(t[0], t[1], pts)
                if d >= half + r["width"] / 2:
                    continue
                q = nearest_point(t[0], t[1], pts)
                ends = [(pts[0], pts[1]), (pts[-1], pts[-2])]
                end = next(((e, f) for e, f in ends if math.hypot(q[0] - e[0], q[1] - e[1]) < 1e-6), None)
                if end is None or not 5.0 <= d <= 6.5:
                    fail.append("road %d runs %.1f m from the centre of the tower at %s" % (k, d, t))
                    continue
                if t[0] > 0:   # the east lanes reach their towers' walls on the slope at an angle
                    continue
                (ex, ey), (fx, fy) = end
                ang = math.degrees(math.atan2(ey - fy, ex - fx)) - TOWER_YAW[t]
                off = min(abs((ang - 90 * n + 180) % 360 - 180) for n in range(4))
                if off > 10:
                    fail.append("road %d meets the wall of the tower at %s %.0f degrees off square" % (k, t, off))
        # every tower has a road end at its wall
        for t in TOWERS:
            if not any(5.0 <= math.hypot(p[0] - t[0], p[1] - t[1]) <= 6.5
                       for r in self.roads for p in (r["points"][0], r["points"][-1])):
                fail.append("no road ends at the wall of the tower at %s" % (t,))
        # the meadow street keeps STREET_GRASS m of grass to every tower
        r = self.roads[self.street]
        for t in TOWERS:
            g = polyline_gap(tower_poly(t), [tuple(p) for p in r["points"]]) - r["width"] / 2
            if g < STREET_GRASS:
                fail.append("meadow street only %.1f m from the tower at %s" % (g, t))
        if fail:
            raise SystemExit("the village violates constraints:\n  " + "\n  ".join(fail))
        return stats


def ring_point(theta_deg):
    """Point of the ring path (4.5 m outside the unwobbled shore ellipse) at polar angle theta."""
    th = math.radians(theta_deg)
    return ((40 * S + 4.5) * math.cos(th), (28 * S + 4.5) * math.sin(th))


def river_t_at(name, pts):
    """Centreline parameter where the polyline pts crosses river `name` (closest approach)."""
    best = (1e9, 0)
    for (ax, ay), (bx, by) in zip(pts[:-1], pts[1:]):
        t = 5.0
        while t < 110:
            px, py = river_pt(name, t)
            d = seg_dist(px, py, ax, ay, bx, by)
            if d < best[0]:
                best = (d, t)
            t += 0.1
    return best[1]


def splice_bridge(v, pts, river):
    """Replace the stretch of polyline pts around its crossing of `river` by a straight run square
    across the channel through a foot bridge."""
    t = river_t_at(river, pts)
    cx, cy = river_pt(river, t)
    # crossing direction: along the polyline there
    k = min(range(len(pts) - 1), key=lambda i: seg_dist(cx, cy, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1]))
    dx, dy = pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1]
    tx, ty = river_tangent(river, t)
    flip = (-ty * dx + tx * dy) < 0
    a, b = v.bridge(river, t, flip=flip)
    h = math.hypot(b[0] - a[0], b[1] - a[1]) / 2 + 2.0
    keep_before = [p for p in pts[:k + 1] if math.hypot(p[0] - cx, p[1] - cy) > h]
    keep_after = [p for p in pts[k + 1:] if math.hypot(p[0] - cx, p[1] - cy) > h]
    return keep_before + [a, b] + keep_after


# --- the layout ----------------------------------------------------------------------------
CSC, HTH, HUT, TWR = "crow_step_cottage", "half_timbered_house", "stone_hut", "short_tower"

# Sites: (kind, variant (sections for the short tower), x, y, garden[, yaw]). Doors face the
# nearest shore point; the south-east three face their lane (explicit yaw), the stone hut by the
# square faces it. Gardens: Village.garden arguments beside the house.
SITES = [(HTH, 2, -26.0, 19.0, {"side": "right", "depth": 4.0, "width": 6.0, "shift": 1.5}),
         (CSC, 0, 8.5, 33.0, {"side": "left", "depth": 4.0, "width": 6.5, "shift": 0.3}),
         (CSC, 1, 31.0, 13.5, None), (HUT, 2, 48.0, 10.5, None, -140.0),
         (HTH, 1, 15.5, -34.0, None, 180.0), (HTH, 0, 11.5, -51.0, None, 180.0),
         (TWR, 1, 1.5, -68.4, None, 90.0), (CSC, 0, -31.6, -13.5, None), (HUT, 0, -17.5, -20.0, None)]
SQUARE, HALL = (30.0, -3.5), (37.5, -5.5)
# south lane: from the ring at 265 degrees between the towers at (-33, -36) and (-8, -40) into
# the meadow street
SOUTH_LANE = [265.0, (-10.0, -28.0), (-16.5, -32.5), (-20.5, -38.0), (-21.0, -44.0)]
# east lane to the tower at (59, -12) (ends at its wall), branching at its foot to the tower at
# (70, 16) round the north of the first tower's plateau (gentle climb)
EAST_LANE = [(46.0, -7.0), (50.5, -8.8), (53.4, -10.0)]
NORTH_EAST_LANE = [(50.5, -8.8), (53.5, -4.6), (58.0, -1.8), (64.0, 0.2), (68.4, 4.0), (70.0, 10.3)]
# south-east lane: ring (angle) -> the two houses' doors (site indices) -> the short tower's door
# -> the meadow tower at (-20, -63) (its east wall); the meadow street's east end joins the lane
# where it passes nearest STREET_EAST
SE_RING, SE_HOUSES, SE_TOWER, SE_END, STREET_EAST = 282.0, (4, 5), 6, (-14.2, -62.1), (-2.8, -57.0)


def place_sites(v):
    """Place the SITES; the door looks at the nearest shore point, or along the explicit yaw
    (degrees) when given. Returns the entries' indices."""
    out = []
    for site in SITES:
        out.append(len(v.entries))
        kind, var, x, y, garden = site[:5]
        if len(site) > 5:
            fx, fy = x + math.cos(math.radians(site[5])), y + math.sin(math.radians(site[5]))
        else:
            fx, fy = nearest_shore(x, y)
        if kind in HOUSES:   # every other house has fruit on its sill
            fruit = 1 if v.fruit_toggle % 2 == 0 else 0
            v.fruit_toggle += 1
            e = v.add(kind, x, y, bearing(x, y, fx, fy), variant=var, fruit=fruit, jitter=4.0)
            if garden:
                v.garden(e, **garden)
        elif kind == HUT:
            v.add(HUT, x, y, bearing(x, y, fx, fy), variant=var, jitter=6, fruit=1 if var == 0 else 0)
        else:
            v.add(TWR, x, y, bearing(x, y, fx, fy), parameter=var, jitter=3)
    return out


def in_corridor(margin):
    c0, c1 = fruit_corridor()
    return lambda x, y: seg_dist(x, y, c0[0], c0[1], c1[0], c1[1]) < FRUIT_HALF + margin


def in_ball_path(margin):
    return lambda x, y: polyline_dist(x, y, SUPER_TRACK) < SUPER_FRUIT["radius"] + BALL_CLEAR + margin


def check_super(v, trees, vision):
    """The super fruit's path: every entry but the hut, and every tree trunk, BALL_CLEAR m from the
    ball's surface along the whole track (plan view, so also in the air); the hut across the first
    rebound arc with 1.5 m between the ball's bottom and its roof top and the second impact at
    least 3 m beyond it; the landing in the lake 8 m or more from the fountain's centre jet (the
    ring of jets stands at 5.2 m); the bazaar fly within sight of a stall's fruit."""
    fail = []
    r = SUPER_FRUIT["radius"]
    out = {"gap": 1e9}
    hut = None
    for i, (e, m) in enumerate(zip(v.entries, v.meta)):
        if m.get("super_hut"):
            hut = m["poly"]
            continue
        g = polyline_gap(m["poly"], SUPER_TRACK)
        if m["yard"]:
            g = min(g, polyline_gap(m["yard"], SUPER_TRACK))
        out["gap"] = min(out["gap"], g - r)
        if g - r < BALL_CLEAR:
            fail.append("%d %s (%.1f, %.1f) only %.1f m from the super fruit" % (i, e["kind"], e["position"][0], e["position"][1], g - r))
    for x, y, name in trees:
        g = polyline_dist(x, y, SUPER_TRACK) - 0.25 - r
        if g < BALL_CLEAR:
            fail.append("%s only %.1f m from the super fruit" % (name, g))
    # the hut across the first rebound arc (impact 1 -> impact 2)
    (ax, ay), (bx, by) = SUPER_TRACK[1], SUPER_TRACK[2]
    length = math.hypot(bx - ax, by - ay)
    ux, uy = (bx - ax) / length, (by - ay) / length
    along = [(px - ax) * ux + (py - ay) * uy for px, py in hut]
    side = (SUPER_HUT[0] - ax) * -uy + (SUPER_HUT[1] - ay) * ux
    z0, sa, za = SUPER_ARC
    top = SUPER_HUT_BASE + HUT_HEIGHT
    s0, s1 = min(along) - r, max(along) + r   # the ball is over the roof while its centre is within r
    out["roof"] = min(za - (za - z0) * ((s0 + (s1 - s0) * k / 50 - sa) / sa) ** 2 for k in range(51)) - r - top
    out["beyond"] = min(math.hypot(bx - px, by - py) for px, py in boundary(hut, 0.1))
    if abs(side) > 1.5:
        fail.append("the super fruit's track passes %.1f m beside the hut's centre" % side)
    if out["roof"] < 1.5:
        fail.append("the super fruit clears the hut's roof by only %.1f m" % out["roof"])
    if out["beyond"] < 3.0 or max(along) > length:
        fail.append("the super fruit lands only %.1f m beyond the hut" % out["beyond"])
    lx, ly = SUPER_TRACK[-1]
    out["centre"] = math.hypot(lx, ly)
    if shore_gap(lx, ly) > -1.0 or out["centre"] < 8.0:
        fail.append("the super fruit lands at (%.1f, %.1f): not in the lake or within 8 m of the centre jet" % (lx, ly))
    if shore_gap(*SUPER_TRACK[0]) < 20:
        fail.append("the super fruit starts within 20 m of the lake")
    # the bazaar fly: a stall's fruit (within 0.8 m of the stall's centre) in sight, nothing under it
    fx, fy = BAZAAR_FLY["position"][:2]
    out["stall"] = min(math.hypot(fx - e["position"][0], fy - e["position"][1]) for e in v.entries if e["kind"] == "market_stall")
    if out["stall"] + 0.8 > vision - 2:
        fail.append("the bazaar fly is %.1f m from the nearest stall (vision %g m)" % (out["stall"], vision))
    for i, m in enumerate(v.meta):
        if point_in_poly((fx, fy), m["poly"]) or min(seg_dist(fx, fy, a[0], a[1], b[0], b[1]) for a, b in zip(m["poly"], m["poly"][1:] + m["poly"][:1])) < 1.0:
            fail.append("the bazaar fly starts on entry %d" % i)
    if fail:
        raise SystemExit("the super fruit / bazaar fly violate constraints:\n  " + "\n  ".join(fail))
    return out


def near_bridge(v, r):
    return lambda x, y: any(math.hypot(x - e["position"][0], y - e["position"][1]) < footprint(e)[0] / 2 + r
                            for e in v.entries if e["kind"] == "foot_bridge")


def promenade():
    v = Village()
    # the ring path, 4.5 m outside the shore, counter-clockwise from the east shore, closed
    ring = [ring_point(7.5 * k) for k in range(49)]
    for river in ("northeast", "north", "west", "southeast"):
        ring = splice_bridge(v, ring, river)
    v.road(ring, 3.0)
    # the market square widening the promenade, the hall on it with its ridge along the shore
    sx, sy = SQUARE
    hx, hy = HALL
    qx, qy = nearest_shore(hx, hy)
    face = bearing(hx, hy, qx, qy)
    v.square((sx + hx) / 2, (sy + hy) / 2, face, 22.0, 16.0)
    v.add("market_hall", hx, hy, face, on_square=True)
    fx, fy = math.cos(math.radians(face)), math.sin(math.radians(face))
    wx, wy = hx + fx * 8.0, hy + fy * 8.0          # well and stalls between the hall and the path
    v.add("well", wx, wy, face, on_square=True)
    for side in (1, -1):
        v.add("market_stall", wx - fy * side * 4.5, wy + fx * side * 4.5, face, fruit=3, on_square=True)
    # lanes to the two east towers
    lane_e = [(hx, hy)] + EAST_LANE
    v.road(lane_e, 3.5)
    v.road(NORTH_EAST_LANE, 3.0)
    lanes = [(lane_e, 3.5, -1, 12.0, 10.0), (NORTH_EAST_LANE, 3.0, -1, 14.0, 6.0)]
    # houses in a loose ring outside the path
    idx = place_sites(v)
    # the stone hut the super fruit jumps (no fruit on its sill: nothing draws flies there early)
    idx.append(len(v.entries))
    v.add(HUT, SUPER_HUT[0], SUPER_HUT[1], SUPER_HUT[2], variant=0)
    v.meta[-1]["super_hut"] = True
    # one lane past the south-east doors and the short tower to the meadow
    w = 3.0
    h1, h2 = (v.entries[idx[k]] for k in SE_HOUSES)
    tw = v.entries[idx[SE_TOWER]]
    off = 1.4 + w / 2          # pavement 1.4 m from the fronts
    r0 = ring_point(SE_RING)
    a = along_front(h1, off, SE_END, 1.0)
    b = along_front(h2, off, SE_END, 2.5)
    c = along_front(tw, off, SE_END)
    cm = front(tw, off)
    se = [r0, ((r0[0] + a[0][0]) / 2 + 0.5, (r0[1] + a[0][1]) / 2)] + a + b + \
         [(cm[0] + 3.2, cm[1] + 1.0), cm, c[1], SE_END]
    se = chaikin(se)
    v.road(se, w)
    lanes.append((se, w, 1, 15.0, 8.0))
    v.joins.append((len(v.roads) - 1, len(se) - 1))
    # the meadow street between the tower rows (ending on the south-east lane), the towers' spurs,
    # and the south lane from the ring between the towers into the street
    street = v.meadow_roads(on_street(se, STREET_EAST, 0.5))
    lane_s = [ring_point(SOUTH_LANE[0])] + SOUTH_LANE[1:]
    lane_s.append(on_street(street, lane_s[-1]))
    spur_feet = [r["points"][0] for r in v.roads[v.street + 1:v.street + 6]]
    foot = min(spur_feet, key=lambda p: math.hypot(p[0] - lane_s[-1][0], p[1] - lane_s[-1][1]))
    if math.hypot(foot[0] - lane_s[-1][0], foot[1] - lane_s[-1][1]) < 1.5:   # a crossroads, not a jog
        lane_s[-1] = tuple(foot)
    v.road(lane_s, 3.5)
    v.joins.append((len(v.roads) - 1, len(lane_s) - 1))
    lanes.insert(0, (lane_s, 3.5, 1, 14.0, 6.0))
    for i in idx:
        v.door_path(i)
    # lamps on the land side of the path (ring runs counter-clockwise: right = outside)
    skip = [in_corridor(1.0), near_bridge(v, 2.0), in_ball_path(3.0)]
    v.lamps(ring, 3.0, -1, spacing=15.0, start=4.0, skip=skip)
    for pts, w, side, spacing, start in lanes:
        v.lamps(pts, w, side, spacing=spacing, start=start, skip=skip, water=4.5)
    return v


# Water for the smaller lake (scene "water"; docs/INTERFACES.md). The ring of jets closes in to
# 5.2 m and its arcs (about 5.9 m/s, 0.9 m high) land short of the centre jet (17 sqrt(s) = 12 m/s,
# about 7.3 m high), a low ring around it. Finer water: smoothing radius 0.3 m (base 0.4), epsilon
# 1500 (h / 0.1 m)^-2 as at the other resolutions, steps of 1/120 s, and spray.
H = 0.3
WATER = {"lake_jet_ring": 0.8, "lake_jet_ring_speed": 0.85, "spray": {"enabled": True, "slots": 900000}}


def build_scene(base, v):
    scene = {}
    for k, val in base.items():
        scene[k] = val
        if k == "terrain":
            scene["terrain_options"] = {"lake_scale": S}
        if k == "settings":
            scene[k] = dict(val, timestep=1 / 120, frames=FRAMES)
        if k == "water":
            scene[k] = dict(val, material=dict(val["material"], smoothing_radius=H),
                            tuning=dict(val["tuning"], epsilon=1500 * (0.1 / H) ** 2), **WATER)
    # the pine trees stay: none within 5 m of a building or 3 m of a prop, a yard or a road's edge
    def near(x, y, poly, lim):
        return poly is not None and (point_in_poly((x, y), poly) or polyline_dist(x, y, poly + poly[:1]) < lim)
    for body in base["bodies"]:
        x, y = body["position"][0], body["position"][1]
        if body["id"].startswith("tree-") and (
                any(near(x, y, m["poly"], 5.0 if e["kind"] in BUILDINGS else 3.0) or near(x, y, m["yard"], 3.0)
                    for e, m in zip(v.entries, v.meta))
                or any(polyline_dist(x, y, r["points"]) < r["width"] / 2 + 3 for r in v.roads)):
            raise SystemExit("the village crowds %s at (%.1f, %.1f)" % (body["id"], x, y))
    scene["village"] = v.entries
    scene["roads"] = v.roads
    scene["physical_materials"] = {"super_fruit_flesh": SUPER_MATERIAL}
    scene["bodies"] = scene.pop("bodies") + [BAZAAR_FLY, dict(SUPER_FRUIT, spawn_time=SUPER_FRUIT["spawn_time"] + PREROLL)]
    scene["settings"]["fly_start_time"] = PREROLL   # the flies wait in place, visible
    for b in scene["bodies"]:   # nothing but the water moves before the story starts
        if b["id"] == "apple-rolling":
            b["spawn_time"] = PREROLL
    return scene


def write_video_scenes(scene):
    """The two runs the presentation video is cut from (scenes/video/README.md):
    intro run = the scene's first 22 s (the pre-roll and 4 s of story);
    main run  = the story without the pre-roll (45 s; the scene as it was before PREROLL)."""
    import copy
    intro = copy.deepcopy(scene)
    intro["settings"]["frames"] = int(round((PREROLL + 4) * 30)) + 1
    story = copy.deepcopy(scene)
    story["settings"]["frames"] = int(round(STORY * 30)) + 1
    del story["settings"]["fly_start_time"]
    for b in story["bodies"]:
        if b["id"] == "apple-rolling":
            del b["spawn_time"]
        elif b["id"] == SUPER_FRUIT["id"]:
            b["spawn_time"] = SUPER_FRUIT["spawn_time"]
    for name, s in (("four_rivers_village_intro_run.json", intro), ("four_rivers_village_main_run.json", story)):
        with open(os.path.join(ROOT, "scenes", "video", name), "w") as f:
            json.dump(s, f, indent=1)
            f.write("\n")


def main():
    with open(os.path.join(ROOT, "scenes", "four_rivers.json")) as f:
        base = json.load(f)
    v = promenade()
    stats = v.check()
    trees = [(b["position"][0], b["position"][1], b["id"]) for b in base["bodies"] if b["id"].startswith("tree-")]
    sup = check_super(v, trees, base["settings"]["fly_vision_range"])
    scene = build_scene(base, v)
    out = os.path.join(ROOT, "scenes", "four_rivers_village.json")
    with open(out, "w") as f:
        json.dump(scene, f, indent=1)
        f.write("\n")
    write_video_scenes(scene)
    counts = {}
    for e in v.entries:
        counts[e["kind"]] = counts.get(e["kind"], 0) + 1
    print("%s: %s; min clearance tower %.1f, river %.1f, shore %.1f, between %.1f, corridor %.1f"
          % (os.path.relpath(out, ROOT), ", ".join("%s %d" % kv for kv in sorted(counts.items())),
             stats["tower"], stats["river"], stats["shore"], stats["between"], stats["corridor"]))
    print("super fruit: %.1f m from every other entry, clears the hut's roof by %.1f m, lands %.1f m beyond "
          "it, ends %.1f m from the lake centre; bazaar fly %.1f m from a stall"
          % (sup["gap"], sup["roof"], sup["beyond"], sup["centre"], sup["stall"]))


if __name__ == "__main__":
    main()
