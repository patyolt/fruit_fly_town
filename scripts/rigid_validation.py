#!/usr/bin/env python3
"""Rigid-body validation: analytic answers vs. the simulation (not part of the CTest suite).

    python3 scripts/rigid_validation.py [impulse_lab|friction_ramp|plank_drops|tumble_lab|all] [--new-scene]

For each case the script reads the initial conditions from scenes/<case>.json, computes the
analytic result, runs build/dev/fft_sim on the scene (rigid module, saved under runs/), and
writes docs/validation/<case>/analytic.md (formulas and expected values) and
docs/validation/<case>/differences.md (expected vs simulated). Velocities are measured from the
animation by finite differences of two consecutive frames (exact for constant velocity, which
is the case between collisions in zero gravity). Theory: docs/RIGID_BODY.md.
Only the Python standard library is used.
"""
import json
import math
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
SIM = ROOT / "build" / "dev" / "fft_sim"
OUT = ROOT / "docs" / "validation"
STICK_SPEED = 0.01  # m/s, kStickSpeed in RigidBodySolver.cpp


# ------------------------------------------------------------------ small vector helpers
def add(a, b): return [x + y for x, y in zip(a, b)]
def sub(a, b): return [x - y for x, y in zip(a, b)]
def mul(s, a): return [s * x for x in a]
def dot(a, b): return sum(x * y for x, y in zip(a, b))
def norm(a): return math.sqrt(dot(a, a))
def cross(a, b): return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def rotation_matrix(q):  # q = [w, x, y, z]
    w, x, y, z = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]


def mat_vec(m, v): return [dot(row, v) for row in m]
def transpose(m): return [list(r) for r in zip(*m)]


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return [w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2]


# ------------------------------------------------------------------ rigid body model (same as the C++)
class Body:
    def __init__(self, j):
        self.id = j["id"]
        self.shape = j.get("shape", "sphere")
        self.mass = j.get("mass", 1.0)
        self.radius = j.get("radius", 0.25)
        self.size = j.get("size", [1, 1, 1])
        self.x = j["position"]
        self.q = j.get("rotation", [1, 0, 0, 0])
        self.v = j.get("velocity", [0, 0, 0])
        self.w = j.get("angular_velocity", [0, 0, 0])
        self.e = j.get("restitution", 0.2)
        self.mu_k = j.get("friction", 0.5)
        self.mu_s = j.get("static_friction", self.mu_k)
        self.c_rr = j.get("rolling_resistance", 0.0)
        self.fixed = j.get("fixed", False)
        self.material = j.get("material", "")

    def inv_mass(self): return 0.0 if self.fixed else 1.0 / self.mass

    def inv_inertia(self, v):  # world-space I^-1 v
        if self.fixed: return [0.0, 0.0, 0.0]
        if self.shape == "sphere":
            return mul(1 / (0.4 * self.mass * self.radius ** 2), v)
        a, b, c = (s * s for s in self.size)
        moments = [self.mass / 12 * (b + c), self.mass / 12 * (a + c), self.mass / 12 * (a + b)]
        R = rotation_matrix(self.q)
        local = mat_vec(transpose(R), v)
        return mat_vec(R, [x / m for x, m in zip(local, moments)])

    def point_velocity(self, r): return add(self.v, cross(self.w, r))

    def apply(self, r, impulse):
        self.v = add(self.v, mul(self.inv_mass(), impulse))
        self.w = add(self.w, self.inv_inertia(cross(r, impulse)))

    def k(self, r, d):  # inverse effective mass at offset r along d: 1/m + (r x d) . I^-1 (r x d)
        rd = cross(r, d)
        return self.inv_mass() + dot(rd, self.inv_inertia(rd))


GROUND = Body({"id": "ground", "position": [0, 0, 0], "fixed": True})


def ground_coefficients(scene, body):
    """(e, mu_k, mu_s) of a body-ground contact: geometric means with settings.ground_material,
    or the body's own values when the scene has no ground material."""
    name = scene["settings"].get("ground_material", "")
    if not name: return body.e, body.mu_k, body.mu_s
    g = scene["physical_materials"][name]
    return (math.sqrt(body.e * g.get("restitution", 0.2)), math.sqrt(body.mu_k * g.get("friction", 0.5)),
            math.sqrt(body.mu_s * g.get("static_friction", g.get("friction", 0.5))))


def single_contact(a, b, p, n, e, mu_k=0.0, mu_s=0.0):
    """Exact impulse of one contact point p (normal n from a to b): Newton restitution on the
    normal, then Coulomb friction: the impulse that stops sliding, capped at mu * normal impulse.
    Returns (normal impulse, friction impulse)."""
    ra, rb = sub(p, a.x), sub(p, b.x)
    vrel = sub(b.point_velocity(rb), a.point_velocity(ra))
    vn = dot(vrel, n)
    jn = -(1 + e) * vn / (a.k(ra, n) + b.k(rb, n))
    a.apply(ra, mul(-jn, n)); b.apply(rb, mul(jn, n))
    vrel = sub(b.point_velocity(rb), a.point_velocity(ra))
    vt = sub(vrel, mul(dot(vrel, n), n))
    slide = norm(vt)
    if slide < 1e-12 or mu_k == 0: return jn, 0.0
    t = mul(1 / slide, vt)
    mu = mu_s if slide < STICK_SPEED else mu_k
    jt = min(mu * jn, slide / (a.k(ra, t) + b.k(rb, t)))
    a.apply(ra, mul(jt, t)); b.apply(rb, mul(-jt, t))
    return jn, jt


# ------------------------------------------------------------------ running the simulation
def simulate(case):
    out = subprocess.run([str(SIM), str(ROOT / "scenes" / f"{case}.json"), "rigid"], capture_output=True, text=True, check=True)
    run = pathlib.Path(re.search(r"Saved run to (.*)", out.stdout).group(1).strip())
    frames = json.loads((run / "animation.json").read_text())["frames"]
    return run, frames


def shown(run):
    """The run's path as written in the reports: relative to the project when it is inside it."""
    return run.relative_to(ROOT) if run.is_relative_to(ROOT) else run


def frame_at(frames, t): return min(range(len(frames)), key=lambda k: abs(frames[k]["time"] - t))


def pose(frames, k, id):
    b = next(b for b in frames[k]["bodies"] if b["id"] == id)
    return b["position"], b["rotation"]


def measured_velocity(frames, id, t):
    """Linear and angular velocity from frames k and k+1: the axis-angle of q1 * q0^-1 over dt. Exact
    for spheres and cubes (they turn by exp(w dt) * q); for other boxes in flight, w changes during
    the step (torque-free tumbling, RIGID_BODY.md 2.1), so this is the step's average."""
    k = frame_at(frames, t)
    (x0, q0), (x1, q1) = pose(frames, k, id), pose(frames, k + 1, id)
    dt = frames[k + 1]["time"] - frames[k]["time"]
    dq = qmul(q1, [q0[0], -q0[1], -q0[2], -q0[3]])
    if dq[0] < 0: dq = mul(-1, dq)
    s = norm(dq[1:])
    angle = 2 * math.atan2(s, dq[0])
    w = [0.0, 0.0, 0.0] if s < 1e-15 else mul(angle / (s * dt), dq[1:])
    return mul(1 / dt, sub(x1, x0)), w


# ------------------------------------------------------------------ impulse lab
def impulse_lab():
    scene = json.loads((ROOT / "scenes" / "impulse_lab.json").read_text())
    B = {j["id"]: Body(j) for j in scene["bodies"]}
    cases, notes = [], []

    # A: aligned head-on boxes, 1D Newton collision law.
    a, b = B["A-heavy-box"], B["A-light-box"]
    e = math.sqrt(a.e * b.e)
    jn, _ = single_contact(a, b, [(a.x[0] + b.x[0]) / 2, a.x[1], a.x[2]], [1, 0, 0], e)
    notes.append(("A", "Head-on, aligned faces (4 contact points, solved together)",
                  f"e = sqrt({B['A-heavy-box'].e} * {B['A-light-box'].e}) = {e:.4f}. Centre-line impact, so no rotation: "
                  f"J = (1+e) m_a m_b / (m_a+m_b) * v_rel = {jn:.4f} N s; v_a' = v_a - J/m_a, v_b' = v_b + J/m_b."))
    cases.append(("A", [a, b], 1.0))

    # B: ball hits a resting cube off-centre. Contact point on the cube face facing the ball.
    cube, ball = B["B-cube"], B["B-ball"]
    e = math.sqrt(cube.e * ball.e)
    p = [cube.x[0] - cube.size[0] / 2, ball.x[1], ball.x[2]]
    rb = sub(p, cube.x)
    kn = cube.k(rb, [-1, 0, 0]) + ball.k(sub(p, ball.x), [-1, 0, 0])
    jn, _ = single_contact(cube, ball, p, [-1, 0, 0], e)
    notes.append(("B", "Ball hits a resting cube 0.15 m off-centre",
                  f"e = {e:.4f}, r_cube = {fmt(rb)}, k = 1/m_ball + 1/m_cube + |r x n|^2 / I_cube = {kn:.4f} 1/kg, "
                  f"J = (1+e) |v_n| / k = {jn:.4f} N s. The cube gets v = J/m and w = I^-1 (r x J n)."))
    cases.append(("B", [cube, ball], 0.6))

    # C, D: oblique ball-ground impacts with Coulomb friction (ground has the ball's coefficients).
    for tag, id in (("C", "C-ball-grips"), ("D", "D-ball-slips")):
        ball = B[id]
        r = [0, 0, -ball.radius]
        vt0 = norm(sub(ball.point_velocity(r), mul(ball.point_velocity(r)[2], [0, 0, 1])))
        e, mu_k, mu_s = ground_coefficients(scene, ball)
        jn, jt = single_contact(GROUND, ball, add(ball.x, r), [0, 0, 1], e, mu_k, mu_s)
        stop = vt0 / (1 / ball.mass + ball.radius ** 2 / (0.4 * ball.mass * ball.radius ** 2))
        regime = "sticks: the friction needed to stop slipping is below the cap" if jt < mu_k * jn - 1e-12 else "slides: friction is capped at mu_k J_n"
        notes.append((tag, f"Oblique ball-ground impact, mu_k = {mu_k:.4g}",
                      f"J_n = (1+e) m |v_n| = {jn:.4f} N s. Slip speed at the contact {vt0:.3f} m/s (> 1 cm/s: kinetic mu). "
                      f"Impulse that stops slipping = |v_t| / (1/m + R^2/I) = 2/7 m |v_t| = {stop:.4f}; cap mu_k J_n = {mu_k * jn:.4f}; "
                      f"J_t = min = {jt:.4f} N s, so it {regime}. Then v_x' = v_x - J_t/m, w_y' = R J_t / I."))
        cases.append((tag, [ball], 0.5))

    # E: tilted cube lands on an edge: two symmetric corners act like one point at the edge midpoint.
    cube = B["E-tilted-cube"]
    R = rotation_matrix(cube.q)
    corners = [mat_vec(R, [sx * cube.size[0] / 2, sy * cube.size[1] / 2, sz * cube.size[2] / 2])
               for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    low = sorted(corners, key=lambda c: c[2])[:2]
    r = mul(0.5, add(low[0], low[1]))
    height = cube.x[2] + r[2]
    t_hit = height / -cube.v[2]
    k = cube.k(r, [0, 0, 1])
    landed = Body({"id": "x", "position": [0, 0, 0]})  # copy to apply the impulse
    landed.__dict__.update({**cube.__dict__, "x": add(cube.x, mul(t_hit, cube.v))})
    jn, _ = single_contact(GROUND, landed, add(landed.x, r), [0, 0, 1], ground_coefficients(scene, cube)[0])
    # until when is this the only impact? first time another corner reaches the ground
    t_end = (scene["settings"]["frames"] - 1) / scene["settings"]["fps"]
    t_second = None
    for i in range(1, int((t_end - t_hit) / 1e-4)):
        t = i * 1e-4
        angle = norm(landed.w) * t
        axis = mul(1 / norm(landed.w), landed.w) if norm(landed.w) > 0 else [0, 0, 1]
        dq = [math.cos(angle / 2)] + mul(math.sin(angle / 2), axis)
        Rt = rotation_matrix(qmul(dq, cube.q))
        zc = landed.x[2] + landed.v[2] * t
        if min(zc + mat_vec(Rt, [sx * cube.size[0] / 2, sy * cube.size[1] / 2, sz * cube.size[2] / 2])[2] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)) < 0:
            t_second = t_hit + t
            break
    cube.v, cube.w = landed.v, landed.w
    notes.append(("E", "Cube tilted 30 degrees lands on an edge (frictionless)",
                  f"The two lowest corners are symmetric, so they act like one point at the edge midpoint r = {fmt(r)} "
                  f"(the solver treats them as two points; symmetry makes their impulses equal). k = 1/m + |r x n|^2/I = {k:.4f}, "
                  f"J = (1+e) |v_n| / k = {jn:.4f} N s. Impact at t = {t_hit:.3f} s; "
                  + (f"another corner hits the ground at t = {t_second:.3f} s, so the state is compared between the two."
                     if t_second else "no other corner reaches the ground before the end of the scene.")))
    cases.append(("E", [cube], (t_hit + t_second) / 2 if t_second else 1.0))

    # F: event-driven 1D chain: always resolve the next pair that touches.
    chain = [B["F-ball-1"], B["F-ball-2"], B["F-ball-3"]]
    t, events = 0.0, []
    xs, vs = [c.x[0] for c in chain], [c.v[0] for c in chain]
    while True:
        best = None
        for i in range(len(chain) - 1):
            closing = vs[i] - vs[i + 1]
            gap = xs[i + 1] - xs[i] - chain[i].radius - chain[i + 1].radius
            if closing > 1e-12 and (best is None or gap / closing < best[0]): best = (gap / closing, i)
        if best is None: break
        dt, i = best
        xs = [x + v * dt for x, v in zip(xs, vs)]
        t += dt
        m1, m2, e = chain[i].mass, chain[i + 1].mass, math.sqrt(chain[i].e * chain[i + 1].e)
        v1, v2 = vs[i], vs[i + 1]
        vs[i] = (m1 * v1 + m2 * v2 - m2 * e * (v1 - v2)) / (m1 + m2)
        vs[i + 1] = (m1 * v1 + m2 * v2 + m1 * e * (v1 - v2)) / (m1 + m2)
        events.append(f"t = {t:.3f} s: {chain[i].id} hits {chain[i + 1].id} -> {vs[i]:+.4f}, {vs[i + 1]:+.4f} m/s")
    for c, v in zip(chain, vs): c.v = [v, 0, 0]
    notes.append(("F", "Three balls in a row: three collisions in sequence",
                  "1D Newton law per collision, e = 0.8, applied in time order:<br>" + "<br>".join(events)))
    cases.append(("F", chain, 1.4))

    # ---- write analytic.md, run, write differences.md
    out = OUT / "impulse_lab"
    out.mkdir(parents=True, exist_ok=True)
    lines = ["# Impulse lab: analytic results", "",
             "Generated by `scripts/rigid_validation.py` from `scenes/impulse_lab.json` (zero gravity, so velocities are",
             "constant between collisions). Formulas: docs/RIGID_BODY.md, sections 3-5. Restitution of a pair is",
             "sqrt(e_a e_b); the ground uses settings.ground_material, or the body's own coefficients if none is set.", ""]
    for tag, title, text in notes: lines += [f"## {tag}. {title}", "", text, ""]
    lines += ["## Expected velocities after the collisions", "", "| case | body | t (s) | v (m/s) | w (rad/s) |", "|---|---|---|---|---|"]
    for tag, bodies, tm in cases:
        for b in bodies: lines.append(f"| {tag} | {b.id} | {tm:.3f} | {fmt(b.v)} | {fmt(b.w)} |")
    (out / "analytic.md").write_text("\n".join(lines) + "\n")

    run, frames = simulate("impulse_lab")
    rows, worst = [], 0.0
    for tag, bodies, tm in cases:
        for b in bodies:
            v, w = measured_velocity(frames, b.id, tm)
            dv, dw = norm(sub(v, b.v)), norm(sub(w, b.w))
            worst = max(worst, dv / max(norm(b.v), 1e-9))
            rows.append(f"| {tag} | {b.id} | {fmt(b.v)} | {fmt(v)} | {dv:.1e} | {fmt(b.w)} | {fmt(w)} | {dw:.1e} |")
    lines = ["# Impulse lab: simulation vs analytic", "",
             f"Simulated with `build/dev/fft_sim scenes/impulse_lab.json rigid` (run `{shown(run)}`), "
             f"timestep {scene['settings']['timestep']:.6f} s, {scene['settings']['solver_iterations']} solver iterations. "
             "Simulated velocities are finite differences of two consecutive frames at the time given in analytic.md.", "",
             "| case | body | v analytic | v simulated | abs. error (m/s) | w analytic | w simulated | abs. error (rad/s) |",
             "|---|---|---|---|---|---|---|---|", *rows, "",
             f"Largest relative velocity error: {100 * worst:.2f} %.", ""]
    (out / "differences.md").write_text("\n".join(lines) + "\n")
    print((out / "differences.md").read_text())


# ------------------------------------------------------------------ friction ramp
def slope_distance(v0, T, g, theta, mu_k, mu_s):
    """Distance travelled down a slope (negative = up) in time T, starting at speed v0 (+ = down).
    Coulomb: at rest it stays if tan(theta) <= mu_s; while moving, kinetic mu_k opposes motion."""
    s, c = math.sin(theta), math.cos(theta)
    x, t, v = 0.0, 0.0, v0
    while t < T - 1e-12:
        if abs(v) < 1e-12:
            if math.tan(theta) <= mu_s: return x  # static friction holds
            a = g * (s - mu_k * c)
            return x + 0.5 * a * (T - t) ** 2
        a = g * s - math.copysign(mu_k * g * c, v)
        t_stop = -v / a if a * v < 0 else math.inf  # decelerating until v = 0?
        dt = min(T - t, t_stop)
        x, v, t = x + v * dt + 0.5 * a * dt * dt, v + a * dt if dt < t_stop else 0.0, t + dt
    return x


def friction_ramp():
    scene = json.loads((ROOT / "scenes" / "friction_ramp.json").read_text())
    mats = scene["physical_materials"]
    B = {j["id"]: Body(j) for j in scene["bodies"]}
    for b in B.values():  # a RIGID material overrides the body's coefficients
        if b.material:
            b.mu_k, b.mu_s = mats[b.material]["friction"], mats[b.material]["static_friction"]
            b.c_rr = mats[b.material].get("rolling_resistance", 0.0)
    g = -scene["settings"]["gravity"][2]
    T = (scene["settings"]["frames"] - 1) / scene["settings"]["fps"]
    ramp = B["ramp"]
    R = rotation_matrix(ramp.q)
    down = mat_vec(R, [1, 0, 0])
    theta = math.asin(-down[2])
    rows, lines = [], ["# Friction ramp: analytic results", "",
                       "Generated by `scripts/rigid_validation.py` from `scenes/friction_ramp.json`. Ramp angle "
                       f"{math.degrees(theta):.1f} degrees, tan = {math.tan(theta):.4f}, g = {g} m/s^2, compared at T = {T:.2f} s.",
                       "Pair coefficients are geometric means with the ramp's (mu_k = "
                       f"{ramp.mu_k}, mu_s = {ramp.mu_s}); on the ground with the ground material "
                       f"({scene['settings'].get('ground_material') or 'none: each body uses its own values'}).",
                       "Motion along the slope: at rest the brick stays if tan(theta) <= mu_s, otherwise and while moving",
                       "a = g (sin(theta) - sign(v) mu_k cos(theta)); a brick moving uphill stops and then the static test applies again.",
                       "The rolling ball (no slip) is braked by the rolling-resistance torque c_rr N R: a = 5/7 c_rr g for a solid sphere.", "",
                       "| body | mu_k pair (ball: c_rr pair) | mu_s pair | v0 along slope (m/s) | expected distance downhill (m) |", "|---|---|---|---|---|"]
    expected = {}
    for id, b in B.items():
        if id == "ramp": continue
        if b.shape == "sphere":  # rolls on the ground: torque c_rr N R gives a = 5/7 c_rr g
            g_name = scene["settings"].get("ground_material", "")
            c_rr = math.sqrt(b.c_rr * mats[g_name].get("rolling_resistance", 0.0)) if g_name else b.c_rr
            mu_k, mu_s, v0 = c_rr, c_rr, b.v[0]
            a = 5 / 7 * c_rr * g
            d = v0 * v0 / (2 * a) if a > 0 and v0 / a < T else v0 * T - 0.5 * a * T * T
            axis = [1, 0, 0]
        elif id == "ground-slider":
            _, mu_k, mu_s = ground_coefficients(scene, b)
            v0 = b.v[0]
            d = v0 * v0 / (2 * mu_k * g) if v0 / (mu_k * g) < T else v0 * T - 0.5 * mu_k * g * T * T
            axis = [1, 0, 0]
        else:
            mu_k, mu_s, v0 = math.sqrt(b.mu_k * ramp.mu_k), math.sqrt(b.mu_s * ramp.mu_s), dot(b.v, down)
            d = slope_distance(v0, T, g, theta, mu_k, mu_s)
            axis = down
        expected[id] = (d, axis)
        lines.append(f"| {id} | {mu_k:.4f} | {mu_s:.4f} | {v0:+.3f} | {d:+.4f} |")
    out = OUT / "friction_ramp"
    out.mkdir(parents=True, exist_ok=True)
    (out / "analytic.md").write_text("\n".join(lines) + "\n")

    run, frames = simulate("friction_ramp")
    last = frame_at(frames, T)
    for id, (d, axis) in expected.items():
        x0, _ = pose(frames, 0, id)
        x1, _ = pose(frames, last, id)
        sim = dot(sub(x1, x0), axis)
        rows.append(f"| {id} | {d:+.4f} | {sim:+.4f} | {sim - d:+.4f} | {100 * (sim - d) / d if abs(d) > 1e-9 else 0:+.2f} % |")
    lines = ["# Friction ramp: simulation vs analytic", "",
             f"Simulated with `build/dev/fft_sim scenes/friction_ramp.json rigid` (run `{shown(run)}`), "
             f"timestep {scene['settings']['timestep']:.6f} s, {scene['settings']['solver_iterations']} solver iterations; "
             f"distance travelled along the slope (ground: along x) after {frames[last]['time']:.3f} s.", "",
             "| body | analytic (m) | simulated (m) | difference (m) | relative |", "|---|---|---|---|---|", *rows, "",
             "Expected discretisation error of symplectic Euler (the velocity is updated before the position):",
             "about -v0 dt / 2 for a brick that slides to a stop and +a T dt / 2 for an accelerating one (dt = 1/240 s).", ""]
    (out / "differences.md").write_text("\n".join(lines) + "\n")
    print((out / "differences.md").read_text())


# ------------------------------------------------------------------ plank drops
# Planar motion: every plank is tilted and spins only about its own y axis (= world y, a
# principal axis, so the free flight is exactly a parabola plus constant spin, as integrated)
# and moves in x and z. An impact is then one point in the plane (a bottom edge = two symmetric
# corners), solved exactly with Newton restitution and Coulomb friction (the solution the
# solver's iterations converge to). Event-driven: fly to the exact moment a corner reaches the
# ground, apply the impulse, repeat, until the plank comes to rest or several corners touch.
BOUNCE_SPEED = 0.01  # m/s, kBounceSpeed in RigidBodySolver.cpp
PLANK_CASES = [  # name, size (x, y, z), tilt (deg), spin (rad/s), vx, vz, height of lowest corner, e, mu_k, mu_s
    ("flat-drop", [1.0, 0.3, 0.15], 0, 0, 0, 0, 1.0, 0.5, 0.5, 0.7),
    ("edge-drop-30", [1.0, 0.3, 0.15], 30, 0, 0, 0, 1.0, 0.5, 0.5, 0.7),
    ("spinning-toss", [0.8, 0.2, 0.1], 0, 8, 1.0, 2.0, 0.5, 0.4, 0.4, 0.6),
    ("skimming", [1.2, 0.3, 0.06], -5, 0, 4.0, -0.5, 0.15, 0.3, 0.3, 0.4),
    ("sticking-corner", [0.6, 0.3, 0.2], 20, 0, 1.5, 0, 0.6, 0.3, 1.0, 1.2),
]


def make_plank_drops_scene(seed=7, count=20):
    import random
    rng = random.Random(seed)
    cases = list(PLANK_CASES)
    for i in range(count):
        mu_k = round(rng.uniform(0.2, 0.8), 3)
        cases.append((f"random-{i:02d}", [round(rng.uniform(0.3, 1.5), 3), round(rng.uniform(0.1, 0.4), 3), round(rng.uniform(0.05, 0.3), 3)],
                      round(rng.uniform(0, 180), 2), round(rng.uniform(-6, 6), 3), round(rng.uniform(-2, 2), 3), round(rng.uniform(-2, 2), 3),
                      round(rng.uniform(0.3, 1.5), 3), round(rng.uniform(0.1, 0.7), 3), mu_k, round(mu_k + rng.uniform(0, 0.3), 3)))
    bodies = []
    for lane, (name, size, tilt, spin, vx, vz, height, e, mu_k, mu_s) in enumerate(cases):
        th = math.radians(tilt)
        low = min(-cx * math.sin(th) + cz * math.cos(th) for cx in (-size[0] / 2, size[0] / 2) for cz in (-size[2] / 2, size[2] / 2))
        bodies.append({"id": name, "kind": "rigid", "shape": "box", "position": [0, 2.0 * lane, round(height - low, 9)],
                       "rotation": [math.cos(th / 2), 0, math.sin(th / 2), 0], "size": size,
                       "mass": round(700 * size[0] * size[1] * size[2], 4), "velocity": [vx, 0, vz], "angular_velocity": [0, spin, 0],
                       "restitution": e, "friction": mu_k, "static_friction": mu_s})
    scene = {"description": f"Plank drops (validation): {len(PLANK_CASES)} chosen and {count} random planks (seed {seed}), "
             "tilted and spinning about y only, bouncing on the ground until rest. Compare with: "
             "python3 scripts/rigid_validation.py plank_drops (regenerate: ... plank_drops --new-scene).",
             "schema_version": 1,
             "settings": {"frames": 721, "fps": 240, "timestep": 1 / 240, "gravity": [0, 0, -9.81], "ground_z": 0.0,
                          "solver_iterations": 10, "enable_fly": False, "enable_biting": False,
                          "bite_rate": 0.06, "bite_distance": 0.15},
             "physical_materials": {}, "bodies": bodies}
    (ROOT / "scenes" / "plank_drops.json").write_text(json.dumps(scene, indent=2) + "\n")


class Planar:
    """x, z, tilt th (about y), vx, vz, w of a plank; size L = (x, y, z) edges."""
    def __init__(self, b, g):
        self.L, self.g = b["size"], g
        q = b["rotation"]
        self.x, self.z, self.th = b["position"][0], b["position"][2], 2 * math.atan2(q[2], q[0])
        self.vx, self.vz, self.w = b["velocity"][0], b["velocity"][2], b.get("angular_velocity", [0, 0, 0])[1]
        self.m = b["mass"]
        self.I = self.m * (self.L[0] ** 2 + self.L[2] ** 2) / 12
        self.e, self.mu_k = b["restitution"], b["friction"]
        self.mu_s = b.get("static_friction", self.mu_k)

    def corners(self, th):  # (x, z) offsets of the four edges in the plane
        c, s = math.cos(th), math.sin(th)
        return [(cx * c + cz * s, -cx * s + cz * c) for cx in (-self.L[0] / 2, self.L[0] / 2) for cz in (-self.L[2] / 2, self.L[2] / 2)]

    def lowest(self, t):
        z = self.z + self.vz * t - 0.5 * self.g * t * t
        return min(z + oz for _, oz in self.corners(self.th + self.w * t))

    def advance(self, t):
        self.x += self.vx * t
        self.z += self.vz * t - 0.5 * self.g * t * t
        self.vz -= self.g * t
        self.th += self.w * t

    def next_hit(self, t_max, step=2e-4):
        t0, h0 = 1e-7, self.lowest(1e-7)
        t = t0
        while t < t_max:
            t1 = min(t + step, t_max)
            if self.lowest(t1) <= 0 and h0 > 0:
                lo, hi = t, t1
                for _ in range(60):
                    mid = (lo + hi) / 2
                    lo, hi = (mid, hi) if self.lowest(mid) > 0 else (lo, mid)
                return hi
            t, h0 = t1, self.lowest(t1)
        return None

    def impact(self, window=0.0):
        """Exact impulse at the lowest corner. Returns (regime, normal impulse, near) or None at rest;
        near = another corner would reach the ground within `window` seconds (a near-flat landing
        that a time-stepping simulation resolves as one simultaneous impact)."""
        cs = sorted(self.corners(self.th), key=lambda c: c[1])
        rx, rz = cs[0]
        near = False
        if cs[1][1] - cs[0][1] < 1e-7:  # a whole face lands: only the symmetric case has a single answer
            if abs(self.w) > 1e-9 or abs(self.vx) > 1e-9: return ("multi", 0, True)
            rx, rz = (cs[0][0] + cs[1][0]) / 2, cs[0][1]
        else:
            ox, oz = cs[1]
            approach = -(self.vz - self.w * ox)  # downward speed of the second-lowest corner
            near = approach > 0 and (oz - rz) < approach * window
        upx, upz = self.vx + self.w * rz, self.vz - self.w * rx
        if upz > -BOUNCE_SPEED: return None
        m, I = self.m, self.I
        K = [[1 / m + rz * rz / I, -rx * rz / I], [-rx * rz / I, 1 / m + rx * rx / I]]
        dvz = -self.e * upz - upz
        det = K[0][0] * K[1][1] - K[0][1] * K[1][0]
        px = (K[1][1] * -upx - K[0][1] * dvz) / det  # sticking: tangential velocity -> 0
        pz = (-K[1][0] * -upx + K[0][0] * dvz) / det
        mu = self.mu_s if abs(upx) < STICK_SPEED else self.mu_k
        regime = "sticks"
        if abs(px) > mu * pz:  # sliding: friction at the Coulomb limit
            sign = math.copysign(1, px)
            pz = dvz / (K[1][0] * sign * mu + K[1][1])
            px, regime = sign * mu * pz, "slides"
        self.vx += px / m
        self.vz += pz / m
        self.w += (rz * px - rx * pz) / I
        return (regime, pz, near)


def plank_events(b, g, T, window=0.0):
    st, t, events = Planar(b, g), 0.0, []
    while t < T and len(events) < 30:
        dt = st.next_hit(T - t)
        if dt is None: break
        st.advance(dt)
        t += dt
        out = st.impact(window)
        if out is None: events.append({"t": t, "kind": "rest"}); break
        if out[0] == "multi": events.append({"t": t, "kind": "multi"}); break
        events.append({"t": t, "kind": out[0], "vx": st.vx, "vz": st.vz, "w": st.w, "x": st.x, "near": out[2]})
    return events


def plank_measure(frames, id, L, g, dt_sim, t):
    """Velocity state of a simulated plank at frame time t, if it is in free flight there."""
    k = frame_at(frames, t)
    if k < 1 or k + 1 >= len(frames): return None
    def planar(j):
        (x, _, z), q = pose(frames, j, id)
        th = 2 * math.atan2(q[2], q[0])
        low = min(-cx * math.sin(th) + cz * math.cos(th) for cx in (-L[0] / 2, L[0] / 2) for cz in (-L[2] / 2, L[2] / 2))
        return x, z, th, z + low
    a, b, c = planar(k - 1), planar(k), planar(k + 1)
    if min(a[3], b[3], c[3]) < 1e-3: return None  # touching the ground: not free flight
    span = frames[k + 1]["time"] - frames[k - 1]["time"]
    dth = (c[2] - a[2] + math.pi) % (2 * math.pi) - math.pi
    # Symplectic Euler moves along an exact parabola whose velocity is the central difference (the
    # stored velocity variable is g dt / 2 larger, it is updated before the position); the motion
    # that can be seen, and that is compared, is the parabola.
    return {"t": frames[k]["time"], "x": b[0], "z": b[1], "th": b[2], "vx": (c[0] - a[0]) / span,
            "vz_path": (c[1] - a[1]) / span, "w": dth / span, "dt": dt_sim, "g": g}


def plank_takeoff(m, L, back):
    """Trace the measured free flight backwards to the moment the lowest corner left the ground:
    the simulation's own impact time and the rebound velocity right after it."""
    st = Planar.__new__(Planar)
    st.L, st.g = L, m["g"]
    st.x, st.z, st.th, st.vx, st.vz, st.w = m["x"], m["z"], m["th"], m["vx"], m["vz_path"], m["w"]
    tau, step = 0.0, 2e-4
    while tau > -back:
        if st.lowest(tau - step) <= 0:
            lo, hi = tau - step, tau
            for _ in range(60):
                mid = (lo + hi) / 2
                lo, hi = (lo, mid) if st.lowest(mid) > 0 else (mid, hi)
            return m["t"] + hi, m["vz_path"] - m["g"] * hi
        tau -= step
    return None


def plank_compare(scene, frames):
    g = -scene["settings"]["gravity"][2]
    dt_sim = scene["settings"]["timestep"]
    T = (scene["settings"]["frames"] - 1) / scene["settings"]["fps"]
    rows, skipped = [], 0
    for b in scene["bodies"]:
        ev = plank_events(b, g, T, 2 * dt_sim)
        bounces = [e for e in ev if e["kind"] in ("sticks", "slides")]
        for k, e in enumerate(bounces):
            if e["near"]:  # near-simultaneous double impact: not comparable, and neither is anything after it
                skipped += len(bounces) - k
                break
            end = ev[k + 1]["t"] if k + 1 < len(ev) else T
            if end - e["t"] < 6 * dt_sim: continue  # flight too short to measure
            m = plank_measure(frames, b["id"], b["size"], g, dt_sim, (e["t"] + end) / 2)
            if m is None: continue
            takeoff = plank_takeoff(m, b["size"], m["t"] - e["t"] + 4 * dt_sim)
            if takeoff is None: continue
            t_sim, vz_sim = takeoff
            half = b["size"][0] / 2
            scale = math.sqrt(e["vx"] ** 2 + e["vz"] ** 2 + (e["w"] * half) ** 2)
            err = math.sqrt((m["vx"] - e["vx"]) ** 2 + (vz_sim - e["vz"]) ** 2 + ((m["w"] - e["w"]) * half) ** 2)
            rows.append({"id": b["id"], "k": k + 1, "regime": e["kind"], "t": e["t"], "a": (e["vx"], e["vz"], e["w"]),
                         "s": (m["vx"], vz_sim, m["w"]), "rel": err / scale if scale > 0 else 0, "abs": err,
                         "dt_hit": t_sim - e["t"]})
    return rows, skipped


def plank_drops(new_scene=False):
    if new_scene or not (ROOT / "scenes" / "plank_drops.json").exists(): make_plank_drops_scene()
    scene = json.loads((ROOT / "scenes" / "plank_drops.json").read_text())
    g = -scene["settings"]["gravity"][2]
    T = (scene["settings"]["frames"] - 1) / scene["settings"]["fps"]
    out = OUT / "plank_drops"
    out.mkdir(parents=True, exist_ok=True)

    # analytic.md: every plank's impact sequence
    lines = ["# Plank drops: analytic results", "",
             "Generated by `scripts/rigid_validation.py` from `scenes/plank_drops.json`. Each plank moves in the x-z plane and",
             "spins about y only (a principal axis: the free flight is a parabola plus constant spin). At each impact the",
             "lowest edge (two symmetric corners) gets the exact Newton-Coulomb impulse: with r = contact - centre and",
             "K = [[1/m + rz^2/I, -rx rz/I], [-rx rz/I, 1/m + rx^2/I]], solve K P = (-u_x, -(1+e) u_z) (contact stops sliding);",
             "if |P_x| > mu P_z the contact slides instead: P_x = sign mu P_z. mu = mu_s if the slip speed is below 1 cm/s,",
             "else mu_k. Impacts slower than 1 cm/s do not bounce (rest). The sequence stops at rest, when a whole face",
             "lands while moving (several corners at once: no single analytic answer), or after 30 impacts.", ""]
    for b in scene["bodies"]:
        ev = plank_events(b, g, T)
        lines.append(f"## {b['id']}  (size {b['size']}, e = {b['restitution']}, mu_k = {b['friction']}, mu_s = {b['static_friction']})")
        lines.append("")
        lines.append("| # | t (s) | regime | vx after | vz after | w after |")
        lines.append("|---|---|---|---|---|---|")
        for k, e in enumerate(ev):
            if e["kind"] in ("rest", "multi"):
                lines.append(f"| {k + 1} | {e['t']:.4f} | {'comes to rest (impact < 1 cm/s)' if e['kind'] == 'rest' else 'face lands while moving: sequence ends'} | | | |")
            else:
                lines.append(f"| {k + 1} | {e['t']:.4f} | {e['kind']} | {e['vx']:+.4f} | {e['vz']:+.4f} | {e['w']:+.4f} |")
        lines.append("")
    (out / "analytic.md").write_text("\n".join(lines) + "\n")

    run, frames = simulate("plank_drops")
    rows, skipped = plank_compare(scene, frames)
    # same planks with a 4x smaller timestep (first order: errors should shrink ~4x)
    import tempfile
    fine = json.loads(json.dumps(scene))
    fine["settings"]["timestep"] = scene["settings"]["timestep"] / 4
    with tempfile.TemporaryDirectory() as tmp:
        path = pathlib.Path(tmp) / "plank_drops_fine.json"
        path.write_text(json.dumps(fine))
        res = subprocess.run([str(SIM), str(path), "rigid"], capture_output=True, text=True, check=True)
        fine_frames = json.loads((pathlib.Path(re.search(r"Saved run to (.*)", res.stdout).group(1).strip()) / "animation.json").read_text())["frames"]
    fine_rows, fine_skipped = plank_compare(fine, fine_frames)

    def summary(rs, k):
        rel = sorted(r["rel"] for r in rs if r["k"] == k)
        if not rel: return "–", "–", "–", 0
        return f"{100 * rel[len(rel) // 2]:.2f} %", f"{100 * sum(rel) / len(rel):.2f} %", f"{100 * rel[-1]:.2f} %", len(rel)

    lines = ["# Plank drops: simulation vs analytic", "",
             f"Simulated with `build/dev/fft_sim scenes/plank_drops.json rigid` (run `{shown(run)}`), timestep "
             f"{scene['settings']['timestep']:.6f} s, {scene['settings']['solver_iterations']} solver iterations, one frame per step.",
             "After every impact the simulated velocity state (vx, vz, w) is measured in the middle of the following flight",
             "(central differences of the frames, exact in free flight). The simulated flight is traced back to the moment its",
             "corner left the ground (the simulation's own impact time), which gives the rebound velocity right after the",
             "impact. Error = |(dvx, dvz, dw L/2)| / |(vx, vz, w L/2)|: the relative error of the rebound velocity of the",
             "plank's ends. The difference in impact time is reported separately.", "",
             f"Not compared: impacts where a second corner reaches the ground within 2 steps (a near-flat landing: the",
             f"simulation resolves both corners as one simultaneous impact, the analytic sequence one after the other; both",
             f"are valid models of a nearly simultaneous double impact but give different rebounds) and every later impact",
             f"of that plank: {skipped} impacts at dt = 1/240, {fine_skipped} at dt = 1/960.", "",
             "## Statistics by impact number", "",
             "| impact | compared (1/240) | median | mean | max | median \\|dt hit\\| | compared (1/960) | median | mean | max | median \\|dt hit\\| |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    def median_hit(rs, k):
        d = sorted(abs(r["dt_hit"]) for r in rs if r["k"] == k)
        return f"{1000 * d[len(d) // 2]:.1f} ms" if d else "–"
    for k in range(1, 1 + max([r["k"] for r in rows + fine_rows] + [0])):
        d1, m1, x1, n1 = summary(rows, k)
        d4, m4, x4, n4 = summary(fine_rows, k)
        lines.append(f"| {k} | {n1} | {d1} | {m1} | {x1} | {median_hit(rows, k)} | {n4} | {d4} | {m4} | {x4} | {median_hit(fine_rows, k)} |")
    fine_by = {(r["id"], r["k"]): r for r in fine_rows}
    named = [r for r in rows if not r["id"].startswith("random")]
    lines += ["", "## Chosen planks", "", "| plank | impact | regime | t (s) | analytic (vx, vz, w) | simulated (vx, vz, w) | error | error at dt/4 |", "|---|---|---|---|---|---|---|---|"]
    for r in named:
        f = fine_by.get((r["id"], r["k"]))
        lines.append(f"| {r['id']} | {r['k']} | {r['regime']} | {r['t']:.3f} | {fmt(r['a'])} | {fmt(r['s'])} | {100 * r['rel']:.2f} % | "
                     + (f"{100 * f['rel']:.2f} % |" if f else "– |"))
    lines += ["", "## Random planks (first three impacts)", "", "| plank | impact | regime | error | error at dt/4 |", "|---|---|---|---|---|"]
    for r in rows:
        if r["id"].startswith("random") and r["k"] <= 3:
            f = fine_by.get((r["id"], r["k"]))
            lines.append(f"| {r['id']} | {r['k']} | {r['regime']} | {100 * r['rel']:.2f} % | {(f"{100 * f['rel']:.2f} %") if f else "–"} |")

    # the flat drop: the whole bounce series until rest
    flat = next(b for b in scene["bodies"] if b["id"] == "flat-drop")
    ev = plank_events(flat, g, T)
    def bounces(frs):
        zs = [(f["time"], next(b for b in f["bodies"] if b["id"] == "flat-drop")["position"][2] - flat["size"][2] / 2) for f in frs]
        hits_, peaks_ = [], []
        for (t0, z0), (t1, z1), (t2, z2) in zip(zs, zs[1:], zs[2:]):
            if z1 < z0 and z1 <= z2 and z1 < 2e-3: hits_.append(t1)
            if z1 > z0 and z1 >= z2 and z1 > 1e-4: peaks_.append((t1, z1))
        return hits_, peaks_
    sim_hits, peaks = bounces(frames)
    _, fine_peaks = bounces(fine_frames)
    lines += ["", "## The flat drop until rest (e = 0.5, from 1 m)", "",
              "Analytic: every impact keeps the plank level, the rebound speed is e times the impact speed, so the k-th",
              "apex is e^(2k) h and the bounces stop when the impact speed falls below 1 cm/s.", "",
              "| bounce | analytic impact time (s) | simulated (lowest frame) | analytic apex (m) | simulated apex (m) | at dt/4 |", "|---|---|---|---|---|---|"]
    hits = [e for e in ev if e["kind"] in ("sticks", "slides")]
    for k, e in enumerate(hits):
        apex_a = e["vz"] ** 2 / (2 * g)
        st = f"{sim_hits[k]:.4f}" if k < len(sim_hits) else "–"
        sp = f"{peaks[k][1]:.5f}" if k < len(peaks) else "–"
        fp = f"{fine_peaks[k][1]:.5f}" if k < len(fine_peaks) else "–"
        lines.append(f"| {k + 1} | {e['t']:.4f} | {st} | {apex_a:.5f} | {sp} | {fp} |")
    rest = next((e["t"] for e in ev if e["kind"] == "rest"), None)
    lines += ["", f"Analytic: {len(hits)} bounces, at rest from t = {rest:.4f} s. Simulated: {len(peaks)} rebounds above 0.1 mm "
              f"({len(fine_peaks)} at dt/4).", "",
              "## Where the differences come from", "",
              "- Contacts are found at the start of a step, after a corner has already crossed the ground: the impulse acts up",
              "  to one step late, at a slightly different tilt (by w dt) and lever arm, so each impact is computed for a",
              "  slightly different configuration. This is a first-order (O(dt)) error: it shrinks roughly 3-7x at dt/4.",
              "- Impact times drift: each simulated impact is detected up to one step late, and later impacts inherit the",
              "  shifts (see the |dt hit| columns). The rebound velocities themselves stay much closer (the flat drop's apex",
              "  heights agree to a few tenths of a millimetre), so the timing is reported apart from the velocity error.",
              "- The contact lasts a few steps (until the overlap is pushed out) while gravity and the rotation keep acting;",
              "  the analytic impact is instantaneous. This leaves 1-3 % on some first impacts even at dt/4.",
              "- Later impacts inherit the earlier timing and tilt errors, and a small difference decides which corner",
              "  hits next, so errors grow with the impact number (the motion is sensitive like a bouncing die).",
              "- Bounces whose flight is shorter than a few steps cannot be resolved (the last bounces of the flat drop: a",
              "  rebound of 2 cm/s flies 4 ms, one step).",
              "- The two corners of an edge are solved one after the other; 10 iterations leave a residual of ~1e-7.", "",
              "How these errors can be reduced (smaller timestep, solver settings, speculative contacts) and what was tried:",
              "docs/RIGID_BODY.md, section 7.6.", ""]
    (out / "differences.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines[:40]))


# ------------------------------------------------------------------ tumble lab (torque-free rotation)
TUMBLE_SIZE, TUMBLE_MASS, TUMBLE_SECONDS = [0.8, 0.4, 0.2], 10.0, 12.0
TUMBLE_CASES = [  # name, body angular velocity at t = 0 (rad/s), what it shows
    ("long-axis", [6.0, 0.0, 0.3], "spin about the smallest moment (long axis), slightly disturbed: stable, a small wobble"),
    ("middle-axis", [0.0, 6.0, 0.2], "spin about the middle moment, slightly disturbed: flips over and back periodically (tennis racket theorem)"),
    ("short-axis", [0.3, 0.0, 6.0], "spin about the largest moment (short axis), slightly disturbed: stable, a small wobble"),
    ("tumbling", [3.0, 0.0, 6.0], "spin about no principal axis: large periodic tumbling"),
]


def make_tumble_lab_scene():
    bodies = [{"id": name, "kind": "rigid", "shape": "box", "position": [3.0 * i, 0.0, 2.0], "rotation": [1.0, 0.0, 0.0, 0.0],
               "size": TUMBLE_SIZE, "mass": TUMBLE_MASS, "velocity": [0, 0, 0], "angular_velocity": w}
              for i, (name, w, _) in enumerate(TUMBLE_CASES)]
    scene = {"description": "Torque-free rotation (validation, zero gravity): four planks 0.8 x 0.4 x 0.2 m spinning in the air, "
                            "about the long, middle and short axis (each slightly disturbed) and about no principal axis. The "
                            "middle-axis one flips over periodically (tennis racket theorem). Compare with: python3 "
                            "scripts/rigid_validation.py tumble_lab (exact solution: Jacobi elliptic functions).",
             "schema_version": 1,
             "settings": {"frames": int(TUMBLE_SECONDS * 240) + 1, "fps": 240, "timestep": 1 / 240, "gravity": [0, 0, 0],
                          "ground_z": -3.0, "solver_iterations": 10, "enable_fly": False, "enable_biting": False,
                          "bite_rate": 0.06, "bite_distance": 0.15},
             "physical_materials": {}, "bodies": bodies}
    (ROOT / "scenes" / "tumble_lab.json").write_text(json.dumps(scene, indent=2) + "\n")


def ellipj(u, m):
    """Jacobi elliptic functions sn, cn, dn of u with parameter m = k^2 (0 <= m < 1), by the
    arithmetic-geometric mean (Abramowitz & Stegun 16.4)."""
    a, b, c = [1.0], math.sqrt(1 - m), [math.sqrt(m)]
    while abs(c[-1]) > 1e-16 and len(a) < 60:
        a.append((a[-1] + b) / 2), c.append((a[-2] - b) / 2)
        b = math.sqrt(a[-2] * b)
    phi = 2 ** (len(a) - 1) * a[-1] * u
    for n in range(len(a) - 1, 0, -1): phi = (phi + math.asin(c[n] / a[n] * math.sin(phi))) / 2
    sn, cn = math.sin(phi), math.cos(phi)
    return sn, cn, math.sqrt(1 - m * sn * sn)


def ellipk(m):  # complete elliptic integral of the first kind K(m), m = k^2
    a, b = 1.0, math.sqrt(1 - m)
    for _ in range(60): a, b = (a + b) / 2, math.sqrt(a * b)
    return math.pi / (2 * a)


def euler_free(I, W0):
    """Exact torque-free motion (Landau & Lifshitz, Mechanics, section 37) for I1 < I2 < I3 and a
    start with W0[1] = 0 or W0[0] = 0: returns body angular velocity w(t), lambda, m = k^2, K and
    whether the motion goes round axis 3 (L^2 > 2 E I2) or axis 1."""
    L2 = sum((i * w) ** 2 for i, w in zip(I, W0))
    E2 = sum(i * w * w for i, w in zip(I, W0))  # 2E
    a, b, c = (0, 1, 2) if L2 > E2 * I[1] else (2, 1, 0)  # c: the axis it goes round (never changes sign)
    lam = math.sqrt((I[c] - I[b]) * (L2 - E2 * I[a]) / (I[a] * I[b] * I[c]))
    m = (I[b] - I[a]) * (E2 * I[c] - L2) / ((I[c] - I[b]) * (L2 - E2 * I[a]))
    A = [0.0] * 3
    A[a] = math.sqrt((E2 * I[c] - L2) / (I[a] * (I[c] - I[a])))
    A[b] = math.sqrt((E2 * I[c] - L2) / (I[b] * (I[c] - I[b])))
    A[c] = math.sqrt((L2 - E2 * I[a]) / (I[c] * (I[c] - I[a])))
    K = ellipk(m)
    tau0 = 0.0 if W0[1] == 0 else K  # w_b = A_b sn: 0 at tau = 0, its maximum at tau = K (then w_a = 0)
    sign = [1.0 if x >= 0 else -1.0 for x in W0]
    def w(t):
        sn, cn, dn = ellipj(lam * t + tau0, m)
        out = [0.0] * 3
        out[a], out[b], out[c] = A[a] * cn, A[b] * sn, A[c] * dn
        return [o * sg for o, sg in zip(out, sign)] if tau0 == 0 else out
    return w, lam, m, K, ("3 (short)" if c == 2 else "1 (long)")


def tumble_lab(new_scene=False):
    if new_scene or not (ROOT / "scenes" / "tumble_lab.json").exists(): make_tumble_lab_scene()
    scene = json.loads((ROOT / "scenes" / "tumble_lab.json").read_text())
    x, y, z = TUMBLE_SIZE
    I = [TUMBLE_MASS / 12 * (y * y + z * z), TUMBLE_MASS / 12 * (x * x + z * z), TUMBLE_MASS / 12 * (x * x + y * y)]
    out = OUT / "tumble_lab"
    out.mkdir(parents=True, exist_ok=True)
    lines = ["# Tumble lab: analytic results", "",
             "Generated by `scripts/rigid_validation.py` from `scenes/tumble_lab.json`: zero gravity, no contacts, so no",
             "torque. Theory: docs/RIGID_BODY.md, section 2.1.", "",
             f"Plank {x} x {y} x {z} m, {TUMBLE_MASS} kg: principal moments I1 = {I[0]:.5f}, I2 = {I[1]:.5f}, I3 = {I[2]:.5f} kg m^2",
             "(about its long, middle and short axis).", "",
             "Exact solution of Euler's equations I dw/dt = -w x (I w) (Landau & Lifshitz, Mechanics, section 37): with",
             "L^2 = |I w|^2 and 2E = w . I w, if L^2 > 2E I2 (else swap axes 1 and 3)",
             "",
             "    w1 = A1 cn(tau), w2 = A2 sn(tau), w3 = A3 dn(tau),   tau = lambda t + tau0,",
             "    A1^2 = (2E I3 - L^2) / (I1 (I3 - I1)),  A2^2 = (2E I3 - L^2) / (I2 (I3 - I2)),  A3^2 = (L^2 - 2E I1) / (I3 (I3 - I1)),",
             "    lambda^2 = (I3 - I2)(L^2 - 2E I1) / (I1 I2 I3),  k^2 = (I2 - I1)(2E I3 - L^2) / ((I3 - I2)(L^2 - 2E I1)).",
             "",
             "The body-frame angular momentum M = I w (= R^T L, L fixed in the world) is periodic with period 4K(k)/lambda.",
             "For the middle-axis plank the middle component M2 changes sign every 2K(k)/lambda: the plank flips over.",
             "The angular momentum L and the energy E stay constant.", "",
             "| plank | w(0) body (rad/s) | goes round axis | k^2 | lambda (1/s) | period 4K/lambda (s) | what it shows |",
             "|---|---|---|---|---|---|---|"]
    exact = {}
    for name, W0, what in TUMBLE_CASES:
        w, lam, m, K, axis = euler_free(I, W0)
        exact[name] = (w, lam, m, K)
        lines.append(f"| {name} | {fmt(W0)} | {axis} | {m:.6f} | {lam:.4f} | {4 * K / lam:.4f} | {what} |")
    _, lam, m, K = exact["middle-axis"]
    lines += ["", f"Middle-axis plank: flips (M2 changes sign) at t = K/lambda + n 2K/lambda = {K / lam:.4f} + n {2 * K / lam:.4f} s.", ""]
    (out / "analytic.md").write_text("\n".join(lines) + "\n")

    run, frames = simulate("tumble_lab")
    rows = []
    flips = []
    for name, W0, _ in TUMBLE_CASES:
        w, lam, m, K = exact[name]
        L0 = [i * c for i, c in zip(I, W0)]  # the bodies start unrotated: world = body frame
        Ln = norm(L0)
        worst, worst_old = 0.0, 0.0
        prev = None
        for k, f in enumerate(frames):
            t = f["time"]
            _, q = pose(frames, k, name)
            M = mat_vec(transpose(rotation_matrix(q)), L0)
            Ma = [i * c for i, c in zip(I, w(t))]
            worst = max(worst, norm(sub(M, Ma)) / Ln)
            # The old solver kept w constant in the world: the plank turned about w(0) at |w(0)|.
            s0 = norm(W0)
            ang, ax = s0 * t, mul(1 / s0, W0)
            half = [math.cos(ang / 2)] + mul(math.sin(ang / 2), ax)
            worst_old = max(worst_old, norm(sub(mat_vec(transpose(rotation_matrix(half)), L0), Ma)) / Ln)
            if name == "middle-axis":
                if prev is not None and (M[1] > 0) != (prev[1] > 0):
                    flips.append(prev[0] + (t - prev[0]) * prev[1] / (prev[1] - M[1]))
                prev = (t, M[1])
        rows.append(f"| {name} | {100 * worst:.1e} % | {100 * worst_old:.1f} % |")
    _, lam, m, K = exact["middle-axis"]
    flip_rows = [f"| {n + 1} | {K / lam + n * 2 * K / lam:.4f} | {tf:.4f} | {1000 * (tf - K / lam - n * 2 * K / lam):+.3f} |"
                 for n, tf in enumerate(flips)]
    lines = ["# Tumble lab: simulation vs analytic", "",
             f"Simulated with `build/dev/fft_sim scenes/tumble_lab.json rigid` (run `{shown(run)}`), timestep "
             f"{scene['settings']['timestep']:.6f} s, {TUMBLE_SECONDS:.0f} s, one frame per step.", "",
             "## Body-frame angular momentum M(t) = R(t)^T L", "",
             "Largest |M_simulated - M_exact| / |L| over the run. M is computed from the simulated orientation, so this",
             "measures the orientation error that matters for the rotation. Last column: the same for the old solver",
             "(angular velocity kept constant in flight), computed in closed form.", "",
             "| plank | simulated | old solver (constant w) |", "|---|---|---|", *rows, "",
             "## Middle-axis plank: flip times (M2 changes sign)", "",
             "| flip | exact t (s) | simulated t (s) | difference (ms) |", "|---|---|---|---|", *flip_rows, "",
             f"The old solver never flips (constant angular velocity). L and E are kept to round-off by the "
             "integrator (tests/test_rigid.cpp, test 9).", ""]
    (out / "differences.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


def fmt(v): return "(" + ", ".join(f"{x:+.4f}" for x in v) + ")"


if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    if not SIM.exists(): sys.exit(f"{SIM} not found: build first (bash scripts/build.sh)")
    if which in ("impulse_lab", "all"): impulse_lab()
    if which in ("friction_ramp", "all"): friction_ramp()
    if which in ("plank_drops", "all"): plank_drops("--new-scene" in sys.argv)
    if which in ("tumble_lab", "all"): tumble_lab("--new-scene" in sys.argv)
