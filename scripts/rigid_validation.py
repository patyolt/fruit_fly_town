#!/usr/bin/env python3
"""Rigid-body validation: analytic answers vs. the simulation (not part of the CTest suite).

    python3 scripts/rigid_validation.py [impulse_lab|friction_ramp|all]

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


def frame_at(frames, t): return min(range(len(frames)), key=lambda k: abs(frames[k]["time"] - t))


def pose(frames, k, id):
    b = next(b for b in frames[k]["bodies"] if b["id"] == id)
    return b["position"], b["rotation"]


def measured_velocity(frames, id, t):
    """Linear and angular velocity from frames k and k+1 (the integrator rotates by
    exp(w dt) * q, so the world angular velocity is the axis-angle of q1 * q0^-1 over dt)."""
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
             f"Simulated with `build/dev/fft_sim scenes/impulse_lab.json rigid` (run `{run.relative_to(ROOT)}`), "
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
             f"Simulated with `build/dev/fft_sim scenes/friction_ramp.json rigid` (run `{run.relative_to(ROOT)}`), "
             f"timestep {scene['settings']['timestep']:.6f} s, {scene['settings']['solver_iterations']} solver iterations; "
             f"distance travelled along the slope (ground: along x) after {frames[last]['time']:.3f} s.", "",
             "| body | analytic (m) | simulated (m) | difference (m) | relative |", "|---|---|---|---|---|", *rows, "",
             "Expected discretisation error of symplectic Euler (the velocity is updated before the position):",
             "about -v0 dt / 2 for a brick that slides to a stop and +a T dt / 2 for an accelerating one (dt = 1/240 s).", ""]
    (out / "differences.md").write_text("\n".join(lines) + "\n")
    print((out / "differences.md").read_text())


def fmt(v): return "(" + ", ".join(f"{x:+.4f}" for x in v) + ")"


if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    if not SIM.exists(): sys.exit(f"{SIM} not found: build first (bash scripts/build.sh)")
    if which in ("impulse_lab", "all"): impulse_lab()
    if which in ("friction_ramp", "all"): friction_ramp()
