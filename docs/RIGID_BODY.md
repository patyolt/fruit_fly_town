# Rigid-body dynamics in Fruit Fly Town

This document explains the rigid-body physics of `fft_core`: what is simulated, which
equations are used, how contacts are found and resolved, how the material parameters of two
bodies are combined, which numbers were measured, and where each idea comes from. The code
is `src/solvers/RigidBodySolver.cpp` (the solver) and `src/solvers/BoxContact.cpp` (box-box
contact points), called once per step by all three simulation drivers (`Simulation`,
`FluidSimulation`, `DeformableSimulation`). Each driver owns one solver object
(`rigidSolver`) for its whole run, because the solver remembers last step's contacts (warm
starting, 4.5).

Notation: `x` position of the centre of mass, `q` orientation
(unit quaternion), `v` linear velocity, `w` angular velocity (world frame), `m` mass, `I`
inertia tensor, `dt` timestep, `n` contact normal, `r` offset from a body's centre of mass to
the contact point, `e` restitution, `mu_s` / `mu_k` static / kinetic friction coefficient.
Units: m, kg, s; Z up.

## Contents

1. [Bodies](#1-bodies)
2. [One time step](#2-one-time-step)
3. [Finding contacts](#3-finding-contacts)
4. [Contact impulses: the velocity solver](#4-contact-impulses-the-velocity-solver)
5. [Removing overlap: split impulse](#5-removing-overlap-split-impulse)
6. [Parameters: per body, per pair, solver constants](#6-parameters-per-body-per-pair-solver-constants)
7. [Validation](#7-validation)
8. [Limitations and next steps](#8-limitations-and-next-steps)
9. [References](#9-references)

## 1. Bodies

A body (`include/fft/model/Body.hpp`) is a solid **sphere** (radius) or **box** (full edge
lengths `size`) with explicit `mass`. Its state is `x, q, v, w`.

Inertia assumes uniform density and is computed from shape and mass
(`Body::localInertia`, `Body::inverseInertia`), in the body frame:

| shape | principal moments |
|---|---|
| sphere, radius R | I = 2/5 m R² (all three) |
| box, edges a, b, c | I_x = m (b² + c²) / 12, I_y = m (a² + c²) / 12, I_z = m (a² + b²) / 12 |

The world-frame inverse inertia is `I_world⁻¹ = R I_body⁻¹ Rᵀ` with `R` the rotation matrix
of `q` [5]. It is computed once per body per step (the orientation does not change while
contacts are solved).

A **fixed** body has inverse mass 0 and inverse inertia 0: impulses do not change it, but its
velocity still counts in relative velocities (kinematic bodies of the fluid lab). The
**ground** plane `z = ground_z` is treated as one more fixed body.

Material `density` is not used by the solver; mass is always the body's own `mass`. The editor
can set masses from it on request (density × volume, per body or for all bodies of a material).

## 2. One time step

`RigidBodySolver::step(scene, dt)`:

```
0. (sleeping on) a sleeping body changed from outside wakes its island
1. contacts = findContacts(positions, velocities)     start-of-step state, before gravity
   (broad phase: sweep and prune; sleeping bodies get no contacts unless an awake body
   touches them, which wakes their island and the search is repeated)
   each contact that existed last step takes over last step's impulses (warm starting)
2. v += g dt                         (non-fixed bodies)
3. apply the warm-start impulses once, then
   repeat solver_iterations times:   body pair by body pair (4.7): one point: friction, then
                                     normal impulse; two points: both together; three or more:
                                     in turn, at an impact repeated until they agree
4. repeat solver_iterations times:   push impulses (pseudo-velocities), two points together
5. x += (v + v_push) dt;   q: torque-free turn over dt (2.1), then q = exp(w_push dt) q;
   w = I_world⁻¹ L for the new orientation (non-fixed, awake bodies)
6. (sleeping on) islands whose bodies have all been still for 0.5 s fall asleep
```

This is the sequential-impulse scheme of Catto [1, 2] (same order as Box2D Lite: apply
forces, prepare and warm start contacts, iterate impulses, integrate positions) with two changes: contacts are
found *before* gravity is added (so the measured impact speed does not contain this step's
gravity kick, see 4.2), and overlap is removed by a split impulse (section 5) instead of a
Baumgarte term.

**Integration** is symplectic (semi-implicit) Euler: velocities first, then positions with
the new velocities [13]. The rotation after the contacts is torque-free: the angular momentum
is kept and the body turns as Euler's equations say (2.1). For spheres and cubes this is one
exact rotation of angle `|w| dt` about `w`.

Symplectic Euler has an O(dt) error in positions that the validation shows directly: a box
sliding to a stop under constant deceleration `a` travels `v0²/(2a) − v0 dt / 2` instead of
`v0²/(2a)` (sum of the discrete steps), 6 mm short at 3 m/s and dt = 1/240 s, which is
exactly what is measured (section 7).

### 2.1 Free rotation: torque-free tumbling

After the contact impulses nothing turns a body (gravity acts at the centre of mass), so for
the rest of the step its **world angular momentum** `L = I_world w` is constant, with
`I_world = R I_body Rᵀ`. The inertia in world space turns with the body, so `w = I_world⁻¹ L`
changes even without any torque. This is Euler's equations, `I dW/dt = −W × (I W)` in the body
frame [27]. A plank spun about a skew axis therefore wobbles, and a spin about the axis of the
middle moment flips over periodically (the tennis racket or Dzhanibekov effect [28]). Until
this step (commit aa786cc) `w` was kept constant in flight. That is right for spheres, cubes and
spins about a principal axis, but wrong otherwise: the orientation of a skew-spinning plank was
off by up to 62° after 2 s and `L` by 31 %, at every timestep (7.2, tumble lab).

**Method: a splitting integrator** [24–26]. With the body-frame angular momentum `M = Rᵀ L`
and a reference moment `I_r`, the kinetic energy splits as

```
T = |M|² / (2 I_r)  +  Σ over the other two axes k of  (1/I_k − 1/I_r) M_k² / 2
```

Each part on its own is an exact rotation. The first turns the body about the fixed vector `L`
at the rate `|L| / I_r` (in world space). Each other part turns it about its own body axis `k`
at the rate `(1/I_k − 1/I_r) M_k`, and `M_k` stays constant. One step composes them
symmetrically:

```
k-axis turns for dt/2 (both corrections) → turn about L for dt → k-axis turns for dt/2 (reverse order)
w = R I_body⁻¹ Rᵀ L
```

Properties:
- `L` is kept to round-off: every part is a rotation that conserves it.
- The energy is not exactly constant, but its error stays small and bounded, with no drift. The
  method is symplectic: it keeps the geometric structure of the exact flow [13, 24].
- It is time reversible and second order: the orientation error falls 16× when dt falls 4×.
- It is exact for a spin about a principal axis, for spheres and cubes, and for symmetric tops
  (two equal moments).

**Reference axis.** The largest or the middle moment works well (over six test shapes the
largest was the more robust); the smallest is poor, because its fast
turn about `L` and its large corrections cancel. When two moments are equal (a square plate),
`I_r` is one of them: then the two remaining parts commute and the step is exact. Measured over
2 s on a 2 × 0.3 × 0.1 m plank spinning about a skew axis, at dt = 1/240, the orientation error
is 9e-6 rad with the middle moment, 5e-5 with the largest, and 1 rad with the smallest.
Fassò [26] compares these choices in detail.

**Split impulse.** The push turn `exp(w_push dt)` (section 5) only corrects overlap; it is not
motion. It is applied after the torque-free turn and does not change `L`: `w` is recomputed from
`L` for the corrected orientation.

**Cost:** five quaternion products per non-spherical body per step, which is invisible in the
timings (town_400: 1.78 s before, 1.83 s after).

Two things the new rotation shows:
- A spin about the middle axis is unstable in reality. A plank tossed spinning about its width
  (the plank-drop scene) now amplifies a tiny out-of-plane spin, as a real plank would. The
  growth rate is `λ = ω √((I3 − I2)(I2 − I1) / (I1 I3))`, about 6/s for the spinning toss. For
  that reason the unit test of steady spin uses only the stable axes, and a separate test checks
  the flips themselves.
- Planks that land on an edge used to get a small out-of-plane spin from the contact solver (the
  two corners were solved one after the other). The old integrator kept that spin constant, the
  new one made it tumble, and the plank-drop planks drifted sideways by centimetres. The contact
  points of one body pair are now solved together (4.7), which removes it.

## 3. Finding contacts

A contact is a point `p`, a unit normal `n` (pointing from body a to body b) and an overlap
depth `d > 0`. All contacts are found once per step from the start-of-step state.

### 3.1 Ground

The candidate points of a body are the bottom point of a sphere (`x − R ẑ`) or the 8 corners
of a box (`x + R (±a/2, ±b/2, ±c/2)`). Every point below `ground_z` is a contact with normal
`+ẑ` and depth `ground_z − z_point`. A box resting flat has 4 ground contacts, one on an edge
2, one on a corner 1.

On the showcase terrain (`"terrain": "four_rivers_v1"`) the ground is also the terrain's
collision mesh, the triangles of the 0.5 m height grid (`LakeTerrain::surfaceAt` gives the
height `h(x, y)` and the triangle's normal `n`). A candidate point is below it by
`d = (h(x, y) − z) n_z`, its distance to the triangle's plane, with normal `n`; the deeper of
plane and terrain counts. A sphere's candidate point is `x − R n` (n under its centre), so it
touches a slope where it really does. Bonded parts within 2 cm of this ground still count as
standing on it (section 10).

### 3.2 Sphere-sphere

Overlap when the centre distance is less than `R_a + R_b`: `n = (x_b − x_a)/|x_b − x_a|`,
`d = R_a + R_b − |x_b − x_a|`, point in the middle of the overlap.

### 3.3 Sphere-box

The sphere centre is expressed in the box frame and clamped to the box (`[-a/2, a/2]` per axis);
that clamped point is the closest point of the box [11, section 5.1.4]. If it is closer than
`R`, the contact point is that closest point, `n` points from it to the centre and
`d = R − distance`. If the centre is inside the box, the sphere leaves through the nearest
face (`Body::contains`) and `d = R + distance to that face`.

### 3.4 Box-box (`BoxContact.cpp`)

1. **Separating axis test** [9, 11]. Two convex boxes are disjoint if and only if their
   projections onto some axis are disjoint. For boxes 15 axes suffice: the 3 face normals of
   each box and the 9 cross products of an edge direction of a with one of b. The axis with
   the smallest overlap is the contact normal and the overlap is the depth. Face axes are
   preferred: an edge-edge axis wins only if its overlap is clearly smaller
   (`< 0.95 · best − 1e-4`), which avoids flipping between nearly equal axes on resting stacks
   (Box2D [16] and Gregorius [12] use the same kind of bias).
2. **Face contact** (reference face of one box, incident face of the other). The incident face
   (the face of the other box most anti-parallel to `n`) is a 4-gon. It is clipped against
   the 4 side planes of the reference face with Sutherland–Hodgman polygon clipping [10]:
   each clip keeps the vertices inside the plane and adds the points where an edge crosses
   it. Every remaining vertex below the reference face is a contact, with its own depth, placed
   half-way between the two surfaces. A brick resting on a brick gives its 4 bottom corners; a
   brick turned on another gives up to 8 points along the edges. This is the standard
   "contact manifold by clipping" used by Box2D and Bullet [2, 12].
3. **Edge-edge contact**: one point half-way between the closest points of the two edge
   lines [11, section 5.1.9].

An earlier version tested only "box corners inside the other box"; equal bricks stacked
exactly on top of each other have no corner strictly inside the other, so the tower fell
through. Clipping fixed that.

### 3.5 Broad phase: sweep and prune, clusters as one box

Testing every pair costs n(n−1)/2 tests per step (1.25 million for 1600 planks). The broad
phase finds the few pairs that can touch, with **sweep and prune** (sort and sweep) [19, 20; 11,
ch. 7]:

1. every body gets an axis-aligned bounding box: a sphere `x ± R`; a box `x ± |R| h`, where
   `|R|` is the rotation matrix with absolute entries and `h` the half size (the extent of a
   rotated box along each world axis), padded by 1e-6 m;
2. the boxes are sorted by their lowest x;
3. sweep: body p can only overlap the following bodies that start before p ends in x; of those,
   the ones that also overlap in y and z are candidate pairs.

Bonded clusters (section 10) take part as **one box each**, the bounding box of their parts
(kept in the cluster's frame, so it is not recomputed from the parts). Where a body's box meets
a cluster's box, a grid of the cluster's parts (1 m cells in the cluster's frame, built when the
cluster forms) gives the parts that may overlap it; where two clusters meet, every part of the
smaller one is looked up in the other's grid. Parts of one cluster are never paired. The
showcase's 60 000 tower bricks are seven boxes in the sweep; sweeping them one by one would pair
thousands of bricks of every wall that runs along y (they all overlap in x).

Then, as before, a pair is skipped if both bodies are fixed or the bounding spheres (radius `R`
or half the box diagonal) do not overlap, and the narrow phase (3.1–3.4) runs.

**No contact is missed**: a body lies inside its bounding box, so two bodies that touch have
overlapping boxes, and the sweep (with the cluster grids) finds every pair of overlapping boxes. The candidate pairs are
sorted back into the old order (i < k, by i then k), so the contacts and the Gauss–Seidel order
are exactly those of the all-pairs loop: the results are **byte-for-byte identical** (checked on
all test scenes and on towns of 100–1600 planks, collapses included, section 7.7). Cost:
O(n log n) for the sort plus the overlapping pairs.

### 3.6 Sleeping (scene setting `sleeping`, off by default)

Most bodies of a town are at rest most of the time. Sleeping (as in Box2D [16, 21]) skips them:

- **Islands.** After each step the awake bodies are grouped into islands: bodies connected by
  contacts (union-find [22]); the ground and fixed bodies do not connect islands, otherwise
  everything on the ground would be one island.
- **State.** Kept per body index (a vector; looked up by id only when bodies were added or
  removed), so 60 000 resting bricks cost a few array passes per step, not map lookups.
- **Falling asleep.** A body slower than 1 cm/s and 2°/s collects "still time". When every body
  of an island has been still for 0.5 s (Box2D's values), the whole island falls asleep: its
  velocities are set to zero and its state is stored.
- **Asleep** means: no gravity, no integration, no contacts (sleeping–sleeping, sleeping–fixed
  and sleeping–ground pairs are skipped before the narrow phase). It keeps its warm-start
  impulses, so a stack that wakes up starts with its load.
- **Waking up.** (a) An awake body (or a fixed body that is being moved) touches a sleeping
  one: its whole island wakes and the contact search is repeated, so the impact is handled in
  the same step. (b) Anything changed a sleeping body from outside (velocity, position,
  rotation, size or radius differ from the stored state: a fly's thrust, a bite, the editor):
  its island wakes.

Waking a whole island matters: a brick sleeping on a brick that gets knocked away must fall too;
it does, because they were one island.

Sleeping changes results slightly (bodies at rest are frozen instead of being re-solved every
step), so it is off by default (the fluid and deformable labs never use it) and switched on in
the town scenes. Measured effects are in section 7.7.

## 4. Contact impulses: the velocity solver

### 4.1 Relative velocity and effective mass

For a contact between a and b at `p`, with `r_a = p − x_a` and `r_b = p − x_b`, the relative
velocity of the two material points is

```
u = (v_b + w_b × r_b) − (v_a + w_a × r_a)          u_n = u · n
```

An impulse `P` applied at `p` (`+P` on b, `−P` on a) changes the velocities by
`Δv = P/m`, `Δw = I⁻¹ (r × P)`. Along a unit direction `d` the change of `u · d` per unit of
impulse is the **inverse effective mass**

```
k_d = 1/m_a + (r_a × d) · I_a⁻¹ (r_a × d) + 1/m_b + (r_b × d) · I_b⁻¹ (r_b × d)
```

(Mirtich [4], Baraff [5]). A push off-centre also turns the body, so the body "feels" lighter
than `m`: `k` is larger than `1/m_a + 1/m_b`. The impulse that changes `u · d` by `Δu` is
`Δu / k_d`. `k_n`, `k_t1`, `k_t2` are computed once per contact.

### 4.2 Restitution (bouncing)

Newton's impact law: after an impact the normal relative velocity is `−e` times the one before.
In the solver this becomes a **target normal velocity**

```
u_n target = −e · u_n0    if u_n0 < −0.01 m/s,     else 0
```

where `u_n0` is the approach speed measured when the contact is found. Slow contacts
(resting, sliding) are made inelastic so they settle instead of jittering; Box2D uses the same
idea with a 1 m/s threshold (`b2_velocityThreshold`) [16].

Why the threshold is measured **before gravity**: at 240 Hz gravity alone gives every resting
body an approach speed of `g dt = 9.81/240 = 0.041 m/s` each step. With the threshold after
gravity (the earlier version used 0.2 m/s, safely above that) a threshold of 0.01 m/s would
make every resting body with `e > 0` bounce by `e · 0.041 m/s` every step. Finding contacts
before the gravity kick means a resting body approaches at ~0, so the threshold can be 20×
smaller than before and only real impacts bounce. Guendelman, Bridson and Fedkiw [7] separate
collisions (with restitution) from resting contact in a similar spirit, by processing
collisions with the velocities before the gravity update.

### 4.3 Sequential impulses with accumulated, clamped impulses

All contacts form a coupled problem: for every contact the normal impulse `λ_n ≥ 0`, the
separation speed `u_n ≥ target`, and `λ_n > 0` only where `u_n = target` (a linear
complementarity problem, LCP [6, 14]). It is solved iteratively, one contact at a time
(projected Gauss–Seidel, "sequential impulses" [1, 2]):

```
Δλ   = (u_n target − u_n) / k_n                 the impulse that would reach the target
λ_new = max(λ_n + Δλ, 0)                        the TOTAL impulse may only push
apply (λ_new − λ_n) n,   λ_n = λ_new
```

The key point of Catto's method is that the **accumulated** impulse `λ_n` (the total of this
step) is clamped, not each correction. A correction may therefore be negative and take back
part of an earlier push, as long as the total still pushes. The previous version (step 1)
clamped each correction separately (`if (u_n ≥ 0) skip`); then an over-strong push of one
contact could never be undone by its neighbours, which caused the resting jitter
(|w| ≈ 0.1–0.3 rad/s) and creep. With accumulation the iteration converges to the LCP
solution: resting bodies now show |v|, |w| < 0.002 (section 7).

`solver_iterations` (scene setting, default 8; the test scenes use 10) is the number of passes
over all contacts. One pass is not enough because fixing one contact disturbs its neighbours:
in a stack the bottom contact must carry the weight of all bricks above, and information
travels about one contact per pass. Measured on the 6-brick tower (top brick drift after
0.6 s) *without* warm starting: 10 iterations 2.3 cm, 20 iterations 1.3 cm, 40 iterations
0.4 cm. Warm starting (4.5) removes most of this need.

Within each pass a contact solves friction first and the normal impulse last (Box2D's order:
non-penetration matters more than friction, so it gets the final word).

### 4.4 Friction: Coulomb, static and kinetic

Coulomb's law: the tangential impulse `λ_t` (a 2-vector in the contact plane) satisfies
`|λ_t| ≤ mu · λ_n`; while the contact sticks it is whatever stops sliding, while it slides it
has magnitude `mu_k λ_n` against the sliding direction.

Per iteration, with two unit tangents `t1, t2` (each with its own `k_t1`, `k_t2`):

```
λ_t new = λ_t − (u·t1 / k_t1,  u·t2 / k_t2)      the impulse that would stop sliding
if |λ_t new| > mu λ_n:   λ_t new *= mu λ_n / |λ_t new|     clamp the TOTAL to the friction disk
apply the change, store λ_t new
```

Clamping the accumulated 2-vector to a disk (instead of each direction separately, as Bullet
does) keeps the friction isotropic: a brick sliding diagonally gets the same
friction as one sliding along x.

**Static vs kinetic.** Each contact gets a state when it is found:

- **sticking** if its tangential speed is below 1 cm/s (`kStickSpeed`): `mu = mu_s`,
- **sliding** otherwise: `mu = mu_k`, and `t1` is the sliding direction.

A sticking contact **breaks loose** inside the iterations: as soon as the friction it needs
exceeds `mu_s λ_n`, it switches to sliding with `mu_k λ_n` for the rest of the step. So a body
at rest is held by up to `mu_s λ_n` (it stays on a slope as long as `tan θ ≤ mu_s`); once that
is exceeded it slides with `mu_k`, and a moving body is braked by `mu_k λ_n` until it slows
below 1 cm/s, then sticks again. This is the textbook Coulomb rule.

Only a contact that existed last step (warm-started, 4.5) may break loose. A brand-new contact
has `λ_n = 0` when its friction is first solved (friction comes before the normal in each pass),
so the test "needed friction > mu_s λ_n" would be true for any friction at all; it waits one
step (4 ms) instead. History of this rule, measured on the friction ramp ("breaks" brick, 1.5 s):

| rule | "breaks" brick | brick that must hold |
|---|---|---|
| state decided once per step from the speed (step 2) | −1.6 % (switches only above 1 cm/s) | holds |
| break inside the iterations, no warm starting | +0.28 % | creeps 5 mm (normal impulses not converged yet) |
| break inside the iterations, remembered contacts only, warm started (now) | −0.11 % | holds |

### 4.5 Warm starting

Consecutive steps of a resting stack need almost the same impulses. Instead of starting every
contact at `λ = 0` and rebuilding the whole load in `solver_iterations` passes, each contact
starts from last step's accumulated impulses and only corrects them [1, 2]. Because the totals
are clamped (4.3), a warm start that is too large is simply taken back.

Matching a new contact to last step's (persistent contacts, as Bullet's contact manifold [15]):

- same pair of bodies (by id; the ground is "" ),
- the remembered point, stored in body b's own frame and moved with b, is within
  `kMatchDistance = 2 cm` of the new point (Bullet's default contact breaking threshold is
  also 0.02),
- the normals differ by less than ~18° (`n_old · n_new > 0.95`).

The normal impulse is taken over as it is; the friction impulse is stored as a world vector and
projected onto the new tangents. The warm-start impulses are applied once after gravity, then
the iterations run as before. The split-impulse push (section 5) is not warm started.

Effect on the 6-brick tower (top brick at 0.85 s, just before the ball hits):

| iterations | without warm starting | with warm starting |
|---|---|---|
| 2 | — | drifts 6 mm, \|v\| 0.039 |
| 4 | — | 0.3 mm, \|v\| 0.003 |
| 10 | 2.3 cm (at 0.6 s), \|v\| ≤ 0.06 | 0.0 mm, \|v\| 0.001 |
| 40 | 0.4 cm (at 0.6 s) | — |

New impacts have no memory, so impacts, bounces and the impulse lab (section 7) are unchanged.

### 4.6 Rolling resistance

A real ball rolling on a surface slows down because both deform slightly: the normal force acts
a little ahead of the lowest point, which gives a torque against the rolling. With the
dimensionless rolling resistance coefficient `c_rr` the classical model is a resisting force
`c_rr N`, i.e. a torque of at most `c_rr N R` about the contact [18]. In the solver it is a third
accumulated, clamped impulse per contact, an **angular** impulse `L` in the contact plane:

```
w_rel  = w_b − w_a                                    relative rolling speed (spin about n is not resisted)
L new  = L − (w_rel·t1 / kr1,  w_rel·t2 / kr2)        kr = t · (I_a⁻¹ + I_b⁻¹) t
if |L new| > c_rr R λ_n:  L new *= c_rr R λ_n / |L new|     clamp the TOTAL to a disk
apply  w_a −= I_a⁻¹ ΔL,  w_b += I_b⁻¹ ΔL
```

It is solved after friction and before the normal impulse, and warm started like the others.

- `R` is the rolling radius: the sphere's radius against a box or the ground, and the effective
  radius `R_a R_b / (R_a + R_b)` for two spheres (as in Hertz contact theory [18]). Contacts
  without a sphere have no rolling resistance: boxes do not roll, and resisting their tipping
  would be wrong.
- Pair value `sqrt(c_a c_b)`; on the ground with the ground material's value, or the body's own.
- `c_rr = 0` (the default) skips the computation entirely: every scene gives byte-for-byte the
  same result as before the feature existed (checked on box_tower, box_drop, impulse_lab,
  friction_ramp and contact_lab). The fluid scenes never read it; the deformable labs' rigid
  bodies keep the default 0.

Analytic check: a solid sphere rolling without slipping, `m a = −F`, `I a/R = F R − c_rr m g R`
with `I = 2/5 m R²`, gives `a = −5/7 c_rr g`. A ball at 2 m/s with `c_rr = 0.1` stops after
`v0²/(2a) = 2.854 m`; simulated 2.850 m = 2.854 − v0 dt/2 (to 4 digits).

### 4.7 Contact points of one body pair: solved together

**The problem.** Projected Gauss–Seidel (4.3) visits the contact points one by one. For a body
that touches with several points at once this leaves a remainder after a finite number of passes
that depends on the order, and the order is arbitrary (the corner index). A plank landing exactly
on an edge (two corners, mirror symmetric) should stay in its plane, but it picked up a spin
about the vertical axis and drifted sideways, a little more every step it slid or rocked on the
edge. Measured on a 1 × 0.3 × 0.15 m plank (mu 0.5, e 0.5, 10 passes, 1 s): 0.03 rad/s and
3.9 mm sideways; in `plank_drops` 25 mm median and 1.08 m at most over 3 s (7.5).

The cause is **friction, not the normal impulse**: with mu = 0 the same landing stays in its plane
(spin 5e-10 rad/s, no drift). The first corner's friction impulse stops *its* sliding; acting off
the centre, it also turns the plank about the vertical axis; the second corner then corrects
that, and so on. The two corners are strongly coupled, so this settles slowly: 40 passes leave
0.09 mm, 100 passes 0.0002 mm.

**Physics: simultaneous within a step.** Two corners that are both below the ground at the start
of a step are one simultaneous impact; a corner that arrives a step later is a separate impact
(contacts only exist for points with depth > 0, 3.1). For perfectly rigid bodies a double impact
has no unique answer: the outcome jumps with the order of arrival (Newton's cradle; Brogliato
[23], Stronge [30]). Real bodies are slightly soft and a contact lasts a few milliseconds; if the
second corner arrives within that time the two impacts overlap and the simultaneous answer is the
physical one. At 240 steps per second "same step" means "within ~4 ms", the same order as real
contact durations, so the model (simultaneous within a step, one after the other across steps) is
a repeatable stand-in for that softness. Measured: the plank above, tilted about x so that one
corner of the edge is `δ` lower; compared with the same solver at a 64× smaller step and
100 passes, which resolves the order of arrival for `δ` > ~0.2 mm (out-of-plane velocity error
at the plank's ends in m/s / in-plane error, after the first impact):

| δ | reference roll (rad/s) | new, 10 passes | old, 10 passes | old, 100 passes (converged) |
|---|---|---|---|---|
| 0 | 0 | 0 / 0.50 % | 1e-4 / 0.50 % | 5e-16 / 0.50 % |
| 0.1 mm | 0.0003 | 9e-6 / 0.50 % | 9e-5 / 0.50 % | 9e-6 / 0.50 % |
| 0.5 mm, 1 mm | −3.36 | 1.8 / 2.12 % | 1.8 / 2.13 % | 1.8 / 2.12 % |
| 3 mm, 1 cm, 3 cm | −3.35 … −3.21 | 0.01 / 0.7–0.8 % | same | same |

From 3 mm on the corners are found in different steps and every variant gives the same, correct
result. At 0.5–1 mm both are in one step: every variant gives the simultaneous answer, while the
fine reference treats them one after the other (the rigid limit). The new solver gives what the
old one converges to, in 10 passes.

Other orders do not give "sequential physics" (same test, 10 passes): reversed, random,
deepest-first and earliest-arrival-first orders all end at the same simultaneous answer as the
index order (error 1.8 at 0.5 mm) and only change the unconverged remainder (≈ 1e-4 at δ = 0).
Real sequential impacts inside a step (estimate each corner's arrival from depth / approach
speed, apply the impacts one after the other with restitution recomputed each time) came 9×
closer to the fine reference at 0.5–1 mm, but with an exact tie (δ = 0) they pick a corner
arbitrarily and add a false roll (error 1.7, also at the fine step), and the in-plane error grew
to 3.4 %. Rejected.

**Two points** (an edge on the ground or on another box): solved as one small problem per pass.

- *Normal impulses*: the 2 × 2 complementarity problem `x ≥ 0`, `w = u + K(x − x_old) ≥ target`,
  `x_i (w_i − target_i) = 0` has only four cases (both push, only the first, only the second,
  neither); the first valid one is the exact solution (Catto's block solver in Box2D v2 [16]).
  `K_ij` = how much a unit impulse at point j along `n_j` changes the normal speed at point i:
  `(1/m_a + 1/m_b) n_i·n_j + (r_ai × n_i)·I_a⁻¹(r_aj × n_j) + (same for b)`. If the matrix is badly
  conditioned (`K11² ≥ 1000 det K`, the two points almost on top of each other) the points are
  solved one after the other as before. The split-impulse push (5) uses the same 2 × 2 solve.
- *Friction while both points stick*: the four impulses (two tangents per point) that stop both
  points come from one 4 × 4 system `K Δ = −v`. **It is always singular**: two points of one rigid
  body have the same velocity along the line joining them (their distance cannot change), so only
  the *sum* of their friction impulses along that line is determined, not the split; the contact
  is statically indeterminate, like a table on four legs. The minimum-norm solution splits that
  part equally; it is computed as `(K + ε I) Δ = −v` with `ε = 1e-9 trace K` (an LDLT
  factorisation; within ~1e-7 of the pseudo-inverse and much cheaper than an eigen-decomposition).
  If both new totals lie inside their friction disks, they are taken.
- *Friction when a point slides*: Coulomb's law says its friction must oppose *its own* sliding;
  the joint solution clamped to the disk would point elsewhere (it also tries to stop the
  rotation) and gave a 21 % in-plane error in the test above. So each point is updated on its own,
  as in 4.4, in both orders (1 then 2, and 2 then 1, from the same start) and the two results are
  averaged: neither point goes first, the average lies inside both disks (a disk is convex), and
  for the undetermined part along the line it is again the equal split. Which points switch from
  static to kinetic friction is decided once, from the joint solution, not inside one of the
  orders (otherwise round-off could switch one corner and not its mirror image).

**Three or more points** (a face, or two edges at once, e.g. a thick plank landing on two edges):
statically indeterminate too, but the motion they lead to is unique (the velocity-level contact
problem is a convex minimisation whose solutions all give the same velocities), and the passes
converge to it. So at an **impact** (a new contact in the group that approached faster than
`kBounceSpeed`, where the impulses change completely within one step) the group is passed over
until its impulses change by less than 1e-8 of its largest normal impulse, at most 30 times, in
every global pass: a local solve inside Gauss–Seidel, as in nonsmooth contact dynamics [31].
Resting groups are warm started (4.5) and close to the answer already; they get one pass, as
before. Measured on the thick plank of `plank_drops` (random-04, 0.99 × 0.26 × 0.27 m): sideways
drift 51 mm → 0.23 mm in 3 s. The cap, by the largest drift over all 25 planks: 10 passes 38 mm
(not converged), 20: 0.8 mm, 30 and 50: 0.23 mm.

**What it does not change.** A single contact point, and every scene with only spheres (flies,
fruit, the fluid couplings), is solved exactly as before. With the pair solve and the group
passes switched off the solver reproduces the previous one bit for bit (checked on town_100). It
is still Gauss–Seidel between body pairs: a whole stack converges with the usual lag (4.3).

**Cost** (`fft_sim`, 8 s): town_400 1.78 → 1.88 s, town_1600 6.43 → 6.75 s, town_100 1.0 → 1.5 s
(a collapse with many face impacts; the pair solve alone costs nothing measurable there, the
group passes double the number of single-contact updates).

## 5. Removing overlap: split impulse

Contacts are found from the start-of-step positions, so bodies may overlap by up to `v dt`
after an impact (1.25 cm at 3 m/s and 240 Hz), and numerical drift adds more. This overlap is
removed by a **split impulse** [3, 15]: a second, separate pass with the same contacts and
effective masses, acting on **pseudo-velocities** `v_push, w_push` that start at zero every
step:

```
target  = beta · max(d − slop, 0) / dt               beta = 0.2, slop = 0.1 mm
Δλ      = (target − u_n push) / k_n,   λ_push = max(λ_push + Δλ, 0)
x += (v + v_push) dt,   q advanced with (w + w_push)
```

and the pseudo-velocities are then discarded. Each step removes 20 % of the overlap beyond the
slop, including rotation (an overlapping corner turns the box back).

Why not Baumgarte stabilisation [8] (adding `beta d / dt` to the normal velocity target, as in
Box2D Lite [2])? That push becomes real velocity: bodies gain energy and "pop" out of deep
overlaps, and every impact gets extra bounce (≈ 0.6 m/s at 3 m/s and 240 Hz). The split
impulse keeps velocities exactly as the impact law gives them, which is why the impulse lab
(section 7) matches the analytic answers to round-off. Catto compares these options for Box2D
v3 [3].

Why a slop: a resting contact must still overlap slightly at the start of the next step,
otherwise it disappears, the body falls for one step and lands again with `g dt` approach speed.
0.1 mm is invisible (Box2D uses 5 mm for metre-sized objects). Resting bodies therefore sit
0.1 mm into what they rest on (e.g. a ball of radius 0.5 rests at z = 0.4999).

## 6. Parameters: per body, per pair, solver constants

### 6.1 Per body (scene JSON or a RIGID material)

| parameter | meaning | used for |
|---|---|---|
| `mass` | kg | inverse mass, inertia |
| `radius` / `size` | sphere radius / full box edges (m) | geometry, inertia |
| `restitution` e | 0 = no bounce, 1 = elastic | target normal speed |
| `friction` mu_k | kinetic (sliding) Coulomb coefficient | sliding contacts |
| `static_friction` mu_s ≥ mu_k | static (sticking) coefficient (default = `friction`) | sticking contacts |
| `rolling_resistance` c_rr ≥ 0 | rolling resistance coefficient (default 0 = off) | rolling spheres |
| `fixed` | never moves (inverse mass and inertia 0) | ramps, walls |

A body with a RIGID `material` takes `friction`, `static_friction`, `restitution` and
`rolling_resistance` from the
material (`Simulation` constructor); mass stays the body's.

### 6.2 Per pair: how the two bodies' values are combined

Friction and restitution are properties of a *pair of surfaces*, but a scene gives them per
body, so the two values must be combined. There is no physical law for this; engines choose
different rules:

| engine | friction | restitution |
|---|---|---|
| **Fruit Fly Town** | sqrt(mu_a mu_b) (static and kinetic separately; rolling resistance too) | sqrt(e_a e_b) |
| Box2D [2, 16] | sqrt(mu_a mu_b) | max(e_a, e_b) |
| Bullet [15] | mu_a · mu_b | e_a · e_b |
| PhysX, Unity (default) [17] | (mu_a + mu_b)/2 | (e_a + e_b)/2 |

Why the geometric mean:

- two bodies of the **same** material interact with exactly that material's value
  (`sqrt(mu · mu) = mu`), so a measured coefficient for wood on wood can be used directly;
- neither body dominates (unlike min or max), and a zero on one side gives zero (ice);
- `mu_s ≥ mu_k` for each body implies `sqrt(mu_s,a mu_s,b) ≥ sqrt(mu_k,a mu_k,b)` for the pair.

The **ground** has a material of its own if the scene names one: `settings.ground_material`
(editor: Settings → Ground material, or the "+ ground_mat" button, which creates a RIGID material
`ground_mat`). A body on the ground then mixes with it like with any other body, sqrt(body ·
ground). Without a ground material a body–ground contact uses the body's own coefficients,
which is the same as treating the ground as made of the body's material (older scenes, and
`impulse_lab.json` on purpose).

Example (friction ramp scene): `ground_mat` mu_k = 0.3, brick mu_k = 0.4 → pair
sqrt(0.12) = 0.346; the brick sliding at 3 m/s stops after 1.324 m instead of 1.147 m.

Example (friction ramp scene): ramp mu_k = 0.25, mu_s = 0.6; "grippy" brick mu_k = 0.4,
mu_s = 0.6 → pair mu_k = sqrt(0.1) = 0.316, mu_s = 0.6.

### 6.3 Solver constants (`RigidBodySolver.cpp`)

| constant | value | meaning |
|---|---|---|
| `kBounceSpeed` | 0.01 m/s | slower impacts do not bounce (measured before gravity) |
| `kStickSpeed` | 0.01 m/s | slower tangential motion counts as sticking (static friction) |
| `kSlop` | 1e-4 m | overlap that is not removed, keeps resting contacts alive |
| `kPushFactor` | 0.2 | fraction of the remaining overlap removed per step |
| `kMatchDistance` | 0.02 m | a contact this close to a remembered one (same bodies) is the same contact |
| `kMatchNormal` | 0.95 | ... if the normals are within ~18° |
| `kBoundsMargin` | 1e-6 m | padding of the broad-phase bounding boxes |
| `kSleepSpeed`, `kSleepSpin` | 0.01 m/s, 0.035 rad/s (2°/s) | slower bodies count as still |
| `kTimeToSleep` | 0.5 s | an island still this long falls asleep |
| `sleeping` | scene setting (default false) | enables sleeping (editor: Settings → Sleeping) |
| `solver_iterations` | scene setting (default 8) | Gauss–Seidel passes of the velocity and the push solver |
| `kMaxCondition` | 1000 | a two-point 2 × 2 solve is used only if `K11² < 1000 det K` (4.7) |
| `kRegularize` | 1e-9 | `ε / trace K` for the singular two-point friction system (4.7) |
| `kGroupPasses`, `kGroupTolerance` | 30, 1e-8 | three or more points at an impact: repeated until the impulses change by less than 1e-8 of the largest, at most 30 times (4.7) |

## 7. Validation

### 7.1 Unit tests (`tests/test_rigid.cpp`, run by `ctest`)

| # | test | expected | measured |
|---|---|---|---|
| 1 | ball dropped from 2 m, e = 0 | rests at z = R − slop | 0.49990 |
| 2 | ball hits ground at 2 m/s, e = 0.5 | bounces at 1 m/s | 1.000 |
| 3 | equal spheres, head-on, e = 1 | velocities swap, momentum conserved | exact |
| 4 | tilted brick, brick on top, ball on top (rolling resistance 0.01) | z = 0.1, 0.3, 0.5, upright, still | z within 0.3 mm; \|v\| < 1e-17. (Without rolling resistance the ball, set rolling while the top brick settles, rolls on at 1–2 cm/s on a face tilted by ~0.01°: before 4.7 it was 1.3 cm/s, after 2.3 cm/s; the test now gives it a small rolling resistance instead of relying on luck) |
| 5 | brick sliding at 3 m/s, mu_k = 0.4 | stops after v0²/(2 mu_k g) = 1.147 m | 1.141 m (= 1.147 − v0 dt/2) |
| 5b | same on a ground material with mu_k = 0.1 | sqrt(0.4 · 0.1) = 0.2: 2.294 − v0 dt/2 = 2.287 m | 2.287 m |
| 6a | brick on 25° incline (via tilted gravity), mu_s = 0.6 > tan 25° | stays | < 0.01 mm |
| 6b | mu_s = 0.4 < tan 25°, mu_k = 0.3 | ½ g (sin θ − mu_k cos θ) T² = 2.957 m | 2.956 m |
| 6c | mu_s = 0.6, but sliding at 1 m/s with mu_k = 0.4 | keeps accelerating: 3.179 m | 3.182 m |
| 7 | ball rolling at 2 m/s, c_rr = 0 and c_rr = 0.1 | rolls on unchanged; stops after 7 v0²/(10 c g) − v0 dt/2 = 2.850 m | exactly 2 m/s; 2.850 m |
| 8 | sleeping: 3-brick stack, a separate brick, a thrown ball | stack asleep after 1 s and exactly still; an outside push wakes only that body; the ball wakes the whole stack | as expected |
| 9 | free tumbling: brick 0.4 × 0.2 × 0.1 m, w = (3, 1, 6) rad/s about a skew axis, no gravity or contact, 2 s at dt = 1/240, 1/480, 1/960 | `L` constant, energy constant, orientation converges to an RK4 reference (dt = 1e-5) | \|ΔL\|/\|L\| ≤ 1e-13; \|ΔE\|/E 1.9e-6, 4.6e-7, 1.2e-7; orientation error 5.7e-5, 1.4e-5, 3.6e-6 rad (4× per halving: second order). The old constant-w update: 0.65 rad and 24 % in L |
| 10 | steady spin about the long and the short axis of a 2 × 0.3 × 0.1 plank, and a sphere spinning about a skew axis | `w` constant | within 1e-10; sphere exactly |
| 11 | tennis racket: the brick of test 9 spinning at 5 rad/s about its middle axis, disturbed by 0.05 rad/s | flips at `t = (K + 2nK)/λ` (exact elliptic-function solution, 2.1) | 3 flips in 12 s, each within 1 ms of the exact time |
| 12 | edge landings (4.7): plank 1 × 0.3 × 0.15 m tilted 0.4 rad about y, mu 0.5, e 0.5, 10 passes; (a) level, (b) one corner 0.5 mm lower (same step), (c) 1 cm lower (different steps), (d) the thick plank random-04 landing on two edges | (a) no sideways drift; (b) 10 passes = 100 passes; (c) the real roll matches a 64× finer step with 100 passes; (d) no sideways drift | (a) 2.8e-7 m in 1 s (old: 3.9 mm, the test fails); (b) 7e-7 m/s; (c) roll −3.325 vs −3.306 rad/s, in-plane error 1.3 %; (d) 0.23 mm in 3 s (old: 51 mm) |

### 7.2 Validation scenes (`scripts/rigid_validation.py`, not part of `ctest`)

```
python3 scripts/rigid_validation.py all       # needs build/dev/fft_sim
```

reads the scene, computes the analytic answer, runs `fft_sim`, and writes
`docs/validation/<case>/analytic.md` (formulas and numbers) and
`docs/validation/<case>/differences.md` (analytic vs simulated).

**`scenes/impulse_lab.json`** (zero gravity, six cases): aligned box-box head-on (4 contact
points, e = sqrt(0.8 · 0.2) = 0.4), a ball hitting a cube 0.15 m off-centre (spin), two oblique
ball-ground impacts with friction (one ends rolling because the impulse that stops slipping,
2/7 m |v_t|, is below mu_k J_n; one keeps slipping because friction is capped), a tilted cube
landing on an edge (two symmetric corners), and a chain of three balls with three collisions in
sequence. All post-collision velocities and angular velocities agree with the analytic values to
1e-12 or better (the box-box face impact 1e-14 since its four points are converged at the impact,
4.7), except the edge landing (4.5e-7). That residual is not the solving order: it is unchanged
with the joint two-point solve (4.7).

**`scenes/tumble_lab.json`** (zero gravity, 12 s): four planks 0.8 × 0.4 × 0.2 m spinning in the
air at 6 rad/s about the long, middle and short axis (each disturbed by 0.2–0.3 rad/s), and about
a skew axis (3, 0, 6). The exact solution of Euler's equations is in Jacobi elliptic functions
(Landau and Lifshitz §37 [27]; computed by the arithmetic-geometric mean, Abramowitz and Stegun
16.4 [29]). The script compares the body-frame angular momentum `M(t) = R(t)ᵀ L`, taken from the
simulated orientation, with the exact solution, and the flip times of the middle-axis plank with
`K/λ + n·2K/λ`. For comparison it also gives what the old constant-`w` solver would have shown:

| plank | max \|M − M_exact\| / \|L\| | old solver (constant w) |
|---|---|---|
| long axis (stable, small wobble) | 4e-7 | 39 % |
| middle axis (flips every 2.55 s) | 4.4e-4 | 200 % (it never flips) |
| short axis (stable, small wobble) | 3.6e-5 | 11 % |
| skew axis (large tumbling) | 3.2e-4 | 99 % |

All five flips fall within 0.12 ms of the exact times (2.55 s apart). In the viewer:
`build/dev/fft_app scenes/tumble_lab.json`.

**`scenes/friction_ramp.json`** (fixed 20° ramp, tan 20° = 0.364, T = 1.5 s):

| brick | pair mu_k / mu_s | expected | simulated | why |
|---|---|---|---|---|
| holds | 0.316 / 0.600 | stays | 0.000 m | mu_s > tan θ |
| breaks | 0.158 / 0.300 | 2.135 m | 2.133 m (−0.11 %) | breaks loose, then kinetic |
| keeps-sliding | 0.316 / 0.600, v0 = 1 m/s | 1.995 m | 1.997 m | mu_k < tan θ: kinetic wins |
| climbs | 0.316 / 0.600, v0 = 1.5 m/s up | −0.179 m, then stays | −0.176 m | stops, then static holds |
| ground-slider | 0.346 / 0.548 (with `ground_mat`) | 1.324 m | 1.318 m | − v0 dt/2 |
| roller (ball, v0 = 1 m/s) | c_rr sqrt(0.1 · 0.1) = 0.1 | 0.714 m | 0.712 m | − v0 dt/2 |

### 7.3 Before / after on the box scenes (`scenes/box_drop.json`, `scenes/box_tower.json`)

Resting bodies, `|v|` (m/s) and `|w|` (rad/s), 2–4 s after landing:

| | non-accumulated impulses (step 1) | accumulated + split impulse (step 2) | + warm starting (step 3) |
|---|---|---|---|
| bricks, plank, ball on the ground | \|v\| 0.02–0.08, \|w\| 0.09–0.54, slow creep (the ball on the box turns by 21° in 2 s) | \|v\| ≤ 0.001, \|w\| ≤ 0.006, no creep | 0.000 / 0.000 |
| tower after collapse | \|v\| 0.02–0.05, \|w\| 0.03–0.24 | 0.000 / 0.000 | 0.000 / 0.000 |
| standing tower before the hit | \|v\| up to 0.08 | up to 0.06, top brick drifts 2 cm | ≤ 0.001, no drift |

(Step 3 also gave the box scenes a ground material, `ground_mat`, so the slider stops at 1.02 m
instead of 1.14 m: mu = sqrt(0.4 · 0.5).)

### 7.4 Town scenes (`scenes/town_50.json`, `town_100.json`, `town_400.json`)

Generated by `python3 scripts/make_town_scene.py 50|100|400|800|1600` (above 100: a grid of
50-plank districts, 6 m apart in x and 9 m in y, only the front row is shot at; the 800 version is not
stored in the repository, the command writes it). Each district: a Jenga tower (3 blocks per layer,
layers turned 90°), a log cabin (2 logs per layer, turned 90°, hollow), a running-bond brick
wall and a pillar-and-lintel portal (the 100 version adds a second, short Jenga tower), hit by
an 80 kg wrecking ball (0.8 s), a 6 kg melon (1.1 s) and a 60 kg boulder (1.4 s), aimed with
the ballistic formula. 8 s, dt = 1/240 s, 10 iterations, `ground_mat` with rolling resistance.

Without sleeping (the first measurements):

| | planks | runtime of `fft_sim` for 6 s | before the hits | after |
|---|---|---|---|---|
| town_50 | 51 | 0.8 s (7.5× real time) | max displacement 0.14 mm | 38 planks moved > 5 cm (Jenga 16/18, cabin 14/16, wall 8/14), portal intact, all at rest by 8 s |
| town_100 | 100 | 1.35 s (4.4× real time) | max displacement 0.7 mm (12-layer stacks) | 54 moved > 5 cm (Jenga towers 22/42, cabin 20/24, wall 12/28), portal intact, at rest by 8 s (≤ 4 mm/s) |

The town scenes now have `sleeping` on; the larger towns and the speed-ups are in 7.7.

### 7.5 Plank drops: bounces until rest (`scenes/plank_drops.json`)

`python3 scripts/rigid_validation.py plank_drops` (`--new-scene` regenerates the scene, seed 7).
25 planks dropped on the ground: 5 chosen ones (a flat drop, an edge drop at 30°, a spinning toss,
a skimming plank, a high-friction corner) and 20 random ones (edges 0.3–1.5 × 0.1–0.4 ×
0.05–0.3 m, any tilt, spin ±6 rad/s, velocity ±2 m/s, lowest corner 0.3–1.5 m high, e 0.1–0.7,
mu_k 0.2–0.8, mu_s up to 0.3 higher), 3 s, one frame per step.

**Analytic model.** Each plank is tilted and spins about its own y axis only, which is also
world y: the motion is planar, and rotation about a principal axis is steady, so the free flight
is exactly a parabola plus constant spin. That spin is about the middle axis, which is unstable
(2.1), so the simulated motion stays planar only approximately. Measured over 3 s (sideways drift
of the centre / out-of-plane turn, median and max over the 25 planks): 0.002 mm / 0.0003° and
0.23 mm / 0.03°. Before the contact points of a pair were solved together (4.7) it was 25 mm /
3.6° and 1.08 m / 172° (planks drifting off and turning over). An impact is one point
in the plane, the lowest edge (two symmetric corners). It is solved exactly with Newton's
restitution and Coulomb friction (the velocity-level problem the solver's iterations converge
to [14]): with `r` = contact − centre and

```
K = [[1/m + rz²/I, −rx rz/I], [−rx rz/I, 1/m + rx²/I]],   I = m (Lx² + Lz²)/12
solve  K P = (−u_x, −(1 + e) u_z)                          (the contact stops sliding)
if |P_x| > mu P_z:  P_x = sign · mu P_z, P_z from the z row  (it slides)
```

with `mu = mu_s` if the slip speed is below 1 cm/s, else `mu_k`. Event-driven: fly to the exact
moment a corner reaches the ground (bisection), apply the impulse, repeat until rest (impact
slower than 1 cm/s), until a whole face lands while moving, or 30 impacts.

**Comparison.** After each impact the simulated velocity state is measured in the middle of the
next flight (central differences, exact in free flight), and the simulated flight is traced back
to the moment its corner left the ground: the simulation's own impact time and rebound velocity.
Error = |(Δvx, Δvz, Δw·L/2)| / |(vx, vz, w·L/2)| (relative error of the rebound velocity of the
plank's ends); impact-time differences are reported separately.

**Excluded from the main statistics, but reported:** impacts where a second corner reaches the
ground within 2 steps of the first (a near-flat landing), and every later impact of that plank.
The simulation finds both corners in the same step and solves them as one simultaneous impact;
the analytic model hits them one after the other. Both are legitimate models of a nearly
simultaneous double impact and give different rebounds (the outcome of simultaneous impacts with
Newton's law is not unique [23]); afterwards the two sequences are different motions. Excluded:
135 impacts at dt = 1/240 s, 27 at dt = 1/960 s.

| impact | compared | median error | max | median impact-time difference | at dt = 1/960: compared | median | max |
|---|---|---|---|---|---|---|---|
| 1st | 15 | 1.7 % | 7.5 % | 3.0 ms | 24 | 0.39 % | 2.3 % |
| 2nd | 11 | 2.3 % | 29 % | 4.3 ms | 20 | 0.65 % | 4.1 % |
| 3rd | 9 | 3.3 % | 159 % | 7.0 ms | 17 | 1.6 % | 28 % |

(With the joint solve of 4.7. Before it: 1st 2.8 % / 7.7 %, at dt/4 0.59 % / 2.7 %; 2nd 10
compared, 3.1 % / 12 %, at dt/4 16 compared, 1.0 % / 70 %; 3rd 7 compared, 3.7 % / 93 %, at dt/4
10 compared, 2.4 % / 2132 %. The first impacts are edge landings, so the converged corners
improve them directly. At dt/4 the later impacts improve 10–75× because the planks stay in their
plane; more of them can be matched, too. At dt = 1/240 two of the newly matched impacts are
large (random-08 2nd and 3rd: 29 % and 159 %, but 0.5 % and 2.2 % at dt/4), which is late
detection, first order in dt, not the solver.)

Chosen planks (error of the rebound velocity, dt = 1/240 → 1/960):

| plank | 1st impact | 2nd | 3rd |
|---|---|---|---|
| flat drop (e = 0.5, 1 m) | 0.19 % → 0.09 % | 0.23 % → 0.24 % | 0.78 % → 0.64 % |
| edge drop 30° | 0.29 % → 0.05 % | 1.25 % → 0.14 % | 6.7 % → 0.34 % |
| spinning toss | 4.4 % → 0.63 % | (2nd, 3rd: flights too short to measure; 4th: 18 % → 3.5 %, before 4.7 70 % → 108 %) | |
| sticking corner (mu_k = 1) | 2.8 % → 0.9 % | 5.7 % → 1.0 % | 10 % → 5.1 % |

The flat drop until rest: analytic 9 bounces with apex e^(2k)·1 m (0.25, 0.0625, 0.0156, 0.0039,
… m) and rest at 1.353 s; simulated apexes 0.2509, 0.0628, 0.0154, 0.0034, 0.0007, 0.0001 m, then
the bounces are shorter than a step and the plank is at rest (6 rebounds above 0.1 mm).

**Where the differences come from** (full tables: `docs/validation/plank_drops/`):

1. *Late detection* (the main one): a contact is found at the start of a step, after the corner
   has crossed the ground, so the impulse acts up to one step late, at a tilt off by `w·δ` and
   with a slightly different lever arm. First order in dt: the first-impact error falls ~5× when
   dt falls 4×.
2. *Contact duration*: the contact lasts until the overlap is pushed out (a few steps, 20 % per
   step) while gravity and rotation keep acting; the analytic impact is instantaneous.
3. *Divergence*: later impacts inherit earlier timing and tilt errors, and a small difference
   decides which corner hits next (like a bouncing die); a different branch gives a large
   "error" that is really a different but valid motion. This is why the mean and max grow with
   the impact number while the medians stay at a few percent.
4. *Short flights*: bounces shorter than a few steps cannot be resolved (the flat drop's last
   bounces: 2 cm/s flies 4 ms, one step).
5. Iteration residual of the two corners of an edge: removed by the joint solve (4.7).

### 7.6 Reducing these errors: what was tried

| change | cost | first impacts (median) | flat drop / stacks | verdict |
|---|---|---|---|---|
| **smaller timestep** dt/4 | 4× per simulated second (sleeping makes it affordable) | 2.8 % → 0.6 %, impact times 3.0 → 1.4 ms, excluded near-flat landings 135 → 27 | better everywhere | the reliable lever; use dt = 1/480 or 1/960 when accuracy matters |
| more solver iterations | linear | no change | no change | the iteration residual is already ~1e-7 |
| faster overlap removal, `kPushFactor` 0.5 / 0.8 (instead of 0.2) | none | 2.1 % / 1.5 %, impact times 2.7 / 1.8 ms | flat-drop apexes too high (0.2516 / 0.2523 m instead of 0.2509), standing tower jitters (\|v\| 0.012 instead of 0.001) | rejected: better impacts, worse resting |
| bounce from the estimated speed at the moment of touching (remove the gravity gained during the late time depth/\|u\|) | none | unchanged (2.8 %) | bounce 1 better (apex +0.3 mm instead of +0.9 mm), later small bounces over-corrected (−18 %) | rejected: in symplectic Euler the velocity is constant through the crossing step, so the continuous-time correction does not fit |
| **speculative contacts / time of impact** | small | removes cause 1 | — | the structural fix, planned for the next round (also needed for fast flies) |

### 7.7 Performance: broad phase and sleeping (towns of 100–1600 planks)

`fft_sim` wall time for 8 simulated seconds (dt = 1/240, 10 iterations, including writing the
animation), the old all-pairs loop (commit 52ac0cf) vs the sweep and prune, without and with
sleeping:

| town | planks | all pairs | sweep and prune | + sleeping | speed-up |
|---|---|---|---|---|---|
| town_100 | 100 | 1.96 s | 1.83 s | 0.94 s | 2.1× |
| town_400 | 408 | 10.1 s | 9.3 s | 1.94 s | 5.2× |
| town_800 | 816 | 22.0 s | 19.3 s | 3.72 s | 5.9× |
| town_1600 | 1581 | 49.0 s | 39.5 s | 7.45 s | 6.6× |

- **Broad phase alone saves 7–19 %.** A profile of town_400 with every body awake (gprof):
  ~70 % of the time is the iterative contact solver (≈ 3,500 contact points, 10 passes, plus the
  split impulse), ~22 % the warm-start bookkeeping (contacts matched through a map keyed by body
  names), ~5 % box–box narrow phase, ~3 % the broad phase including its sort. The old all-pairs
  test was cheap per pair; the cost is in the real contacts, which a broad phase cannot remove.
  Its share grows with n² for spread-out scenes (more bodies far apart), where it matters most.
- **Sleeping removes the contacts themselves**: in town_800, 762 of 825 bodies sleep after 1 s,
  675 right after the impacts (woken islands), 816 at the end; a simulated second then costs
  0.16–0.3 s instead of 2.2 s. The first second (everything awake until 0.5 s of stillness) costs
  as much as without sleeping.

**Does it still behave the same?**

- Broad phase: byte-identical animations to the all-pairs version for every test scene and for
  town_100, 400, 800 and 1600 without sleeping.
- Sleeping, town_400: the 306 planks of untouched districts end within 0.001 mm of the
  no-sleeping run. In the hit districts the debris differs (76 vs 74 planks moved more than
  5 cm; final positions differ by 3.5 cm median, 46 cm max). That is the natural sensitivity of a
  collapse: moving the thrown balls by 1 µm in the no-sleeping run changes the debris just as
  much (76 vs 76 planks, 1.9 cm median, 42 cm max).

A plank dropped at 81° now lands and stays on its narrow edge (its centre of mass is above the
support, as it physically should); before, the jitter toppled it.

## 8. Limitations and next steps

- A new contact cannot break loose from static friction in its first step (4.4); a 4 ms delay.
- **Speculative contacts / time of impact** (next round): contacts within a small margin before
  they touch would remove the late-detection error (7.5, 7.6), the visible overlap of up to
  `v dt` after fast impacts, and tunnelling of small fast bodies (flies).
- **Performance with everything awake**: the iterative solver and the warm-start bookkeeping
  dominate (7.7). Matching contacts by body index instead of names, and solving islands in
  parallel, are the next speed-ups.
- Sleeping: a body sleeping on a *fixed* body that is moved only wakes if the fixed body has a
  velocity (the editor's moves reset the simulation anyway).
- Rolling resistance is off by default (a ball then rolls forever).
- **Order dependence between body pairs.** The points of one body pair are solved together
  (4.7), but body pairs are still visited one after the other: a stack converges with the usual
  Gauss–Seidel lag, and a resting face (three or more points, no impact) gets one pass per
  iteration, as before. Double impacts within one step are simultaneous by design (4.7).
- The ground material affects rigid bodies only; the deformable labs and the fluid basin keep
  their own contact friction.
- Rigid bodies are limited to spheres and boxes. Both shapes can
  [interact with water](USER_GUIDE.md#everything-together-water-soft-fruit-rigid-bodies-and-flies).

## 9. References

1. E. Catto. *Iterative Dynamics with Temporal Coherence*. Game Developers Conference 2005.
   <https://box2d.org/files/ErinCatto_IterativeDynamics_GDC2005.pdf> — constraints as
   velocity equations, sequential impulses / projected Gauss–Seidel, accumulated impulses,
   friction, warm starting (temporal coherence).
2. E. Catto. *Fast and Simple Physics using Sequential Impulses*. Game Developers Conference
   2006 (Box2D Lite). <https://box2d.org/files/ErinCatto_SequentialImpulses_GDC2006.pdf> —
   the step order used here, clamping the accumulated impulse, Baumgarte bias, box-box
   contact manifolds by clipping (in 2D).
3. E. Catto. *Solver2D*. Box2D blog, February 2024. <https://box2d.org/posts/2024/02/solver2d/>
   — comparison of PGS, split impulse / pseudo-velocities, NGS, soft step.
4. B. Mirtich. *Impulse-based Dynamic Simulation of Rigid Body Systems*. PhD thesis,
   University of California, Berkeley, 1996 — impulse response, effective mass at a contact
   point, restitution.
5. D. Baraff. *Physically Based Modeling: Rigid Body Simulation*. SIGGRAPH 2001 course notes
   (with A. Witkin) — rigid body state, inertia tensor in world space, contact impulses.
6. J. Bender, K. Erleben, J. Trinkle. *Interactive Simulation of Rigid Body Dynamics in
   Computer Graphics*. Computer Graphics Forum 33(1):246–270, 2014 — survey: LCP formulation,
   PGS, friction cones.
7. E. Guendelman, R. Bridson, R. Fedkiw. *Nonconvex Rigid Bodies with Stacking*. ACM
   Transactions on Graphics 22(3) (SIGGRAPH 2003):871–878 — separate collision (restitution)
   and contact (resting) processing.
8. J. Baumgarte. *Stabilization of constraints and integrals of motion in dynamical systems*.
   Computer Methods in Applied Mechanics and Engineering 1(1):1–16, 1972.
9. S. Gottschalk, M. C. Lin, D. Manocha. *OBBTree: A Hierarchical Structure for Rapid
   Interference Detection*. SIGGRAPH 1996 — the 15-axis separating axis test for boxes.
10. I. E. Sutherland, G. W. Hodgman. *Reentrant Polygon Clipping*. Communications of the ACM
    17(1):32–42, 1974.
11. C. Ericson. *Real-Time Collision Detection*. Morgan Kaufmann, 2005 — closest points
    (5.1.4 point–box, 5.1.9 segment–segment), separating axis test (4.4).
12. D. Gregorius. *Robust Contact Creation for Physics Simulations*. Game Developers
    Conference 2015 — SAT with face preference, contact clipping.
13. E. Hairer, C. Lubich, G. Wanner. *Geometric Numerical Integration*. Springer, 2nd ed.,
    2006 — symplectic Euler.
14. D. E. Stewart, J. C. Trinkle. *An Implicit Time-Stepping Scheme for Rigid Body Dynamics
    with Inelastic Collisions and Coulomb Friction*. International Journal for Numerical
    Methods in Engineering 39(15):2673–2691, 1996 — velocity-level complementarity contact.
15. E. Coumans. *Bullet Physics SDK* (`btSequentialImpulseConstraintSolver`, split impulse
    option; `btManifoldResult::calculateCombinedFriction/Restitution`).
    <https://github.com/bulletphysics/bullet3>
16. E. Catto. *Box2D* (`b2MixFriction`, `b2MixRestitution`, `b2_velocityThreshold`, the
    face-preference tolerance in `b2CollidePolygons`; in version 2.4 the two-point block solver of
    `b2ContactSolver::SolveVelocityConstraints`). <https://github.com/erincatto/box2d>
17. NVIDIA. *PhysX SDK documentation*, `PxCombineMode` (default: average).
18. K. L. Johnson. *Contact Mechanics*. Cambridge University Press, 1985 — Hertz contact
    (effective radius), rolling contact and rolling resistance.
19. D. Baraff. *Dynamic Simulation of Non-Penetrating Rigid Bodies*. PhD thesis, Cornell
    University, 1992 — sort-and-sweep of bounding boxes with coherence.
20. J. D. Cohen, M. C. Lin, D. Manocha, M. Ponamgi. *I-COLLIDE: An Interactive and Exact
    Collision Detection System for Large-Scale Environments*. ACM Symposium on Interactive 3D
    Graphics 1995 — sweep and prune.
21. E. Catto. *Simulation Islands*. Box2D blog, October 2023.
    <https://box2d.org/posts/2023/10/simulation-islands/> — islands and sleeping.
22. R. E. Tarjan. *Efficiency of a Good But Not Linear Set Union Algorithm*. Journal of the ACM
    22(2):215–225, 1975 — union-find.
23. B. Brogliato. *Nonsmooth Mechanics*. Springer, 3rd ed., 2016 — impacts with friction,
    multiple (simultaneous) impacts and their non-uniqueness.
24. R. I. McLachlan. *Explicit Lie–Poisson integration and the Euler equations*. Physical Review
    Letters 71(19):3043–3046, 1993 — splitting the free rigid body into exactly solvable rotations.
25. A. Dullweber, B. Leimkuhler, R. McLachlan. *Symplectic splitting methods for rigid body
    molecular dynamics*. Journal of Chemical Physics 107(15):5840–5851, 1997 — the symmetric
    splitting of the kinetic energy and its conservation properties.
26. F. Fassò. *Comparison of splitting algorithms for the rigid body*. Journal of Computational
    Physics 189(2):527–538, 2003 — which axis to split around, accuracy of the variants.
27. L. D. Landau, E. M. Lifshitz. *Mechanics* (Course of Theoretical Physics, vol. 1). 3rd ed.,
    Pergamon, 1976, §§35–37 — Euler's equations and the free asymmetric top in elliptic functions.
28. M. S. Ashbaugh, C. C. Chicone, R. H. Cushman. *The twisting tennis racket*. Journal of
    Dynamics and Differential Equations 3(1):67–85, 1991 — the flip of a spin about the middle axis.
29. M. Abramowitz, I. A. Stegun. *Handbook of Mathematical Functions*. Dover, 1964, §16.4 and
    §17.6 — Jacobi elliptic functions and K(k) by the arithmetic-geometric mean.
30. W. J. Stronge. *Impact Mechanics*. Cambridge University Press, 2000 — multiple and
    simultaneous impacts, their dependence on contact compliance and on the order of arrival.
31. M. Jean. *The non-smooth contact dynamics method*. Computer Methods in Applied Mechanics and
    Engineering 177(3–4):235–257, 1999 — Gauss–Seidel over contacts, each solved exactly in turn.

## 10. Mortar bonds (`BondNetwork`)

**Why.** A tall stack of loose bricks cannot stand in a sequential-impulse solver. Every step
gravity adds a little velocity to each brick and the contacts must cancel it through the whole
column, but each Gauss–Seidel pass carries the correction about one contact further down (3.4,
section 7). With ~120 courses and 10 passes the lower contacts are never fully solved: the
column sinks a little each step and the overlap removal pushes it back, so it behaves like a
soft spring and bounces (measured on a clean 10 x 10 m brick shaft, 120 courses: the top moved
14 cm down and back up, above its start, at 10 and still at 40 iterations). While it bounces the
normal forces drop for moments, friction lets bricks slip sideways, and after ~2.5 s the 19 m
tower collapses by itself.

**What.** Boxes with the same `bond_group` that share a face (found once at the start with each
box grown by 6 mm, so 1 cm mortar joints count, and at least 3 contact points: a face, not an
edge) are bonded. Bonded parts form clusters (union–find over intact bonds). The solver steps one
**proxy body** per cluster: total mass, centre of mass, inertia tensor of all parts (parallel-axis
theorem), its principal axes as the proxy's rotation and the box with those principal moments as
its shape. Every contact of a part acts on its cluster's proxy (offset from the cluster's centre
of mass, the part's own material and id). Contacts between parts of one cluster are skipped. After
the step the parts are placed from the proxy. An intact tower is thus one stiff body: it stands
perfectly still (no part moves 2 mm in 3 s) and sleeps, and it is cheaper than loose bricks.

**Breaking.** `bond_strength` (N) is the shear/tension one bond holds; compression never breaks a
bond (the contact carries it).

- *Impacts.* The impulse a part receives from outside its cluster in collisions (contacts that
  approached faster than 1 cm/s), and any push of a loose body (debris, a thrown ball), is
  compared with what its bonds hold, `bond_strength x intact bonds x dt`. If a bonded neighbour
  lies ahead of the push (within 60 degrees), the push goes into it as compression and only the
  sideways part counts. A part pushed harder breaks all its bonds; also anything over 20 x the
  hold (crushing). The step is then solved again with the part free (up to 24 times), so the
  blow goes into the parts it really hits instead of the whole cluster (otherwise a knocked-out
  brick would carry the tower's whole momentum change, or the ball would bounce off the tower).
- *Loads.* Every 12 steps and after each break, in every cluster that stands on something, the
  carriers are the parts held up from outside (by the ground, fixed bodies or other clusters, or
  within 2 cm of the ground: a rocking cluster keeps its base as a foundation) and fixed parts.
  Loose debris is not a carrier. Each part hands its weight plus what it received to bonded
  neighbours closer to a carrier (Dijkstra, cost 1 down, 2 sideways, 4 up), preferring those
  below. Down a bond it is compression; if no neighbour below is closer, the load goes sideways
  or up as shear/tension, shared by those bonds, and above `bond_strength` they break. A part over
  a hole hands its load sideways until the bonds tear, so a tower whose base is knocked out
  collapses progressively.

Broken bonds split a cluster; its pieces keep the cluster's motion (momentum and angular momentum
of the parts). A piece without bonds is an ordinary rigid body again.

**Measured** (19 m tower of `TowerTown`, 6858 bricks and timbers, bond_strength 10 kN):
standing 3 s: nothing moves; a 60 kg ball at 24 m/s knocks two bricks out of the wall, the tower
stays; a 1.5 t ball at 24 m/s through the base breaks the wall open and the tower collapses
progressively (top from 18.9 m to 7.3 m within 5 s). Tests: `tests/test_bonds.cpp` (a bonded
60-course column stands still; a cantilever holds with strong and tears with weak mortar; a ball
knocks bricks out of a wall and leaves most of it bonded).

**In the showcase** (`"towers": true`, 59 865 bricks and timbers in seven towers on the
terrain, 3 rigid substeps per 1/90 s water step): the towers settle within 1e-7 m and fall
asleep after about 0.3 s, then cost almost nothing (cluster broad phase, section 3.5); the
water couples only bodies over water, so it never takes them.

A fruit sits on a window sill of every tower (the sill and lintel timbers are where the walls are
open), and flies of 0.07–1.8 m and 1.5 kg–150 t come for them (`scenes/four_rivers.json`). A fly's
impact is shared by all of its tower's intact bonds (a tower is ~200 t), so light and even 20 t
flies only knock out the parts they hit: a 20 t fly at cruise speed breaks a sill and a few
bricks around it, and a five times weaker mortar changes little. The three flies of 100–150 t
break through the sill into the ground floor and bring their towers (0, 2 and 5) down within a
few seconds; the others' fruit is eaten, and fruit knocked off an upper sill is eaten on the
ground. A collapsing tower moves its 7 000–10 000 parts for many seconds, which makes those steps
slow (10 s of the showcase without water: about an hour).

**Limits.** Loads are a heuristic, not a statics solve (no arching, no bending of a beam over
its span, one path per part). The proxy's shape is only its inertia; contacts are always found
per part. Debris piles still have the loose-stack limits above. A step with knocked-out parts is
solved again, which makes impact steps expensive.

