# Rigid bodies and flies: cheat sheet

The short version of [RIGID_BODY.md](RIGID_BODY.md) (section numbers in brackets).

**Bodies** [1]: spheres and boxes. Mass is given per body; inertia comes from the shape
(uniform density). Fixed bodies and the ground have inverse mass 0.

**One step** [2], in order:
1. Find contacts, before gravity (broad phase first; sleeping bodies are skipped).
2. Warm start them.
3. Add gravity.
4. Velocity impulses.
5. Split-impulse overlap removal.
6. Update positions (symplectic Euler) and turn each body torque-free (2.1).
7. Islands that have been still for 0.5 s fall asleep (if `sleeping` is on).

**Contacts** [3]:
- **Ground:** box corners or the sphere's bottom point.
- **Sphere–box:** the closest point on the box.
- **Box–box:**
  - the separating axis test over 15 axes gives the normal and the depth (Gottschalk et al.);
  - the touching face is clipped against the other box's face (Sutherland–Hodgman), giving up to 8 points;
  - for two edges, a single point between them.
- **Broad phase** [3.5]: sweep and prune. Bounding boxes are sorted along x, and only pairs whose
  boxes overlap reach the exact test. Bodies lie inside their boxes, so no contact is missed;
  results are byte-identical to testing all pairs.

**Solver** [4.3]: Catto's sequential impulses.
- Each contact keeps a running total of its impulse, and it is the total that gets clamped:
  - the normal total stays ≥ 0, so it only ever pushes;
  - the friction total stays inside a disk of radius μ·λₙ.
- Clamping the total (not each correction) lets later passes take back too-large pushes. That is what removed the resting jitter.
- `solver_iterations` passes per step. In each pass: friction, then rolling resistance, then the normal impulse.

**Points of one body pair together** [4.7]: one at a time leaves an order-dependent remainder (an edge landing drifted sideways: friction of corner 1 turns the plank, corner 2 corrects, …).
- Two points: normal impulses by the exact 2 × 2 complementarity solve (Box2D v2 block solver); friction while both stick from one 4 × 4 system, which is always singular (two points of a rigid body have the same velocity along their joining line, so only the sum of their friction along it is fixed: minimum-norm = equal split); if a point slides, both orders averaged.
- Three or more points: at an impact passed over until they agree (≤ 30 times).
- Corners in the same step are one simultaneous impact; a corner a step later is a separate one. Rigid double impacts have no unique answer; real contacts last ms, about one step.

**Warm starting** [4.5]: each contact starts from last step's impulses instead of zero. Contacts are matched by the same body pair and a point within 2 cm. As a result, a 6-brick tower stands still with 4 passes.

**Sleeping** [3.6]: bodies connected by contacts form an island. An island that has been still
(< 1 cm/s, < 2°/s) for 0.5 s freezes: no gravity, no contacts, no solving. It wakes as a whole when
an awake body touches it or something changes it from outside. Box2D's thresholds.

**Restitution** [4.2]:
- Newton's law: separation speed = −e × approach speed.
- Bounce only above 1 cm/s, measured **before** gravity is added in the step, so resting bodies don't micro-bounce. Similar in spirit to Guendelman et al. 2003.

**Friction** [4.4]: Coulomb friction.
- A contact is *sticking* (|v_t| < 1 cm/s): up to μₛ·λₙ.
- If it needs more, it breaks loose within the step and slides with μₖ·λₙ.
- A brand-new contact waits one step before it can break loose.

**Rolling resistance** [4.6]: a torque at most c_rr·R·λₙ that opposes rolling (spheres only).
- A rolling solid sphere decelerates at (5/7)·c_rr·g.
- c_rr = 0 means the feature is switched off (results are byte-for-byte identical).

**Free rotation** [2.1]: in flight the **angular momentum** L = I_world·w is kept, not w. A box's
world inertia turns with it, so w changes: skew spins wobble, and a spin about the middle axis
flips periodically (tennis racket effect). A splitting integrator does this (exact turns about L
and the body axes): L is kept to round-off, energy within 1e-6, second order; spheres, cubes
and principal-axis spins are exact.

**Overlap** [5]: split impulse. Separate throw-away "push" velocities remove 20% of the overlap beyond 0.1 mm per step. Unlike Baumgarte, this adds no energy, so impacts stay exact.

**Mixing two bodies** [6.2]:
- Friction, static friction, restitution and rolling resistance all use √(a·b) of the two bodies' values.
- The ground uses `settings.ground_material` if one is set, otherwise the body's own values.
- For comparison: Box2D uses √ for friction and max for restitution; Bullet uses the product; PhysX uses the average.

**Validated** [7]:
- The impulse lab matches the analytic values to 1e-12.
- Friction ramp, sliding stop distance and rolling stop distance are within 0.5%. The only systematic gap is symplectic Euler's −v₀·dt/2.
- Plank drops (exact event-driven analytic bounces):
  - 1st impact: median 1.7% at dt = 1/240, 0.4% at 1/960;
  - flat drop: rebounds within 0.2–0.8%;
  - the planks stay in their plane (0.002 mm median sideways drift in 3 s; before 4.7: 25 mm);
  - the main error is contacts found up to one step late; near-flat double impacts are excluded and reported.
- Tumble lab (free rotation vs the exact elliptic-function solution): body-frame angular momentum within 0.04 %, middle-axis flips within 0.12 ms (the old constant-w update: 11–200 % off, no flips).
- Town of 1600 planks: 6.6× faster with sleeping. The broad phase alone saves 7–19%, because the contacts, not the pair tests, dominate.

**Not yet** [8]: speculative contacts / time of impact (late detection, fast flies); body pairs are still solved one after the other (stacks converge with the usual lag).

**Main references**:
- Catto, GDC 2005 and GDC 2006 (sequential and accumulated impulses, warm starting).
- McLachlan 1993, Dullweber et al. 1997, Fassò 2003 (splitting integrator); Landau and Lifshitz §37 (free top).
- Brogliato 2016, Stronge 2000 (simultaneous impacts); Jean 1999 (local solves inside Gauss–Seidel).
- Catto, Solver2D blog post, 2024 (split impulse versus Baumgarte).
- Mirtich 1996 (effective mass at a contact).
- Baraff 1992 and Cohen et al. 1995 (sweep and prune); Catto, Simulation Islands, 2023 (sleeping).
- Guendelman, Bridson & Fedkiw 2003.
- Ericson 2005 (collision geometry).

## Flies ([FLIES.md](FLIES.md))

**In the step:** fly controller (steering force incl. hover), then the rigid solver (flies are ordinary spheres), then biting; eaten fruit is removed. **Thrust is in multiples of the fly's weight** (1 = hover).

**Seeing filter:**
- exact within 1 m;
- noisy beyond that, σ = 0.15·(d − 1) per axis, redrawn every 0.25 s glance;
- invisible beyond 8 m;
- no occlusion.

**Goal:** the nearest seen fruit (switching only to one 25% nearer). The fly aims at the point of the biting zone closest to itself, at least 45° above the fruit.

**Nothing seen → search:** an outward spiral around where it lost sight at 2.5 m/s, 0.75 × vision range further out per loop (loops overlap), 0.8–2.5 m high, plus a slow random wander (~0.4 m).

**Stuck → climb:** far from the goal (> 0.3 m) and the smoothed velocity below 0.25 m/s for 0.75 s → climb straight up 1 m, then try again. Obstacles are only felt.

**Drifter:** continuous force up to `drifter_thrust`·W (2). PID with the error clamped to 1.2 m: a = ω²·e + 0.3·∫e + 2ζω·(v_fruit − v), ω = 2.2 rad/s.
- **`drifter_damping` = ζ** (0.3) is the drift knob: 1 = no overshoot; 0.3 → 37% overshoot.
- It also sets the cruise speed, 0.6·ω/ζ (4.4 m/s at 0.3): less damping = faster to distant fruit, more swinging around it.

**Thruster (flappy):**
- 0.05 s flaps of 2–8 W, at most one per `thruster_flap_interval` (0.25 s); it falls freely in between.
- A flap targets v_plan = v_fruit + min(2 m/s, √(2·a·d)) as the average velocity over the next interval T (flap f, then free fall): F = m·[(v_plan − v)·T − g·(T − f)²/2] / (f·(T − f/2)) − m·g.
- If a flap would be below the minimum thrust it skips it and falls. Hovering = a 2.8 W flap every 0.25 s, about 6 cm hops, no net rise.

**Eaten fruit:** at the minimum radius it is removed: no motion, no contacts, invisible to flies and to the viewer.

**Measured (damping 0.3):**
- the drifter arrives first in the open (apple 1.8 vs 2.7 s), with a wall behind the fruit (2.0 vs 3.2 s) and past a tower;
- the thruster stays on the fruit longer (5.1 vs 2.5 s within reach) and catches rolling fruit;
- both find a fruit beyond sight by searching.
