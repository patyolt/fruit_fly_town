# Rigid bodies: cheat sheet

The short version of [RIGID_BODY.md](RIGID_BODY.md) (section numbers in brackets).

**Bodies** [1]: spheres and boxes. Mass is given per body; inertia comes from the shape
(uniform density). Fixed bodies and the ground have inverse mass 0.

**One step** [2], in order:
1. Find contacts, before gravity (broad phase first; sleeping bodies are skipped).
2. Warm start them.
3. Add gravity.
4. Velocity impulses.
5. Split-impulse overlap removal.
6. Update positions (symplectic Euler).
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

**Overlap** [5]: split impulse. Separate throw-away "push" velocities remove 20% of the overlap beyond 0.1 mm per step. Unlike Baumgarte, this adds no energy, so impacts stay exact.

**Mixing two bodies** [6.2]:
- Friction, static friction, restitution and rolling resistance all use √(a·b) of the two bodies' values.
- The ground uses `settings.ground_material` if one is set, otherwise the body's own values.
- For comparison: Box2D uses √ for friction and max for restitution; Bullet uses the product; PhysX uses the average.

**Validated** [7]:
- The impulse lab matches the analytic values to 1e-12.
- Friction ramp, sliding stop distance and rolling stop distance are within 0.5%. The only systematic gap is symplectic Euler's −v₀·dt/2.
- Plank drops (exact event-driven analytic bounces):
  - 1st impact: median 2.8% at dt = 1/240, 0.6% at 1/960;
  - flat drop: rebounds within 0.2–0.8%;
  - the main error is contacts found up to one step late; near-flat double impacts are excluded and reported.
- Town of 1600 planks: 6.6× faster with sleeping. The broad phase alone saves 7–19%, because the contacts, not the pair tests, dominate.

**Not yet** [8]: speculative contacts / time of impact (late detection, fast flies), gyroscopic term.

**Main references**:
- Catto, GDC 2005 and GDC 2006 (sequential and accumulated impulses, warm starting).
- Catto, Solver2D blog post, 2024 (split impulse versus Baumgarte).
- Mirtich 1996 (effective mass at a contact).
- Baraff 1992 and Cohen et al. 1995 (sweep and prune); Catto, Simulation Islands, 2023 (sleeping).
- Guendelman, Bridson & Fedkiw 2003.
- Ericson 2005 (collision geometry).
