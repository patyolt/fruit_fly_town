# Flies

How the flies of Fruit Fly Town find, reach and eat fruit: `include/fft/agents/FlyController.hpp`,
`src/agents/FlyController.cpp`. Biting and eating are in `src/interactions/FruitInteraction.cpp`.

## 1. Where flies fit in a step

`Simulation::step` (main scene, `fft_app` / `fft_sim`):

```
1. FlyController   (enable_fly)     every fly sees, picks a goal, and gets a steering force
2. RigidBodySolver                  gravity, contacts with fruit, planks, ground, other flies
3. FruitInteraction (enable_biting) a fruit shrinks while a fly is within biting reach; eaten
                                    fruit is removed from the simulation
```

A fly is an ordinary rigid sphere (`kind: "fly"`): it collides, pushes and gets pushed like any
other body. The controller only adds a force, applied as a velocity change `Δv = F/m · dt`, and
that force **includes cancelling gravity** (the rigid solver adds gravity afterwards).

**All thrust is given in multiples of the fly's weight** `W = m · 9.81 N`: a thrust of 1 just
hovers, 2 leaves as much again for steering. A heavy and a light fly with the same settings
therefore fly the same way; mass only matters when they collide.

The controller keeps a memory per fly between steps (what it saw, its goal, its controller
state), so `Simulation` owns one `FlyController` for the whole run, like the rigid solver.

## 2. The seeing filter (both fly types)

Each step, a fly gets every fruit's position and radius and its own position. The seeing filter
decides what it actually perceives of each fruit (`FlyController::see`), by the distance `d`:

| distance | perceived |
|---|---|
| `d ≤ fly_clear_range` (1 m) | the exact position, updated every step |
| `fly_clear_range < d ≤ fly_vision_range` (8 m) | a noisy position: true position + Gaussian noise with standard deviation `σ = fly_vision_noise · (d − fly_clear_range)` (0.15 m per m: 0.6 m at 5 m) in each axis |
| `d > fly_vision_range` | nothing |

- **Glances.** The noisy position is redrawn only every 0.25 s and held in between. The goal
  jumps a little four times a second instead of shaking every step, and as the fly closes in, σ
  shrinks. Inside 1 m the position is exact.
- **Moving fruit.** A fruit seen exactly in two consecutive steps also gives its velocity
  (difference of the positions). Both controllers use it to follow moving fruit.
- **Gone.** Eaten fruit (section 7) is not seen, nor a body before its `spawn_time`.
- **Super fruit** (`"super": true`): every fly sees it at any distance, exactly (no vision range,
  no noise).
- **Reproducible.** Every fly has its own random generator, seeded from its id.
- **No occlusion.** A fly sees through walls; it only learns about obstacles by bumping into
  them (section 4).

## 3. Target and goal (both fly types)

- **Target:** the nearest perceived fruit. A fly keeps its current target unless another fruit
  is nearer than 75 % of its distance; otherwise noisy glimpses would make it switch back and
  forth.
  While a super fruit exists (spawned, not eaten) it is every fly's target (the nearest one if
  there are several), whatever else it sees; once it is eaten the rule above applies again.
- **Goal:** the point of the biting zone around the fruit that is **closest to the fly**, at the
  distance `r_fruit + r_fly + bite_distance/2` from the fruit's centre (biting reach is
  `r_fruit + r_fly + bite_distance`), but at least 45° above the fruit. Two flies coming from
  different sides therefore settle next to each other instead of fighting for one spot on top.
  Keeping the goal at least 45° up stops the slower drifter from sagging to the ground while it
  chases a rolling fruit.
- **Nothing in sight** (all eaten, or all beyond 8 m): the fly searches (section 4b).

## 4. Obstacles: stuck, then climb straight up (both fly types)

The flies know nothing about obstacles; they feel them. A fly is **stuck** when it is more than
0.3 m from its goal and its velocity, smoothed over 0.5 s, stays below 0.25 m/s for 0.75 s: it
is pushing but not getting anywhere. It then **climbs straight up**: for 1.5 s its goal is the
point 1 m above where it got stuck. Afterwards it heads for the fruit again; if it is still
blocked, it climbs again from there.

Two details matter, found the hard way:
- the **velocity vector** is smoothed, not the speed: the thruster hops up and down at about
  ±1 m/s while pinned against a wall, and its speed never looked slow;
- the climb goal is **straight up**, not "the fruit, but higher": with the fruit 2 m away
  horizontally the drifter's steering went mostly into the wall and it stopped 8 cm below the
  top.

## 4b. Searching when nothing is in sight (both fly types)

When a fly sees no fruit, its goal runs along an **outward spiral** (an Archimedean spiral, the
radius grows linearly with the angle) around the point where it lost sight:

- speed along the spiral 2.5 m/s, starting 0.5 m from the centre;
- the spiral grows by `0.75 · fly_vision_range` (6 m) per loop, up to 30 m. A fly sees
  `fly_vision_range` to both sides, so consecutive loops overlap and no area is skipped;
- height between 0.8 and 2.5 m (the centre is lifted to at least 0.8 m);
- each fly turns its own way (left or right) and starts at its own angle (random, from its seed);
- on top a **random wander**: a slowly changing offset of about 0.4 m (an Ornstein–Uhlenbeck
  process: it is pulled back to zero over about 1 s and pushed by noise), so the path looks less
  mechanical;
- the goal's velocity along the spiral is passed to the controllers, like a moving fruit's.

As soon as any fruit is seen, the fly goes for it; when it loses sight again, a new spiral starts
where it is. Stuck detection (section 4) also works while searching. In `fly_lab_open` the flies
eat the apple and the pear, search, and find the plum 14 m away (11.6 m from the pear, beyond
their sight) after about 8 s of searching.

## 5. The drifter: continuous force, PID controller

`fly_type: "drifter"`. A continuous force from a PID controller on the position error
`e = goal − x`, at most `drifter_thrust · W` (default 2):

```
e  clamped to 1.2 m
a = kP·e + kI·∫e dt + kD·(v_fruit − v)      kP = ω², kD = 2·ζ·ω, kI = 0.3 1/s³, ω = 2.2 rad/s
F = W·(up) + m·a                             hovering first; steering gets what is left (1 W at default)
```

- **One setting for the drift: `drifter_damping` = ζ** (default 0.3). It is the damping ratio of
  the controller: 1 = critically damped (arrives without overshoot), lower = it shoots past its
  goal and swings back (overshoot `exp(−ζπ/√(1−ζ²))`: 37 % at 0.3, 16 % at 0.5).
- **Error clamp.** Far away, P and D balance at the cruise speed `kP · 1.2 / kD = 0.6·ω/ζ`
  (4.4 m/s at ζ = 0.3). Less damping therefore also means **faster over long distances**: a
  low-damping drifter wins races to distant fruit and to fruit with a wall behind it (the wall
  stops its overshoot), and loses time swinging around fruit in the open.

  Measured, fruit 4 m away (exact vision):

  | `drifter_damping` | top speed | first within reach | furthest past the fruit |
  |---|---|---|---|
  | 0.2 | 4.3 m/s | 1.34 s | 1.34 m |
  | 0.3 (default) | 3.7 m/s | 1.48 s | 0.95 m |
  | 0.5 | 2.6 m/s | 1.86 s | 0.41 m |
  | 0.7 | 2.0 m/s | 2.39 s | 0.12 m |
  | 1.0 | 1.4 m/s | 3.49 s | stops 0.11 m before it |
- **Integral.** It removes a steady offset (sagging, a slow push). It is limited to 1 m·s and
  reset when the target changes, so it cannot wind up while the fly is pressed against a wall.
- **Derivative on the velocity difference** `v_fruit − v`: it follows a moving fruit, and a new
  glimpse that moves the goal does not make the force jump.
- **History.** The first version (ω = 1.5 rad/s, ζ = 0.35, no clamp) accelerated during its whole
  approach and always lost. With the clamp, ζ = 0.6 made both types spend equally long within
  biting reach but drifted too little to see; the damping is now a setting, default 0.3.

## 6. The thruster: flaps

`fly_type: "thruster"`, a "flappy" fly. It cannot apply a gentle continuous force; it **flaps**:
- a flap is a burst of 0.05 s (at most half the flap interval);
- its force is between `thruster_min_thrust · W` (default 2) and `thruster_max_thrust · W`
  (default 8);
- it can flap again only after `thruster_flap_interval` (default 0.25 s), and falls freely in
  between.

When it may flap, it decides whether and how:

1. **Plan a velocity** towards the goal that it can still brake from, plus the fruit's own
   velocity when known:
   `v_plan = v_fruit + dir(goal − x) · min(2 m/s, √(2·a_brake·|goal − x|))`, where `a_brake` is
   half the net acceleration its flaps can deliver on average:
   `½ · 9.81 · (max_thrust · flap / interval − 1)` (3 m/s² by default).
2. **The flap that makes the coming interval average `v_plan`.** During the flap (length `f`)
   it accelerates at `a = F/m + g`; afterwards it falls freely for `T − f`. Over the interval it
   therefore moves `v·T + a·f·(T − f/2) + g·(T − f)²/2`, and this must equal `v_plan·T`:
   `F = m · [(v_plan − v)·T − g·(T − f)²/2] / (f·(T − f/2)) − m·g`.
   (Until the fix after step 7 the formula was `m·(v_plan − v − g·(T/2 + f))/f`. It counted the
   free fall as lasting the whole `T` and left out the rise during the flap, so a hovering
   flap was 3.5 W and rose about 8 cm net per interval; the position feedback then kept it about
   2 cm above its goal.)
3. **Too weak to bother:** if `|F|` is below the minimum thrust, it does not flap. It keeps
   falling and checks again next step (it is going down anyway). If `|F|` is above the maximum,
   the flap is capped.

Hovering is therefore a flap of `W·(1 + (T − f)²/(2·f·(T − f/2))) = 2.78 W` every 0.25 s. It
rises 2.2 cm during the flap and another 3.9 cm to the top of the hop, then falls back to where
it started: hops of about 6 cm (computed), still clearly visible, with no net rise. A goal must
not move along with the fly (an early version hovered at "where the fly is now" and climbed at
0.37 m/s); the search spiral of section 4b has a fixed centre.

## 7. Eating: fruit disappears

`FruitInteraction`: while any fly is within biting reach (`r_fruit + r_fly + bite_distance`
between centres), the fruit's radius shrinks at `bite_rate` (m/s), and its mass with the volume.
When it reaches the minimum radius (0.025 m) it is **eaten**: `Body::removed` is set and the
fruit is out of the simulation:
- no gravity, no motion, no contacts (the broad phase skips it), never woken;
- flies do not see it;
- the editor hides it, and the animation stores radius 0 so Blender does not draw it.

It stays in the body list (a runtime flag, not saved in the scene file), so ids and indices do
not change.

A **super fruit** is not bitten down: the first fly within biting reach (the nearest, if several
reach it in the same step) eats it whole in that step (removed as above) and becomes a large fly:
its radius becomes `super_fly_radius` (default 2 m) if it was smaller, its mass grows with the
volume (constant density), id, type, position and velocity stay; it is lifted if it would now
reach into the ground or terrain. The animation's per-frame radius shows the growth.

**Waiting.** With `fly_start_time` > 0 (settings) the flies wait where they start until that
time: they are out of the simulation like a body before its `spawn_time` (no gravity, no
contacts, not steered), but stay in the animation with their radius, so they are drawn. From
then on a fly flies exactly like one spawned at that time (`test_spawn`). Used for the
showcase's pre-roll, while the water settles.

## 8. Parameters

| where | parameter | default | meaning |
|---|---|---|---|
| scene `settings` | `enable_fly` | true | run the controller |
| | `drifter_thrust` | 2 | drifter's maximum force, × its weight (1 = just hovers) |
| | `drifter_damping` | 0.3 | drifter's damping ratio ζ: 1 = no drift, lower = more drift and faster |
| | `thruster_min_thrust`, `thruster_max_thrust` | 2, 8 | weakest and strongest flap, × its weight |
| | `thruster_flap_interval` | 0.25 s | earliest time between two flaps |
| | `fly_vision_range` | 8 m | fruit further away is invisible |
| | `fly_clear_range` | 1 m | fruit closer is seen exactly |
| | `fly_vision_noise` | 0.15 | noise standard deviation per metre beyond the clear range |
| | `bite_distance`, `bite_rate` | 0.15 m, 0.06 m/s | biting reach beyond the two radii; how fast a bitten fruit shrinks |
| body | `fly_type` | thruster | `thruster` or `drifter` |
| code (`FlyController.cpp`) | glance 0.25 s, target switch 75 %, goal ≥ 45° up, ω = 2.2 rad/s and 1.2 m clamp, flap 0.05 s, cruise 2 m/s, stuck 0.3 m / 0.25 m/s / 0.75 s, climb 1 m / 1.5 s, search 2.5 m/s / 0.75 × vision range per loop / wander 0.4 m | | |

All scene parameters are in the editor (Settings; a fly body has a **Fly type** field). The old
`fly_force` (newtons, one value for all flies) is gone; old scene files that still contain it
just ignore it.

## 9. Scenes and what was measured

`build/dev/fft_app scenes/fly_lab_open.json` (or `_obstacles`, `_moving`), Play. The thruster
weighs 0.05 kg (r = 5 cm), the drifter 0.12 kg (r = 6 cm); default settings (drifter damping 0.3).

| scene | what happens | first within reach: thruster / drifter | time within reach: thruster / drifter |
|---|---|---|---|
| `fly_lab_open` (30 s) | both start 5 m from an apple (seen with ~0.6 m noise), eat it, then a pear 3 m further; then they search in spirals and find a plum 14 m away (beyond sight) | apple 2.7 / **1.8** s, pear 6.9 / **6.4** s, plum **17.0** / 17.9 s | **5.1** / 2.5 s (the drifter swings around the fruit) |
| `fly_lab_moving` (12 s) | a thrown fruit bounces and rolls, another rolls sideways at 1.5 m/s | roller **2.1** / 3.2 s, bouncer 7.2 / **6.5** s | **3.6** / 1.7 s |
| `fly_lab_obstacles` (15 s) | lane 0: a 1.2 m brick wall between flies and apple; lane 4: a Jenga tower before the cherry; lane 8: a fixed wall right **behind** the plum | wall 6.7 / **5.9** s; tower: the drifter gets past in **2.3** s, the thruster (stuck longer) finds the cherry eaten and goes for the apple; backstop 3.2 / **2.0** s | similar (1.1–2.3 s each) |

The drifter wins races to distant fruit and where something stops its overshoot (a wall behind
the fruit); the thruster wins at staying on a fruit and catching rolling fruit. Eaten fruit
disappears.

## 10. Tests (`tests/test_fly.cpp`)

1. Thrust caps: one controller step changes a fly's velocity by at most
   `drifter_thrust · 9.81 · dt` (drifter) or `thruster_max_thrust · 9.81 · dt` (thruster).
2. Flaps: over 4 s a thruster never starts a flap less than `thruster_flap_interval` after the
   previous one (set to 0.3 s), and every flap's peak force is within [min, max] thrust.
   Measured in free flight only: hovering at the fruit, its hops touch it, and a contact push is
   not a flap.
3. Seeing filter: exact within 1 m, invisible beyond 8 m, and at 5 m the measured noise standard
   deviation over 2000 glances is within 10 % of `0.15 · (5 − 1) = 0.6 m`, with no bias.
4. Both types reach biting reach of a fruit 5 m away within 8 s and bite it; the eaten fruit is
   then removed and does not move any more. With nothing in sight both search and find a fruit
   11 m away (beyond their 8 m sight) within 25 s, staying between 0.1 and 3 m high.
5. Drifter damping: with 0.3 the drifter goes at least 0.2 m further past its fruit than with 1.
6. A thruster behind a fixed 1.2 m wall climbs over it and reaches the fruit within 12 s.

## 11. Limitations

- No occlusion and no obstacle knowledge: obstacles are only felt (section 4), and a fly may
  climb repeatedly against a very tall wall.
- Flies do not avoid each other (they only avoid sitting on the same spot of a fruit).
- No air drag.
- Fly bodies are ordinary rigid spheres. Tunnelling would need about
  (0.05 + 0.075) · 240 = 30 m/s at dt = 1/240 for a 5 cm fly against a 15 cm plank. Flies cruise
  at about 2 m/s, and one strongest flap adds 8 · 9.81 · 0.05 ≈ 3.9 m/s.
