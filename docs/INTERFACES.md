# Interfaces

`fft_app` (C++) authors the initial state and runs the simulation. Polyscope shows it
live (debug), or Blender (`scripts/blender_import.py`) renders the recorded animation.

## Scene JSON

`schema_version: 1`; `settings`: fps, frames (frame 1 = initial state), fixed timestep,
gravity, ground_z, solver_iterations, ground_material, sleeping (bool, default false), bond_strength
(N per mortar bond, default 0 = no bonds; docs/RIGID_BODY.md 10), rigid_substeps (1–16, default 1:
rigid-body steps of timestep / rigid_substeps per step, for stiff brick piles under a water
timestep), enable_fly,
fly_vision_range, fly_clear_range, fly_vision_noise (see docs/FLIES.md), enable_biting, drifter_thrust, drifter_damping (PID damping ratio, lower = more drift),
thruster_min_thrust, thruster_max_thrust (thrust as multiples of a
fly's weight), thruster_flap_interval (s), bite_rate,
bite_distance, super_fly_radius (m, default 2: a fly that eats a super fruit grows to it),
fly_start_time (s, default 0: until then the flies wait where they start, drawn but out of the simulation),
fruit_mesh_refinement (0–3, default 1) and fruit_mesh_layers (1–6, default 3)
(the tet mesh of soft fruit), water_on_gpu (default true). `water` (optional): the scene's
water, in the fluid-scene format below, inline or as the path of a fluid scene file relative to
the scene file; its fps, timestep, gravity and ground_z are replaced by the scene's. Written
inline (with the basin inline: `"basin": {"solids": [...], "drain": {...}}`).
`physical_materials`: name → `{type: RIGID|FLUID|DEFORMABLE, ...}`
(RIGID: density, friction, static_friction, restitution, rolling_resistance; FLUID: density, viscosity, smoothing_radius,
iterations; not allowed as a body's material (the water is the `water` section); DEFORMABLE: density, youngs_modulus (Pa; the old name `stiffness` is still
read), poisson_ratio, damping (β, s), mass_damping (α, 1/s), yield_strength (Pa, 0 =
elastic), hardening (Pa), friction; only for bodies of kind fruit and shape sphere: they are soft
fruit, FEM meshes, see [coupled scenes](USER_GUIDE.md#everything-together-water-soft-fruit-rigid-bodies-and-flies)). `bodies`: unique id, optional bond_group (boxes of one group that share a
face are bonded with mortar when bond_strength > 0), optional
material, kind (rigid/fruit/fly), shape (box/sphere), position, rotation, size (full
box dimensions), radius, mass, fixed, friction, static_friction, restitution,
rolling_resistance (default 0 = off; spheres only), fly_type (flies: thruster | drifter, default
thruster), velocity,
angular_velocity, spawn_time (s, default 0; written only when > 0), super (fruit only, default
false; written only when true). A body with `spawn_time` > 0 does not exist before that time (no
gravity, motion or contacts, not seen by flies, not bitten, not coupled to water, radius 0 and no
soft mesh in the animation); at the end of the first step whose time is >= spawn_time it appears
with its scene position, rotation, velocity and angular velocity (a soft fruit gets its mesh and
water coupling only then). A **super** fruit is seen by every fly at any distance, exactly, and is
every fly's target while it exists; the first fly within biting reach (the nearest, if several
in one step) eats it whole in that step and grows to `super_fly_radius` if smaller (mass scaled
with the volume, lifted out of the ground if needed). `friction` is the kinetic (sliding) Coulomb coefficient, `static_friction`
the static (sticking) one, `static_friction >= friction`; when `static_friction` is missing
it equals `friction` (older files). A RIGID material overrides the body's
friction/static_friction/restitution/rolling_resistance (not the mass: a body's `mass` is always
its own, a RIGID material's `density` is informational). Missing fields take the C++
defaults. Two touching bodies use sqrt(a·b) of their friction, static_friction,
restitution and rolling_resistance. `settings.ground_material` (optional) names a RIGID material for the ground, mixed
the same way; without it a body on the ground uses its own values. `solver_iterations` is the number of
rigid contact solver passes per step (see `docs/RIGID_BODY.md`).

Right-handed, Z up. Units m, kg, s. Quaternions w,x,y,z. Invalid values and unknown
material references are rejected by `Scene::validate()`.

## Animation JSON

`schema_version`, `fps`, `timestep`, `module`, `frames`. Each frame has `frame`, `time`
(the simulated time it shows) and `bodies` with id, position, rotation, radius and mass (a soft
fruit: its stand-in, the centre of mass and the bitten radius; radius 0 once eaten, and for
any body, a box too, before its `spawn_time`: readers hide it). With soft
fruit, `soft`: per fruit `id` and `vertices` (x, y, z of every mesh vertex, flat; the mesh is
`TetMesh::sphere(radius, fruit_mesh_refinement, fruit_mesh_layers)` of the scene; only frames in
which the fruit exists list it). The basin's
boxes (runtime bodies of kind `basin`) are not in the frames. A scene with more than 2000 bodies
(the showcase towers) gives a **sparse** animation, `"sparse": true`: frame 1 lists every body,
later frames only the bodies whose entry changed since they were last listed (a reader keeps
each body's last state): a new radius or mass, or a position or rotation component that differs
by more than 1e-3 (1 mm; so bodies creeping in a resting pile are not listed every frame).
`fft_sim` writes the animation frame by frame while it simulates (`simulateRun`); the file is
the same as one written whole.

## Water of a run (`water.bin`)

Beside `animation.json` when the scene has water (`fft::WaterFrames`), and in fluid runs with
spray: 8 bytes `FFTWATR2`, then per output frame:

- uint32 n, n × 3 float32 positions, n uint8 speeds (0–8 m/s, step 8/255), n int8 density
  errors ρ/ρ₀ − 1 (−0.127…0.127, step 0.001) of the liquid particles. Only particles in the
  pool and the jet (not those waiting in the drain); order may change between frames.
- uint32 k, then the k spray parcels (22 bytes each, stored as arrays): k × 3 float32
  positions, k float32 droplet diameters d (m), k float32 droplet counts w (parcel mass /
  (ρ₀ π d³/6); below 1 for a light parcel), k uint8 speeds (0–25.5 m/s, step 0.1) and k uint8
  kinds (1 droplets, 2 mist: drops that relax to the air within `spray.mist_time`). k = 0
  without spray.

`FFTWATR1` (older runs) is the same without the parcel block; `WaterFrameReader`,
`blender_spray.py` and `lake_render.py` read both. A frame cut off at the end is not counted.

## Time stepping

Every physics step is exactly `timestep` long; output frames never shorten or change it.
Frame k (1-based) belongs to time `(k - 1) / fps` and shows the state after
`round(time / timestep)` whole steps (`Simulation::advanceTo`), so its recorded `time` may
differ from the frame time by up to half a step. When `timestep > 1/fps`, consecutive
frames can show the same step.

## Runs

`saveRun()` writes each run to a new folder `runs/<YYYY-MM-DD_HH-MM-SS>/` (suffix `_2`,
`_3`, … within the same second) holding `scene.json` (the input) and `animation.json`
(the outcome); `writeRun()` writes the same two files into a given folder. The JSON helper calls `fsync` when writing these files. The streaming writer in
`fft_sim` writes `animation.json` incrementally. Wait for `Saved run to` before replay.
In `fft_app` runs are saved only by **Save run** or with **Auto-save runs** ticked; the
Blender button otherwise writes to `runs/latest/`. `fft_sim` always saves. Only **Save
scene** writes the scene file itself.

## Modules

The solvers have separate step functions.
`Simulation(scene, module)` runs `all` or a single module (`rigid`, `fly`, `fruit`,
`fluid`, `deformable`). Rigid motion always runs; fly/fruit/fluid/deformable add their engine
on top (`SoftFruits`, `SceneWater`; step order in [Simulation.cpp](../src/model/Simulation.cpp)). The standalone labs
(below) run the fluid and deformable solvers on their own.
Physics must not depend on Polyscope or Blender.

## Fluid scene (`fft_fluid`)

A separate JSON file, e.g. `scenes/fountain.json`: `settings` (fps, timestep, gravity,
ground_z), `material` (density = rest density, viscosity = XSPH factor, smoothing_radius =
kernel radius h, iterations), `basin` (path to the basin model, relative to the scene file),
`water_block` (min/max of the water filled at the start) and `fountain` (enabled, nozzle,
direction, speed, radius). The fountain only releases water that has left through the
drain, so the number of particles never changes.

Optional:

- `tuning`: PBF parameters `epsilon`, `k`, `delta_q` (× h), `n`, `body_coupling`,
  `ground_friction` (μ of water on the ground, default 0.5; only water that left the basin
  touches it), `deformable_sampling` (a deformable body's water particles per spacing along
  each surface-triangle side, default 1; 1.5 for h ≤ 0.07 m, see [fruit particle density](USER_GUIDE.md#fruit-particle-density)), `cohesion` (factor on
  the density constraint's pull on thin water, default 1), `cohesion_exponent` (p, default 3:
  the pull is also scaled by min(1, (dt/dt_ref)^p); 0 = plain PBF) and
  `cohesion_reference_timestep` (dt_ref, default 1/240 s), see [Sticky water and cohesion](USER_GUIDE.md#sticky-water-and-cohesion); defaults are `FluidSolver::Tuning` (found for h = 0.1 m). Finer resolutions need a larger epsilon
  (about 1500 × (0.1 m / h)², see `scenes/fountain_ball_h07.json`, `_h05.json`).
- `settings.remove_water_beyond`: metres; water farther than this sideways outside the
  basin's outline (x-y extent of its solids) leaves the simulation like drained water (a
  running fountain pumps it back). Default -1: off.
- `drain`: `"open"` (default) or `"plugged"`. Plugged adds the basin's `drain_plug` box as a
  solid, so the pool keeps its water while the fountain is off (the fountain then has no
  water to pump).
- `fountain.half_width`: m; when set, the outlet is a rectangle 2 × half_width wide across the
  flow (horizontal) and 2 × radius tall instead of a disc (`scenes/waterfall_spray.json`).
- `spray`: the breakup model ([Spray and mist](USER_GUIDE.md#spray-and-mist-breakup-model), `FluidSolver::Spray`). `enabled`
  (default false), `slots` (free particle slots for parcels; default -1 = as many as water
  particles), and the model constants, all optional (defaults in brackets): `surface_tension`
  (0.072 N/m), `curvature_bound` (C_κ = 6.45: the CSF curvature is bounded by |κ| ≤ C_κ / h;
  ≤ 0 = no bound), `air_density` (1.2), `air_viscosity` (1.8e-5 Pa s; 0 = vacuum: no drag, no
  aerodynamic breakup), `water_viscosity` (1e-3), `air_velocity` ([0, 0, 0] m/s),
  `aero_efficiency` η_a (0.01), `collision_efficiency` η_c (0.05), `relax_time` (0.1 s, decay
  of E_b), `weber_critical` (12), `splash_critical` (657, K = We Oh^-0.4; Mundo's Oh Re^1.25 > 57.7 is K > 57.7^1.6 = 657), `split_density`
  (0.5 ρ₀), `split_exposure` (0.5 πd²), `contact_density` (0.6 ρ₀), `merge_density` (0.8 ρ₀),
  `merge_energy` (0.01 J/kg), `merge_time` (0.05 s), `min_parcel_fraction` (1/64 of a
  particle's mass), `min_diameter` (10 µm), `max_diameter` (d_max, m; default -1 = 3 capillary lengths
√(σ/((ρ₀ − ρ_a) g)) ≈ 8.1 mm from `weber_critical` and gravity, none without gravity),
`max_children` (8), `max_shed` (0.5 of a particle
  per step), `eject_fraction` (0.3), `restitution` (0.3), `coalescence_efficiency` (1),
  `merge_distance` (0.5 spacings), `mist_time` (0.01 s).
- `bodies`: rigid spheres coupled two-way with the water (`scenes/float.json`,
  `scenes/splash.json`). Each has `id`, `radius` (m, at least one particle spacing),
  `position`, optional `velocity`, `density` (kg/m³, mass = density × volume; default 500)
  or `mass` (kg), `restitution` (default 0) and `friction`. A body with
  `"kinematic": {"velocity": [x, y, z], "until": t}` is not moved by gravity or the water:
  it moves with that velocity until time t (s), then stays; it still pushes the water, and
  the water's force on it is measured. Water is not filled where a body is.

The basin model `scripts/assets/basin/basin.json` lists `solids`, each an axis-aligned box
with `min`/`max` (m, Z up), an optional `drain` region and an optional `drain_plug` box
(`min`/`max`). `FluidSolver::addSolid` turns each box into a collision box and immovable
wall particles; `FluidSolver::setDrain` parks every particle that enters the drain region
until `respawn()` puts it back. Particle spacing is h/2.

Both fluid apps read it with `fft::loadFluidScene` (`src/io/FluidSceneIO.cpp`) and run it
with `fft::FluidSimulation` (`src/model/FluidSimulation.cpp`).

## Fluid runs (`fft_fluid_render`)

One folder per run, `runs/fluid/<YYYY-MM-DD_HH-MM-SS>/` (`_2`, `_3` within one second; never
overwritten), or `runs/fluid/latest/` for a window simulation that was not saved. A folder
counts as a run once `run.json` exists (written last). All files are fsynced.

- `scene.json` + `basin.json`: the exact input; `scene.json`'s `basin` points at the copy, so
  the folder can be simulated again on its own.
- `run.json`: `schema_version` 1, `kind` `"fluid"`, `fps`, `timestep`, `gravity`, `ground_z`,
  `smoothing_radius`, `spacing`, `particle_mass`, `rest_density`, `iterations`, `tuning`,
  `particles` (total, incl. the drain), `wall_particles`, `device`, `solids` (the basin boxes
  as simulated, incl. a plug), `bodies` (`id`, `shape`, `radius`, `mass`, `kinematic`),
  `steps`, `simulate_seconds`, `ms_per_step`, `surface_seconds`, and `frames`: per frame
  `frame` (1 = start), `time`, `particles` (in the pool and jet), `density_error_mean`,
  `density_error_worst`, `ms_per_step`, `bodies` (`id`, `position`, `rotation` w,x,y,z,
  `velocity`, `angular_velocity`, `water_force`).
  With spray, each frame also has `spray`: `liquid_kg`, `droplet_kg`, `mist_kg`, `drained_kg`
  (parked in the drain; the four add up to the constant total), `liquid`, `droplet_parcels`,
  `mist_parcels`, `free_slots`, `reservoir_j` (Σ E_b), `spray_area_m2` (Σ w π d²),
  `sauter_diameter_m` (d32 of the spray),  (parcels created since the start:
  free slots taken by shedding and splits).
- `water.bin` (only with spray): liquid and spray parcels per frame, `FFTWATR2` (above).
  `blender_fluid.py` draws droplets of d ≥ 1 mm as refractive spheres (up to 32 per parcel)
  and the rest as a white scattering volume (`blender_spray.py`; sparse OpenVDB files cached
  in the run's `mist/`, named after the spread and the sphere cut). The volume's density is
  the droplets' extinction times `--mist-density` (default 0.02). At the physical value the
  spray of a 0.1 m resolution run is an opaque cloud, because each parcel's drops sit within
  a few centimetres. `--spray water` draws every parcel as one sphere of its liquid volume
  with the water material instead.
  Rendering only, in `blender_import.py` (showcase runs; `blender_fluid.py` has neither):
  the density is multiplied by 1 - c_l (c_l the liquid volume fraction, so no mist inside the
  water; `--no-mist-mask` turns it off) and by rho_s / (rho_s + RHO) (rho_s the drops' local
  mass concentration, kg/m^3; `--mist-reference RHO`, default 10, 0: off); `--mist-spread S` sets the parcel cloud's width in spacings
  (default 2). Their grids are cached under names with `_rRHO` and `_m`.
- `particles.bin` (replay), little-endian: `"FFTP"`, uint32 version 1, uint32 frame count;
  per frame uint32 n and n × (x, y, z) float32.
- `surface.bin` (Blender), little-endian: `"FFTS"`, uint32 version 1, uint32 frame count,
  then a uint64 byte offset per frame; at each offset uint32 V, uint32 T, V × (x, y, z)
  float32 and T × (a, b, c) uint32 vertex indices, counter-clockwise seen from outside the
  water. No normals (renderers smooth-shade).

The surface comes from `fft::reconstructSurface` (`src/render/FluidSurface.cpp`): on a grid
of cell spacing/2, φ(x) = |x − x̄| − 0.75 spacing with x̄ the kernel-weighted mean of the
particles within 2 spacings (Zhu & Bridson 2005), then marching cubes at φ = 0
(MarchingCubeCpp, public domain, header-only, from the Polyscope source snapshot). The grid is
sparse: only blocks of 32³ cells near particles are filled, in parallel, and their meshes are
welded along shared block faces.
`scripts/blender_fluid.py -- RUN_DIR [--render OUTDIR] [--frames A B] [--camera X Y Z TX TY TZ]
[--samples N] [--spray mist|water] [--mist-spread S] [--mist-anisotropy G] [--mist-density F]
[--drop-diameter D] [--sky] [--sun W] [--sky-strength F]` builds the Blender
scene; `scripts/blender_import.py -- scene.json animation.json [--render OUTDIR] [--frames A B]
[--camera X Y Z TX TY TZ] [--samples N] [--cpu] [--sky] [--river-water]` stays the importer for `fft_app` runs (`--camera`
replaces the showcase's orthographic overview with a perspective camera; samples default 64,
OptiX before CUDA (CUDA first under WSL; `--optix` / `--cuda` force one), OpenImageDenoise on
the GPU (`--no-gpu-denoise`: on the CPU); further options in its docstring;
`--cpu` renders on the CPU, e.g. while a simulation holds the GPU; the water is the clear
material of `blender_fluid.py` (`scripts/blender_look.py`) unless `--river-water` keeps the
showcase's tinted river material; `--sky` adds the same physical sky).

## Fluid–rigid coupling

`FluidSolver::addBody(const Body&)` (spheres) samples the body with two shells of body
particles, half and one and a half spacings inside its surface; each has a volume weight
(water mass × its share of the shell area / spacing²). A coupled step is
`RigidBodySolver::step(scene, dt)` (unchanged: gravity, integration, ground, sphere pairs)
followed by `FluidSolver::step(dt, gravity, scene.bodies)`, which takes the bodies' predicted
pose, lets the water and the bodies correct each other in every PBF iteration and writes the
position, rotation and velocity changes back into the `Body` objects. Fixed bodies
(`Body::fixed`, also kinematic ones) never move. `bodyForce(i)` / `bodyTorque(i)` give the
water's force (N) and torque (N m) on body i during the last step. Boxes are supported too
(a lattice of particles inside the box within two spacings of its surface, each weighted by its
cell volume; keep-out against the grown oriented box, with torque). `clearRigidBodies()`
lets the coupled set change between steps (`SceneWater` couples the bodies near the water, at
most `kMaxBodies` = 64). Deformables: `addDeformable`, `scaleDeformable` (a bitten fruit: weights
× f², keep-out distance × f), `removeDeformable`.

## Fluid solver code (CPU and GPU)

`include/fft/solvers/FluidKernels.hpp` holds one function per PBF phase for one particle,
written in float with `__host__ __device__` so CPU and GPU run the same code. Each phase
only reads what the previous phase finished for all particles (Jacobi). The grid hashes
cells of size h into a power-of-two table, sorts particle indices by bucket and stores
each bucket's start/end. Neighbour lists hold up to 64 water, 64 wall and 64 body
particles. Body particles move, so they are sorted into their own grid every step. The
water's reaction on each body is summed with atomic adds on 64-bit fixed-point integers
(2^32 units per kg m), so the sums do not depend on thread order. Up to 16 bodies.
`FluidSolver` keeps host copies; with `Device::Gpu`, `FluidGpu` (CUDA, built only when
CMake finds `nvcc`) owns the particles and the host reads the particle states after each
step and the positions only when they are read.

Spray (`include/fft/solvers/SprayKernels.hpp`, the same CPU/GPU scheme): particles carry a
mass, a diameter, a breakup reservoir E_b and a state. Parcels (`kSpray`) live in the same
arrays as the liquid (`kActive`) and take pre-allocated `kFree` slots (`addFreeSlots`; the
free list is rebuilt every step and slots are claimed with an atomic counter). The PBF
constraint is mass weighted. After the PBF iterations come: surface normals and exposed area;
surface tension and impact energy; liquid shedding; parcel gather and update (breakup,
deposits, rejoining); partner choice and pair merging or coalescence; and finally the liquid
takes up the deposits (64-bit fixed-point sums of mass and momentum, like the body
reactions).

## Deformable bodies (`fft_deform`, `fft_deform_fluid`)

No new file format: the deformable labs set their scene up in C++, `fft_deform_fluid` reads
the basin and water from a fluid scene (`scenes/deform_basin.json`, fountain off, drain
plugged). `TetMesh` (rest vertices, positively oriented tets, outward surface triangles;
`TetMesh::sphere(radius, refinement, shells)`), `DeformableBody(mesh, DeformableMaterial)`
(positions `x`, velocities `v`, lumped masses, per-tet plastic strain), and
`DeformableSimulation(body, timestep)` with `groundZ`, `solids` (static boxes), `plates`
(`ContactPlate`: corners a, b, c, contact side along (b−a)×(c−a), prescribed `velocity`),
`rigid` (a `Scene` whose bodies touch the deformable, stepped by RigidBodySolver), optional
`guideRigidBodies` and `addWater(fluidScene, device)`. `useTled(TledSolver::Options)` /
`useCorotational()` choose the FEM solver between steps; with TLED a step is
`substeps` explicit substeps (rigid bodies and plates move with them, the water steps once).
`elasticEnergy()` and `vonMises()` follow the active solver's material model.
`DeformableSolver::step(body, dt, gravity, externalForces, contacts)` and
`TledSolver::step/substep(body, dt, gravity, externalForces, contacts)` are the FEM steps
alone. `TledSolver::Options`: `material` (`HyperelasticMaterial`: model, polynomial C01,
C20, C11, C02, D2, Arruda–Boyce locking stretch, fibre stiffness and direction, isochoric
and volumetric Prony terms {alpha, tau}, at most 2 each; μ and κ come from the body's
E and ν), `element`, `integrator`, `device`, `timestepSafety`. With TLED, `body.v` holds the
central difference's half-step velocity (x_n+1 − x_n)/dt or explicit Newmark's U̇_n; outside
changes to `x` and `v` (the water coupling) carry over. TLED throws for plastic materials
(yield strength > 0). `DeformableContact::massAlongNormal` gives the obstacle's effective
mass for the Heinstein response (infinite for static obstacles and plates). Water: `FluidSolver::
addDeformable(body)` returns its index; `step(dt, gravity, rigidBodies, {&body, ...})` then
expects the deformables in that order and changes their vertex velocities and positions;
`deformableForce(i)` / `deformableVertexForces(i)` give the water's force in the last step.
Body particles of deformables have owner `kDeformable` (-1) in `FluidKernels.hpp`; the host
places them before each step and reads their reactions back (`FluidGpu::step` uploads the
positions and downloads the reactions when deformables exist).

### Four rivers terrain (whole scene)

Optional top-level `"terrain": "four_rivers_v1"` selects the C++ showcase
catchment, in metres, centred at (0,0) with north along +Y. Omit it for the
existing plane/box scenes. The preset defines the bed, initial water levels and
velocities, surface cover and four replenishment inlets. Its PBF water still
uses the scene timestep and the ordinary water material/tuning and basin drain
box. The preset replaces the rectangular water block and single fountain;
`basin.solids` may be empty here. Water collides with the terrain with the same
Coulomb friction as the ground plane (`tuning.ground_friction`); rigid bodies collide
with its collision mesh (`LakeTerrain::surfaceAt`, docs/RIGID_BODY.md 3.1) as with the
ground. Only bodies over water (1 m grid of the preset's water, grown by 3 m) and less than
1 m above its surface are coupled with the water.
The finite pump inventory is replenished only at the lakebed intake.

Optional top-level `"terrain_options": {"waterfall_drop": 10}` (only with this terrain):
the west waterfall's drop in metres (6–20, default 10). The lip, the upper west river, its
head and the ridge around it move with it; the plunge pool, the outlet, the lake and the
other rivers do not, and the rocks keep their places. The setting is global to the process
(`LakeTerrain::setWaterfallDrop`, set before the terrain is first sampled): opening a scene
with another drop needs a new process. A saved `scene.json` repeats it when it is not 10.
`"terrain_options": {"lake_scale": 0.5}` (0.4–1, default 1; may be combined with
`waterfall_drop`) shrinks the central lake horizontally to `80 s × 56 s` m. Its 7 m depth
and the drain pit stay; the four rivers run on to the new shore (same lake and river-head
levels, lower reaches regraded evenly), the freed ring is flat dry ground at about 0.55 m,
and the lake's ring jets move to a `13 s` m circle with speed `11 sqrt(s)` m/s (the centre jet:
`17 sqrt(s)` m/s). Global and
frozen like the drop (`LakeTerrain::setLakeScale`); written to `scene.json` when not 1.
The `water_block` of a terrain scene is not used for seeding (the terrain fills the lake and
rivers), so it need not follow the lake size.
In the scene's `water` section, optional `"lake_jet_scale"` (default 1) multiplies the
nozzle speeds of the lake's centre jet (`17 sqrt(s)` m/s, s = `lake_scale`) and ring jets;
`"lake_jet_ring"` (default 1, 0.5–1.5) scales the ring radius to `13 s ring` m and the ring
speed to `11 sqrt(s ring)` m/s (the arcs still meet at the centre); `"lake_jet_ring_speed"`
(default 1, 0.3–1.5) multiplies the ring jets' speed only, on top of everything else (below 1
the arcs land short of the centre, a low ring around the centre jet). Ring speed in all:
`11 sqrt(s ring) lake_jet_ring_speed lake_jet_scale`. Each is written back only when not 1.
`"spray"` (format as in fluid scenes) turns on the breakup model; parcels then go to `water.bin`
(FFTWATR2) and `blender_import.py` draws them as droplets and mist like `blender_fluid.py`.

A saved showcase run includes `terrain.json`, generated in C++ for Blender.
It stores `width` samples per axis, `cell` in metres, `radius` in metres,
row-major vertex elevations `z` (x fastest, origin at -radius on both axes),
and one `cover` per cell (0 grass, 1 mud, 2 moss, 3 rock). Each cell uses the
southwest-to-northeast diagonal. `rocks` is an array of
`[x, y, z0, a, b, c, yaw, kind]` rows: metres, yaw in radians about +Z,
with horizontal half-axes `a >= b` along/across yaw and vertical half-axis `c`.
`z0` is the original bed at the centre minus `0.3*c`; the crown is `z0+c`.
Kind 0 is waterside (40 rocks), kind 1 hillside (60 boulders). Placement uses a
fixed integer seed. The ellipsoid caps, with rounded buried seams/shoulders,
are already sculpted into `z` and marked rock in `cover`; render models use
these transforms without adding separate physics bodies. Older exports may omit
`rocks`. `lake_scale` repeats the terrain option (1 when absent). `LakeTerrain::rocks()` returns the same rows as typed boulders.
The visible water surface: `fft_surface RUN_DIR` (rendering only, the run's physics is not
touched) reconstructs every frame of `water.bin` with `fft::reconstructSurface` and writes
`surface.bin` beside it (format above, spacing = smoothing radius / 2). `blender_import.py`
then loads one mesh per timeline frame; without `surface.bin` Blender rebuilds the surface
from the liquid samples of `water.bin` on each frame (geometry nodes). Measured on the four-rivers run,
both take about 30 s per frame: Cycles' sync and BVH build of the ~3 M-triangle water mesh
and the sampling dominate, not the reconstruction.

Optional top-level `"towers": true` (only with this terrain) adds the seven tower houses of
`TowerTown` as rigid boxes when the scene is read: ids `tower<t>-b<k>` (bricks, material
`tower_brick`, 1900 kg/m³, μ 0.6 / μ_s 0.8) and `tower<t>-t<k>` (timber, `tower_wood`,
700 kg/m³, μ 0.4 / μ_s 0.6), mass from density × volume, `bond_group` `tower<t>`: with
`bond_strength` > 0 each tower is a mortar-bonded cluster (docs/RIGID_BODY.md 10). About
60 000 bodies; a saved `scene.json` lists them as ordinary bodies (and no `towers` key).
Blender draws bodies of a `tower*` bond group as two meshes (bricks, timber) moved per frame.
In the showcase, fixed rigid box bodies with ids `tree-<k>` are tree trunks: Blender draws
the BlenderKit pine on each instead of the box, standing on the box's base, turned by its
rotation and scaled so that the box height is 45% of the tree's height.

A showcase run whose towers are not physical includes `towers.json` from `TowerTown` (seven tower houses,
five on the southwest meadow, two on the east bank): `towers` (centre `x`, `y`,
base `z`, `yaw` in radians, `sections`, `height` in metres), `bricks` (flat, 7
floats per brick: centre x, y, z, full size x, y, z, yaw about +Z) and `timber`
(flat, 9 floats per piece: centre, full size, XYZ Euler angles applied as
Rz*Ry*Rx). Parts are boxes that rest on each other (0.1 mm overlap), ready to become
rigid bodies; there they are render geometry only (use `"towers": true` for physical ones).

### Village buildings (`"village"`)

Optional top-level `"village"` (any scene, with or without the terrain) adds collapsible
buildings and props of `fft::Village` as rigid boxes when the scene is read, like `"towers"`:

```json
"village": [{"kind": "crow_step_cottage", "variant": 1, "position": [x, y], "yaw_degrees": 20, "parameter": 0}, ...]
```

`kind`: `crow_step_cottage`, `half_timbered_house`, `stone_hut` (each `variant` 0–2: mirrored
door side, chimney or window position, length, roof pitch), `short_tower` (`parameter`: 1 or 2
TowerTown sections, default 1), `market_hall`, `well`, `market_stall`, `foot_bridge`
(`parameter`: span 8–14 m, default 10), `fence` (`parameter`: length, default 8 m, along the
local y axis) and `lamp_post`. Local frame: +x is the front (the door), the building's footprint
is centred on `position`; `yaw_degrees` turns it about +z (default 0). It stands at `"z"` if
given, else on its level pad (`four_rivers_v1`, below) or on `ground_z`. Optional `"fruit": n`
(default 0) puts a fruit on each of the building's first n sills (`Village::Building::sills`;
more than it has is an error): bodies `fruit-<group>-<i>`, kind `fruit`, sphere of radius
0.22 m and mass 40.1 kg like the showcase's `fruit-tower*`, resting on the sill (its centre
2 cm above the 0.2 m sill spot). Every entry is one bond group, `house<k>` (the five building
kinds) or `prop<k>` (the props), k = its index in the list. Body ids are
`<group>-<look>-<n>`: the **look** (`brick`, `plaster`, `timber`, `roof`, `stone`, `slab`,
`lantern`) is the second-to-last `-`-separated field and tells Blender how to draw the box.
Materials (added to `physical_materials`): `village_brick` (1900 kg/m³, μ 0.6 / μ_s 0.8,
e 0.05), `village_wood` (700 kg/m³, μ 0.4 / μ_s 0.6, e 0.1), `village_stone` (2500 kg/m³,
μ 0.6 / μ_s 0.8, e 0.05); mass from density × volume. The footings of the thin props (fence
posts, lamp post, bridge abutments) are `fixed`; their other parts are bonded to them. A saved
`scene.json` lists all of them as ordinary bodies (and no `village` key). With
`bond_strength` > 0 each building is one mortar-bonded cluster (the market hall's two stall
tables stand loose, each its own cluster). `Village::make(kind, variant, parameter)` also
reports the footprint half extents, the height and window-sill / table spots where a
0.2 m fruit rests (`Village::Building::sills`: position, outward direction).
`blender_import.py` draws the village bodies (material `village_*`) of any run, plain or
showcase, as one mesh per look (`lake_render.build_village`), animated like the towers.
Example: `scenes/four_rivers_village.json` (written by `scripts/make_four_rivers_village.py`;
it also has a DEFORMABLE material `super_fruit_flesh` and a soft `super` fruit with
`spawn_time` 38, or 20 seconds after the flies start, see [The village](USER_GUIDE.md#the-village)).
Tests: `tests/test_village.cpp` (every kind and variant).

**Level pads (four_rivers_v1).** Before the terrain is first sampled, every village entry
without `"z"` becomes a level pad of the terrain (`LakeTerrain::setSites`, global and frozen
like `lake_scale`): its footprint rectangle (turned by the yaw) plus a margin (buildings 1 m,
props 0.75 m) is flattened to one height, joined to the ground by a smoothstep apron (buildings
3.5 m, props 1.5 m). The height is the mean of the unpadded dry ground under the rectangle, so a
pad on a slope is half cut, half fill. Pads whose rectangles overlap (a lamp on the square of a
hall) share one height (area-weighted mean). A pad never changes a wet cell, fades out between
1 m and 3.5 m from the water's edge (never touching beds or their 0.9 m banks) and within
12–15 m of the seven tower centres; loading a scene prints a warning for every pad that could
therefore not be made level, and for every `tree-*` body standing on a pad or its apron. A
**foot bridge** gets no pad: each abutment (local x = ±(span/2 + 0.6), 1.2 × 2.6 m) gets a small
"bank" pad (0.3 m margin, 1.5 m apron, fading out only within 0.5–1.5 m of the water), both at
the height of the higher bank top under them, and the bridge stands at that height (girder
undersides 1 m above it). The buildings rest on the collision mesh of the padded terrain.
Without pads the terrain is bit-identical to before. A saved `scene.json` (which lists the
village as bodies) repeats the pads as `terrain_options.pads` (`centre`, `yaw` in radians,
`half_size`, `apron`, `bank`, `group`; exact internal values) so that it loads with the same
terrain; a scene may also give pads there directly.

### Roads (`"roads"`)

Optional top-level `"roads": [{"points": [[x, y], [x, y], ...], "width": 3.5}, ...]`: paved
polylines (at least two points; width in m, default 3.5). A square is a short, wide road
(e.g. two points 6 m apart, width 14). Render-side only (no physics): `lake_render.road_weights`
paves them (0.5 m soft edge, round joints, never on mud/wet cells: a road crossing a river needs
a foot bridge), and the 3D grass thins out next to them. Without a `"roads"` key the render adds
an automatic network joining the meadow towers (x < 0) centre to centre; a scene that gives
`"roads"` gets no automatic network (its roads are the whole road system). On `four_rivers_v1` the boulders keep
2 m clear of every road and level pad (only when there are any: the default scene keeps its 100
boulders unchanged). Saved in `scene.json`. Tests: `tests/test_village_terrain.cpp`.
