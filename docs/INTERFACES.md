# Interfaces

`fft_app` (C++) authors the initial state and runs the simulation. Polyscope shows it
live (debug), or Blender (`scripts/blender_import.py`) renders the recorded animation.

## Scene JSON

`schema_version: 1`; `settings`: fps, frames (frame 1 = initial state), max timestep,
gravity, ground_z, solver_iterations, ground_material, sleeping (bool, default false), bond_strength
(N per mortar bond, default 0 = no bonds; docs/RIGID_BODY.md 10), rigid_substeps (1–16, default 1:
rigid-body steps of timestep / rigid_substeps per step, for stiff brick piles under a water
timestep), enable_fly,
fly_vision_range, fly_clear_range, fly_vision_noise (see docs/FLIES.md), enable_biting, drifter_thrust, drifter_damping (PID damping ratio, lower = more drift),
thruster_min_thrust, thruster_max_thrust (thrust as multiples of a
fly's weight), thruster_flap_interval (s), bite_rate,
bite_distance, fruit_mesh_refinement (0–3, default 1) and fruit_mesh_layers (1–6, default 3)
(the tet mesh of soft fruit), water_on_gpu (default true). `water` (optional): the scene's
water, in the fluid-scene format below, inline or as the path of a fluid scene file relative to
the scene file; its fps, timestep, gravity and ground_z are replaced by the scene's. Written
inline (with the basin inline: `"basin": {"solids": [...], "drain": {...}}`).
`physical_materials`: name → `{type: RIGID|FLUID|DEFORMABLE, ...}`
(RIGID: density, friction, static_friction, restitution, rolling_resistance; FLUID: density, viscosity, smoothing_radius,
iterations; not allowed as a body's material (the water is the `water` section); DEFORMABLE: density, youngs_modulus (Pa; the old name `stiffness` is still
read), poisson_ratio, damping (β, s), mass_damping (α, 1/s), yield_strength (Pa, 0 =
elastic), hardening (Pa), friction; only for bodies of kind fruit and shape sphere: they are soft
fruit, FEM meshes, see README). `bodies`: unique id, optional bond_group (boxes of one group that share a
face are bonded with mortar when bond_strength > 0), optional
material, kind (rigid/fruit/fly), shape (box/sphere), position, rotation, size (full
box dimensions), radius, mass, fixed, friction, static_friction, restitution,
rolling_resistance (default 0 = off; spheres only), fly_type (flies: thruster | drifter, default
thruster), velocity,
angular_velocity. `friction` is the kinetic (sliding) Coulomb coefficient, `static_friction`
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
fruit: its stand-in, the centre of mass and the bitten radius; radius 0 once eaten). With soft
fruit, `soft`: per fruit `id` and `vertices` (x, y, z of every mesh vertex, flat; the mesh is
`TetMesh::sphere(radius, fruit_mesh_refinement, fruit_mesh_layers)` of the scene). The basin's
boxes (runtime bodies of kind `basin`) are not in the frames. A scene with more than 2000 bodies
(the showcase towers) gives a **sparse** animation, `"sparse": true`: frame 1 lists every body,
later frames only the bodies whose entry changed since they were last listed (a reader keeps
each body's last state): a new radius or mass, or a position or rotation component that differs
by more than 1e-3 (1 mm; so bodies creeping in a resting pile are not listed every frame).
`fft_sim` writes the animation frame by frame while it simulates (`simulateRun`); the file is
the same as one written whole.

## Water of a run (`water.bin`)

Beside `animation.json` when the scene has water (`fft::WaterFrames`): 8 bytes `FFTWATR1`, then
per output frame: uint32 n, n × 3 float32 positions, n uint8 speeds (0–8 m/s, step 8/255), n int8
density errors ρ/ρ₀ − 1 (−0.127…0.127, step 0.001). Only particles in the pool and the jet
(not those waiting in the drain); particle order may change between frames.

## Time stepping

Every physics step is exactly `timestep` long; output frames never shorten or change it.
Frame k (1-based) belongs to time `(k - 1) / fps` and shows the state after
`round(time / timestep)` whole steps (`Simulation::advanceTo`), so its recorded `time` may
differ from the frame time by up to half a step. When `timestep > 1/fps`, consecutive
frames can show the same step.

## Runs

`saveRun()` writes each run to a new folder `runs/<YYYY-MM-DD_HH-MM-SS>/` (suffix `_2`,
`_3`, … within the same second) holding `scene.json` (the input) and `animation.json`
(the outcome); `writeRun()` writes the same two files into a given folder. Files are
flushed to disk with `fsync` so a WSL shutdown right after saving cannot leave them empty.
In `fft_app` runs are saved only by **Save run** or with **Auto-save runs** ticked; the
Blender button otherwise writes to `runs/latest/`. `fft_sim` always saves. Only **Save
scene** writes the scene file itself.

## Modules

Each engine is a class with `step(Scene&, double dt)` in its own header/source pair;
`Simulation(scene, module)` runs `all` or a single module (`rigid`, `fly`, `fruit`,
`fluid`, `deformable`). Rigid motion always runs; fly/fruit/fluid/deformable add their engine
on top (`SoftFruits`, `SceneWater`; step order in `Simulation.hpp`). The standalone labs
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
  each surface-triangle side, default 1; 1.5 for h ≤ 0.07 m, see README), `cohesion` (factor on
  the density constraint's pull on thin water, default 1), `cohesion_exponent` (p, default 3:
  the pull is also scaled by min(1, (dt/dt_ref)^p); 0 = plain PBF) and
  `cohesion_reference_timestep` (dt_ref, default 1/240 s), see README "Sticky water and cohesion"; defaults are `FluidSolver::Tuning` (found for h = 0.1 m). Finer resolutions need a larger epsilon
  (about 1500 × (0.1 m / h)², see `scenes/fountain_ball_h07.json`, `_h05.json`).
- `settings.remove_water_beyond`: metres; water farther than this sideways outside the
  basin's outline (x-y extent of its solids) leaves the simulation like drained water (a
  running fountain pumps it back). Default -1: off.
- `drain`: `"open"` (default) or `"plugged"`. Plugged adds the basin's `drain_plug` box as a
  solid, so the pool keeps its water while the fountain is off (the fountain then has no
  water to pump).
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
`scripts/blender_fluid.py -- RUN_DIR [--render OUTDIR] [--frames A B]` builds the Blender
scene; `scripts/blender_import.py` stays the importer for `fft_app` runs.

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
`rocks`. `LakeTerrain::rocks()` returns the same rows as typed boulders.
The visible water surface: `fft_surface RUN_DIR` (rendering only, the run's physics is not
touched) reconstructs every frame of `water.bin` with `fft::reconstructSurface` and writes
`surface.bin` beside it (format above, spacing = smoothing radius / 2). `blender_import.py`
then loads one mesh per timeline frame; without `surface.bin` Blender rebuilds the surface
from the `FFTWATR1` samples on each frame (geometry nodes). Measured on the four-rivers run,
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
