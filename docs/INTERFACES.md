# Interfaces

`fft_app` (C++) authors the initial state and runs the simulation. Polyscope shows it
live (debug), or Blender (`scripts/blender_import.py`) renders the recorded animation.

## Scene JSON

`schema_version: 1`; `settings`: fps, frames (frame 1 = initial state), max timestep,
gravity, ground_z, solver_iterations, enable_fly, enable_biting, fly_force, bite_rate,
bite_distance. `physical_materials`: name → `{type: RIGID|FLUID|DEFORMABLE, ...}`
(RIGID: density, friction, restitution; FLUID: density, viscosity, smoothing_radius,
iterations; DEFORMABLE: density, stiffness, damping). `bodies`: unique id, optional
material, kind (rigid/fruit/fly), shape (box/sphere), position, rotation, size (full
box dimensions), radius, mass, fixed, friction, restitution, velocity, angular_velocity.
A RIGID material overrides the body's friction/restitution. Missing fields take the C++
defaults.

Right-handed, Z up. Units m, kg, s. Quaternions w,x,y,z. Invalid values and unknown
material references are rejected by `Scene::validate()`.

## Animation JSON

`schema_version`, `fps`, `timestep`, `module`, `frames`. Each frame has `frame`, `time`
(the simulated time it shows) and `bodies` with id, position, rotation, radius and mass.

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
`fluid`, `deformable`). Rigid motion always runs; fly/fruit add their engine on top.
Unimplemented engines (fluid, deformable) throw, also when a body uses such a material.
Physics must not depend on Polyscope or Blender.

## Fluid scene (`fft_fluid`)

A separate JSON file, e.g. `scenes/fountain.json`: `settings` (fps, timestep, gravity,
ground_z), `material` (density = rest density, viscosity = XSPH factor, smoothing_radius =
kernel radius h, iterations), `basin` (path to the basin model, relative to the scene file),
`water_block` (min/max of the water filled at the start) and `fountain` (enabled, nozzle,
direction, speed, radius). The fountain only releases water that has left through the
drain, so the number of particles never changes.

Optional:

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

## Fluid–rigid coupling

`FluidSolver::addBody(const Body&)` (spheres) samples the body with two shells of body
particles, half and one and a half spacings inside its surface; each has a volume weight
(water mass × its share of the shell area / spacing²). A coupled step is
`RigidBodySolver::step(scene, dt)` (unchanged: gravity, integration, ground, sphere pairs)
followed by `FluidSolver::step(dt, gravity, scene.bodies)`, which takes the bodies' predicted
pose, lets the water and the bodies correct each other in every PBF iteration and writes the
position, rotation and velocity changes back into the `Body` objects. Fixed bodies
(`Body::fixed`, also kinematic ones) never move. `bodyForce(i)` / `bodyTorque(i)` give the
water's force (N) and torque (N m) on body i during the last step. `step(Scene&, dt)`, used
by `fft_app`, still throws.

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
