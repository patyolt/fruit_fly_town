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

`schema_version`, `fps`, `module`, `frames`. Each frame has `frame` and `bodies` with
id, position, rotation, radius and mass. C++ substeps exactly to every frame boundary.

## Modules and C API

Each engine is a class with `step(Scene&, double dt)` in its own header/source pair;
`Simulation(scene, module)` runs `all` or a single module (`rigid`, `fly`, `fruit`,
`fluid`, `deformable`). Rigid motion always runs; fly/fruit add their engine on top.
Unimplemented engines (fluid, deformable) throw, also when a body uses such a material.

`int fft_run_module(module, scene_path, animation_path, error, capacity)` in
`include/fft/c_api.h` returns 0 on success; on failure it writes a bounded, terminated
message. No C++ types or exceptions cross the boundary. Physics must not depend on
Polyscope or Blender.
