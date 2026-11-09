# Interface contract v1

Blender authors the initial state; C++ owns numerical state evolution; Blender consumes
recorded output. All paths passed to executables are explicit. Cached animation can
be replayed/scrubbed without running the solver.

## Scene JSON

`schema_version: 1`; `settings`: integer fps, frames (including initial frame 1),
maximum timestep, gravity, ground_z, solver_iterations, feature switches and fly/bite
parameters. `bodies`: stable string id, name, kind (rigid/fruit/fly), shape (box/sphere),
position, rotation, size (full box dimensions), radius, mass, fixed, friction,
restitution, initial linear/angular velocities. Each body may reference a `material` ID. The C++ Scene stores typed material classes
in a variant registry, validates them and rejects unknown references.
`physical_materials` holds Blender
material parameter records for future constitutive models.

World axes: right-handed, Z up. Units: m, kg, s. Quaternion order: w,x,y,z. C++ normalizes
valid input quaternions. Zero/NaN values, duplicate IDs and invalid timing are rejected.
Visual detail may exceed collider detail. Boxes use their local mesh bounds and scale;
spheres must have uniform dimensions. No parenting or double simulation with Blender
rigid bodies in v1. Blender object origins must coincide with collider centres.

## Animation JSON

`schema_version`, `fps`, `module`, `capabilities`, `frames`. Each frame has an integer
`frame` and `bodies` with id, world position, quaternion, radius and mass. The initial
state is frame 1. C++ substeps exactly to every output frame boundary. Output writes
to a temporary file and then renames, so failed runs do not replace a valid cache.
Blender validates IDs and finite values before replacing FFT transform channels,
then uses linear keyframe interpolation. Mass evolution remains in the cache.

## Module and C contracts

Solvers operate on shared Scene state with `step(Scene&, double dt)`. New solver state
must not depend on Polyscope or bpy. `Simulation::advance` controls fixed substeps.
Each class has its own header/source pair. Material classes have separate parameter
validation; constitutive laws belong in C++ solver modules, not Blender properties.

`fft_run_module(module, scene_path, cache_path, error_buffer, capacity)` returns 0 on
success. The error buffer is always bounded and terminated. Callers own the buffer;
no C++ objects or exceptions cross the ABI. Module-specific runs keep rigid motion
available as the environment for fly/fruit tests. A null argument or unfinished
fluid/deformable module returns a nonzero error.
