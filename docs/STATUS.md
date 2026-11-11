# Implementation status

Starter implementation, not a finished rigid-body or fluid engine.

| Module | Baseline | Required next work |
|---|---|---|
| RigidBodySolver | Gravity, quaternion integration, single-contact ground response; sphere normal impulses | SAT box/box and sphere/box; manifold generation; warm starting; angular friction; stable stacking; sleeping |
| FlyController | Bounded force, gravity compensation, seek/forward-cruise fallback | Obstacle avoidance, multiple agents, controller tuning |
| FruitInteraction | One bite rate per fruit, radius floor, constant-density mass and inertia update | Contact-event/cooldown policies, spawn/despawn, bite diagnostics |
| FluidSolver / FluidMaterial / FluidGpu | PBF in the standalone `fft_fluid` app, Jacobi phases on the GPU (CUDA, 1.5 ms/step for 6144 particles) or CPU (OpenMP): sorted spatial grid, reused neighbour lists, density constraint with lambdas, artificial pressure, wall particles + geometric non-penetration against solid boxes, XSPH viscosity, drain + fountain pump with a constant particle count (or a plugged drain). Settling pool within ~3% of rest density; GPU and CPU agree. Two-way coupling with rigid spheres in `fft_fluid`: body particles (two moving shells) in the density, water–body reaction (density constraint and collisions) given back to the body every iteration with fixed-point atomic sums, body–basin contact through the body particles; RigidBodySolver unchanged. Measured: buoyancy on a held sphere within 1% of ρgV, momentum conserved to <0.01%, floating heights within 1 cm of Archimedes, 1.6 ms/step on the GPU with 4 spheres. `step(Scene&, dt)` still throws | Coupling with boxes and with the `fft_app` scene, water–body and body–basin friction, a real splash crown (finer resolution, less damping), fluid output for Blender, vorticity confinement, surface tension, non-box basins |
| DeformableSolver / DeformableMaterial | Material parameters; solver throws "not implemented" | Mass-spring or Projective Dynamics, connectivity, deformation output |
| Renderers | Polyscope live playback in `fft_app`; Blender import of the frame cache with Cycles GPU | Particle/deforming-mesh rendering |

Ground is an infinite horizontal plane at `ground_z`. Box ground response uses a single
lowest corner and is not a stable stacking solver. Sphere-pair friction is not
implemented. The rigid inertia tensor is recomputed from current shape/mass. Material
density is metadata for now; body mass is explicit.
