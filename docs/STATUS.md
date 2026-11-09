# Implementation status

This repository is a project environment and starter implementation, not a finished
rigid-body or fluid engine. Public cache output includes capability flags.

| Module | Baseline | Required next work |
|---|---|---|
| RigidBodySolver | Gravity, quaternion integration, single-contact ground response; sphere normal impulses | SAT box/box and sphere/box; manifold generation; warm starting; angular friction; stable stacking; sleeping |
| FlyController | Bounded force, gravity compensation, seek/forward-cruise fallback | Obstacle avoidance, multiple agents, controller tuning |
| FruitInteraction | One bite rate per fruit, radius floor, constant-density mass and inertia update | Contact-event/cooldown policies, spawn/despawn, bite diagnostics |
| FluidSolver | Explicit not-implemented error; parameter class | PBF particles, spatial hash, density constraints, basin boundaries, viscosity |
| DeformableSolver | Explicit not-implemented error; parameter class | Mass-spring or Projective Dynamics, connectivity and deformation caches |
| Blender bridge | Box/sphere export, IDs, frame cache import, transform baking, RTX backend selection | Particle/deforming-mesh interchange and richer diagnostics |

Ground is an infinite horizontal plane controlled in Blender, not arbitrary static
geometry. Box ground response uses a single lowest corner and is not a stable stacking
solver. Sphere-pair friction is not implemented. Do not use the town blockout as evidence
of building-collapse correctness. Physical material density is currently metadata;
body mass is explicit. The rigid inertia tensor is recomputed from current shape/mass.
