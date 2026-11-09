# Fruit Fly Town: scope and work distribution

Based on the supplied Group R plan (26 October 2026). The minimum goal is 30–100
box-shaped planks, spherical fruit, one bounded-thrust fly, sequential impulses with
friction/restitution, and contact-triggered bites. The 24 November milestone should
demonstrate this integrated minimum. Final presentation: 15 December.

## Suggested parallel workstreams

1. **Rigid contacts**: `src/solvers/RigidBodySolver.cpp`, collision helper files and
   `tests/test_rigid.cpp`. Start with box-ground and sphere-box, then SAT box-box,
   persistent manifolds, warm starting and friction. Validate a resting stack before
   building the town. This is the critical path.
2. **Scene, flies and fruit**: `src/agents/`, `src/interactions/`, `apps/fruit_fly_town.cpp` and
   fly/fruit tests. Use the frozen body interface; develop steering/biting independently
   of box contact work. Author the town, trees and fruit spawners in `fft_app` / scene JSON.
3. **Optional fluid** after the minimum is stable: `src/solvers/FluidSolver.cpp`,
   `src/materials/FluidMaterial.cpp`, particle state/tests and a particle-cache bridge. Start
   with a fixed basin. Two-way rigid coupling is a separate bonus.

Desired scene: 2–3 buildings, trees/spawners, 3–5 flies, 100–300 planks, fountain with
Position Based Fluids against fixed geometry. Bonus: deformable fruit, two-way fluid
coupling, breakable cohesion and a learned controller. Keep the baseline controller
available for comparison even if learning is added.

## Integration rules

- Add collision helpers as separate files rather than growing SceneIO or the editor.
- Keep physics in C++. Blender is only a renderer; visual-only touches belong in `scripts/blender_import.py`.
- Agree on additions to `docs/INTERFACES.md` before changing the shared scene/cache schema.
- Give each feature deterministic test scenes and diagnostics; do not validate by video alone.
- Preserve the same initial conditions when comparing solver variants.
- Use small feature branches and review changes to shared model/schema files together.

References to implement: Catto (2006), Sequential Impulses; Reynolds (1999), Steering
Behaviors; Macklin & Müller (2013), Position Based Fluids. Catto's cited 2D demo is a
method reference, not a complete 3D collision implementation.
