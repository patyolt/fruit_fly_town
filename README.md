# Fruit Fly Town

Semester project, Group R. Linux/WSL C++ physics, based on the PBS26 framework's
Eigen/Polyscope/ImGui workflow. Pipeline: the scene is set up in C++ (`fft_app`) →
C++ engines compute the motion → render with Polyscope (debug) or Blender Cycles (RTX).

## Start

```bash
cd ~/eth/fruit-fly-town
bash scripts/build.sh                 # build + tests
build/dev/fft_app                     # opens scenes/contact_lab.json
build/dev/fft_app scenes/town_blockout.json
```

`~/.local/bin/fruit-fly-town` and the desktop entry also start `fft_app`.

In the **fft_app** window:

- **Settings**: frames, FPS, timestep, gravity, ground, fly/bite parameters.
- **Materials**: add solid, fluid or deformable materials and edit their parameters.
- **Bodies**: add box/sphere/fruit/fly; edit material, pose, size, mass, velocities; delete.
- **Save / Reload** write or re-read the scene JSON.
- **Module** (debug): run `all` engines or just `rigid`, `fly`, `fruit`, `fluid`,
  `deformable` to check one physics engine at a time.
- **Renderer**
  - *Polyscope (debug)*: Play / Step / Reset the simulation live in the same window.
  - *Blender (RTX)*: saves the scene, simulates to `runs/animation.json` and opens
    Blender with the result as keyframes (`scripts/blender_import.py`, Cycles on the
    NVIDIA GPU). Tick *Render in background* to render PNG frames to `runs/render/`
    without a window. Log: `runs/blender.log`. Blender: `$BLENDER_BIN`, else `~/.local/bin/blender`.

Units: metres, kilograms, seconds, Z up, quaternions w,x,y,z. Rotations are edited as
XYZ Euler angles in degrees.

## Scope

Working: gravity, rotation integration, ground contacts, sphere/sphere normal impulses,
bounded-thrust fruit-seeking flies, proximity-triggered fruit shrinking, materials,
scene/animation JSON, C API. Not implemented: box-box/sphere-box contact, manifolds,
stacking, friction impulses, fluids (PBF), deformables. The fluid/deformable engines
fail with an explicit error instead of faking results. `town_blockout.json` (30 planks)
is scene scaffolding until box contacts exist. See `docs/STATUS.md` and `docs/PROJECT_PLAN.md`.

## Command line and C

```bash
build/dev/fft_sim scenes/contact_lab.json runs/animation.json [module]   # headless
build/dev/fft_c_example rigid scenes/contact_lab.json runs/rigid.json    # from plain C
bash scripts/build.sh sanitize        # ASan/UBSan tests
```

Every engine is callable from C through `include/fft/c_api.h`
(`fft_run_module(module, scene, animation, error, capacity)`, library
`build/dev/libfruit_fly_town.so`).

VS Code (connected to WSL): F5 runs `fft_app`, Ctrl+Shift+B builds and tests.

## New teammate

```bash
bash scripts/bootstrap_wsl.sh         # apt packages, Blender 5.2.3, build
```

Docker (same toolchain, headless build/tests): `docker compose run --rm dev`.

## Repository map

One class per `.hpp/.cpp` pair so people can work in parallel:
`src/solvers/` RigidBody/Fluid/Deformable solvers; `src/materials/` Rigid/Fluid/Deformable
materials; `src/agents/` fly control; `src/interactions/` bites; `src/model/` scene and
simulation loop; `src/io/` JSON; `src/c_api.cpp` C API; `apps/` executables
(`fruit_fly_town.cpp` = editor); `scripts/blender_import.py` Blender renderer;
`tests/` one regression suite per module; `docs/` interfaces and plan.
