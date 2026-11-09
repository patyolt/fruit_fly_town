# Fruit Fly Town

Semester project, Group R. Linux/WSL C++ physics with Blender scene authoring and
Cycles GPU rendering. Based on the PBS26 framework's Eigen/Polyscope/ImGui workflow.

## Start on this computer

Project: `~/fruit-fly-town` in Ubuntu WSL (not a Windows-mounted build).

```bash
cd ~/eth/fruit-fly-town
~/.local/bin/fruit-fly-town
```

In Blender: press **N** in the 3D viewport and choose **Fruit Fly Town**.
The launcher selects the working X11/OpenGL backend under WSL; see `docs/LOCAL_SETUP.md`.
The saved `scenes/contact_lab.blend` is a working example with cached motion.
Use normal Blender tools for geometry, placement, cameras, lights and visual materials.
Use the **Physics** tab for C++ body settings and the **Material** tab for physical
parameters. Simulation duration and FPS come from the timeline and Output properties.
Set initial poses at **frame 1**. Simulated objects must be unparented, use box/sphere
colliders, and must not also have Blender's rigid-body solver enabled.

Buttons: **Build C++ engines**, **Export C++ scene**, **Simulate in C++ and load result**,
**Load simulated animation**, **Open Polyscope debug viewer**, **Configure RTX / Cycles**.
Build/simulate jobs run in the background; their log is `runs/blender/task.log`.
Re-simulation replaces transform keyframes on explicitly opted-in objects; unrelated
animation is preserved. Save a copy before hand-editing imported simulation channels.
Scene timing uses metres, kilograms, seconds, Z up, and quaternions in w,x,y,z order.

## Scope: environment + validated baseline, not the completed semester project

Working now: gravity, rotation integration, ground contacts, sphere/sphere normal
impulses, bounded-thrust fruit-seeking flies, proximity-triggered fruit shrinking,
scene/cache interchange, C ABI, debug viewer and Blender import/render.
Not implemented: robust box-box/sphere-box contact, persistent contact manifolds,
stable plank stacks, full frictional sequential impulses, PBF, deformable bodies,
two-way fluid coupling, cohesion or learned control. Fluid/deformable modes fail
explicitly. The 30-plank blockout is scene scaffolding, not a validated collapse demo.
See `docs/STATUS.md` and `docs/PROJECT_PLAN.md` before assigning work.

## C++ development and testing

```bash
bash scripts/build.sh                 # build viewer, CLI, C ABI and tests
build/dev/fft_debug scenes/contact_lab.json
build/dev/fft_sim scenes/contact_lab.json runs/animation.json all
build/dev/fft_c_example rigid scenes/contact_lab.json runs/from-c.json
python3 scripts/smoke_c_api.py
bash scripts/build.sh sanitize        # headless ASan/UBSan tests
```

Open this folder in **VS Code connected to WSL**. F5 runs the Polyscope lab;
the second launch configuration debugs the headless simulation. Ctrl+Shift+B builds
and tests. These are plain process tasks, without the earlier CMake task-provider issue.
Every solver/material has its own `.hpp` and `.cpp`. `include/fft/c_api.h` is callable
from a C program; no C++ class ABI crosses that boundary. Choose `rigid`, `fly`, `fruit`
or `all`; unfinished `fluid`/`deformable` modules return descriptive errors.

## New teammate

Clone/copy the complete repository including `third_party/`, then on Ubuntu 26.04/WSL:

```bash
bash scripts/bootstrap_wsl.sh
~/.local/bin/blender -b --python scripts/enable_addon.py
```

Blender 5.2.3 LTS is downloaded from blender.org with a pinned SHA-256. The development
add-on is linked into the user's Blender scripts directory; changes appear after a
Blender restart or add-on reload. `scripts/install_addon.py` does not overwrite unrelated
add-on folders. The add-on link points at the checkout, so keep that checkout in place.

## Docker

```bash
docker compose run --rm dev
# Optional GPU renderer (NVIDIA runtime required):
docker compose --profile render run --rm render
```

The portable dev container has the same toolchain and headless tests. Blender GUI and
the debug viewer use native WSLg on this computer. GPU rendering uses Cycles: OptiX is
preferred, CUDA is the explicit fallback when WSL cannot initialize OptiX; no silent
CPU fallback. See `runs/blender/validation.json` for the locally verified backend.

## Repository map

`src/solvers/` physics; `src/materials/` constitutive parameters; `src/agents/` fly
control; `src/interactions/` bites/coupling; `src/model/` orchestration;
`src/io/` versioned interchange; `blender_addon/` authoring and visualization;
`tests/` independent regression suites; `docs/` interfaces, scope and workstreams.

No physics time integration is performed in Blender Python. Blender Python serializes
geometry/settings, invokes the C++ executable and imports its results.
