# Fruit Fly Town

Semester project, Group R. Linux/WSL C++ physics, based on the PBS26 framework's
Eigen/Polyscope/ImGui workflow. Pipeline: the scene is set up in C++ (`fft_app`) →
C++ engines compute the motion → render with Polyscope (debug) or Blender Cycles (RTX).

## Start

```bash
cd ~/eth/fruit-fly-town
bash scripts/build.sh                 # build + tests
build/dev/fft_app                     # opens scenes/contact_lab.json
```

`~/.local/bin/fruit-fly-town` and the desktop entry also start `fft_app`.

In the **fft_app** window:

- **Settings**: frames, FPS, timestep, gravity, ground, fly/bite parameters.
- **Materials**: add solid, fluid or deformable materials and edit their parameters.
- **Bodies**: add box/sphere/fruit/fly; edit material, pose, size, mass, velocities; delete.
- **Save scene / Reload** write or re-read the scene JSON. Nothing else changes that file.
- **Renderer**
  - **Module** (debug): run `all` engines or just `rigid`, `fly`, `fruit`, `fluid`,
    `deformable` to check one physics engine at a time.
  - *Polyscope (debug)*: **Play** / **Step** / **Reset** the simulation live in the same
    window. Playback runs at the scene's FPS in real time (see below).
  - *Blender (RTX)*: **Simulate and open in Blender** simulates the whole scene and opens
    Blender with the result as keyframes (`scripts/blender_import.py`, Cycles on the
    NVIDIA GPU). Blender: `$BLENDER_BIN`, else `~/.local/bin/blender`.
- **Runs**
  - **Save run** saves the latest simulation (what you played in Polyscope, or the last
    Blender simulation) as a new run folder. Nothing is saved unless you press it,
    unless **Auto-save runs** is ticked: then every finished run is saved automatically.
  - **Run** list + **Open run in Blender** opens any saved run in Blender without
    simulating again.
  - **Blender: render PNG frames in the background** renders frames into the run's
    `render/` folder instead of opening a Blender window.

### Is Polyscope real time?

Yes. Playback shows the scene's frames at its FPS in wall-clock time (a 30 fps scene
shows 30 frames per second, whatever the screen refresh rate). If simulating a frame
takes longer than 1/FPS, the panel says *Slower than real time* and playback continues
in slow motion: every frame is still simulated and shown, nothing is skipped, and the
physics result is the same because the simulation always uses fixed timesteps.

## Saved runs

Each saved run gets its own folder; earlier runs are never overwritten:

```
runs/2026-11-09_20-53-26/
  scene.json       exact starting scene used (open it with fft_app to rerun)
  animation.json   the outcome: every frame's poses, radii and masses
  render/          PNG frames (Blender background render only)
  blender.log      Blender output (after opening the run in Blender)
```

Without auto-save, **Simulate and open in Blender** writes to `runs/latest/`, which the
next Blender simulation overwrites; press **Save run** to keep it. `fft_sim` always saves
a run. `runs/` is local and ignored by git; copy a run elsewhere to share it.

To open a saved run in Blender from a terminal instead:

```bash
WAYLAND_DISPLAY= ~/.local/bin/blender --factory-startup --gpu-backend opengl \
  --python scripts/blender_import.py -- runs/<run>/scene.json runs/<run>/animation.json
```

Units: metres, kilograms, seconds, Z up, quaternions w,x,y,z. Rotations are edited as
XYZ Euler angles in degrees.

## Scope

Working: gravity, rotation integration, ground contacts, sphere/sphere normal impulses,
bounded-thrust fruit-seeking flies, proximity-triggered fruit shrinking, materials,
scene/animation JSON. Not implemented: box-box/sphere-box contact, manifolds,
stacking, friction impulses, fluids (PBF), deformables. The fluid/deformable engines
fail with an explicit error instead of faking results.
See `docs/STATUS.md` and `docs/PROJECT_PLAN.md`.

## Command line

```bash
build/dev/fft_sim scenes/contact_lab.json [module]   # headless; saves a new run folder
bash scripts/build.sh sanitize        # ASan/UBSan tests
```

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
simulation loop; `src/io/` JSON; `apps/` executables (`fruit_fly_town.cpp` = editor,
`simulate.cpp` = headless `fft_sim`); `scripts/blender_import.py` Blender renderer;
`tests/` one regression suite per module; `docs/` interfaces and plan.
