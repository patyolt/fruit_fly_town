# Fruit Fly Town

Semester project, Group R. Linux/WSL C++ physics, based on the PBS26 framework's
Eigen/Polyscope/ImGui workflow. Pipeline: the scene is set up in C++ (`fft_app`) →
C++ engines compute the motion → render with Polyscope (debug) or Blender Cycles (RTX).

All commands below are run in WSL from the project folder:

```bash
cd ~/eth/fruit-fly-town
```

## How to run: overview

| I want to… | Run |
|---|---|
| Build everything and run the tests | `bash scripts/build.sh` |
| Edit a scene and watch it live (Polyscope) | `build/dev/fft_app` → Renderer **Polyscope** → **Play** |
| Edit a scene and render it in Blender | `build/dev/fft_app` → Renderer **Blender** → **Simulate and open in Blender** |
| Open an earlier run in Blender | `build/dev/fft_app` → **Run** list → **Open run in Blender** |
| Simulate without any window | `build/dev/fft_sim scenes/contact_lab.json [module]` |
| Run the water fountain (PBF fluid) | `build/dev/fft_fluid` → **Play** |
| Test one physics engine on its own | pick a **Module** in `fft_app`, or pass it to `fft_sim` |
| Debug the code step by step | VS Code: **Run and Debug** → pick a configuration → F5 |

## 1. Build

```bash
bash scripts/build.sh              # dev preset: fft_app, fft_sim and tests, then runs the tests
bash scripts/build.sh headless     # no editor (no Polyscope/GLFW needed): fft_sim and tests
bash scripts/build.sh sanitize     # headless build with AddressSanitizer/UBSan, then the tests
ctest --preset dev                 # only rerun the tests of the last dev build
```

Rebuild after every code change. Programs end up in `build/<preset>/`.

## 2. The editor: `fft_app`

Start it in any of these ways:

```bash
build/dev/fft_app                                    # opens scenes/contact_lab.json
build/dev/fft_app path/to/other_scene.json           # opens another scene
build/dev/fft_app runs/<run>/scene.json              # reopens the exact start of a saved run
fruit-fly-town                                       # same as build/dev/fft_app (in ~/.local/bin)
```

It also starts from the **Fruit Fly Town** desktop entry, and from VS Code with F5
(configuration **Fruit Fly Town: editor**).

The panel, top to bottom:

- **Save scene / Reload** write or re-read the scene JSON. Nothing else changes that file.
- **Settings**: frames, FPS, timestep, gravity, ground, fly/bite parameters.
- **Materials**: add solid, fluid or deformable materials and edit their parameters.
- **Bodies**: add box/sphere/fruit/fly; edit material, pose, size, mass, velocities; delete.
- **Renderer**: choose *Polyscope (debug)* or *Blender (RTX)* and the **Module** (below).
- **Runs**: Auto-save, Save run, the list of saved runs and Open run in Blender.

### Time: frames, fps and timestep

- **`timestep`** is the physics step. Every step has exactly this length, always; the
  visualization never shortens or changes it.
- **`fps`** and **`frames`** only decide which moments are shown: frame k belongs to time
  (k − 1) / fps and shows the simulation state at the **nearest whole step**
  (round(time / timestep) steps). A frame can therefore be up to half a step early or
  late, and if `timestep` is longer than 1/fps some frames repeat the same step.
- Simulated duration = (frames − 1) / fps. Physics steps ≈ duration / timestep.
- Each saved frame records the time it actually shows (`time` in `animation.json`), and
  the Polyscope panel shows the current step number and simulated time.

For frames that land exactly on steps, pick a timestep that divides 1/fps (for 30 fps:
1/60, 1/120, 1/240).

### Polyscope mode (fast debug view)

Renderer **Polyscope (debug)**, then **Play** / **Pause**, **Step** (one frame) or
**Reset** (back to the start state). The simulation runs live in the same window.

Playback is real time: a 30 fps scene shows 30 frames per second, whatever the screen
refresh rate. If simulating a frame takes longer than 1/FPS, the panel says *Slower than
real time* and playback continues in slow motion: every frame is still simulated and
shown, nothing is skipped, and the physics result is the same because the simulation
always uses the same fixed timestep.

### Blender mode (RTX render)

Renderer **Blender (RTX)**, then **Simulate and open in Blender**. The whole scene is
simulated in C++ and Blender opens with the result as keyframes
(`scripts/blender_import.py`, Cycles on the NVIDIA GPU via CUDA, EEVEE if no GPU).
Tick **Blender: render PNG frames in the background** to get PNG frames in the run's
`render/` folder instead of a Blender window. Blender is `$BLENDER_BIN`, else
`~/.local/bin/blender`.

### Module: one physics engine at a time

Works in both modes and in `fft_sim`:

| Module | What runs |
|---|---|
| `all` | everything (normal use) |
| `rigid` | only rigid bodies: gravity, ground, sphere collisions |
| `fly` | rigid + fly steering |
| `fruit` | rigid + fruit biting |
| `fluid` | stops: the fluid is not coupled to rigid bodies yet; run it in `fft_fluid` |
| `deformable` | stops with "not implemented yet" |

### Saving runs

- **Save run (N frames)** saves the latest simulation (what you played in Polyscope, or
  the last Blender simulation) as a new run folder.
- **Auto-save runs** (off by default) saves every finished run automatically.
- Without either, nothing is saved. Blender needs files, so **Simulate and open in
  Blender** then writes to `runs/latest/`, which the next Blender simulation overwrites.
- **Run** list + **Open run in Blender** reopens any saved run (newest first) without
  simulating again.

## 3. The terminal app: `fft_sim`

Simulates a scene without any window and always saves the result as a new run folder.

```bash
build/dev/fft_sim scenes/contact_lab.json            # all engines
build/dev/fft_sim scenes/contact_lab.json rigid      # one module (see the table above)
build/dev/fft_sim runs/<run>/scene.json              # rerun a saved run's start state
build/headless/fft_sim scenes/contact_lab.json       # same, from the headless build
```

It prints the folder it saved, e.g. `Saved run to …/runs/2026-11-09_21-40-12`.

## 4. The fluid lab: `fft_fluid`

A separate app for the water: Position Based Fluids (Macklin & Müller 2013) in a basin
with a fountain, shown live in Polyscope. It is not coupled to the rigid bodies yet.

```bash
build/dev/fft_fluid                       # opens scenes/fountain.json
build/dev/fft_fluid path/to/fluid.json    # another fluid scene
```

- **Play / Pause / Step / Reset**, real-time pacing like `fft_app`; **Reload scene**
  re-reads the scene and basin files.
- **Fountain on** toggles the jet. Once `max_particles` exist, the fountain becomes a pump
  and reuses the lowest particles in the pool, so the water keeps flowing.
- **Colour by speed / density error**, **Show wall particles** (the basin's boundary particles).
- **PBF tuning (live)**: epsilon, artificial pressure k, Δq and n, applied immediately.
- **Statistics**: particle counts, simulated time, ms per step, mean/worst density error,
  fastest particle.

Files:

- `scenes/fountain.json`: time settings, fluid material (rest density, XSPH viscosity,
  kernel radius h, solver iterations), the basin file, the block of still water and the
  fountain (nozzle, direction, speed, radius, max particles).
- `scripts/assets/basin/basin.json`: the basin model, five solid boxes (floor and walls).

How the solver works (`src/solvers/FluidSolver.cpp`), per step of exactly `timestep`:

1. Gravity, then predict positions.
2. Find neighbours with a hash map from grid cell (size h) to particles.
3. Repeat `iterations` times: density constraint ρ/ρ₀ − 1 and its Lagrange multiplier λ
   per particle; position corrections with the artificial pressure s_corr against
   clustering; keep particles out of the basin (geometric non-penetration).
4. Velocities from the corrected positions, XSPH viscosity.

The basin walls are made of immovable water particles (two lattice layers inside each wall)
that count in the density, plus the geometric constraint. The free surface has no
constraint. Particle spacing is h/2; the mass is chosen so a fully surrounded particle has
exactly the rest density. The default tuning (epsilon 1500, k 0.0001, Δq 0.2h, n 4) was
found by experiment; see the comment in `FluidSolver.hpp`.

## 5. Saved runs

Each saved run gets its own folder, named by date and time (`<run>` below, e.g.
`2026-11-09_20-53-26`); earlier runs are never overwritten:

```
runs/<run>/
  scene.json       exact starting scene used (open it with fft_app or fft_sim to rerun)
  animation.json   the outcome: timestep, and per frame its simulated time and every body's pose, radius and mass
  render/          PNG frames (Blender background render only)
  blender.log      Blender output (after opening the run in Blender)
```

`runs/` is local and ignored by git, so runs never go to GitHub; copy a run elsewhere to
share it. To delete runs, delete their folders (keep `runs/.gitkeep`):

```bash
rm -rf runs/<run>                  # one run
rm -rf runs/20*/ runs/latest       # all runs
```

To open a saved run in Blender from the terminal (window):

```bash
WAYLAND_DISPLAY= ~/.local/bin/blender --factory-startup --gpu-backend opengl \
  --python scripts/blender_import.py -- runs/<run>/scene.json runs/<run>/animation.json
```

…or render its PNG frames without a window:

```bash
~/.local/bin/blender --background --factory-startup \
  --python scripts/blender_import.py -- runs/<run>/scene.json runs/<run>/animation.json \
  --render runs/<run>/render
```

## 6. VS Code (connected to WSL)

- **Ctrl+Shift+B**: build and test (task *FFT: Build and test*). Task *FFT: Run regression
  tests* runs only the tests.
- **Run and Debug** → **Fruit Fly Town: editor**: `fft_app` in the debugger.
- **Run and Debug** → **Fruit Fly Town: Headless simulation**: `fft_sim` on
  `contact_lab.json` in the debugger (saves a run).

## 7. Docker (same toolchain, no GUI)

```bash
docker compose run --rm dev        # headless build + tests in a container
```

## New teammate

```bash
bash scripts/bootstrap_wsl.sh      # apt packages, Blender 5.2.3, then build + tests
```

## Units

Metres, kilograms, seconds, Z up, quaternions w,x,y,z. Rotations are edited as XYZ Euler
angles in degrees.

## Scope

Working: gravity, rotation integration, ground contacts, sphere/sphere normal impulses,
bounded-thrust fruit-seeking flies, proximity-triggered fruit shrinking, materials,
scene/animation JSON, and a standalone PBF fountain (`fft_fluid`). Not implemented:
box-box/sphere-box contact, manifolds, stacking, friction impulses, fluid coupling with
rigid bodies and Blender output for the fluid, vorticity confinement and surface tension,
deformables. Unfinished engines fail with an explicit error instead of faking results.
See `docs/STATUS.md` and `docs/PROJECT_PLAN.md`.

## Repository map

One class per `.hpp/.cpp` pair so people can work in parallel:
`src/solvers/` RigidBody/Fluid/Deformable solvers; `src/materials/` Rigid/Fluid/Deformable
materials; `src/agents/` fly control; `src/interactions/` bites; `src/model/` scene and
simulation loop; `src/io/` JSON; `apps/` executables (`fruit_fly_town.cpp` = editor,
`simulate.cpp` = terminal `fft_sim`, `fluid_lab.cpp` = `fft_fluid`);
`scripts/blender_import.py` Blender renderer; `scripts/assets/` models such as the basin;
`tests/` one regression suite per module; `docs/` interfaces, plan and `run-graph.html`.
