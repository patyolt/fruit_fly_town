# Fruit Fly Town user guide

See [Setup](SETUP.md) for installation and the [short tests](../README.md#short-tests)
for a first look. Run commands in Bash from the project root.

**Our main simulation is [four_rivers_village.json](../scenes/four_rivers_village.json).**
Four rivers feed a lake. Flies chase fruit between the market, bridges and towers.
The full 63 seconds would cost about six hours and 65 GB on our laptop.
[Inspect the village](#the-village) while paused. Use the short scenes for live tests.

## How to run: overview

A **scene** describes the starting conditions. A **run** contains the frames
computed from that scene. **Replay** means showing the frames again without
solving the physics. A **headless** program works without a window. Our windows
use Polyscope, a 3D viewer. A **lab** is a program for testing one part of the project.

In live windows, **Play** starts the simulation, **Pause** stops it and **Step**
advances one displayed frame. A **timestep** is one physics update. Several
updates usually fit in one frame. **Module** selects which engines to use.
Leave it on **all** to include everything enabled in the file.

[Build](#1-build) · [Editor](#2-the-editor-fft_app) · [Replay and cameras](#replay-cameras-and-videos) ·
[Headless simulation](#3-the-terminal-app-fft_sim) · [Fluid lab](#4-the-fluid-lab-fft_fluid) ·
[Spray](#spray-and-mist-breakup-model) · [Deformable labs](#5-the-deformable-labs-fft_deform-and-fft_deform_fluid) ·
[Saved runs and Blender](#6-saved-runs) · [Four rivers](#four-rivers-showcase) · [References](#references)

### Scene files by program

**Editor scenes** contain `bodies` and may specify `water`. Open them with
`fft_app` or compute them with `fft_sim`. All names below are relative to `scenes/`.

| Test | Editor scenes |
|---|---|
| Contacts, collisions and rotation | `contact_lab.json`, `box_drop.json`, `box_tower.json`, `friction_ramp.json`, `impulse_lab.json`, `plank_drops.json`, `tumble_lab.json` |
| Fly steering and biting | `fly_lab_open.json`, `fly_lab_moving.json`, `fly_lab_obstacles.json` |
| Structures made of planks | `town_50.json`, `town_100.json`, `town_400.json`, `town_1600.json` |
| One house and a fountain, with soft or rigid fruit | `town_test.json`, `town_test_rigid_fruit.json` |
| Terrain, water and village | `four_rivers.json`, `four_rivers_spray_coarse.json`, `four_rivers_spray_fine.json`, `four_rivers_village.json` |
| Village scenes for the film | `video/four_rivers_village_intro_run.json`, `video/four_rivers_village_main_run.json` |

**Fluid scenes** contain `basin` and `water_block` at the top level. Use
`fft_fluid`, `fft_fluid_render` or, for the pool alone, `fft_deform_fluid`.

| Test | Fluid scenes |
|---|---|
| Still pool, floating spheres or a forced splash | `deform_basin.json`, `float.json`, `splash.json` |
| Jet alone or with a ball | `fountain.json`, `fountain_ball_h10.json`, `fountain_ball_h07.json`, `fountain_ball_h05.json`, `fountain_ball_top.json` |
| Water breaking into drops (spray) | `fountain_spray.json`, `waterfall_spray.json`, `waterfall_tall_spray.json` |

The [fluid reader](../src/io/FluidSceneIO.cpp) looks for `basin` at the top
level, so even `town_test.json` gives a missing `basin` error. The
[editor reader](../src/io/SceneIO.cpp) needs `bodies`. For example,
`fountain_spray.json` fails with `key 'bodies' not found`. The fluid files
with spheres (`float.json`, `splash.json` and `fountain_ball_*.json`) can
load silently as ordinary bodies. The basin, water, prescribed paths and
density settings for those spheres are lost. Selecting the `fluid` module
does not change the file reader.

### Starting each program

- **`fft_app`** opens `contact_lab.json` with a plank, a fruit and a fly.
  Pass another editor scene at launch to change it. The window starts paused.
  **Run** chooses a saved run. Only `--replay` starts playback automatically.
- **`fft_sim`** needs an editor scene. With no arguments it prints usage.
  It saves a new run without opening a window. Set `RUN` in the examples
  below to the folder printed after `Saved run to`, e.g.
  `RUN=runs/2026-12-22_13-37-28`.
- **`fft_fluid`** opens `fountain.json` or the fluid scene passed at launch.
  Press **Play** to watch the water.
- **`fft_fluid_render`** opens a **Scene** menu with `deform_basin.json`
  first. Click **Simulate** to compute frames and **Play** to replay them.
  Passing a fluid scene at launch skips the window and saves a run immediately.
- **`fft_deform`** opens a built-in ball drop. It takes no file.
  **`fft_deform_fluid`** puts a built-in fruit above `deform_basin.json`
  or a supplied fluid scene. Both open paused. Press **Play**.
- **`fft_surface`** prints usage without an argument. Pass a saved editor run
  folder with water to compute its surface for Blender. It runs headlessly.
- **`fft_spray_study`** runs the standard spray experiments headlessly on
  the CPU and prints results as Markdown. It accepts experiment names such as
  `jet` and an optional `--gpu` flag. Neither utility takes a scene file.

## 1. Build

```bash
bash scripts/build.sh --no-tests   # editor, labs, fft_sim and fft_surface
bash scripts/build.sh              # also build fft_spray_study and run the tests
bash scripts/build.sh headless     # fft_sim, fft_surface, fft_spray_study and tests, no viewer
bash scripts/build.sh sanitize     # headless build with AddressSanitizer/UBSan, then the tests
ctest --preset dev                 # only rerun the tests of the last dev build
```

Rebuild after every code change. Programs end up in `build/<preset>/`.

CUDA lets an NVIDIA GPU compute water and run the second soft-body solver,
total Lagrangian explicit dynamics (TLED). When CMake finds a CUDA compiler it reports `Fluid and TLED solvers: CPU and GPU`.
The CPU build reports `Fluid and TLED solvers: CPU only`. See [Setup](SETUP.md)
for CUDA and [Docker](SETUP.md#docker).

## 2. The editor: `fft_app`

The editor opens the chosen file paused. Press **Play** for continuous motion
or **Step** for one frame. Drag to turn, scroll to zoom. **Reload** reads the
same file again. To switch scenes, relaunch with a different file.
Opening a saved `scene.json` lets you change its starting conditions.
**Save scene** overwrites the file you opened, including one in a run folder.

There are two ways to steer a fly. A **drifter** pushes continuously and
a **thruster** flaps at intervals. Both can take bites out of nearby fruit.
**FPS** means frames per second.

```bash
build/dev/fft_app                                    # opens scenes/contact_lab.json
build/dev/fft_app scenes/box_tower.json              # opens another scene
build/dev/fft_app "$RUN/scene.json"              # reopens the exact start of a saved run
```

In VS Code, select **Fruit Fly Town: editor** and press F5.

The editor panel has the following controls.

- **Save scene** writes the scene JSON. **Reload** reads it again.
- **Settings** includes frames, FPS, timestep, gravity, ground height,
  **Ground material**, contact iterations and **Sleeping (freeze bodies at rest)**.
  Under **Fly steering** you can adjust thrust as a multiple of the fly's
  weight, the interval between flaps, vision range and noise. Lower
  **Drifter damping (1 = no drift)** for more drift. **Fruit biting**
  enables bites. **Bite rate (m/s)** and **Bite reach (m)** set their effect.
- **Materials** lets you add and edit rigid and deformable materials. The
  ground material is marked “ground”.
- **Water** controls the basin or rivers and the water solver.
- **Bodies** lets you add and delete bodies or change their material, position,
  orientation, size, mass and velocity. **Fly type** chooses the steering method.
  Folders group bodies by kind, shape and material, then by the start of the
  body name for large groups. Use **search body id** to find `ball` or `melon`.
  In Polyscope's **Structures** panel, **bodies** shows or hides all of them.
- **Renderer** offers **Polyscope (debug)** and **Blender (RTX)**.
  **Module** selects the engines.
- **Runs** contains **Auto-save runs**, **Save run (N frames)**, the **Run**
  list and **Open run in Blender**.

**Mass and density.** Every rigid body has its own **Mass (kg)**. Changing the
material's **Density (kg/m^3)** leaves existing masses unchanged.
Use **Mass = material density x volume** for one body or **Set the mass
of its N bodies = density x volume** for every user of that material.
Each body shows its volume and the density its mass implies. A rigid material
supplies friction, static friction, restitution and rolling resistance.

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

Playback aims for the scene's frame rate. The editor can advance up to four frames
per draw to catch up. If it falls behind, the panel says *Slower than real time*
and playback continues in slow motion. The simulation always uses the same fixed timestep.

### Blender mode (RTX render)

Renderer **Blender (RTX)**, then **Simulate and open in Blender**. The whole scene is
simulated in C++ and Blender opens with the recorded animation
(`scripts/blender_import.py`, Cycles via OptiX or CUDA, EEVEE if neither is available).
Tick **Blender: render PNG frames in the background (no window)** to get PNG frames in the run's
`render/` folder instead of a Blender window. Blender is `$BLENDER_BIN`, else
`~/.local/bin/blender`, then `blender` on PATH.

### Module selection

Rigid motion always runs. We use Position Based Fluids (PBF) to correct
particle positions so the water stays close to its rest density. For soft fruit,
the finite element method (FEM) calculates how the tetrahedra in a mesh
stretch and compress. The smoothing radius `h` sets how far a water particle
looks for neighbours. The starting particle spacing is `h/2`.

In either editor mode or in `fft_sim`, choose what to add. The scene settings
still control whether flies steer and bite.

| Module | What runs |
|---|---|
| `all` | everything (normal use) |
| `rigid` | only rigid bodies: gravity, ground, sphere and box contacts, friction ([RIGID_BODY.md](RIGID_BODY.md)) |
| `fly` | rigid + fly steering |
| `fruit` | rigid + fruit biting |
| `fluid` | rigid + the scene's water (coupled with the rigid bodies near it) |
| `deformable` | rigid + soft (FEM) fruit |

### Everything together: water, soft fruit, rigid bodies and flies

`scenes/town_test.json` combines all four systems in a 12-second scene.
`scenes/town_test_rigid_fruit.json` keeps the same layout with rigid fruit.
Both files are included. The optional generator `python3 scripts/make_test_town.py`
rewrites both. Open either scene and press **Play** with **Module** set to **all**.

```bash
build/dev/fft_app scenes/town_test.json            # with squishy (FEM) fruit, then Play
build/dev/fft_app scenes/town_test_rigid_fruit.json  # the same with rigid fruit only
```

The rigid version has the plum and the apple as rigid fruit of the same size and density; without
the FEM it runs at about 0.75 ms per step instead of about 4.3 ms (h = 0.1 m, GPU).

**The test scene** (`scenes/town_test.json`, 12 s) brings together the fountain basin
of `fft_fluid` with its water and jet; a wooden crate and a plank that float, a stone that
sinks, a rigid pear and a squishy plum (FEM) released from different positions at the start; a
two-storey building of posts and floor slabs beside the fountain, hit after about 3 s by a
thrown stone ball and a block falling onto its roof; a squishy apple on the ground; four flies
(two drifters, two thrusters) that go for the fruit in the water and outside it, biting them
smaller until they are eaten.

**What is in a scene file** ([INTERFACES.md](INTERFACES.md)):
- **`water`**: the fluid-scene format of `fft_fluid` (basin, water block, fountain, material,
  tuning), inline or as the path of a fluid scene file (`"water": "fountain.json"`). Its time
  settings and gravity are the scene's. Saved scenes and runs write it inline.
- **Soft fruit**: a body of kind `fruit` whose material is DEFORMABLE is a tet-mesh ball
  (`fruit_mesh_refinement`, `fruit_mesh_layers`; default 127 vertices, 560 tets) stepped by the
  corotational FEM of `fft_deform`. Its mass comes from the material's density.
- **`spawn_time`** (s, any body): it appears only then, at its scene position and velocity (a
  soft fruit gets its mesh and water coupling then). **`super`** (fruit): every fly sees it from
  anywhere and goes for it; the first fly to reach it eats it whole and grows to
  `super_fly_radius` ([FLIES.md](FLIES.md)).

**One step** (`Simulation::step`, every part exactly one timestep long):
1. flies choose their thrust;
2. rigid bodies: gravity, contacts with each other, the ground and the basin's walls (the basin's
   boxes join the rigid bodies as fixed boxes);
3. soft fruit: one FEM step each, with contacts against the ground (on the four-rivers terrain also the
   terrain's collision mesh), the basin and the rigid bodies near it (two-way: a crate landing
   on a fruit squashes it and is pushed back);
4. water: the fountain pumps, then PBF with the soft fruit and the rigid bodies near the water,
   two-way (buoyancy, splashes, drag);
5. biting: fruit near a fly shrinks; a soft fruit scales its whole mesh down, mass following
   (`DeformableBody::scale`); an eaten fruit leaves the simulation and the water;
6. each soft fruit's stand-in body (what flies and the rigid parts see) follows its mesh.
7. bodies whose `spawn_time` has come appear.

**Rigid bodies in the water** may be spheres or boxes (planks, crates). Which ones take part
is decided every step like a broad phase: bodies whose bounding box overlaps the water region
(the basin's box grown by one kernel radius, reaching 2 m above it for the jet), at most 64,
nearest first; flies, eaten fruit and soft fruit never (soft fruit has its own coupling). In
the water, a particle only tests the bodies whose surface particles are among its neighbours,
so far-away bodies cost nothing. A box is represented like the basin's walls: a lattice of
particles inside it, within two spacings of its surface. Floating depths (Archimedes in
brackets): h = 0.05 m: box 47 % (50), 26 % (30), 67 % (70), sphere 48 % (50); h = 0.1 m: boxes
float about 10 points too high, spheres 5 (a 0.16 m box is then only 1.6 kernel radii tall).
A bitten fruit in the water keeps its coupling down to the smallest size (one particle at its
centre below 0.75 spacings); a soft fruit's particles shrink with it (their keep-out distance
too), so it does not get lifted out of the water when small.

**Panels** (same places as for rigid scenes):
- **Settings**: steps per second (typed, any multiple of the fps), soft-fruit mesh settings.
- **Water**: water on/off (adds the fountain basin), water block, particle size h (epsilon
  follows (h0/h)²), PBF iterations, viscosity, constraint iterations per second with the
  warnings of the labs, fountain, PBF tuning and coupling (cohesion, ground friction, soft-fruit
  particle density, removal of escaped water). Saved with the scene.
- **Materials**: solid and deformable (soft fruit) materials, and the scene water's material
  (rest density, viscosity, iterations).
- **Bodies**: **+ Soft fruit** adds a fruit with the material `fruit_flesh` (700 kg/m³,
  E = 1e5 Pa).
- **Water and soft fruit (live)**, in simulation and replay shows water by
  speed or density error. During simulation it also shows the particles on the
  walls and bodies, soft fruit, water forces and live settings. Replay uses
  recorded water and meshes. Live forces and tuning require a running solver.
- The physics line shows ms per step.

**Runs, replay and video** work as for rigid scenes: `animation.json` also holds each soft
fruit's vertices per frame, and the water goes into `water.bin` beside it (positions, speed and
density error per particle and frame, 14 bytes per liquid particle, about 31 MB for the 12 s test at h = 0.1 m). While
playing it streams to `runs/.current/water.bin`. **Save run (N frames)** copies it into the run.
`fft_sim` writes it too. Replays show the water (both colourings) and the soft meshes, so the
cameras and the video recording include them. Blender animates the soft meshes.
The scene importer draws water only on the four-rivers terrain. Use Polyscope to
see the basin water in `town_test.json`, or `fft_fluid_render` for standalone water runs.

**Cost per step** (RTX 2060 SUPER, h = 0.1 m, 6144 water particles, two soft fruits):

| scene | rigid + flies | soft fruit | water |
|---|---|---|---|
| `town_test.json` (26 scene bodies and 10 basin boxes) | 0.10 ms | 2.85 ms | 1.41 ms |
| with the 1600-plank town added (1629 bodies) | 8.17 ms | 2.65 ms | 1.67 ms |

The water and the soft fruit do not get slower with the town: both use a broad phase (water:
the water region; each soft fruit: only bodies whose box overlaps the fruit's). The soft fruit's
cost is its implicit FEM solve (~1.4 ms per fruit; its conjugate gradient runs to a tolerance of
1e-20, which could be loosened). Checked by `tests/test_town.cpp`: crate and fruit float, stone
on the floor, the plum squashes on impact, the building comes down, water within 3 % of rest
density, flies bite, frames hold the soft meshes; CPU and GPU. Purely rigid scenes are
byte-identical to before (`town_50`, `fly_lab_moving`).

**Limits.** Soft fruits do not collide with each other. Flies do not interact directly
with water. The scene uses the corotational solver for soft fruit. TLED is available in the labs.

### Saving runs

For a complete recording, wait for the last frame before saving. Saving partway
through playback saves only those frames. The save button then reads **Run saved**
and stays disabled for the rest of that simulation.

- **Save run (N frames)** saves the latest simulation (what you played in Polyscope, or
  the last Blender simulation) as a new run folder.
- **Auto-save runs** (off by default) saves every finished run automatically.
- Without either, the editor keeps no permanent run. Blender needs files, so **Simulate and open in
  Blender** then writes to `runs/latest/`, which the next Blender simulation overwrites.
- **Run** list + **Open run in Blender** reopens any saved run (newest first) without
  simulating again.

### Replay, cameras and videos

The section **Replay, camera and video** (in the editor's panel, below Runs) shows a run again
**without simulating**: only the saved poses are drawn, at adjustable speed. You can step in either direction. It
also places the camera and records videos (MP4 with ffmpeg, see below). Nothing here touches
the physics.

**Open a run**
- Both buttons open a paused replay. Press **Play** to start it.
- **Replay the current run**: the run you just played with Play in Polyscope (in memory).
- **Replay the selected run**: a saved run, chosen under **Runs** → **Run**.
  Use **Save run (N frames)** or `fft_sim` to make one.
- **Back to editing** leaves the replay. Editing the scene also ends it.
- From the terminal, `build/dev/fft_app --replay "$RUN"` opens a folder
  anywhere on disk or a name under `runs/`. It starts playing in a loop.
  The saved scene becomes the scene you can edit.
- `--water-detail K` draws every K-th liquid particle. The command accepts
  integers from 1 to 16. The **Water detail** menu offers 1, 2, 4, 8 and 16.
  The default is 8. At reduced detail, points are larger and water loads into
  memory in the background. Until it catches up you can see an earlier water
  frame. Full detail reads each frame from disk.
- Water can break up into small drops (droplets). A **parcel** represents
  a group of equal-sized droplets moving together. In `fft_app` the **spray**
  checkbox under **Water and soft fruit (live)** toggles one white point per
  parcel. **Water detail** only thins the liquid.
- The panel shows the drawn fps, how many run frames per second are shown (playing follows the
  wall clock and skips frames when drawing is slower) and the milliseconds per shown frame.
- Add `--replay-benchmark N` to the replay command to time N consecutive
  frames from a fixed camera (0 for the whole run). The program uses EGL
  for offscreen drawing, opens a window if EGL fails, prints the timings
  and exits. Add `--screenshot FILE.png` for the middle frame.

  We measured replay on an earlier 10-second village run with 301 frames,
  71,710 bodies and 1.9 million water particles. The RTX 5080 laptop took
  about 25 seconds to open it, mostly to read the 970 MB `animation.json`
  (2.5 GB RAM). At 1920 × 1080 it drew about 110 frames per second at default
  detail. Each frame took 9 ms, including 6 ms for tower meshes and 1.4 ms
  for water. At full detail we measured 38 frames per second (26 ms each).

- **Print this view for Blender** prints the current view as `--camera X Y Z TX TY TZ --lens MM`
  for `scripts/blender_import.py` (target: where the view meets z = 0, else 30 m ahead; the lens
  gives Blender's 36 mm-wide frame the window's horizontal field of view), with the frame number
  and time, and appends it to the run's `blender_cameras.txt`.

**Timeline:** Play/Pause, `|<` (start), `<` `>` (one frame), Loop, the Frame slider (drag to
scrub), Speed (0.1–4×). Eaten fruit disappears at the moment it was eaten.

**Camera** (Mode):

| mode | what it does | how to set it up |
|---|---|---|
| Free (mouse) | the normal Polyscope camera | drag to turn, scroll to zoom, right-drag to move |
| Fixed shot | one still camera | tick **Adjust (move the camera freely)**, frame the shot with the mouse, press **Use the current view**; Field of view = zoom |
| Path | the camera glides through keyframes (a smooth spline for position, aim and zoom whose speed does not jump at unevenly spaced keys; it eases in at the first key and out at the last) | tick **Adjust**; for each keyframe go to a frame (slider), frame the view, press **Add the current view at … s**; each key has its own zoom, **go to** and **delete**; untick Adjust to watch |
| Follow a body | stays at an offset from a body (a fly, a fruit, the wrecking ball) and looks at it, smoothed | pick the body (search box; flies and fruit are listed first); **Use the current view as offset**, or type the offset (m); **Offset grows with the body's radius** (saved as `offset_radius`: a fly that grows from 0.2 to 2 m is then filmed from ten times as far instead of from inside); field of view; smoothing (s) |
| Track a body | stands still (or moves along the Path keyframes) and turns to keep a body in view | pick the body; tick **Adjust**, frame the view, **Use the current view's position**; field of view; smoothing (s) |
| First person | the body's own view: from its surface, looking where it moves | pick the body; field of view; eye height; turn smoothing; **Level horizon** keeps the view level (a thruster's hops would otherwise bob it) |

**Save camera** writes `cameras.json` into the saved run folder. Opening it
from the panel restores the camera. `--replay` starts in **Free (mouse)**.
Recording an unsaved run saves it first.

#### Shot lists

A **shot** is a continuous view of part of a run. A **cut** joins shots in
the order given in an edit list. A **camera track** saves the camera and
source frame for each frame of the video. The [film directory](../scenes/video/README.md)
contains the shot lists, edit lists and final camera track.
The recorder tries EGL for offscreen drawing and falls back to a window.
Install FFmpeg for MP4. Recording a shot again replaces its output files.

```text
build/dev/fft_app --replay RUN --record-shots SHOTS.json --video-dir DIR [--only NAME] [--watch] [--water-detail K]
```

The recorder writes each shot to `DIR/<name>.mp4` (H.264 at the run's fps) and
`DIR/<name>.camera.json`. The latter stores the camera used for each frame in
`{"name", "fps", "resolution", "frames": [{"out", "run_frame", "position", "target", "fov"}]}`.
The recorder prints one line per shot and exits. `--only` records one shot.
`--watch` keeps the run open and re-records each shot whose entry changes. The file is `{"resolution": [1280, 720], "shots": [{"name": "...", "frames":
[A, B], "camera": {...}}]}`: `frames` are run frames **1-based as the replay's Frame slider shows
them** (frame = 30 × seconds + 1 at 30 fps), shots may overlap or go back in time, and
`"frames": [A, A], "hold_seconds": S` films the frozen frame A for S seconds while the camera
moves. `camera` is the `cameras.json` of **Save camera** (paste it in): `"mode"` `"fixed"`
(`"fixed": {"position", "target", "fov"}`), `"path"` (`"path": [{"time", "position", "target",
"fov"}]`, times in seconds from the shot's start), `"follow"` (`"body"`, `"offset"`,
`"offset_radius"`, `"follow_fov"`, `"follow_smoothing"`), `"track"` (`"body"`, `"fixed"`
position and fov or a `"path"`, `"follow_smoothing"`) or `"first_person"`; positions in metres,
fov = vertical field of view in degrees.

#### Record video

Set **Name** and **Frames from / to**, press **Record video**. The replay is rendered
**frame by frame** (not in real time), so the video is smooth at the run's fps even for the
1581-plank town:
- what is recorded is exactly what the camera shows, without the panels. In **Free** mode you
  can move the camera with the mouse while it records; in the other modes the camera rig drives
  it;
- each frame goes, at the window size, straight into ffmpeg through a pipe (no files in between),
  which encodes `runs/<run>/videos/<name>.mp4` (H.264, `-crf 18`, even width/height) while you
  record. Names are never overwritten (`<name>_2.mp4`, …);
- it takes about 19 ms per frame at 2560×1400: a 30 s run at 30 fps (901 frames) records in
  about 17 s;
- don't resize the window while recording (the video's size is fixed at the start; recording
  stops and keeps what it has). **Stop recording** keeps the frames so far. **Back to editing** appears again once recording stops.
- if the current run is not saved yet, Record saves it first, so the video sits next to its run;
- `runs/` is in `.gitignore`, so videos are never committed.

**ffmpeg is needed for MP4.** Without it every frame is saved as a PNG in
`runs/<run>/videos/<name>_frames/` instead (about 8× slower: 0.15 s per frame), and the panel
says so:

```bash
sudo apt install ffmpeg
```

To encode a PNG folder by hand, use the frame rate of the recording.

```bash
NAME=video    # replace with the recording name
ffmpeg -framerate 30 -i "$RUN/videos/${NAME}_frames/frame_%05d.png" -c:v libx264 -pix_fmt yuv420p video.mp4
```

Polyscope's own **Screenshot** button (top left) still saves single images. The code is
`apps/camera_video.hpp` (cameras, recorder, the camera panel; shared with the labs),
`apps/replay_view.hpp` (the replay) and `apps/scene_view.hpp` (drawing the bodies, shared
with the live view).

**The same cameras and recorder in the labs** (`fft_fluid`, `fft_deform`,
`fft_deform_fluid`, section **Camera and video**). The labs don't save runs, so **Record
video** simulates while it records: from the state shown now, it captures a frame, simulates
exactly one frame (1/fps), and repeats for **Length (s)**. The video is smooth at the lab's
fps (30, `fft_deform` 60) even when the water simulates slower than real time. Press
**Reset** first to record from 0 s. While recording, Play, Step and the restart controls are
paused; live settings (fountain on, PBF tuning, dropping the weight, the plate) still work and
show in the video.
- All six camera modes work. **Follow a body** and **First person** can pick the spheres
  (`fft_fluid`), the ball and the weight (`fft_deform`) or the fruit (`fft_deform_fluid`); a
  deformable body is followed at its centre of mass.
- **Path** keyframe times are simulated times. Play or Step to a time, add the view, and so
  on; then Reset and record with the same settings.
- Videos go to `runs/videos/<name>.mp4`; **Save camera** writes
  `runs/cameras/<app>.json`, which loads when the lab starts.

## 3. The terminal app: `fft_sim`

Simulates a scene without any window and always saves the result as a new run folder.

```bash
build/dev/fft_sim scenes/contact_lab.json            # all engines
build/dev/fft_sim scenes/contact_lab.json rigid      # one module (see the table above)
build/dev/fft_sim "$RUN/scene.json"              # rerun a saved run's start state
build/headless/fft_sim scenes/contact_lab.json       # same, from the headless build
```

It prints the folder it saved, e.g. `Saved run to …/runs/2026-11-09_21-40-12`.

### Rigid-body test scenes

| Scene | What to look for |
|---|---|
| `scenes/box_drop.json` | boxes, a plank and a ball dropped on the ground come to rest without jitter; a brick sliding at 3 m/s stops after v²/(2 μ_k g) |
| `scenes/box_tower.json` | six bricks stand until a 20 kg ball hits the top at ~0.9 s, then topple and settle |
| `scenes/friction_ramp.json` | 20° ramp: a brick held by static friction, one that breaks loose, one that keeps sliding although static friction could hold it, one pushed uphill that stops and stays |
| `scenes/impulse_lab.json` | zero gravity: six collisions (box-box, ball off-centre on a cube, oblique bounces with friction, a cube landing on an edge, a three-ball chain) |
| `scenes/town_50.json`, `town_100.json`, `town_400.json`, `town_1600.json` | a town (Jenga towers, log cabins, brick walls, portals) of 51 / 100 / 408 / 1581 planks knocked down by thrown balls and melons, with sleeping on; any size: `python3 scripts/make_town_scene.py 800` |
| `scenes/fly_lab_open.json` | a thruster fly (flaps) and a drifter fly (continuous steering) find and eat two fruit (noisy vision at distance); eaten fruit disappears; then they search in spirals for a third fruit beyond their sight ([FLIES.md](FLIES.md)) |
| `scenes/fly_lab_obstacles.json` | flies behind a brick wall and a Jenga tower (they push, get stuck, climb over), and a fruit with a wall behind it that stops the drifter's overshoot |
| `scenes/fly_lab_moving.json` | flies chase a bouncing and a rolling fruit |
| `scenes/plank_drops.json` | 25 planks of different sizes dropped at different angles and spins, bouncing until rest (analytic comparison) |
| `scenes/tumble_lab.json` | zero gravity: four planks spinning in the air about the long, middle and short axis and a skew axis; the middle-axis one flips over every 2.55 s (tennis racket effect; analytic comparison) |

The ground can have its own material: in the editor, **Settings → Ground material** picks a
RIGID material, or **+ ground_mat** creates one; its friction, static friction, restitution and
rolling resistance can be edited right there (or under **Materials**). In the scene file this is
`settings.ground_material`. Without one, a body on the ground uses its own values.

**Settings → Sleeping (freeze bodies at rest)** freezes groups of bodies that have been at rest for 0.5 s until something
touches them (`settings.sleeping`; 6.6× faster on the 1600-plank town).

`python3 scripts/rigid_validation.py all` simulates `impulse_lab`, `friction_ramp`, `plank_drops` and `tumble_lab` and writes the analytic
answers and the differences to `docs/validation/<scene>/` (`analytic.md`,
`differences.md`). The physics, the parameters and their references are in
[RIGID_BODY.md](RIGID_BODY.md). A one-page summary is
[RIGID_BODY_CHEATSHEET.md](RIGID_BODY_CHEATSHEET.md).
You can set `FFT_RUNS_DIR` to an absolute path outside the project. The reports
then show the full path to each run.

## 4. The fluid lab: `fft_fluid`

A separate app for the water: Position Based Fluids (Macklin & Müller 2013) in a basin
with a fountain, shown live in Polyscope, on the GPU (CUDA) or the CPU. Rigid spheres in
the water are coupled both ways (they float, sink and are pushed by the water, and push
it back). The same water also runs in `fft_app` scenes, with boxes and soft fruit too
([Everything together](#everything-together-water-soft-fruit-rigid-bodies-and-flies)); this lab is its test bench.

```bash
build/dev/fft_fluid                       # opens scenes/fountain.json
build/dev/fft_fluid scenes/float.json     # three spheres: two float, one sinks
build/dev/fft_fluid scenes/splash.json    # a sphere driven into the pool rocks a floating one
build/dev/fft_fluid scenes/fountain_spray.json    # 4 m/s jet, blue liquid and white spray points
```

Press **Play**. In `fountain.json` water drains through the grate and returns
through the centre of the pool. Untick **Fountain on** to stop the pump.
The drain stays open. Use **Reset** to start again with a full pool.

In `fountain_spray.json` the pump returns drained water to a nozzle just above
the centre of the pool. Press **Play** for four seconds and look at the jet
from the side. It can look like blue beads with gaps. [The live lab](../apps/fluid_lab.cpp)
uses a fixed speed scale by default. Still water is pale blue. The jet leaves
the nozzle at 4 m/s, where the scale reaches dark blue.

The large balls show liquid particles. Their diameter is the particle spacing,
5 cm in this coarse scene. The small white points around the jet show spray.
Each point represents one **parcel**, a group of equal-sized drops moving
together. Its display radius is one eighth of the spacing. The small tests
produce only a few visible droplets. For a cloud, [render the lake fountain](../README.md#the-white-cloud-over-the-lake).

Liquid that splashes over the rim settles on the ground or on the flat tops
of the basin walls. Spray drops stick to solid surfaces. The walls are partly
transparent, so particles resting on them can look as if they hang in the air.
Turn the view to see where they landed.

The total under **Water particles** includes storage reserved for spray. It
can exceed the sum of the pool, jet and drain counts.
See [how to check spray](#spray-and-mist-breakup-model) for measurements and rendering.

- **Play**, **Pause**, **Step** and **Reset** work as in the editor. **Reload scene**
  reads the scene and basin files again. The particle size and timestep overrides persist.
- **Run on the GPU (restarts the scene)** (on by default when CUDA and an NVIDIA GPU are available) switches
  between the CUDA and the CPU (OpenMP) solver; the scene restarts.
- **particle size h** (0.04–0.15 m, starts at the scene's smoothing radius) restarts the
  scene with the same water, basin and fountain at that particle size: the spacing is h/2,
  so the particle count grows as 1/h³ (about 1.8 k at 0.15 m, 19 k at 0.07 m, 96 k at
  0.04 m), and epsilon is scaled by (h_scene/h)² as in the `fountain_ball_h*` scenes.
  The scene file is not changed.
- **Fountain on** toggles the jet.
- **Colour by speed** or **by density error**, **Show wall particles** (the basin's boundary
  particles), **Show body particles** (the spheres' boundary particles).
- **PBF tuning (live)**: epsilon, artificial pressure k, Δq and n, and with bodies the
  **body coupling** (share of the water's reaction applied to the bodies), applied immediately.
- **Statistics**: particles in the pool and jet and in the drain, simulated time, ms per
  step and device, mean/worst density error, fastest particle; per body its height, speed
  and the water's force compared with its weight and with ρ g V; total momentum of the
  water and the free bodies.
- **cohesion** and **cohesion: dt exponent p** (in the PBF tuning panel, live): the pull on thin
  water, scaled down automatically above 240 steps/s so the water does not turn sticky, see
  [Sticky water and cohesion](#sticky-water-and-cohesion).
- **Water outside the basin** has **ground friction mu (water)** (default
  0.5) and **Remove water that gets far from the basin** (off by default), see
  [Water that leaves the basin](#water-that-leaves-the-basin).
- **Timestep (restarts the scene)**: steps per second, PBF iterations per step and the XSPH
  viscosity, see [Timestep in the labs](#timestep-in-the-labs).

### Water that leaves the basin

A hard splash can squeeze single particles out at several m/s (e.g. a fruit dropped into
h = 0.045 m water threw one out at 6.8 m/s). Such a drop flies over the wall and lands on
the ground.
- **Ground friction.** The ground used to be frictionless, and a lone particle has no
  neighbours to slow it, so the drop slid on forever (5.8 m/s, 76 m away after 15 s). Now
  water on the ground has position-based Coulomb friction (Macklin et al. 2014, "Unified
  particle physics", eqs. 24–25, one μ for sticking and sliding): the step's sideways move
  shrinks by at most μ × the depth the particle pressed into the ground, which gives the
  deceleration μg. Tested in `tests/test_fluid.cpp`: at 2 m/s with μ = 0.5 it slides
  0.404 m and stops after 0.408 s (Coulomb: 0.408 m, 0.408 s), on CPU and GPU. The water in
  the basin never touches the ground, so scenes without escaped water are bit-identical.
  Set per scene with `tuning.ground_friction`.
- **Optional removal.** `settings.remove_water_beyond` (metres, scene file) or the checkbox:
  water farther than this sideways outside the basin's outline leaves the simulation like
  drained water (a running fountain pumps it back). Off by default, so water can move
  freely. The distance is measured from the basin.
- **Viewer.** Polyscope sized its ground checkerboard, clip planes and zoom by the extents of
  everything drawn, recomputed every frame. The far drop made the ground grow while the
  basin stayed the same: the scene looked like it shrank. `fft_fluid`, `fft_deform_fluid`
  and `fft_fluid_render` now take the extents once from the start state
  (`fft_view::fixSceneExtents()`), so nothing far away changes the view.
- **Camera and video**: cameras and MP4 recording, see
  [Replay, cameras and videos](#replay-cameras-and-videos).

### Timestep in the labs

The three live labs use a fixed timestep `dt`. Enter **steps per second** as
a multiple of the frame rate and press Enter. The panel rounds to a multiple
between one and 4,000 steps per second, with at least one step per frame.
Changing the value restarts the live scene. In `fft_fluid_render` it applies
to the next simulation. The supplied fluid scenes use 30 frames and 240 steps
per second. `fft_deform` uses 60 frames and 240 steps per second.
The fluid solver also repeats its density correction four times per step
and smooths neighbouring velocities (XSPH viscosity, default `c = 0.01`).

| parameter | where | why it depends on dt |
|---|---|---|
| **steps per second** (1/dt) | all three labs and the fluid recorder | For soft bodies, TLED splits every step into substeps below its critical timestep by itself (safety factor in the solver panel); the corotational solver takes one implicit step. |
| **PBF iterations per step** | Both water labs and the fluid recorder | Each step predicts positions with gravity, then corrects them toward rest density this many times. A larger dt moves particles further per step, so they squeeze more and need more iterations; a smaller dt makes the same iterations stiffer. The panel shows **Constraint iterations per second** = steps per second × iterations (default 960). |
| **XSPH viscosity c (per step)** | Both water labs and the fluid recorder | Each step blends every particle's velocity by c toward its neighbours', so the damping per second grows with the number of steps. For about the same damping per second scale it: c' = 1 − (1 − c)^(dt'/dt). |

The fountain also releases at most one disc of water per step, so a dt longer than
spacing / jet speed (0.02 s at h = 0.1 m) weakens the jet. PBF's stiffness depending on
dt and the iteration count is a known property of the method; XPBD (Macklin et al. 2016)
was made to remove it.

**Measured** (GPU tests using the lab code),
with plain PBF, i.e. before the automatic cohesion scaling: at 240/s and above results now
differ, see [Sticky water and cohesion](#sticky-water-and-cohesion):

| setting | fountain (6 s) | floating spheres (`float.json`, 8 s) | fruit in the basin (6 s) |
|---|---|---|---|
| 240/s × 4 (default) | density error +0.7 %, jet runs | cork 4.9 cm above the surface (Archimedes 4.1), stone on the floor | 70 % under water (Archimedes 70 %) |
| 480/s × 4 | +0.0 %, same jet | within 4 mm of the default | 72 % |
| 120/s × 4 / × 8 | +3.0 % / +1.4 % | +4.0 % / +1.9 %, within 1 cm | 66 % / 70 % |
| 60/s × 4 / × 16 | +9.7 % / +2.4 % | +12.9 % / +3.6 % | 70 % / 67 %, the fruit loses 8 % volume |
| 30/s × 4 | +11 %, weaker jet, overlapping discs at the nozzle | | |
| 960/s × 4, 1920/s × 1 | **sticky**: water hangs over the drain grate, the fountain stops | the stone hovers 4.5 cm above the floor | the fruit sinks in only to 64 % |
| 960/s × 1 | jet runs, +0.0 % | stone on the floor, cork within 1 cm | 68 % |

So: for a **larger dt**, raise the iterations (keep about 960 iterations per second). For a
**smaller dt** (more steps per second), stay within 240–600 steps/s, where the automatic
cohesion scaling keeps the water from turning sticky (next section). The panel warns below
480 iterations per second and above 600 steps per second.

### Sticky water and cohesion

**What it looked like.** Small particles (h ≈ 0.05 m) need more steps per second for a low
density error, but from about 240 steps/s the water turned sticky, clearly at 480: the
fountain's jet, which at 240 opens into an umbrella and falls as a curtain, became a slow
gel-like blob on the water, and less water drained through the grate.

**Cause.** PBF's density constraint C = ρ/ρ₀ − 1 is not clamped, so where water is too thin
(C < 0, at the surface, in a jet) it pulls particles together: cohesion. The pull is a position
correction per step that does not shrink with dt, so per second it grows about as 1/dt²: more
steps make the water stiffer against compression (wanted) but also stickier (not wanted). The
XSPH viscosity is not the cause (switching it off at 480 changes nothing).

**Fix: scale only the pull.** Where C < 0 the solver uses C × cohesion × min(1, (dt/dt_ref)^p),
dt_ref = 1/240 s (where the PBF tuning was found); the compression side is unchanged.
- **p** (`tuning.cohesion_exponent`, default 3): the automatic part. p = 2 would keep the pull's
  acceleration constant; p = 3 matched the 240-steps/s jet in the tests below. p = 0 is plain PBF.
  At 240 steps/s and below the factor is 1, so default scenes are bit-identical (tested).
- **cohesion** (`tuning.cohesion`, default 1): a manual factor on top (0 = no pull at all).
- Panel (live, kept over restarts): `fft_fluid` → PBF tuning, `fft_deform_fluid` → Water
  cohesion; it shows the factor at the current dt. `tuning.cohesion_reference_timestep` changes
  dt_ref in a scene file.

**Measured** (h = 0.05 m; jet = water in the air above the rim, 2–8 s; 240 steps/s: 1547):

| steps/s × 4 | jet, plain PBF | jet, p = 3 | `float.json` with p = 3: density mean / worst, spheres | fruit with p = 3 |
|---|---|---|---|---|
| 360 | 993 | 1510 | +0.85 % / 15 %, all within 3 mm of 240's | |
| 480 | 820 | 1361 | −0.51 % / 26 %, within 3 mm | 70 % under water (plain: 73 %; Archimedes 70 %) |
| 600 | 732 | 1498 | −1.51 % / 36 %, within 3 mm | |

Cohesion factor at 480 (manual sweep): 1 → jet 820, 0.25 → 1125, 0.1 → 1549, 0 → 1894; mean
density +0.5, −0.15, −0.6, −3.0 %. With less pull some surface particles stay thin (the "worst"
column) and the surface looks a little rougher; at 0 the water no longer settles to its density
(the unit tests then fail at 240 steps/s, which is why the factor must stay 1 there).

**Limits.** Tested for 240–600 steps/s. Above that neither works: at 960 × 4 (h = 0.1) plain
PBF still blocks the fountain's drain, p = 2 nearly does, and p = 3 lets the water expand (−6 %
mean density, drops thrown at 10 m/s). Tried and not helpful: ε scaled with dt² (partial, and it
gives back the density error), a stronger artificial pressure k (stickier), XSPH changes.

The scaling keeps some attraction between particles. A constraint that only
resists compression would need a separate model for attraction, such as
Akinci et al. (2013), “Versatile surface tension and adhesion for SPH fluids”.

Deformable ball (`fft_deform`, dropped from 0.5 m, then a 40 kg weight):

| solver | 60/s | 240/s (default) | 960/s |
|---|---|---|---|
| corotational: bounce height of the centre | 0.15 m (no bounce) | 0.20 m | 0.25 m |
| corotational: height under the weight | 83.2 % | 82.5 % | 83.4 % |
| TLED: bounce / under the weight | 0.40 m / 80.0 % (29 substeps) | 0.40 m / 80.6 % (8) | 0.40 m / 80.6 % (2) |

The resting compression (a static equilibrium) barely depends on dt. The corotational
bounce does: backward Euler damps more at a larger dt, as the panel says.

### Drain and fountain: the water never changes

The basin starts full of still water. Its floor has a drain hole; water that falls into
the drain region leaves the pool and is parked (not simulated, not drawn). The fountain is
the pump: it releases a disc of parked particles at the nozzle each time the previous disc
has moved one spacing, so no particle is ever created or destroyed. In the default scene
6144 particles stay 6144; about 300 per second flow through the drain and the jet.

Files:

- `scenes/fountain.json`: time settings, fluid material (rest density, XSPH viscosity,
  kernel radius h, solver iterations), the basin file, the block of water filled at the
  start (up to 0.45 m) and the fountain (nozzle, direction, speed, radius).
- `scripts/assets/basin/basin.json`: the basin model, solid boxes (four floor pieces around
  the 0.3 m drain hole, a two-bar grate over it and four walls), the `drain` region and
  the `drain_plug` box.
- `scenes/float.json`, `scenes/splash.json`: the same basin with `"drain": "plugged"` (the
  fountain is off, so an open drain would empty the pool) and a `bodies` list; see
  `docs/INTERFACES.md`.

### How the solver works

Every step (exactly `timestep` long) runs the parallel PBF algorithm from the paper, one
particle per thread. Each phase is one function in `include/fft/solvers/FluidKernels.hpp`
and only reads results the previous phase finished for all particles (Jacobi style), so
the same code runs as OpenMP loops on the CPU and as CUDA kernels on the GPU
(`src/solvers/FluidGpu.cu`):

1. Apply gravity. 2. Predict positions.
3. Calculate spatial cell keys: each particle's cell (size h) hashed into a bucket.
4. Construct the spatial grid: sort the particle indices by bucket and store where each
   bucket's range starts and ends (GPU-friendly, no hash map).
5. Find neighbours in the 27 surrounding cells (water and wall particles, up to 64 each).
6. Calculate densities and λ. 7. Calculate PBF corrections (with the artificial pressure
   s_corr against clustering). 8. Basin collisions (geometric non-penetration).
   Steps 6–8 repeat `iterations` times. The neighbour lists are reused, while distances,
   densities and gradients are recalculated from the updated positions.
9. Update velocities from the corrected positions, then XSPH viscosity, then commit; a
   particle that entered the drain is parked.

The basin walls are made of immovable water particles (two lattice layers inside each wall)
that count in the density, plus the geometric constraint. The free surface has no
constraint. Particle spacing is h/2; the mass is chosen so a fully surrounded particle has
exactly the rest density. The default tuning (epsilon 1500, k 0.0001, Δq 0.2h, n 4) was
found by experiment; see the comment in `FluidSolver.hpp`.

Speed on an RTX 2060 SUPER for the default scene (6144 particles, 1/240 s steps):
GPU 1.5 ms per step (2.7× faster than real time), CPU on 12 cores 7.7 ms (0.5×).
The test suite checks that the GPU and the CPU give the same result.

### Rigid spheres in the water (two-way coupling)

Each sphere is sampled by two shells of **body particles** (half and one and a half
spacings inside its surface, about one per spacing² of area), like the wall layers but
moving with the body. One coupled step (exactly `timestep`):

1. `RigidBodySolver::step` (unchanged) applies gravity, moves the bodies and handles their
   contacts (ground, spheres, boxes): the bodies' predicted pose.
2. The fluid step places the body particles at that pose and sorts them into the grid.
   They count in the water density like walls (weighted by the volume each stands for).
3. In every PBF iteration, the part of a water particle's correction caused by a body
   particle (density constraint: pressure, hence buoyancy) and the push that keeps water
   out of the sphere are given back to the body with the opposite sign: −m Δx, plus the
   torque about the centre. The body moves by the sum divided by its mass and inertia,
   then its particles are kept out of the basin solids, which is how bodies rest on the
   floor. Many water particles add to one body at once; the sums are atomic adds on
   64-bit fixed-point integers, so the result does not depend on thread order.
4. After the iterations, each body's total move / dt is added to its velocity (likewise
   the rotation), and the summed reaction / dt² is the water's force on it.

Measured by `tests/test_coupling.cpp` (spheres r = 0.15 m, h = 0.1 m): the water force on
a held, fully submerged sphere is within 2% of ρ g V; held at three depths (0.30, 0.45,
0.60 m under the surface) it stays within 3% of ρ g V at each (spread 3.9%), although the
force on each half of the sphere changes by about 150% of ρ g V between them, so the
pressure gradient is right, not only the total at one depth (with less than three
spacings of water between sphere and floor or surface, the force drops by 5–10%); water
touching a sphere has the same density as water at the same depth elsewhere (+1.6%); a
floating sphere held 5 cm below its rest height is pushed up by 14% more than ρ g ΔV, and
released it springs back, overshoots and oscillates with a period of 0.70 s (0.63 s
without added mass) and damping ratio 0.23; a sphere shot into free water
loses 74% of its speed while the total momentum changes by less than 0.01%; spheres of
density 300 / 500 / 800 kg/m³ float at the heights Archimedes predicts (within 1 cm) and
a 2000 kg/m³ sphere rests on the floor; GPU and CPU agree to 1e-6 m. In the basin with
four spheres: GPU 1.6 ms per step (2.6× real time), CPU 9.5 ms. In this lab the limits are spheres only, no
friction between water and body or between body and basin, no sphere-box contacts, and a
sphere driven in at 4 m/s throws the water up by about 6 cm: a bulge, not a thin splash
crown (that would need a finer resolution and less damping).

### Fluid runs and the Blender water surface: `fft_fluid_render`

Use `fft_fluid_render` for a saved fluid run with a water surface.
`scenes/fountain_ball_h05.json` drops one ball beside a jet at the finest
of the three resolutions compared below. The first command opens the window.
The second computes ten seconds without a window. Both need the viewer build.

```bash
build/dev/fft_fluid_render                                         # window
build/dev/fft_fluid_render scenes/fountain_ball_h05.json --seconds 10   # no window: simulate, save, summary
```

- In the window, **Scene** lists the JSON files with a top-level `basin`
  directly under `scenes/`, sorted by name. Select a file and set **seconds**
  (default 10) and **Run on the GPU**. To change the step settings, open **Timestep (overrides the scene file)** (steps per second, PBF
  iterations, viscosity; [Timestep in the labs](#timestep-in-the-labs); the run's saved
  `scene.json` gets the values it was simulated with), then click **Simulate**. It runs as fast as it can, showing the particles (or, slower,
  the reconstructed surface) while it goes. The finished run is written to
  `runs/fluid/latest/` (overwritten next time) unless **Auto-save runs** is on;
  **Save run (keep runs/fluid/latest)** keeps it as `runs/fluid/<date_time>/`.
- The finished run opens paused. Press **Play**. Toggle **Water surface** and
  **Particles** to compare the mesh with the liquid points. For a previous
  recording use **Run** → **Replay in Polyscope**. In `fft_fluid_render` both
  replay views show only liquid. The live lab `fft_fluid` also shows spray.
  **Open run in Blender** shows the result with spray if the scene enabled it.
  The background option writes PNG files into the run's `render/` directory.
- On the command line the program always saves a dated folder in `runs/fluid/`.
  Use `--seconds S` for the duration (default 10) and `--cpu` to force CPU
  simulation. It prints timing, density error after one second, sphere motion
  and, when enabled, spray measurements. **Only `fft_sim` uses `FFT_RUNS_DIR`.**
  A fluid run has `run.json`, `particles.bin` and `surface.bin`. Open it with
  `fft_fluid_render` or `scripts/blender_fluid.py`. `fft_app --replay` expects
  `animation.json` and cannot read these runs.

The Blender water is a **continuous surface**, rebuilt for every frame when the run is
saved: the particles become a scalar field on a grid (cell = half a particle spacing,
Zhu & Bridson: distance to the kernel-weighted mean of the nearby particles minus a radius)
and marching cubes extracts its zero level as a triangle mesh (`surface.bin`).
`scripts/blender_fluid.py` swaps that mesh into one `Water` object on every frame and gives
it a clear water material (full transmission, IOR 1.33, light blue absorption); the basin,
the keyframed ball, sun, sky and camera are set up around it, rendered with Cycles on the
GPU when available, otherwise with EEVEE. The water casts no shadow, so the pool floor stays lit through it.

### One ball, large fountain, three particle counts

`scenes/fountain_ball_h10.json`, `_h07.json`, `_h05.json`: the full basin, a fountain with
a nozzle of radius 0.14 m at 3 m/s (the basin drain is 0.3 m wide with a grate, so the pump gets
enough water and the ball cannot fall in) and one ball of half the water's density dropped
beside the jet. Only the resolution changes (epsilon scaled as 1/h²). 10 s each on an
RTX 2060 SUPER (`fft_fluid_render … --seconds 10`):

| h | water particles | GPU ms/step | × real time | CPU ms/step | density error (mean / worst) | surfaces | run size |
|---|---|---|---|---|---|---|---|
| 0.10 m | 6 144 | 1.65 | 2.5 | 14.9 | +0.7% / 46% | 4 s | 165 MB |
| 0.07 m | 19 044 | 2.22 | 1.9 | 28.9 | +1.3% / 60% | 11 s | 373 MB |
| 0.05 m | 49 152 | 4.29 | 0.97 | — | +2.6% / 81% | 30 s | 878 MB |

The GPU cost grows much slower than the particle count (8× the particles, 2.6× the time:
the small runs do not fill the GPU), the CPU about linearly. The mean compression grows at
finer resolution with this tuning (epsilon ∝ 1/h² softens the constraint a little more than
needed); the worst values are single particles where the jet lands. The ball floats at
every resolution; the current toward the drain carries it there at the finest one, where
it rides on the grate. Reconstructing the surfaces takes longer than simulating at the
finest resolution, and the runs are large (particles + meshes for 301 frames).

### Spray and mist (breakup model)

**Spray** is water that separates from the continuous liquid as small drops.
Each **parcel** represents a group of droplets of equal diameter travelling
together. **Mist** is the solver's name for drops that respond very quickly
to the surrounding air. The code tests a response time below 10 milliseconds
(about 57 µm diameter at the default density and air viscosity). The
[corrected fountain and jet experiments](validation/spray_drag/README.md#impact-corrections-implemented-second-iteration)
found no drops below 50 µm. We measured zero mist throughout four seconds
in each of the three small tests below. The [coarse river study](validation/spray_drag/README.md#surface-normals-near-solids-implemented)
reported 3.4 kg of mist in 99.5 tonnes of spray after eight seconds.

The rendering scripts also use the name `mist` for the white volume that
Blender draws for fine droplets. This is what makes the cloud in the film.
In our [lake fountain example](../README.md#the-white-cloud-over-the-lake),
only 24 of the 110,407 spray parcels in frame 110 were classified as mist.

**Check the fountain.** In `scenes/fountain_spray.json` the jet points straight
up. In `scenes/waterfall_spray.json` the pump feeds a channel above the pool.
`scenes/waterfall_tall_spray.json` has a higher drop. Each recirculates water.
To measure spray, save four seconds of the fountain without a window.

```bash
build/dev/fft_fluid_render scenes/fountain_spray.json --seconds 4
```

Read the `droplets` mass and parcel count in the summary. In one GPU run,
the last frame had about 5.06 kg in 197 droplet parcels and zero mist.
Counts vary between runs. See `frames[].spray` in `run.json` for every frame.
Both `fft_fluid` and `fft_app` draw one small white point per parcel.
The Polyscope replay in `fft_fluid_render` shows only the liquid.

For a Blender view of the fountain, replace this example with the **fluid**
folder just printed. This renders one frame two seconds into the run.

```bash
FLUID_RUN=runs/fluid/2026-12-22_13-37-28
blender --background --factory-startup --python-exit-code 1 \
  --python scripts/blender_fluid.py -- "$FLUID_RUN" --render "$FLUID_RUN/render" \
  --frames 61 61 --sky
```

**Model.** Enable `"spray": {"enabled": true}` at the top level of a fluid
scene or inside an editor scene's `water` object. See [the parameters](INTERFACES.md#fluid-scene-fft_fluid).
Each particle carries mass, a diameter d and stored breakup energy E_b.
It represents liquid or a spray parcel of w drops. Breakup transfers mass
and momentum between the two.
Parcels use pre-allocated free particle slots (`spray.slots`). The PBF constraint is mass
weighted, so light liquid particles move more.

- **Surface.** The exposed area of a liquid particle is A = c |∇c| m/ρ₀, with c the colour
  field (walls, bodies, the ground and the terrain count as liquid; the ground and the terrain as
  exact solid half-spaces, so a solid surface is not an interface). c is calibrated on a flat
  surface, so A is independent of resolution (a ball's area within 7% at h = 0.1 and 0.05 m).
  We model surface tension σ = 0.072 N/m as a continuum surface force (CSF), F = σ κ A n, with the curvature bounded by
  |κ| ≤ C_κ/h (`curvature_bound`, C_κ = 6.45). The finest liquid PBF carries is one particle of
  volume (h/2)³, whose sphere has 2/R = 6.45/h. Sparse clusters of one to three neighbours gave estimates up to 4 × 10⁵ 1/m
  (kicks up to 4.8 m/s) without it; resolved liquid stays below the bound at the physical σ.
- **Energy.** dE_b/dt = η_a (1 − We_c/We)₊ · drag power − E_b / t_relax, plus η_c of the
  impact energy when water lands on water or a solid. For bulk liquid that is the kinetic
  energy the PBF step actually removed from the particle (less the step's ½m|g dt|²). Drag uses Schiller–Naumann C_D in still
  (or moving) air, a = −(3ρ_a C_D / (8ρ_w r))|U|U with r the radius of one droplet. Drag is
  integrated in substeps, exactly for a frozen rate, with a predictor–corrector. Parcels move by
  ∫U dt, so mist travels its stopping distance. The drag power is the kinetic energy the drag
  actually removed. Below We_c it feeds nothing: surface tension holds the load elastically.
  η_a = 0.01 comes from Pilch–Erdman breakup times. The
  [spray study](validation/spray_drag/README.md) traced excessive mist in an
  earlier model to impacts between liquid particles. The corrected model uses
  the energy lost in those impacts.
- **Breakup.** For exposed, thin liquid the trigger is an aerodynamic Weber
  number We_a above 12. This number compares air forces with surface tension.
  Drops hitting liquid or a solid can also splash when the impact parameter
  K = We·Oh^-0.4 exceeds 657. Here We, Oh and Re are the Weber, Ohnesorge and
  Reynolds numbers. Mundo et al. give Oh·Re^1.25 > 57.7, equivalent to
  K > 57.7^1.6. The target size is d_stable = We_c σ/(ρ_a U²), or, for parcels hitting liquid or
  a solid, the impact size d (K_crit/K)^(1/1.2). Bulk liquid uses only d_stable: a PBF particle
  is not a drop, so K with its diameter has no meaning. The mass shed is limited by the energy:
  each kg costs 6σ/(ρ d) of new surface, plus the kinetic energy of the parent–child velocity
  split. A parcel splits into N ≤ min((d/d_target)³, max_children) drops (not rounded up), one numerical
  split at a time with Δv = L Δx (L the velocity gradient), and only if the surface and
  kinetic energy fit the budget. Drops never get smaller than `min_diameter` (10 µm).
  They never get larger than d_max either (next point).
  Detached water leaves with the local liquid velocity (kernel average over the neighbours),
  not with the particle's own. A single PBF particle can carry a brief correction spike, for
  example where the pump inserts water. A droplet keeping that spike flew at 11 m/s from a
  4 m/s fountain. The spike's momentum stays in the liquid.
- **Largest droplet.** A falling drop is stable up to about d_max = 3 l_c ≈ 8.1 mm, with
  l_c = √(σ/((ρ_w − ρ_a) g)) = 2.71 mm the capillary length. At terminal velocity drag
  balances weight, ½ρ_a U² C_D πd²/4 = (ρ_w − ρ_a) g πd³/6, so We = ρ_a U² d/σ =
  (4/3) d²/(C_D l_c²), and We = We_c gives d_max = l_c √(3 We_c C_D / 4). With We_c = 12
  (diameter based, as above) and C_D ≈ 1 (an 8 mm drop falls at about 9.2 m/s,
  Gunn–Kinzer) that is 3 l_c. The literature agrees: capillary-gravity wave stability gives
  about 8.5 mm (Komabayasi et al.); drops up to about 10 mm survive in the lab only briefly;
  Villermaux & Bossa (2009) find that drops of 6 mm and more shatter, about the largest
  raindrops observed. Radius-based papers quote We_c ≈ 4–6; this is the same criterion. A
  parcel whose d exceeds d_max (from coalescence, a whole particle detaching, or a splash)
  becomes w' = w (d/d_max)³ drops of d_max, with the same mass and velocity, and the shedding
  and splash target sizes are capped at d_max. The new surface, at most 6σ/(ρ d_max) ≈
  0.054 J/kg, is not charged to E_b. d_max follows `weber_critical` and the scene's gravity
  unless `max_diameter` (m) is set; without gravity there is no limit. Before this limit the
  four-rivers scene carried several tonnes of water in "drops" larger than 5 cm.
- **Solids.** Droplets that touch a solid or the ground wet it and stop sliding along it (they
  keep only their motion normal to the surface). Without this, small parcels slid metres
  across the ground.
- **Reintegration.** A parcel deposits its mass and momentum into the liquid near it (spread
  over the neighbours' kernel weights) when it touches the liquid or enters dense water and is
  not receding. Above the splash threshold, part of it bounces back. Dense, calm spray
  becomes liquid again, and so does a film on a solid that holds at least half a particle.
  Parcels coalesce in pairs (O'Rourke, K = π(r_i + r_j)²|Δv|E).
- **Output.** `water.bin` (`FFTWATR2`) holds the liquid and parcels. In fluid
  runs `run.json` records the mass of liquid, droplets, mist and drained water.
  Both Blender importers use `scripts/blender_spray.py`. By default, droplets
  at least 1 mm across can appear as refractive spheres, up to 32 per parcel.
  The remaining drops form a white volume that scatters light, including any
  large drops above the cap. The volume uses extinction σ_ext = 2 Σ w πd²/4
  per unit volume. Blender stores it in an OpenVDB grid for each frame and
  renders it at 2% density by default. In `blender_fluid.py` use `--mist-density`
  to adjust this. At full density the cloud obscures the jet. Spread, anisotropy and
  density were tuned by eye on the spray fountain. `--sky` adds a physical sky for
  reflections. Omit `--frames 61 61` above for the full animation.

Tests (`tests/test_spray.cpp`, CPU and GPU): a still pool does not fragment; a drop falling
in vacuum does not break up; 4 mm drops break up at 30 m/s and not at 5 m/s; a stretched jet
forms drops; a jet into a pool splashes; d_max is 3 l_c = 8.13 mm and a 5 cm parcel splits
into d_max drops with its mass and velocity unchanged (no limit without gravity); drops returning to a pool rejoin it with their exact
mass; a closed fountain keeps its mass; spray that rejoins the liquid on the ground (or a particle
that splits there) is lifted to its contact height and not launched; the CSF curvature of a close
pair stays within C_κ/h and a resolved ball's tension is unchanged by that bound. Single droplets from 10 µm to 4 mm decay and travel as
the drag law says (within 2%). A 1 mm drop reaches its Schiller–Naumann terminal velocity. Drag
work and impulse equal the kinetic energy and momentum lost. Vacuum and subcritical drops gather
no aerodynamic energy. The reservoir ledger closes in a jet hitting a pool. Test scenes: `scenes/fountain_spray.json` (4 m/s jet)
and `scenes/waterfall_spray.json` (a 1.4 m waterfall into a small pool). 4 s at h = 0.1 m,
about 2.1 ms/step on the GPU; the total mass stays constant (760.565 / 713.030 kg).

Bulk liquid no longer uses K_crit; parcels hitting surfaces still do. In the fountain study
(`build/dev/fft_spray_study fountain`, 3 s, h = 0.1) the spray fraction is 0.08 / 0.03 (CPU / GPU) at
3 m/s and 0.33–0.46 at 6 m/s, with d32 1.5–3.7 mm and no mist below 50 µm. Before the impact
correction it was 0.33–0.41 with mist. See [spray validation](validation/spray_drag/README.md).
The CSF curvature estimate is unreliable on sparse liquid: two nearly coincident particles got a
curvature up to ~8000× too large and sideways kicks of up to ~5 m/s. It is now bounded by
|κ| ≤ 6.45/h, which leaves kicks below 6 mm/s ([spray validation](validation/spray_drag/README.md), "Curvature
bound"). The ground and the terrain count as liquid in the surface normal, like the basin's wall
particles (an implicit wetting assumption: the free surface is seen to continue along the solid,
and there is no contact-line force); before, the normal's part towards them was dropped, so a film
on the ground had no exposed area ("Surface normals near solids" there).
Sheets and jets thinner than ~5 particles follow the PBF cohesion's dt scaling ([sticky
water](#sticky-water-and-cohesion)), not the spray model: a 3 × 3 stretched jet gives 1.0 spray
at dt = 1/240 and 0.39 at 1/480, while the tested 5 × 5 and 7 × 7 jets gave at most 6.5% on the CPU.

## 5. The deformable labs: `fft_deform` and `fft_deform_fluid`

Both labs open a Polyscope window and wait for **Play** or **Step**.
`fft_deform` builds a ball and floor in C++ and rejects any argument.
`fft_deform_fluid` adds one soft fruit to the still pool in `scenes/deform_basin.json`.
An optional fluid scene supplies the basin solids, initial water block, gravity,
timing and water properties. The lab [sets up its own fruit](../apps/deform_fluid_lab.cpp)
and [omits the file's rigid spheres, pump, active drain and spray](../src/model/DeformableSimulation.cpp).
An unplugged hole in the floor can still let water escape.

The default solver calculates deformation relative to each tetrahedron's
rotation and can model permanent changes of shape (plasticity). It is also
used in [coupled scenes](#everything-together-water-soft-fruit-rigid-bodies-and-flies).
The labs offer a second solver, [TLED](#tled-niftysim-total-lagrangian-explicit-dynamics),
which uses explicit steps and nonlinear materials on the CPU or GPU.

```bash
build/dev/fft_deform                                  # ball above the ground, optional weight
build/dev/fft_deform_fluid                            # ball dropped into the water basin
build/dev/fft_deform_fluid scenes/deform_basin.json   # default file (fft_fluid format)
```

Both have **Timestep (restarts)** ([Timestep in the labs](#timestep-in-the-labs); in
`fft_deform_fluid` also the water's PBF iterations and viscosity) and **Camera and video**
([cameras and recording](#replay-cameras-and-videos)).

### Drop and load a ball

`fft_deform` shows a ball (radius 0.15 m, 127 vertices, 560 tets) dropped from 0.5 m onto
the ground.

- **Play / Step / Reset (drop the ball)**, real-time pacing as in the other apps.
- **Solver (live)**: *Corotational implicit (plasticity)* or *TLED explicit (NiftySim)*; for TLED the
  constitutive model (neo-Hookean, polynomial, Arruda–Boyce, transversely isotropic) and its
  parameters, a visco-hyperelastic Prony term (α, τ), the element (linear tet or
  nodal-averaged pressure tet), the integrator (central difference or explicit Newmark),
  the GPU, and the timestep safety factor; it shows the critical timestep and the number of
  explicit substeps per step. Switching keeps the current state.
- **Material (live)**: Young's modulus E, Poisson ratio ν (up to 0.499: ν = 0.5 would make
  the bulk modulus infinite; near it the solvers get slower, TLED needs ~10× the substeps),
  density, stiffness damping β,
  mass damping α, yield strength (0 = purely elastic), hardening H, friction μ. Changes
  apply immediately, also in the middle of a run; **Forget plastic deformation** resets the
  plastic state (the current shape stays).
- **Ball and mesh (restart)**: radius, drop height, icosphere refinement and tet layers
  (refinement 2 / 4 layers: 649 vertices, 3200 tets).
- **Timestep (restarts)** sets steps per second in multiples of 60 (default 240). See [Timestep in the labs](#timestep-in-the-labs).
- **Heavy weight**: mass, size; **Drop weight on the ball** drops a rigid box onto it
  (default 40 kg, 3× the ball), **Lift weight off** removes it. With **weight on a vertical
  guide (press)** (default) it moves like a press platen: only up and down, no tilting. Untick it
  to see why: a board on a free ball rolls off like a balance board.
- **Contact plate**: **Lower plate onto the ball** moves a rigid plate (NiftySim's analytic
  contact plate) down at 0.1 m/s until it squeezes the ball to 60% of its diameter; **Lift
  plate** raises it again.
- **View**: colour by von Mises stress or plastic strain; **Show tets (use a slice plane)** (add a slice plane
  in Polyscope's *View* menu to look inside).
- **Statistics**: height and width relative to the rest diameter (and the largest
  compression so far), volume change, largest stress and plastic strain, contact forces of
  the ground and the weight, kinetic / elastic / gravity energy and how much has been
  dissipated, with plots of the height and total energy.

Things to try: the default ball compresses by ~19% of its diameter on impact, bounces and
settles back to its resting shape. Drop the weight: the ball stays ~10% flatter while
loaded and springs back when it is lifted. Set the yield strength to 3e4 Pa and the
hardening to 3e4 Pa, reset, drop the weight: the ball flattens more, and after lifting it
stays ~10% flatter (permanent deformation). Switch to TLED and reset: the ball bounces much
higher (no numerical damping) and rocks on the ground afterwards; set ν to 0.49 and compare
the linear tet with the averaged-pressure tet under the weight (the linear tet locks).

### Drop a fruit into water

`fft_deform_fluid` uses the fountain basin of `fft_fluid` full of still water
(`scenes/deform_basin.json`, drain plugged, fountain off, 6144 particles) and a fruit
(default 700 kg/m³, E = 1e5 Pa) dropped from 0.9 m. Same material panel as above, plus the
fruit's start position, speed and mesh, **Water on the GPU (restarts)**, **particle size h** (as in
`fft_fluid`: 0.04–0.15 m, same water and basin, spacing h/2, epsilon scaled by
(h_scene/h)²; restarts), the **water -> fruit share**
of the coupling, **Water colour by speed / by density error** (ρ/ρ₀ − 1, blue −5 %, white 0,
red +5 %, as in `fft_fluid`), **Water cohesion** ([sticky water](#sticky-water-and-cohesion)),
**Water outside the basin** (ground friction, optional removal;
[details](#water-that-leaves-the-basin)), **Show the fruit's water particles** and **Show the
water force on the vertices** (arrows). Statistics: water surface (the height below which 98 % of the water
away from the fruit lies, plus half a spacing), fastest water particle (splash), how much
of the fruit is under water against Archimedes, the water's force against the weight and
ρgV, deformation and energies. Light fruit floats and dense fruit settles near the floor. The
solver panel is the same as in `fft_deform`; the water coupling works with both solvers.

Particle size, measured (fruit 700 kg/m³, Archimedes: 70 % under water; 6 s):

| h (m) | water / fruit particles | 240/s × 4 (default) | accurate water (240/s × 8 or 480/s) |
|---|---|---|---|
| 0.15 | 1.8 k / 160 | 61 %* | |
| 0.10 (scene) | 6.1 k / 160 | 67 %, water +0.9 % | 65–67 % |
| 0.07 | 19 k / 640 | 65 %, water +1.7 % | |
| 0.05 | 49 k / 640 | 70 %, water +3.5 % | 75–79 %, water −0.1…+1.5 % |
| 0.04 | 96 k / 1440 | 69 %, water +4.8 % | 78 %, water +0.5 % |

\* old surface measure. Smaller h compresses the water more at the default timestep (raise
the iterations or the steps per second, see [Timestep in the labs](#timestep-in-the-labs)).

#### Fruit particle density

**Set it to 1.5 for h ≤ 0.07.** The fruit takes part in the water
through two layers of particles on its surface triangles. Under **Coupling**,
**fruit particle density (restarts)** sets the number per spacing along each
triangle side (`tuning.deformable_sampling` in the file).
At the default 1 they are about one spacing apart, and water is kept one spacing from each,
so water settles in the dips between them. At small h that shows: drops stick to the fruit
above the waterline and pull it down. Measured at h = 0.05, 240/s × 8 (accurate water):

| fruit particle density | under water (Archimedes 70 %) | drops stuck on the fruit | fruit particles | 6 s simulated |
|---|---|---|---|---|
| 1 (default) | 79 % | 29 | 640 | 4.0 s |
| 1.5 | 70 % | 0 | 1720 | 4.3 s |

A rigid sphere of the same size and density (analytic surface, `fft_fluid`) floats at
69–70 % there. At h = 0.045 and 240 × 4 the fruit with 1.5 floats at 68 %, nothing stuck.
1 stays the default because at the scene's h = 0.1 (the fruit is then only 3 spacings in
radius) 1.5 gives a held, fully submerged sphere ~13 % more force than ρgV, while the
[CPU buoyancy check](../NOTES.md#how-we-checked-it) at 1 measured 1.1 % above ρgV.

### How the deformable solver works

`DeformableBody` (mesh, positions, velocities, lumped masses, plastic state),
`DeformableSolver` (the FEM step), `DeformableContact` (ground, static boxes and rigid
bodies) and `DeformableSimulation` (the step order used by both apps and the tests). Every
step (exactly `timestep` long):

1. For each tet: deformation gradient F = D_s D_m⁻¹, its rotation R (polar decomposition,
   via SVD), corotated small strain ε = B (Rᵀx − X). Elasticity is linear in the rotated
   frame, so a turning fruit has no artificial stress.
2. Plasticity (yield strength > 0): von Mises yield σ_vm > σ_y + H·α → radial return moves
   the excess into the plastic strain ε_p (α grows: linear isotropic hardening). The stress
   uses ε − ε_p, so unloading leaves a permanent deformation.
3. Element stiffness K_e = V Bᵀ E B (E from Young's modulus and Poisson ratio), rotated
   R K_e Rᵀ, assembled into a sparse global K; elastic forces f = −R K_e (Rᵀx − X) + R V Bᵀ E ε_p.
4. Backward Euler on M ü + C u̇ + K u = f_ext with Rayleigh damping C = αM + βK:
   (M + dt C + dt² K) v′ = M v + dt (f + f_ext + M g), x′ = x + dt v′.
5. Contacts are constraints of that solve: a vertex that would end up inside the ground, a
   static box or a rigid body gets its normal velocity fixed so it lands on the surface
   (filtered conjugate gradient, Baraff & Witkin 1998). New contacts stick (static
   friction); beyond μ times the normal impulse they slide; pulling contacts are released;
   repeated until the set of contacts settles. A rigid body gets the opposite impulse.
   (Projecting vertices out after an unconstrained implicit solve does not work: the
   solve then lets the whole ball follow its contact vertices into the ground, and it
   rests squashed.)
6. With water: the coupled PBF step (below).

**Water coupling.** Two layers of body particles, half and one and a half spacings inside
the fruit's surface, are embedded in its tets (barycentric weights) and follow the
deformed mesh. They count in the water density like the rigid spheres' particles, and
water keeps one spacing away from them. The reaction of every correction they cause is
summed per particle (fixed-point atomics, CPU and GPU), spread over the tet's four
vertices with the same weights, and changes the vertices' velocities and positions after
the step, so momentum goes both ways and the pressure acts locally (it can squash the
fruit). Measured (`tests/test_deformable_fluid.cpp`): buoyancy on a held fruit within ~1% of
ρgV (CPU and GPU), a 500 kg/m³ fruit floats ~43% submerged (Archimedes 50%) after a splash
of ~2 m/s, a 1500 kg/m³ fruit sinks and rests, its volume ~4% smaller under the water
pressure (−p/K ≈ 3%). A thin film remains beneath the sunken fruit. In the
[CPU sinking test](../tests/test_deformable_fluid.cpp) at h = 0.1 m, the bottom of the
fruit rested 22 mm above the floor, just under half a particle spacing (25 mm).
The solver applies the water's reaction to the fruit vertices once per step and
to rigid spheres at each PBF iteration.

**Numbers.** Backward Euler damps fast vibrations: with 240 steps/s the default ball
bounces back to ~1/10 of its drop height; more steps per second keep more of the bounce.
With 127 vertices the resting ball sags ~7% of its diameter (a point-like contact on a
coarse mesh); finer meshes sag less. One step of the default ball takes about 3 ms on the CPU.

### TLED (NiftySim): total Lagrangian explicit dynamics

`TledSolver` implements the solver of *NiftySim: a GPU-based nonlinear finite element
package for simulation of soft tissue biomechanics* (Johnsen, Taylor et al., Int J CARS
10:1077–1095, 2015) for the same `DeformableBody`. It is geometrically exact (large
rotations and strains) and materially nonlinear. The per-element and per-node code is in
`TledKernels.hpp` and runs on the CPU (double) and in CUDA kernels (`TledGpu.cu`, float).
One explicit step is the paper's Algorithm 1:

1. **Element loop** (total Lagrangian: the shape-function derivatives ∂h of the rest mesh
   are computed once): F = I + Σ Uᵢ ∂hᵢ; the second Piola–Kirchhoff stress
   S = 2 ∂Ψ/∂C of the material (`HyperelasticMaterial`); the element forces
   f = V ∂h S Fᵀ, stored per element. The **nodal-averaged pressure tet** (the default)
   first averages J = det F over each node's elements (volume-weighted) and uses
   F̃ = (J̃/J)^⅓ F with the element mean J̃. This avoids the volumetric locking of the
   linear tet.
2. **Node loop**: R_eff = M g + f_ext − R_int (gathered from the element slots, no
   atomics; the GPU layout of the paper's Fig. 6), then the **central difference** update
   Uₙ₊₁ = A R_eff + B Uₙ + C Uₙ₋₁ (eqs. 10–11) or the **explicit Newmark** update (eq. 12).
   Damping is mass-proportional only, D = α_D M (α_D = *mass damping α* in the panel).
3. **Contacts** (prediction–correction): a predicted vertex inside the ground, a box, a
   plate or a rigid body gets Heinstein's explicit Lagrange-multiplier force
   f = −n β_s m_s g / dt² (eq. 23), with β_s = m_m / (m_s + m_m). Here m_m is the
   obstacle's mass along n; it is infinite for the ground, boxes and plates, which gives the
   −g n correction of eq. 22. The force goes into a second evaluation of the update formula.
   Rigid bodies get the opposite impulse. Coulomb friction is added the same way: the paper
   mentions friction only for its mesh contacts and gives no formula.
   **Contact plates** (`ContactPlate`) follow the paper's Algorithm 2.
4. **Dirichlet constraints** (`TledSolver::fix`) are substituted at the end of the step.

Explicit steps are stable only below the critical timestep, estimated as the smallest
element altitude divided by the dilatational wave speed √((κ + 4μ₀/3)/ρ). Each
`DeformableSimulation` step runs as many substeps as needed to stay below
*timestep safety* × that estimate (default 0.5; 8 substeps of the default ball at 240
steps/s). The rigid bodies and plates move with the substeps; the water steps once per
step.

**Materials** (paper appendix), with μ = E/(2(1+ν)) and κ = E/(3(1−2ν)) from the panel:
- **neo-Hookean**: Ψ = μ/2 (Ī₁−3) + κ/2 (J−1)².
- **polynomial** (N = 2): C₁₀ + C₀₁ = μ/2, plus C₂₀, C₁₁, C₀₂, D₁ = 2/κ and D₂.
- **Arruda–Boyce**: locking stretch λ_m, exactly as the paper's eq. 34.
- **transversely isotropic**: η/2 (Ī₄−1)² along a fibre direction a₀.
- **Visco-hyperelasticity** (eqs. 30–31): Prony series α(t) = α_∞ + Σ αᵢ e^(−t/τᵢ),
  separately for the isochoric and volumetric stress (up to 2 terms each). Internal
  variables are updated with backward Euler, qᵢ ← (dt Sₑ + τᵢ qᵢ)/(dt + τᵢ), and
  S = Sₑ − Σ αᵢ qᵢ. This is the material's own dissipation; a fruit-like default is
  α = 0.3, τ = 20 ms.

TLED has no elastoplasticity, so it refuses materials with a yield strength (the panel
switches the yield strength off) and does not use the stiffness damping β.

**Measured** (`tests/test_tled.cpp`):
- **Stress formula**: S = 2 ∂Ψ/∂C for all four models (finite differences, error ≤ 4e-10).
- **Rigid motion**: zero internal force under a 143° rotation (1e-11 N) without a
  corotational frame.
- **Patch test**: exact under a large homogeneous deformation (interior forces 4e-13 N,
  Σ f Xᵀ = V P to 1e-15).
- **Cantilever, locking**: at ν = 0.49 the linear tet keeps 30% of its ν = 0.3 deflection
  and the averaged-pressure tet 79%.
- **Energy**: the undamped linear tet keeps its energy to +0.075% (falling as dt²).
- **Critical timestep**: a step at 3× the estimate diverges.
- **Visco-hyperelastic relaxation**: matches the analytic Prony curve to 0.01%.
- **Ball drop from 0.5 m**: 26% compression, rebound of the centre to 0.40 m, energy never
  grows, back to its resting shape.
- **40 kg weight**: 12% compression that holds while loaded, contact force 392 N = its
  weight, recovers to 98.7% when lifted.
- **Contact momentum**: kept exactly in contact with a free rigid sphere.
- **Plate**: plate and ground forces balance.
- **All models and both integrators**: a dropped ball comes to sit on the ground.
- **Floating**: a 500 kg/m³ TLED fruit floats 46% submerged.
- **GPU = CPU**: within 0.4 mm after a 2 s drop.

**Speed**:

| Ball | TLED, CPU | TLED, GPU | Corotational |
|---|---|---|---|
| default (560 tets) | 1.2 ms per step | 3.9 ms | 2.9 ms |
| 3200 tets | 14 ms | 16 ms | 34 ms |

The GPU uploads the positions and downloads the prediction every substep, because contacts
and constraints run on the CPU. That only pays off for much larger meshes.

**Limits**:
- Nothing damps rolling except the material's viscosity, so a TLED ball that landed
  off-centre rocks and rolls for a while.
- The averaged-pressure tet's forces are not exactly the gradient of an energy; it keeps its
  energy only approximately (within ~6%).
- Not implemented from the paper: hexahedra with hourglass control, membranes and shells,
  reduced-order modelling, mesh–mesh and self contact (BVH), and the XML/VTK front end.

## 6. Saved runs

Each run saved by `fft_sim` or `fft_app` gets a folder named by date and time (`<run>` below, e.g.
`2026-11-09_20-53-26`); earlier runs are never overwritten:

```
runs/<run>/
  scene.json       exact starting scene used (open it with fft_app or fft_sim to rerun)
  animation.json   the outcome: timestep, and per frame its simulated time and every body's pose, radius and mass
  water.bin        the water particles per frame (if the water solver ran)
  terrain.json     terrain mesh for four-rivers runs
  surface.bin      the water surface mesh per frame (after fft_surface, rendering only)
  render/          PNG frames (Blender background render only)
  blender.log      Blender output (after opening the run in Blender)
```

`runs/` is local and ignored by git, so runs never go to GitHub; copy a run elsewhere to
share it. To free space, remove only run folders you no longer need.
The editor may reuse `runs/latest/` and `runs/.current/`. Only `fft_sim` uses
`FFT_RUNS_DIR` to place new runs on another disk. Wait for `Saved run to` before
opening the folder. For [fluid runs](#fluid-runs-and-the-blender-water-surface-fft_fluid_render)
use the fluid importer instead.

To open a saved run in Blender from the terminal (window):

```bash
WAYLAND_DISPLAY= blender --factory-startup --gpu-backend opengl \
  --python scripts/blender_import.py -- "$RUN/scene.json" "$RUN/animation.json"
```

…or render its PNG frames without a window:

```bash
blender --background --factory-startup \
  --python scripts/blender_import.py -- "$RUN/scene.json" "$RUN/animation.json" \
  --render "$RUN/render"
```

Blender can render with Cycles or EEVEE. The importer tries Cycles on the
NVIDIA GPU first, using OptiX then CUDA. Under WSL it tries CUDA first
because we saw an OptiX error while rendering. If neither works at setup,
it selects EEVEE. The line `FFT: render settings` shows the settings in use.

- `--cpu` selects Cycles on the CPU. `--optix` and `--cuda` set which GPU
  backend to try first. `--samples N` changes the default 64 Cycles samples.
- Cycles uses OpenImageDenoise with colour and surface normal information.
  `--no-gpu-denoise` keeps denoising on the CPU. `--persistent` keeps static
  geometry between frames.
- `--resolution W H` sets the image size (default 1280 × 720).
  `--camera X Y Z TX TY TZ` sets the camera and target coordinates.
  `--lens MM` selects its focal length (default 32 mm). `--sky` adds a sky.

`--fly-look plain|eyes|fruitfly` (default `eyes`, `scripts/fly_look.py`, rendering
only) gives flies red compound eyes (`fruitfly`: also an amber banded body and folded wings) and turns the
head smoothly towards the direction of flight (`TURN_TAU`, `TURN_RATE_MAX`); `plain` is the plain sphere
with the simulated rotation. The **hero fly** is the fly given the detailed body and wings
for close shots. `--hero-fly ID` selects it regardless of `--fly-look`.
In the film this is the **market fly**, `fly-bazaar`. `--no-mist` keeps
the large drop spheres and omits the white spray volume for quick drafts.
Building an uncached volume takes about a minute per frame on our laptop.
The film uses two recordings. The **intro run** includes the initial wait.
The **main run** starts with the flies moving.
`--camera-track FILE --track-run intro|main [--track-range A B] [--track-step N]` renders
through a camera track such as `scenes/video/final_cut_v3.camera.json` (entries `out`, `run`,
`run_frame`, `position`, `target`, `fov`): for every entry of that run (only `out` in A..B, every
N-th) it sets the run frame, places the camera at `position` looking at `target` with the vertical
field of view `fov` (the same framing at any 16:9 size) and writes `<render dir>/cut_<out, 6
digits>.png`; entries whose file exists are skipped, so an interrupted job resumes (`--overwrite`:
render them again). See [Render in Blender](../scenes/video/README.md#5-render-in-blender). `animation.json` is read as
a stream and only the run frames to render (`--frames` or the track) are kept, with every body's
state there (and all frames' fly positions, for the smoothed heads): for the 3.3 GB main run of the
video, reading takes about 45 s and a Blender process rendering 100 frames peaks at 7-9 GB; with
neither option the whole run is kept. Blender draws each soft fruit from its deforming surface mesh.

You can precompute the surface of a four-rivers run outside Blender. This leaves
the simulation unchanged. Blender then only loads it per frame; render
time per frame stays about the same (see [Interfaces](INTERFACES.md)). Leave out
`surface.bin` for the film so the closing shot can filter stray particles.

```bash
build/dev/fft_surface "$RUN"    # writes surface.bin in the run folder
```

## 7. VS Code

In WSL, open the repository in a WSL window. Use the C/C++ extension for debugging.

- **Ctrl+Shift+B**: build and test (task *FFT: Build and test*). Task *FFT: Run regression
  tests* runs only the tests.
- **Run and Debug** → **Fruit Fly Town: editor**: `fft_app` in the debugger.
- **Run and Debug** → **Fruit Fly Town: Headless simulation**: `fft_sim` on
  `contact_lab.json` in the debugger (saves a run).

## Units

Metres, kilograms, seconds, Z up, quaternions w,x,y,z. Rotations are edited as XYZ Euler
angles in degrees.

## Repository map

One class per `.hpp/.cpp` pair so people can work in parallel:
`src/solvers/` RigidBody/Fluid/Deformable solvers; `src/materials/` Rigid/Fluid/Deformable
materials; `src/agents/` fly control; `src/interactions/` bites; `src/model/` scene and
simulation loop; `src/io/` JSON; `apps/` executables (`fruit_fly_town.cpp` = editor,
`simulate.cpp` = terminal `fft_sim`, `spray_study.cpp` = `fft_spray_study`,
`fluid_render.cpp` = `fft_fluid_render`, `surface.cpp` = `fft_surface`, `fluid_lab.cpp` = `fft_fluid`, `deform_lab.cpp` =
`fft_deform`, `deform_fluid_lab.cpp` = `fft_deform_fluid`, `deform_view.hpp` their shared
panel and drawing);
`apps/camera_video.hpp` cameras and video recording (editor replay and labs), `apps/replay_view.hpp` the editor's replay,
`apps/step_settings.hpp` the labs' timestep panel, `apps/scene_view.hpp` drawing the bodies and the basin in Polyscope,
`apps/world_view.hpp` drawing water and soft fruit (live and replay);
`src/model/SceneWater.cpp` the scene's water (coupled bodies, fountain), `src/model/SoftFruits.cpp` soft fruit in the scene,
`src/io/WaterFrames.cpp` water.bin of runs; `scripts/make_test_town.py` the whole-scene test (`scenes/town_test.json`);
`scripts/blender_import.py` Blender renderer; `scripts/assets/` models such as the basin;
`src/solvers/FluidGpu.cu` + `include/fft/solvers/FluidKernels.hpp` the GPU/CPU fluid phases;
`src/solvers/TledGpu.cu` + `include/fft/solvers/TledKernels.hpp` the GPU/CPU TLED loops;
`src/solvers/BoxContact.cpp` box-box contact points; `scripts/rigid_validation.py` analytic
checks of the rigid solver;
`tests/` one regression suite per module; `docs/` interfaces, plan, `RIGID_BODY.md` (rigid physics
and references), `validation/` and the early prototype diagram `run-graph.html`.

## Four rivers showcase

`scenes/four_rivers.json` is the terrain and tower scene from which we made
[the full village](#the-village). Both are large. To inspect the terrain,
open `build/dev/fft_app scenes/four_rivers.json` and leave it paused. The
catchment is 220 m across, rising from a flat southwestern meadow (reserved
for the towers) to a 26–30 m rocky ridge in the west and northwest. Rivers run
nearly level with their banks. The 12 m wide west river slows on an almost flat
reach, falls 10 m from a horseshoe rock lip into an 18 × 14 m plunge pool, then passes
through an 8 m outlet into the central 80 × 56 m lake (7 m deep, with a 10 m
drain pit at the centre). The brink curves 4 m upstream at its centre, with a
steep rock face over a 0.75 m horizontal transition into the plunge gorge.
Forty waterside rocks and sixty hillside boulders are bedded into the terrain,
so rigid bodies and PBF water collide with them. Their ellipsoid transforms are
exported in `terrain.json` for rock models; tower sites and the fruit route stay clear.
Three 6 m wide rivers enter from the north, northeast
and southeast. At 0.2 m particle spacing the scene holds about 2 million PBF
particles; rectangular river heads span each channel's cross-section, and the
terrain applies the water's ground friction, so the rivers stay full. The
lakebed intake is a steady sink (a per-step drain budget equal to the heads'
mean discharge), so it does not send pressure rings to the lake surface.
In the middle of the lake a 15 m jet rises, ringed by eight jets on a 13 m
circle that arc in at 45 degrees; their nozzles are submerged and they are fed
by the same intake. A run
writes about 0.9 GB of water frames per simulated second. The lakebed intake returns actual PBF particles to the river heads.
For a short run, reduce **Settings** → **Frames**, select **Blender (RTX)**
and use **Simulate and open in Blender**
to inspect the terrain and scrub the water animation. For large scenes use `fft_sim` to stream the frames to disk. The command
`FFT_RUNS_DIR="$HOME/fft-runs" build/dev/fft_sim scenes/four_rivers.json all` writes to
`~/fft-runs/`. Using `fluid` in place of `all` disables fly steering and biting. The scene's `water` section can add `"spray"`
(water breaking into droplets, see [Spray and mist](#spray-and-mist-breakup-model)) and `"lake_jet_scale"` (factor on the
lake jets' speeds); top-level `"terrain_options": {"waterfall_drop": 15}` changes the west
waterfall's 10 m drop ([INTERFACES.md](INTERFACES.md)). `"lake_scale": 0.5` in the same object halves the
lake's length and width (same depth): the rivers run on to the smaller shore across flat dry
ground (about 41% of the default seeded water).

### Water and spray studies

These two editor scenes simulate eight seconds of water on the four-rivers
terrain (241 frames), with no buildings or flies. Both include the waterfall
and a lake fountain with a central jet and eight more around it.

- `scenes/four_rivers_spray_coarse.json` has a smoothing radius of 0.4 m,
  about 2 million liquid particles and room for 400,000 spray parcels.
  Our RTX 5080 laptop took 2 min 19 s and wrote about 6.9 GB. Follow the
  [lake fountain example](../README.md#the-white-cloud-over-the-lake) to simulate,
  replay and render frame 110. That frame took about 75 s, including 56 s
  to build the white spray volume.
- `scenes/four_rivers_spray_fine.json` uses a smoothing radius h of 0.3 m,
  epsilon 1500 (0.1/h)² and 120 steps/s. It has about 4.8 million liquid
  particles, room for 900,000 parcels, a 15 m waterfall and 1.25 times the jet
  speed. It took about 19 minutes and wrote a 16 GB `water.bin`.

To render the first ten frames of the finer scene, first compute the run.

```bash
FFT_RUNS_DIR="$HOME/fft-runs" build/dev/fft_sim scenes/four_rivers_spray_fine.json fluid
```

Set `RUN` to the folder printed after `Saved run to`. Both scenes set
`"towers": false`, but the [run writer](../src/io/SceneIO.cpp) still saves
a static model when the terrain has no simulated towers. The [Blender script](../scripts/lake_render.py)
loads it if `towers.json` exists. Rename it once in the run folder to leave
the towers out of the picture.

```bash
RUN="$HOME/fft-runs/2026-12-23_15-30-00"
mv "$RUN/towers.json" "$RUN/towers_unused.json"
blender --background --factory-startup --python scripts/blender_import.py -- \
  "$RUN/scene.json" "$RUN/animation.json" --render "$RUN/video" \
  --frames 1 10 --camera 40 -70 40 -25 0 3 --sky --samples 48
```

Blender's memory grows by ~0.3 GB per frame here (spray points and mist volume), so render
in chunks of about 10 frames.
By default (rendering only) no mist is drawn inside the water and dilute mist fades as
rho_s / (rho_s + 10 kg/m^3); `--no-mist-mask` and `--mist-reference 0` turn these off, and
`--mist-spread 1` narrows the parcel clouds for close views; see "Mist rendering" in
[spray validation](validation/spray_drag/README.md).

### The village

**`scenes/four_rivers_village.json` is the main simulation.** Open it for
inspection and leave it paused. The blue mesh shows the initial water level.
Later arrivals can already appear at their starting positions in the editor.

```bash
build/dev/fft_app scenes/four_rivers_village.json
```

Follow the rivers to the lake, half the width and length of the one in
`four_rivers.json`. Look for six houses, three stone huts, a short tower,
the market hall, a well, two stalls, four footbridges, fences and lamps.
Five houses cross the meadow in a zigzag. Twenty roads connect the village.
Blender adds the paving and the crowns of the 27 trees. Only their trunks
are collision boxes. The lake has a smaller fountain (`lake_jet_ring` 0.8,
`lake_jet_ring_speed` 0.85). The water uses `h = 0.3` m, 120 steps per second
and spray. There are about 1.9 million water particles and 71,922 bodies,
including 12,001 for the village and its fruit.

**Time in the full scene**

- **0–18 s.** The water settles. Flies wait in place (`fly_start_time`).
- **18 s.** The flies set off. An apple rolls down the northwestern hillside.
  Each of seven brick towers has fruit on a sill. Three drifters weighing
  100–150 tonnes can bring towers down. The light drifter `fly-bazaar`
  starts near the south-east footbridge and heads for the market.
- **38 s.** The **super fruit** appears. All flies can see it at any distance.
  It is a soft ball of radius 1 m and mass about 2.56 tonnes. Its material
  has Young's modulus 1 MPa, Poisson ratio 0.3 and density 700 kg/m³, with
  zero damping. It starts at z = 31.7 m, moving roughly south at 14 m/s and down
  at 8 m/s. The first fly to eat it grows to a radius of 2 m.
- **63 s.** End of the scene, including the initial wait (1,891 frames).

The [film guide](../scenes/video/README.md) describes the two overlapping
runs we measured. We used the first 22 seconds with the wait and a separate
45-second run without it. In the latter the fruit arrives at 20 s, flattens
to about half its height and clears a hut by about 4 m. After three bounces
it lands in the lake around 27.5 s. It floats 10–13 m from the centre jet.
At 37 s `fly-bazaar` eats it and grows from 0.2 to 2 m in radius. This run
took about 5 hours and 46 GB (43 GB for `water.bin`). See [simulation limits](../NOTES.md#limits-visible-in-the-village)
for the late jet impacts and stray water.

The generator `python3 scripts/make_four_rivers_village.py` writes all three
village scenes and checks the fruit's path against the buildings and fountain.
They are already included. For a few frames of fly motion alone, open the
version without the wait, `build/dev/fft_app scenes/video/four_rivers_village_main_run.json`.
Choose **fly** under **Module** before pressing **Step**. This computes rigid
motion and steering without water, deformation or biting.

**Full calculation.** Allow about 6 hours and 65 GB on our RTX 5080 laptop
with 10 CPU cores, estimated from the two film runs. For the entire village
use the terminal solver. Set `RUN` to its printed folder before the second
command, which renders just the first ten frames.

```bash
FFT_RUNS_DIR="$HOME/fft-runs" build/dev/fft_sim scenes/four_rivers_village.json all
RUN="$HOME/fft-runs/2026-12-22_13-37-28"  # replace the timestamp
blender --background --factory-startup --python scripts/blender_import.py -- \
  "$RUN/scene.json" "$RUN/animation.json" --render "$RUN/video" \
  --frames 1 10 --camera 4 -46 15 0 0 3 --lens 35 --sky --resolution 1920 1080 \
  --hero-fly fly-bazaar
```

### Showcase assets

On its first showcase import Blender installs and enables BlenderKit, then
downloads the requested materials, models and lighting image (HDRI) into its per-user datafiles
cache. Internet access is needed for uncached assets. An existing installation
is reused. To supply the installer locally set `FFT_BLENDERKIT_ZIP` to the full
path of the official add-on ZIP visible to Blender. The ground blends the
BlenderKit grass (its anti-tiling on), mud (also a strip at the waterline), rock
and, on the banks, light moss (the grass images, lightened) with BlenderKit
stones; pavement roads join the meadow houses. Rock models are drawn over the
terrain's boulders, the pine over every `tree-*` body. Rendering only (no effect
on the simulation): pavement roads, 3D grass (BlenderKit garden-grass tufts
scattered by geometry nodes on open grass away from the houses, patchier towards
water, rock and roads) and wild grass clumps where the grass thins out.

## References

Rigid bodies (contacts, friction, impulses): see the reference list in
[RIGID_BODY.md](RIGID_BODY.md#9-references), mainly E. Catto, *Iterative Dynamics with
Temporal Coherence* (GDC 2005) and *Fast and Simple Physics using Sequential Impulses* (GDC 2006).

- M. Macklin, M. Müller. *Position Based Fluids*. ACM Transactions on Graphics 32(4)
  (SIGGRAPH 2013). [Preprint](https://mmacklin.com/pbf_sig_preprint.pdf). The water solver of
  `fft_fluid` and `fft_deform_fluid`.
- M. Macklin, M. Müller, N. Chentanez, T.-Y. Kim. *Unified Particle Physics for Real-Time
  Applications*. ACM Transactions on Graphics 33(4) (SIGGRAPH 2014).
  [doi:10.1145/2601097.2601152](https://dl.acm.org/doi/10.1145/2601097.2601152). Particle-based
  coupling of fluids with rigid and deformable bodies.
- Z. Zeng, H. Courtecuisse. *Efficient parallelization strategy for real-time FE simulations*.
  arXiv:2306.05893, 2023. [arXiv](https://arxiv.org/abs/2306.05893). Parallel (GPU) real-time
  finite element simulation.
