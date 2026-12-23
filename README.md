# Fruit Fly Town

Patrik Pesti and Botond Biebel · Group R · ETH Zürich · Physically Based Simulation in Computer Graphics

Flies chase fruit through a village. Some are heavy enough to knock down a tower.
We simulate rigid bodies that keep their shape, water as moving particles
(Position Based Fluids) and soft fruit that can squash (finite elements).
We call the code that computes each kind of motion a **solver**. The same
C++ program steers the flies and shrinks the fruit as they bite.

A scene file describes the starting conditions.
**Our main simulation is [scenes/four_rivers_village.json](scenes/four_rivers_village.json).**
Four rivers feed a lake surrounded by houses, bridges, a market and brick towers.
Computing all 63 seconds would take **about 6 hours and 65 GB** on our laptop.
**Play** starts the simulation. We recommend opening the village just to look
around. **Leave it paused and don't press Play.** Use the short tests below
to see how the rigid bodies, water, soft fruit and flies move.

## Setup

Follow [Setup](docs/SETUP.md) for Ubuntu 24.04 or 26.04, including the
Windows Subsystem for Linux (WSL).
The setup scripts already build the programs. If the dependencies are installed,
you can build them yourself from the project root.

```bash
bash scripts/build.sh --no-tests
```

Run the examples in Bash from the same directory, one at a time. The windows use
Polyscope, our interactive 3D viewer, and need a desktop with OpenGL.
**Headless** means without a window. A **frame** is the state of the scene
at one instant. A **run** is the sequence of frames computed from a scene.
A **replay** shows those frames again without computing the physics.
A **lab** is a separate program for trying one part of the simulation.
We use Blender 5.2.3 to render the frames, turning them into images.

## What to run

[Short tests](#short-tests) · [White cloud over the lake](#the-white-cloud-over-the-lake) · [Replay](#replay-a-saved-run) · [Blender test](#check-blender-on-the-tower) · [Village tour](#the-full-village)

### Which program opens which scene?

Scenes are JSON text files in `scenes/`. There are **two kinds**, and each program
reads only one kind. Some programs need no scene file at all.

| What you open | Programs | Scenes |
|---|---|---|
| **Editor scenes**: bodies (bricks, fruit, flies), sometimes with water | `fft_app` (window), `fft_sim` (no window) | Rigid body tests, fly tests, plank towns, the coupled test town, the four-rivers scenes and the full village |
| **Fluid scenes**: a water basin, sometimes with spheres, a jet or spray | `fft_fluid` (live), `fft_fluid_render` (saves a run for replay and Blender) | Still pool, floating spheres, splash, fountains, fountain with a ball, spray tests |
| **Fluid scene, pool only** | `fft_deform_fluid` (soft fruit dropped into water) | Starts with `deform_basin.json` and uses its own fruit |
| **No scene file** | `fft_deform` (soft ball test), `fft_spray_study` (spray experiments, prints tables) | Built in |
| **A saved run folder** | `fft_app --replay` (replay), `fft_surface` (water surface for Blender) | Any run saved by `fft_sim` or the editor; `fft_surface` needs one with water |

The [scene list](docs/SCENES.md) names every scene file, the command that opens it
and what to look for.

A program given the wrong kind of scene usually stops with a missing `basin` or
`bodies` error. One case is less obvious. Fluid scenes with spheres, such as
`float.json`, do load in `fft_app` and `fft_sim`, but only the spheres appear,
**without the basin or the water**.

In the editor and live labs, **Step** advances one frame and **Play** starts continuous
motion. **Pause** stops it. In `fft_app` leave **Renderer** on **Polyscope (debug)**.
**Module** selects which parts of the simulation to run. The default **all** uses everything
enabled in the scene. Drag to turn, right-drag to pan and scroll to zoom.
Only `fft_fluid_render` lets you pick a scene in the window. In the other
viewers, reopen the program to change files. **Spray** is water that breaks away
from a jet or pool as small drops called droplets. The simulation can run on the main
processor (CPU) or use the graphics processor (GPU) for water.

| Program | With no arguments | Other input |
|---|---|---|
| `fft_app` | Editor window with `contact_lab.json` (fruit, plank and fly). Press **Play**. | Pass an editor scene to open it paused. `--replay` takes a run folder and plays it in a loop. |
| `fft_fluid` | Water lab with `fountain.json`. Press **Play**. | Pass a fluid scene to change the basin, jet or spheres. |
| `fft_deform` | Soft ball above a floor. Press **Play**. | Built into the program. Takes no file. |
| `fft_deform_fluid` | Soft fruit above the pool in `deform_basin.json`. Press **Play**. | Takes a fluid scene for the pool. Supplies its own fruit and ignores the file's spheres, pump, active drain and spray. |
| `fft_fluid_render` | Window with a **Scene** menu, initially `deform_basin.json`. Pick a fluid scene and click **Simulate**. | A fluid scene on the command line starts a headless run and saves it. Default length is 10 seconds. |
| `fft_sim` | Prints usage. | Requires an editor scene. Computes and saves a run headlessly. The headless build places it at `build/headless/fft_sim`. |
| `fft_surface` | Prints usage. | Takes a saved editor run folder with water. Builds the water surface for Blender headlessly. |
| `fft_spray_study` | Runs all standard water breakup experiments on the CPU and prints tables. | Headless. Takes experiment names and optional `--gpu`, no scene file. Build with `bash scripts/build.sh`. |

### Short tests

Times below refer to motion in the scene. Water can take longer to compute,
especially on the CPU. The three live labs keep going until you pause them.

**1. Rigid bodies** · `build/dev/fft_app scenes/box_tower.json`

Press **Play**. Six bricks stand until a red ball hits near the top about
one second in. The sequence lasts about four seconds. Click **Reset** to start over,
then **Step** to inspect the impact.

**2. Water** · `build/dev/fft_fluid scenes/float.json`

Press **Play** and watch the three orange spheres for a few seconds. Two float
at different heights. The densest one, `stone`, sinks to the floor. To try the
fountain, start `build/dev/fft_fluid`, press **Play** and toggle **Fountain on**.

**3. Water with spray (quick test)** · `build/dev/fft_fluid scenes/fountain_spray.json`

Press **Play** for about four seconds. The pump sends drained water to a nozzle
above the centre of the pool. The jet shoots straight up at 4 m/s.
The blue balls show liquid particles.
The speed scale stays fixed, from pale blue at rest to dark blue at 4 m/s or more.
This coarse test produces only a few visible droplets. Look for tiny white
points around the jet. Each point marks a **parcel**, a group of equal-sized
droplets travelling together.

Each blue ball is 5 cm across, the spacing between particles at rest. The white
points have a radius of one eighth of that spacing. The jet can look like a
string of beads. Splashes settle on the ground and on top of the basin walls.
Spray drops stick where they land on a solid. The walls are
partly transparent, so water on the rim can look suspended in mid-air.

For a white cloud like the one in the film, try the [lake fountain](#the-white-cloud-over-the-lake).
To [measure the spray](docs/USER_GUIDE.md#spray-and-mist-breakup-model) without a window, run
`build/dev/fft_fluid_render scenes/fountain_spray.json --seconds 4`.
Look for the `droplets` mass followed by the parcel count in parentheses.
The program saves the run in `runs/fluid/`. The Polyscope replay in `fft_fluid_render` shows only liquid.

**4. Soft bodies** · `build/dev/fft_deform`

Press **Play**. The ball flattens on impact and bounces. After a few seconds
click **Drop weight on the ball**, then **Lift weight off**. Watch it recover.
For a soft fruit above still water, start `build/dev/fft_deform_fluid`.
Press **Play** and watch it dip and float over the next few seconds.

**5. Everything together** · `build/dev/fft_app scenes/town_test.json`

This is a 12-second test with one house and a fountain. Press **Play**.
Zoom in on the basin beside the house. In the first four seconds the crate
floats, the stone sinks, the soft plum squashes and the house falls. Look for
fruit shrinking as the flies bite. In a headless test with four CPU threads,
computing all 12 seconds took about 30 seconds.

**6. Flies** · `build/dev/fft_app scenes/fly_lab_open.json`

This scene has two kinds of fly. The **drifter** steers continuously.
The **thruster** moves in short flaps.
The drifter is the slightly larger of the two dark spheres.
Press **Play** and watch them eat the apple
and pear, then search in spirals for a plum beyond their initial sight.
The whole sequence lasts 30 seconds.

### The white cloud over the lake

We recommend [scenes/four_rivers_spray_coarse.json](scenes/four_rivers_spray_coarse.json)
for seeing spray in Blender. It uses the same terrain and water model as the
[full village](#the-full-village), with a larger lake and coarser water particles.
You get eight seconds of the four rivers, the waterfall and the nine jets of
the lake fountain, without buildings or flies.

On our RTX 5080 laptop the simulation took **2 min 19 s** and wrote **about 6.9 GB**.
Allow extra space for Blender's scenery and images. You need an NVIDIA GPU and
a build with CUDA, NVIDIA's computing toolkit, for similar speeds.
`FFT_RUNS_DIR` tells `fft_sim` where to save the run. The `fluid` argument
selects the water simulation.

```bash
FFT_RUNS_DIR="$HOME/fft-runs" build/dev/fft_sim scenes/four_rivers_spray_coarse.json fluid
```

Set `RUN` to the folder printed after `Saved run to`, replacing the example
timestamp. The replay starts automatically. Zoom in on the lake to see blue
liquid and white spray points. Close the window to continue.

```bash
RUN="$HOME/fft-runs/2026-12-23_15-20-00"
build/dev/fft_app --replay "$RUN"
```

The run includes `towers.json` even though there are no towers in the simulation.
Rename it in this run so Blender leaves out the static towers. On first use
Blender downloads scenery from BlenderKit and needs internet access.

```bash
mv "$RUN/towers.json" "$RUN/towers_unused.json"
blender --background --factory-startup --python scripts/blender_import.py -- \
  "$RUN/scene.json" "$RUN/animation.json" --render "$RUN/render" \
  --frames 110 110 --camera 4 -60 18 0 0 4 --sky
```

Open `$RUN/render/frame_0110.png`. Look for the white cloud above the fountain.
Blender draws the largest drops as spheres and the rest as a white volume.
The whole Blender command took about **75 seconds**, including **56 seconds**
to build the volume.

The water solver calls drops that quickly follow the air **mist**. This class was
[almost empty in our runs](docs/USER_GUIDE.md#spray-and-mist-breakup-model).
Fine droplets make up the white cloud both here and in the film.

### Replay a saved run

In a headless test the six-brick tower took less than a second to compute. The first
command saves it. Set `RUN` to the **tower** folder printed
after `Saved run to`. The four-second replay starts automatically.

```bash
build/dev/fft_sim scenes/box_tower.json all
RUN=runs/2026-12-22_13-37-28
build/dev/fft_app --replay "$RUN"
```

Press **Pause** and drag **Frame** across the impact. To save from the editor
instead, finish playing, click **Save run (120 frames)** and select the folder
under **Run**. Under **Replay, camera and video**, click **Replay the selected run**
and then **Play**. [Camera controls](docs/USER_GUIDE.md#replay-cameras-and-videos)
let you follow a body and **Record video** with FFmpeg, a video encoder.

For fluid scenes, start `build/dev/fft_fluid_render`, choose `fountain_ball_h10.json`
(one ball beside a jet), set **seconds** to 3 and click **Simulate**.
The replay opens paused once the water surface is ready. Press **Play**.
To reopen it later, select **Run** → **Replay in Polyscope**. Use **Open run
in Blender** for the Blender view. By default the next simulation replaces
`runs/fluid/latest/`. Tick **Auto-save runs** before simulating to keep it.

### Check Blender on the tower

With Blender 5.2.3 installed and `RUN` set to the tower folder, render one frame without a
window. It took about five seconds on four CPU threads. Open
`$RUN/render/frame_0032.png` to see the bricks tipping beside the ball.

```bash
blender --background --factory-startup -t 4 --python-exit-code 1 \
  --python scripts/blender_import.py -- "$RUN/scene.json" "$RUN/animation.json" \
  --render "$RUN/render" --frames 32 32 --samples 8 --cpu
```

For the animation, open the tower in `fft_app` and choose **Blender (RTX)** →
**Simulate and open in Blender**. No **Play** is needed in the editor.
For an existing run, use **Run** → **Open run in Blender**. Use the playback controls in Blender to watch it.
The Blender script for editor scenes draws water only on the four-rivers
terrain. Use Polyscope for the basin in `town_test.json`.

## The full village

```bash
build/dev/fft_app scenes/four_rivers_village.json
```

**Leave this scene paused.** Spend a minute following the four channels into the
lake. Find the waterfall to the west, the footbridges, the market stalls and
the fruit on the tower windowsills. The blue surface shows the starting water.
The editor can show objects at their starting positions before they enter the
simulation. For a few frames of motion without water, see the
[separate steering check](docs/USER_GUIDE.md#the-village).

In the simulation the water settles for 18 seconds before the flies set off.
Three heavy flies bring down towers. At 38 seconds the **super fruit** appears.
This soft fruit attracts every fly, however far away. It bounces over a hut
and lands in the lake. The fly that eats it in one bite grows to a radius of
two metres.

There are about 72,000 bodies and 1.9 million water particles. Our estimate
of **6 hours and 65 GB** for 1,891 frames comes from two overlapping film runs
on a laptop with an RTX 5080 and 10 CPU cores. The CPU alone can take much longer.

<details>
<summary>Compute and replay the full 63 seconds</summary>

Use `fft_sim` to write frames as it goes. Choose a disk with ample free space.
This example puts the run under your home directory. For the submitted film,
skip this calculation and use the two scenes below.

```bash
RUNS="$HOME/fft-runs"
FFT_RUNS_DIR="$RUNS" build/dev/fft_sim scenes/four_rivers_village.json all
```

Replace the timestamp with the printed folder name. Drawing every 16th liquid
particle saves replay memory. The default is every eighth.

```bash
build/dev/fft_app --replay "$RUNS/2026-12-22_13-37-28" --water-detail 16
```

</details>

Two [known issues](NOTES.md#limits-visible-in-the-village) affect the final seconds.
Jets can launch light objects too fast, and stray water can fly above the valley.

## The submitted film

The **market fly** (`fly-bazaar` in the scene) starts beside the south-east
footbridge. We follow it from breakfast at the stalls to the race across the lake.
We chose the views in Polyscope and rendered 22 shots with Blender's Cycles renderer at
1920 × 1080 and 30 frames per second. The finished film lasts 82.4 seconds.
We submitted it with audio separately. The repository contains the scenes,
camera settings and edit list. It omits the film and soundtrack.

Music includes [“En mon nom”](https://commons.wikimedia.org/wiki/File:Carmina_-_En_mon_nom.ogg)
(2004) by Carmina, [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/).
We used excerpts, crossfaded them, adjusted equalisation and levels and synced them to the picture.
The soundtrack also uses Crazy Frog’s “Axel F” for private use only. Please do not
publish the film with that track. We synthesised the remaining music and effects.

## Render the film in Blender

The **cut** is the sequence of shots in the finished film. The **camera track**
gives the source frame, camera position, target and field of view for every
frame of the cut. It uses two runs with different starting times.

- The **intro run** (`scenes/video/four_rivers_village_intro_run.json`) includes
  the 18-second wait and four seconds of flight. It took about 40 minutes and 19 GB.
- The **main run** (`scenes/video/four_rivers_village_main_run.json`) starts
  with the flies moving. Its 45 seconds took about 5 hours and 46 GB.

The **hero fly** is the fly Blender gives wings and a striped body for close
shots. We chose the market fly. This changes only its appearance.

Our render took 15.5 hours with **two** Blender processes and 14 workers preparing
the white spray volume. Allow about 5–8 GB of GPU memory per renderer, 205 GB
for cached spray volumes and 9 GB for PNGs in addition to the runs.
See the [film guide](scenes/video/README.md) for parallel rendering, shot
timings and why a new render can differ by a few pixels.

<details>
<summary>Simulate both runs and render the silent film in Bash, one batch at a time</summary>

These two commands compute all the motion needed for the film.

```bash
RUNS="$HOME/fft-runs"
FFT_RUNS_DIR="$RUNS" build/dev/fft_sim scenes/video/four_rivers_village_intro_run.json all
FFT_RUNS_DIR="$RUNS" build/dev/fft_sim scenes/video/four_rivers_village_main_run.json all
```

In Bash, replace the two example timestamps with the printed folder names.
Keep this terminal open for the commands below. The Blender script installs BlenderKit if needed and
downloads scenery on first use, so it needs internet access. Check that
`blender --version` reports 5.2.3. If needed, run `export PATH="$HOME/.local/bin:$PATH"`.

```bash
INTRO="$RUNS/2026-12-22_09-00-00"
MAIN="$RUNS/2026-12-22_10-00-00"
DIR="$RUNS/frames"
mkdir -p "$DIR"
render_cut() {
  blender --background --factory-startup -t 8 --python-exit-code 1 \
    --python scripts/blender_import.py -- "$1/scene.json" "$1/animation.json" \
    --render "$DIR" --sky --hero-fly fly-bazaar --resolution 1920 1080 \
    --camera-track scenes/video/final_cut_v3.camera.json --track-run "$2" \
    --track-range "$3" "$4" "${@:5}"
}
```

Render one frame or an inclusive range. Cut frames start at zero. Look for
`cut_000000.png` in `$DIR`. Existing PNGs are skipped. A complete range gives
the message `FFT: no camera track frames left to render`. For Cycles on the
CPU, append `--cpu` to a `render_cut` call.

```bash
render_cut "$INTRO" intro 0 0
render_cut "$MAIN" main 423 432
```

For the whole cut, render in batches to limit memory use. The last call hides
stray water in the closing shot, as in the submission. Use the original runs
without a precomputed `surface.bin`.

```bash
render_cut "$INTRO" intro 0 422
for first in $(seq 423 100 2425); do
  last=$((first + 99))
  render_cut "$MAIN" main "$first" "$((last < 2425 ? last : 2425))"
done
render_cut "$MAIN" main 2426 2471 --drop-stray-water 4
```

Check for missing frames. If the loop prints nothing, use FFmpeg to encode
the silent film.

```bash
for i in {000000..002471}; do test -s "$DIR/cut_$i.png" || echo "Missing frame $i"; done
ffmpeg -framerate 30 -i "$DIR/cut_%06d.png" -c:v libx264 -pix_fmt yuv420p -crf 16 "$DIR/film.mp4"
```

</details>

## Repository map

- `apps/` contains the programs. `include/fft/` and `src/` contain the simulation.
- `scenes/` holds inputs. `scripts/` contains setup, scene generators and Blender tools.
- `bash scripts/build.sh` builds the programs and the [spray experiments](docs/validation/spray_drag/README.md), then runs the [tests](tests/).
  See [validation results](docs/validation/) for comparisons with theory.
- [Simulation notes](NOTES.md) cover the tests, known limits and possible extensions.
- The [scene list](docs/SCENES.md) names every scene and the program that opens it.
- The [user guide](docs/USER_GUIDE.md) covers controls, examples and solver details.
  See also [file formats](docs/INTERFACES.md), [implementation and limits](docs/STATUS.md),
  [rigid bodies](docs/RIGID_BODY.md), [flies](docs/FLIES.md) and [dependencies](docs/PROVENANCE.md).
