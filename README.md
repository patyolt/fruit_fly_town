# Fruit Fly Town

Flies chase fruit through a village. Some are heavy enough to knock down a tower.
Our C++ simulation couples rigid bodies, particle water (Position Based Fluids)
and soft fruit (finite elements) with fly steering and biting.

Patrik Pesti and Botond Biebel · Group R · ETH Zürich · Physically Based Simulation in Computer Graphics

## Setup

Start with [Setup for Ubuntu 24.04, Ubuntu 26.04 and WSL](docs/SETUP.md).
If the dependencies are installed, run these commands from the project root.

```bash
bash scripts/build.sh --no-tests
build/dev/fft_app scenes/box_tower.json
```

Press **Play**. Six bricks should stand until a ball hits the tower after about a second.

## What to run

### Polyscope editor

`fft_app` opens a scene in Polyscope, the interactive 3D viewer. Select **Polyscope (debug)**
and leave **Module** set to **all** for the complete simulation. Drag to turn, scroll to zoom.
**Step** advances one frame. **Reset** returns to the start.

```bash
build/dev/fft_app                              # contact lab
build/dev/fft_app scenes/fly_lab_open.json     # compare two ways of steering a fly
build/dev/fft_app scenes/town_test.json        # all engines together, 12 seconds
```

Try the small town first. Watch a crate float, a stone sink and a soft plum
squash on impact while the flies look for food.

### Saved runs and replay

After playing, click **Save run**. Select the folder under **Run**, open
**Replay, camera and video** and click **Replay the selected run**.
You can scrub the timeline, follow a fly or use **Record video** to make an MP4.

To simulate without a window and then replay, use the directory printed after
`Saved run to`. Replace the example timestamp with yours.

```bash
build/dev/fft_sim scenes/box_tower.json all
build/dev/fft_app --replay runs/2026-12-22_13-37-28
```

A headless build provides `build/headless/fft_sim`. Replay needs the viewer build.

### Fluid and deformable labs

Run one command at a time. Press **Play** in the live labs.

| Command | What to try |
|---|---|
| `build/dev/fft_fluid` | Switch the fountain on and off. |
| `build/dev/fft_fluid scenes/float.json` | Compare spheres that float and sink. |
| `build/dev/fft_deform` | Click **Drop weight on the ball**, then **Lift weight off**. |
| `build/dev/fft_deform_fluid` | Drop soft fruit into still water. |
| `build/dev/fft_fluid_render` | Pick a fluid scene, click **Simulate**, then **Replay in Polyscope** or **Open run in Blender**. |

### Blender

In `fft_app`, try the tower with **Blender (RTX)** → **Simulate and open in Blender**.
For a saved run, select **Run** → **Open run in Blender**. Blender renders the motion
computed in C++. The scene importer draws water on the four-rivers terrain.
Use Polyscope to see the basin water in `town_test.json`.

## The full village

In [four_rivers_village.json](scenes/four_rivers_village.json), four rivers feed a lake.
The flies wait 18 seconds while the water settles. Then they head for windowsills
and market stalls. Three heavy flies bring down towers. At 38 seconds a soft
super fruit drops into the valley, bounces over a hut and lands in the lake.
All the flies give chase. The first to bite it grows to a radius of two metres.

**To look around first**, open `build/dev/fft_app scenes/four_rivers_village.json`
and leave it paused. To see the first movements at lower cost, open
`build/dev/fft_app scenes/video/four_rivers_village_main_run.json`, choose **fly**
under **Module** and press **Step** a few times. This runs rigid motion and steering
from the start, without water, soft deformation or biting.

**For the full simulation**, use `fft_sim` so it writes frames as it goes.
Choose a disk with ample free space. The example uses your home directory.

```bash
RUNS="$HOME/fft-runs"
FFT_RUNS_DIR="$RUNS" build/dev/fft_sim scenes/four_rivers_village.json all
```

There are about 72,000 bodies and 1.9 million water particles. For the full 63 seconds
(1,891 frames), budget roughly **six hours and 65 GB** on an RTX 5080 laptop with
10 CPU cores. This estimate combines measurements from the two overlapping film
runs below. CPU simulation can take much longer.

Replay the printed folder, replacing the timestamp. Drawing every 16th water
particle reduces replay memory use. The default is every eighth.

```bash
build/dev/fft_app --replay "$RUNS/2026-12-22_13-37-28" --water-detail 16
```

Two [known issues](NOTES.md#limits-visible-in-the-village) affect the final seconds.
Jets can launch light objects too fast, and stray water can fly above the valley.

## The submitted film

The 82.4-second film follows the market fly from breakfast to the race across
the lake. We chose the shots in Polyscope and rendered
22 shots in Blender Cycles at 1920 × 1080 and 30 fps. We submitted the film with audio separately.
This repository contains the scenes, edit list and cameras. It omits the film and soundtrack.

Music includes [“En mon nom”](https://commons.wikimedia.org/wiki/File:Carmina_-_En_mon_nom.ogg)
(2004) by Carmina, [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/).
We used excerpts, crossfaded them, adjusted EQ and levels and synced them to the picture.
The soundtrack also uses Crazy Frog’s “Axel F” for private use only. Please do not
publish the film with that track. We synthesised the remaining music and effects.

## Render the film in Blender

The saved cameras use **two runs**. The intro includes the wait (22 s, about
40 minutes and 19 GB). The main run starts with the flies moving (45 s, about
5 hours and 46 GB). Skip the 63-second simulation if you only want the film.

```bash
RUNS="$HOME/fft-runs"
FFT_RUNS_DIR="$RUNS" build/dev/fft_sim scenes/video/four_rivers_village_intro_run.json all
FFT_RUNS_DIR="$RUNS" build/dev/fft_sim scenes/video/four_rivers_village_main_run.json all
```

In Bash, replace the two example timestamps with the printed folder names.
Keep this terminal open for the commands below. Blender installs BlenderKit and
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

Render one frame or an inclusive range. Cut frames start at zero. Existing PNGs
are skipped. For Cycles on the CPU, append `--cpu` to a `render_cut` call.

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

Check for missing frames before encoding the silent cut. The first command
should print nothing.

```bash
for i in {000000..002471}; do test -s "$DIR/cut_$i.png" || echo "Missing frame $i"; done
ffmpeg -framerate 30 -i "$DIR/cut_%06d.png" -c:v libx264 -pix_fmt yuv420p -crf 16 "$DIR/film.mp4"
```

Our render took 15.5 hours with **two** Blender processes and 14 workers preparing
mist. Allow about 5–8 GB of GPU memory per renderer, 205 GB for cached mist and
9 GB for PNGs in addition to the runs. The commands above run sequentially.
See the [film guide](scenes/video/README.md) for parallel rendering, shot timings
and why the supplied cameras can differ by a few pixels from the film.

## Repository map

- `apps/` contains the programs. `include/fft/` and `src/` contain the simulation.
- `scenes/` holds inputs. `scripts/` contains setup, scene generators and Blender tools.
- `fft_surface` precomputes water meshes. `fft_spray_study` runs [spray experiments](docs/validation/spray_drag/README.md).
- `bash scripts/build.sh` also builds the spray study and runs the [tests](tests/).
  See [validation results](docs/validation/) for comparisons with theory.
- [Simulation notes](NOTES.md) explain the limits, fixes and checks against theory.
- The [user guide](docs/USER_GUIDE.md) covers controls, examples and solver details.
  See also [file formats](docs/INTERFACES.md), [implementation and limits](docs/STATUS.md),
  [rigid bodies](docs/RIGID_BODY.md), [flies](docs/FLIES.md) and [dependencies](docs/PROVENANCE.md).
