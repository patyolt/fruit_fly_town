# Fruit Fly Town film guide

The [submitted film](../../README.md#the-submitted-film) follows the market
fly, called `fly-bazaar` in the scene and “the shopper” in the captions.
It starts by the south-east footbridge and races the other flies to the
**super fruit**, a large soft fruit that makes the fly that eats it grow.
The film lasts 82.4 seconds at 30 frames per second (fps), 1920 × 1080.
We submitted the version with audio separately.

A **run** is the sequence of frames computed from one scene. A **shot** shows
part of a run through one camera. The **cut** joins 22 shots in the order
given by `final_cut_v3_edl.txt`. The **camera track** in
`final_cut_v3.camera.json` gives the run, source frame and camera for each
frame of the cut. In Blender, `--hero-fly fly-bazaar` gives the market fly
a striped body and wings for close shots. It has no effect on the simulation.

Run commands in Bash from the project root after [setup](../../docs/SETUP.md).
For the Blender film, use **steps 1 and 5**. The camera track is included.
Steps 2 and 3 build a silent 1280 × 720 preview in Polyscope, the project's
3D viewer. Use them if you want to change the shots.

## 1. Simulate the two runs

Our main scene, `scenes/four_rivers_village.json`, includes 18 seconds
while the flies wait for the water to settle, followed by 45 seconds of
flight. The film uses two overlapping variants written by
`scripts/make_four_rivers_village.py`. **Skip the 63-second calculation
for this workflow.** The supplied cameras use the following files in
`scenes/video/`.

| Run | Scene | Motion in the run | Cost on our RTX 5080 laptop (10 CPU cores) |
|---|---|---|---|
| **Intro** | `four_rivers_village_intro_run.json` | 22 s, 661 frames. Includes the wait and four seconds of flight. The first shot starts at 7 s. | About 40 min, 19 GB |
| **Main** | `four_rivers_village_main_run.json` | 45 s, 1,351 frames. Flies start immediately. The super fruit appears at 20 s and was eaten at 37 s in our run. | About 5 h, 46 GB |

Both are editor scenes. `fft_sim` computes them without a window and saves
one folder per command. Wait for `Saved run to` each time.

```bash
RUNS="$HOME/fft-runs"
FFT_RUNS_DIR="$RUNS" build/dev/fft_sim scenes/video/four_rivers_village_intro_run.json all
FFT_RUNS_DIR="$RUNS" build/dev/fft_sim scenes/video/four_rivers_village_main_run.json all
```

Set these variables in the same Bash session, using the actual folder names printed by `fft_sim`.

```bash
INTRO="$RUNS/2026-12-22_09-00-00"
MAIN="$RUNS/2026-12-22_10-00-00"
DIR="$RUNS/frames"
T=scenes/video/final_cut_v3.camera.json
mkdir -p "$DIR"
```

The two runs overlap from 18 to 22 s of the intro, or 0 to 4 s of the main
run. The market fly stayed within 1 cm of the same position in both runs
throughout that overlap. The heavy flies at the towers differed by up to
0.6 m after four seconds, so we used the main run for the tower shots.
A new simulation can differ slightly. The supplied track fixes every camera
in space. Check the framing before rendering the whole film.

## 2. Record the shots

**Replay** draws a saved run without computing the physics again.
`fft_app --replay` normally opens a window and starts playing in a loop.
With `--record-shots` it records automatically and exits. It tries EGL for
drawing without a window and falls back to a window if needed. Use the
viewer build and install FFmpeg for the MP4 files.

The four `shots_*.json` files below describe the main shots, two extra
selections and the opening shots. Each command took 1–3 minutes, mostly
to load the run. The folder names under `V/` must match the edit list.
Use `--only NAME` for one shot or `--watch` to record changed entries again.

```bash
build/dev/fft_app --replay "$MAIN"  --record-shots scenes/video/shots_main_run.json            --video-dir V/rec
build/dev/fft_app --replay "$MAIN"  --record-shots scenes/video/shots_main_run_extra.json      --video-dir V/rec
build/dev/fft_app --replay "$MAIN"  --record-shots scenes/video/shots_main_run_earlier_cut.json --video-dir V/earlier_cut/rec
build/dev/fft_app --replay "$INTRO" --record-shots scenes/video/shots_intro_run.json           --video-dir V/rec_intro
```

Recording again replaces clips of the same name. Each shot gives `<name>.mp4`
and `<name>.camera.json` with the position, target and vertical field of view
of every frame. In a shot file, `frames` counts run frames from 1
(frame = 30 × seconds + 1). A fixed camera stays still. A path joins saved
views timed from the start of the shot. A follow camera rides with a body.
A tracking camera turns to face a body from a fixed position or a path.
See [Shot lists](../../docs/USER_GUIDE.md#shot-lists).

## 3. Join the preview shots

`scripts/make_video_cut.py` uses FFmpeg to assemble the clips. The first
command also joins their camera data into a new track in `V/`. The second
omits the captions. The captioned version uses DejaVu Sans Bold (`sudo apt-get install fonts-dejavu-core`).

```bash
python3 scripts/make_video_cut.py scenes/video/final_cut_v3_edl.txt V/final_cut_v3.mp4 --dir V --camera V/final_cut_v3.camera.json
python3 scripts/make_video_cut.py scenes/video/final_cut_v3_edl.txt V/final_cut_v3_clean.mp4 --dir V --clean   # no captions, for the music edit
```

Each line of the edit list has the form `NAME IN OUT [FOLDER]`.
The times are seconds inside the recorded clip. The first time is included
and the second excluded. The folder is relative to `V/` and defaults to
`rec`. Lines beginning with `# @` supply captions. The original recordings
gave the same 2,472 frames and camera sequence as the Polyscope preview.

## 4. The final cut, shot by shot

Start and length are seconds in the finished film. Run seconds refer to the
source simulation. Positions are in metres with the lake at the origin,
x east, y north, z up and water level −0.45 m. The arrows give the first
and last camera positions, targets and vertical fields of view (fov, degrees).
The camera column names the motion used for each shot.

**Run frames start at 1. Cut frames start at 0.** The track's `run_frame`
selects a simulation frame, while `out` numbers the final PNG. Cut frame 0
uses intro frame 211. Cut frames 0–422 use the intro and 423–2471 use the main run.

| # | start | length | caption | shot | shot file | run | run seconds | camera | camera position | target | fov |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.0 | 6.5 | Fruit Fly Town | `The_town_wakes` | `shots_intro_run` | intro | 7.0–13.5 | path | (-45.8, 11.9, 11) → (-5.5, -13.3, 7.1) | (-24.9, 18, 3.4) → (1.1, 1.8, 2.2) | 39 → 43 |
| 2 | 6.5 | 4.5 | At the footbridge | `01_intro_wander` | `shots_intro_run` | intro | 13.5–18.0 | path | (10.7, 7.2, 5) → (21.5, -6, 3.6) | (30.5, -5.7, 1.5) → (19.5, -8.5, 3) | 45 → 40 |
| 3 | 11.0 | 3.1 | Meet the shopper | `Meet_the_shopper` | `shots_intro_run` | intro | 18.0–21.1 | follow `fly-bazaar` | (17.5, -9.8, 3.7) → (27, -8.9, 2.8) | (19.5, -8.5, 3) → (29, -7.7, 2.1) | 40 → 40 |
| 4 | 14.1 | 4.0 | A window seat | `A_window_seat` | `shots_main_run` | main | 1.9–5.9 | path | (-38.9, -20, 6.5) → (-33.8, -28.6, 7.4) | (-35.6, -24.9, 5.5) → (-32.4, -31.3, 6.7) | 40 → 34 |
| 5 | 18.1 | 2.4 | Room for one more? | `Room_for_one_more` | `shots_main_run` | main | 0.1–2.5 | path | (-1, -24, 6.7) → (-4.1, -27, 4.9) | (-8.5, -31.2, 4.1) → (-9, -34.3, 3.3) | 41 → 43 |
| 6 | 20.5 | 3.0 | Down it comes | `03_heavy_fly_tower2` | `shots_main_run_earlier_cut` | main | 2.5–5.5 | fixed | (8, -22, 3) → (8, -22, 3) | (-8, -38, 9) → (-8, -38, 9) | 60 → 60 |
| 7 | 23.5 | 3.0 | Across town | `Along_the_skyline` | `shots_main_run` | main | 5.2–8.2 | fixed | (0, 128, 59) → (0, 128, 59) | (6, -8, 6) → (6, -8, 6) | 41 → 41 |
| 8 | 26.5 | 5.3 | Two more to go | `Two_more_to_go` | `shots_main_run` | main | 8.7–14.0 | path | (25.7, -9.6, 2.4) → (26.8, -9, 2.1) | (29.3, -9, 1.9) → (28.3, -8.9, 1.8) | 35 → 36 |
| 9 | 31.8 | 5.9 | One for the road | `One_for_the_road` | `shots_main_run` | main | 14.0–19.9 | path | (26.9, -7.3, 2.1) → (25.9, -8, 2.8) | (28.3, -8.8, 1.8) → (29.3, -5, 1.7) | 36 → 44 |
| 10 | 37.7 | 2.0 | Special delivery | `The_delivery` | `shots_main_run` | main | 20.0–22.0 | follow `super-fruit` | (-18.3, 72.7, 34.5) → (-19.1, 46.7, 6.3) | (-17.4, 67.5, 31.7) → (-18.2, 41.5, 3.5) | 41 → 41 |
| 11 | 39.7 | 2.2 | Over the roof | `Over_the_roof` | `shots_main_run` | main | 22.0–24.2 | fixed | (-37.5, 29.5, 5.3) → (-37.5, 29.5, 5.3) | (-17, 33.9, 5.6) → (-17, 33.9, 5.6) | 36 → 36 |
| 12 | 41.9 | 3.2 | Everybody up | `Everybody_up` | `shots_main_run` | main | 21.2–24.4 | path | (-14.8, -25.1, 5.9) → (-10.8, -23.4, 8.6) | (-10, -36.8, 3.7) → (-10, -38.6, 7.4) | 39 → 43 |
| 13 | 45.1 | 3.0 | Out of the well | `Out_of_the_well` | `shots_main_run` | main | 22.1–25.1 | follow `fly-bazaar` | (26.8, -5.7, 2.1) → (22, -12, 1.9) | (29, -4.5, 1) → (24.3, -10.8, 0.8) | 46 → 46 |
| 14 | 48.1 | 2.8 | Two skips | `Two_skips` | `shots_main_run` | main | 24.2–27.0 | follow `super-fruit` | (-20.4, 29.8, 8) → (-17.9, 13.5, 5.3) | (-15.7, 27.2, 5.2) → (-13.2, 10.9, 2.5) | 46 → 46 |
| 15 | 50.9 | 3.5 | Into the lake | `Into_the_lake` | `shots_main_run` | main | 27.0–30.5 | fixed | (-21.6, 6, 3.4) → (-21.6, 6, 3.4) | (-12.7, 7.5, 1) → (-12.7, 7.5, 1) | 41 → 41 |
| 16 | 54.4 | 4.7 | Under the bridge | `Mind_the_bridge` | `shots_main_run` | main | 26.5–31.2 | path | (22.7, -17.3, 3.2) → (10.2, -14.5, 1.7) | (20.7, -14.8, 1.4) → (8, -12.9, 1.4) | 46 → 45 |
| 17 | 59.1 | 4.0 | All roads to the lake | `All_roads_to_the_lake` | `shots_main_run` | main | 30.0–34.0 | path | (-2.3, -30.6, 79.4) → (-4.5, -23.9, 55) | (-2.3, -19.2, 0) → (-4.5, -11.2, 0) | 48 → 47 |
| 18 | 63.1 | 3.0 | The chase | `The_chase` | `shots_main_run` | main | 31.8–34.8 | follow `fly-tower2-heavy` | (-11.3, -40, 11.1) → (-12.1, -27.3, 9.7) | (-7.5, -30, 5.3) → (-8.3, -17.3, 3.9) | 49 → 49 |
| 19 | 66.1 | 5.3 | Closing in and through the bridge | `Closing_in_bridge` | `shots_main_run_extra` | main | 33.6–38.9 | path | (-19.8, 15.3, 14) → (-7, 1.5, 7.5) | (-3.7, -5.8, -0.5) → (14.9, -14.7, 1.8) | 49 → 26 |
| 20 | 71.4 | 2.8 | The inside line | `The_inside_line` | `shots_main_run` | main | 33.5–36.3 | follow `fly-bazaar` | (1.4, -9.3, 2.1) → (-6.3, -1.2, 1.6) | (1.3, -7.4, 1.3) → (-6.5, 0.7, 0.8) | 48 → 48 |
| 21 | 74.2 | 2.9 | First to the fruit | `First_to_the_fruit` | `shots_main_run` | main | 36.3–39.2 | path | (-12.7, -3.5, 3.6) → (-12.8, 11.3, 4.1) | (-7.7, 2.1, 0.3) → (-3.8, 9, 1.3) | 42 → 40 |
| 22 | 77.1 | 5.3 | Room for dessert | `Room_for_dessert` | `shots_main_run` | main | 39.2–44.5 | path | (2.7, 8.6, 5.6) → (33, 86, 88) | (-5.2, 8.7, 1.3) → (0, -10.5, 2) | 40 → 49 |

We show parts of the race from several sides. Shots 12, 13, 16 and 20
go back in simulation time. The bite at 37.0 s first appears in shot 21.
Shot 19 runs past 37.0 s, but the fruit leaves the view by 36.4 s.

## 5. Render in Blender

Use Blender 5.2.3. On the first import the scripts install BlenderKit if
needed and download [scenery](../../docs/USER_GUIDE.md#showcase-assets).
Keep the variables from step 1 in the same terminal.

**What the white cloud shows.** Water that breaks into droplets is called
spray. A parcel represents many equal-sized drops moving together.
`fft_app` draws one white point per parcel. Blender draws the largest
drops as spheres and combines the rest in a white volume that scatters
light. The scripts call this volume `mist` and cache it as a 3D grid.
The [corrected fountain and jet tests](../../docs/validation/spray_drag/README.md#impact-corrections-implemented-second-iteration)
found no droplets below 50 µm, the mist range in the study. Fine droplets
make the cloud visible in the film.

With `--camera-track`, `scripts/blender_import.py` loads each `run_frame`
and places the camera at `position` looking at `target` with a vertical field
of view of `fov` degrees. At 16:9 this matches the Polyscope framing. Output
files are named `cut_<out>.png` with six digits. Existing files are skipped.
If the entire range exists, the importer exits with
`FFT: no camera track frames left to render`. Use `--overwrite` to replace them.

The 3.3 GB main animation takes about a minute to read. A frame range keeps
only the required body states and the fly data for the whole run in memory.
The [README commands](../../README.md#render-the-film-in-blender) cover one
frame, a range, the entire film and FFmpeg encoding.

For a quick draft, render every tenth frame of the first three seconds at 720p
without the spray volume. The first image is `cut_000000.png`. Keep drafts
in their own directory so the full render skips only finished frames.

```bash
mkdir -p "$DIR/draft"
blender --background --factory-startup -t 8 --python-exit-code 1 \
  --python scripts/blender_import.py -- "$INTRO/scene.json" "$INTRO/animation.json" \
  --render "$DIR/draft" --sky --hero-fly fly-bazaar --camera-track "$T" \
  --track-run intro --track-range 0 89 --track-step 10 --samples 8 --no-mist
```

The importer defaults to 1280 × 720. Cycles uses 64 samples and prefers OptiX
(CUDA first under WSL). Without either backend the importer selects EEVEE.
Use `--cpu` for Cycles on the CPU. The final film uses `--resolution 1920 1080`.
Use separate terminals for different `--track-range` values if GPU memory
allows (5–8 GB each). `--no-mist` keeps the large drop spheres.

On our RTX 5080 laptop at 720p, 32 samples and `-t 8`, startup took 6 s for
the intro and 53 s for the main run, including 49 s to read `animation.json`.
Each frame took 12–18 s plus 1–1.6 minutes on the CPU the first time we
built its spray volume. The grids in `<run>/mist` used about 0.12–0.14 GB
each. At that rate the 1,737 distinct run frames would use roughly 235 GB.
Peak system memory was 6–9 GB per process. Frames can be rendered in any order.

### Stopping, resuming and using the whole machine

- **Stop and resume.** A file `STOP` in `<DIR>` ends every job cleanly before its next frame
  (`touch "$DIR/STOP"`; remove it and start the same calls again to go on). Frames and mist grids get
  their final names only when complete, so a killed job leaves nothing half written (left-over
  `part_*.png` and `*.vdb.part` files can be deleted).
- **Two renderers.** `--track-reverse` renders a chunk last frame first. One process going through
  the chunks from the start and one going through them from the end (with `--track-reverse`) share
  the GPU. Use disjoint frame ranges to avoid duplicate work. Two different
  shots can still use the same source frame. To avoid a clash over its
  temporary grid file, build shared grids before rendering in parallel.
- **Mist ahead of the render.** Building a mist grid uses one CPU core, so a renderer that builds
  its own grids leaves the GPU idle most of the time. `scripts/precompute_mist.py` builds the same
  grids without loading the scene (0.7 GB RAM, one core per process):

  ```bash
  P="blender --background --factory-startup -t 1 --python scripts/precompute_mist.py --"
  # One of seven parts. Use a different K from 0 to 6 for each process.
  $P "$MAIN" --camera-track "$T" --track-run main --part 0 7 --stop-file "$DIR/STOP" --frames-dir "$DIR"
  ```

  The example computes one seventh of the main run frames used in the cut. For 14 workers, use
  `--part K 14` with a different K from 0 through 13 for each worker.
  To start at the end, add `--reverse` to **all** workers for that run.
  The script reverses the order before dividing the work. Mixing directions
  can make workers write the same grid. For the intro use `"$INTRO"` and
  `--track-run intro`. Existing grids are skipped. With `--frames-dir` the
  script also skips run frames whose cut frames are all rendered. Use the
  same volume settings as the renderer. The defaults match.

Measured for the final film (RTX 5080 laptop, 24 threads, 1920x1080, 64 samples, two renderers and
14 mist builders): 15.5 h for the 2472 frames. A grid takes about 80 s with one builder but 4-7 min
with 14 at once, 2.4-3.5 grids per minute in total, so the mist (1737 grids, 205 GB) took about 10 h
and set the pace; with all grids cached a frame takes 24-45 s per renderer (about 230 frames per
hour together). The frames are 9 GB. Two processes must not write the same video file at the same
time: run the final `ffmpeg` once, after all jobs have ended.

### Stray water in the last frames

From 43.2 s of the main run (run frame 1296, `out` 2432) lone liquid particles leave the foot of
the waterfall at about 50 m/s and reach 72 m height by the end of the run; drawn, each is a blob of
about 25 cm flying over the closing overview. Measured in the run: in the four frames before, one
spray parcel there grew to 43 liquid particle masses while about 37,000 parcels disappeared
(coalescence has no mass limit, and a parcel becomes one liquid particle with its whole mass:
`pairUp`, `takeDeposits` in `SprayKernels.hpp`); that this throws out the neighbours is the likely
cause, not confirmed by a new run. A particle without neighbours has no exposed area in the
engine (`|grad c| = 0`), so it gets neither air drag nor breakup and keeps its speed.

The simulation files retain the stray particles. The frames `out` 2426-2471 were rendered with
`--drop-stray-water 4` (liquid particles faster than 2 m/s and more than 4 m from bulk water by the grid test are
hidden, 8–69 particles per frame). We left the filter off for the other frames.

```bash
blender --background --factory-startup -t 8 --python-exit-code 1 \
  --python scripts/blender_import.py -- "$MAIN/scene.json" "$MAIN/animation.json" \
  --render "$DIR" --sky --hero-fly fly-bazaar --resolution 1920 1080 \
  --camera-track "$T" --track-run main --track-range 2426 2471 --overwrite --drop-stray-water 4
```

This filter runs when Blender reads the particles. If you have precomputed
`surface.bin`, move it out of the run directory before rendering these frames.

### Camera precision

`final_cut_v3.camera.json` holds the recorded cameras to 6 decimals (within 1e-6 m and 1e-6° of
the recordings). The first render used a track rounded to 1 cm and 0.01°. On close shots the rounded steps show as a shaking image (measured frame to
frame at 1080p, median: 5-7 px against 0.1-0.5 px in the Polyscope recording). Keep the full
precision when the track is rebuilt.

The delivered film has the exact camera only in the four shots that were rendered again,
"Meet the shopper", "A window seat", "Two more to go" and "One for the road" (`out` 330-422,
423-542, 795-953, 954-1130; median shake afterwards 0.1-0.3 px). All other frames still come from
the rounded track; a new render from this track differs from them by up to a few pixels, most in
"At the footbridge" (`out` 195-329) and "Under the bridge" (`out` 1632-1772). The fixed-camera
shots 6, 7, 11 and 15 are not affected.

## Files

| File | What |
|---|---|
| `four_rivers_village_main_run.json`, `four_rivers_village_intro_run.json` | the two scenes (generated) |
| `shots_main_run.json` | main run: the shots of both edits and some alternates |
| `shots_main_run_extra.json` | main run: `Closing_in_bridge` (shot 19) |
| `shots_main_run_earlier_cut.json` | main run: the shots of an earlier cut; the final edit uses `03_heavy_fly_tower2` (shot 6) |
| `shots_intro_run.json` | intro run: the opening shots (1-3; `Fruit_Fly_Town` and `The_fountain` belong to the alternative edit) |
| `final_cut_v3_edl.txt`, `final_cut_v3.camera.json` | the final edit and its camera track |
| `alternative_cut_v2_edl.txt` | the alternative edit (78.4 s, 20 shots), built the same way |
