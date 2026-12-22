# Fruit Fly Town film guide

The [submitted film](../../README.md#the-submitted-film) runs for 82.4 seconds
(22 shots, 1920 × 1080, 30 fps). It was rendered in Blender and submitted with
audio separately. The scenes, shot lists, edit list and final camera track are here.

**For the Blender cut**, simulate the two runs below and jump to
[Render in Blender](#5-render-in-blender). The checked-in track already contains
the camera for every output frame. Steps 2 and 3 recreate the silent 1280 × 720
Polyscope preview and are useful if you change the cameras. Run all commands
from the project root.

## 1. Simulate the two runs

Both are variants of `scenes/four_rivers_village.json` written by `scripts/make_four_rivers_village.py`.

| Run | Scene | Length | What it is | Cost (RTX 5080 laptop, 10 cores) |
|---|---|---|---|---|
| **main** | `four_rivers_village_main_run.json` | 45 s, 1351 frames | the story without pre-roll: flies start at 0 s, super fruit at 20 s, bite at 37.0 s (identical to the scene of commit c1955a9) | about 5 h, 46 GB |
| **intro** | `four_rivers_village_intro_run.json` | 22 s, 661 frames | the scene with its 18 s pre-roll, cut off after 4 s of story: 0-3 s the water settles (not shown), 3-18 s only the water moves and the flies wait, 18-22 s = story seconds 0-4 | about 40 min, 19 GB |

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

Story second s is main-run second s and intro-run second 18 + s. The shopper (`fly-bazaar`) is
within 1 cm of the same position in both runs for the 4 s that overlap, so the cut from the intro
run to the main run does not show; the heavy flies at the towers differ by up to 0.6 m after
4 s, so tower shots come from the main run. A new simulation is not guaranteed to repeat the old
one exactly. When you record new shots, follow and track cameras adapt to the body.
The supplied Blender track uses fixed coordinates for each frame. Check framing and
timing against your run before rendering the entire film.

## 2. Record the shots

One call per shot file, into one working folder `V` (each takes 1-3 min, mostly opening the run;
`--only NAME` records one shot, `--watch` keeps the run open and records a shot again when its
entry changes):

```bash
build/dev/fft_app --replay "$MAIN"  --record-shots scenes/video/shots_main_run.json            --video-dir V/rec
build/dev/fft_app --replay "$MAIN"  --record-shots scenes/video/shots_main_run_extra.json      --video-dir V/rec
build/dev/fft_app --replay "$MAIN"  --record-shots scenes/video/shots_main_run_earlier_cut.json --video-dir V/earlier_cut/rec
build/dev/fft_app --replay "$INTRO" --record-shots scenes/video/shots_intro_run.json           --video-dir V/rec_intro
```

Each shot gives `<name>.mp4` and `<name>.camera.json` (position, target and vertical field of view
of every recorded frame). In a shot file, `frames` are 1-based run frames (frame = 30 x seconds
+ 1) and `camera` is fixed, a path (keys with times from the shot's start), follow (rides at an
offset from a body) or track (stands or moves on a path and turns to a body); see [Shot lists](../../docs/USER_GUIDE.md#shot-lists).

## 3. Join the preview shots

The captioned version uses DejaVu Sans Bold (`sudo apt-get install fonts-dejavu-core`).

```bash
python3 scripts/make_video_cut.py scenes/video/final_cut_v3_edl.txt V/final_cut_v3.mp4 --dir V --camera V/final_cut_v3.camera.json
python3 scripts/make_video_cut.py scenes/video/final_cut_v3_edl.txt V/final_cut_v3_clean.mp4 --dir V --clean   # no captions, for the music edit
```

An edit list has one line per shot, `NAME IN OUT [FOLDER]`: seconds inside the recorded clip (IN
included, OUT excluded), and the folder under `V` it was recorded to (none: `rec`); `# @` lines
are the captions. Checked: built this way from the original recordings, the cut has the same
2472 frames and camera sequence as the original Polyscope preview.

## 4. The final cut, shot by shot

Seconds; positions in metres (x east, y north, z up; lake centre at the origin, water level
-0.45); camera and target are given at the first → last frame of the shot, fov is the vertical
field of view in degrees. "run seconds" are seconds of the run in the "run" column (for the intro
run, story time = run seconds - 18). The camera of every single frame is in
`final_cut_v3.camera.json` (`out` = frame of the cut, `run`, `run_frame`, `position`, `target`,
`fov`), which is what a Blender render should follow.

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
Several shots overlap or go back in run time on purpose (parallel action), e.g. 12, 13, 16 and
20: the race is shown from several sides before the bite at run second 37.0, which is first seen
in shot 21. Shot 19 runs past 37.0, but the fruit has left its frame by run second 36.4.

## 5. Render in Blender

`scripts/blender_import.py --camera-track` renders the cut through exactly these cameras: for
every entry of one run it sets `run_frame`, places the camera at `position` looking at `target`
with the vertical field of view `fov` (same framing as the Polyscope recording at any 16:9 size)
and writes `<DIR>/cut_<out>.png` (6 digits, the frame of the finished video). Existing files are
skipped. Use `--overwrite` to replace them. The 3.3 GB main animation takes
about a minute to read. Rendering a range keeps only the required run frames
in memory. The [README commands](../../README.md#render-the-film-in-blender)
cover one frame, a range, the entire film and FFmpeg encoding.

For a quick draft, render every tenth frame of the opening seconds at 720p
without mist. Keep drafts in their own directory so the full render can resume
without picking up preview frames.

```bash
blender --background --factory-startup -t 8 --python-exit-code 1 \
  --python scripts/blender_import.py -- "$INTRO/scene.json" "$INTRO/animation.json" \
  --render "$DIR/draft" --sky --hero-fly fly-bazaar --camera-track "$T" \
  --track-run intro --track-range 0 89 --track-step 10 --samples 8 --no-mist
```

The importer defaults to 1280 × 720. Cycles uses 64 samples and prefers OptiX
(CUDA first under WSL). Without either backend the importer selects EEVEE.
Use `--cpu` for Cycles on the CPU. The final film uses `--resolution 1920 1080`.
Several chunks can run at the same time in
separate terminals (different `--track-range`), as far as GPU memory allows (5-8 GB each).
Drafts: `--track-step 10` (every 10th frame), `--no-mist` (no mist volume). Measured (RTX 5080
laptop, `-t 8`, 720p, 32 samples): start-up 6 s (intro) and 53 s (main, of it 49 s reading
animation.json); per frame 12-18 s rendering plus, the first time a run frame is rendered, 1-1.6
min building its mist grid on the CPU (cached in `<run>/mist`, 0.12-0.14 GB per frame; the cut shows
1737 different run frames, about 235 GB); peak RAM 6-9 GB per process. Rendering a frame again, also out of
order, gives the same image.

### Stopping, resuming and using the whole machine

- **Stop and resume.** A file `STOP` in `<DIR>` ends every job cleanly before its next frame
  (`touch "$DIR/STOP"`; remove it and start the same calls again to go on). Frames and mist grids get
  their final names only when complete, so a killed job leaves nothing half written (left-over
  `part_*.png` and `*.vdb.part` files can be deleted).
- **Two renderers.** `--track-reverse` renders a chunk last frame first. One process going through
  the chunks from the start and one going through them from the end (with `--track-reverse`) share
  the GPU and meet in the middle; a frame another process has written meanwhile is skipped.
- **Mist ahead of the render.** Building a mist grid uses one CPU core, so a renderer that builds
  its own grids leaves the GPU idle most of the time. `scripts/precompute_mist.py` builds the same
  grids without loading the scene (0.7 GB RAM, one core per process):

  ```bash
  P="blender --background --factory-startup -t 1 --python scripts/precompute_mist.py --"
  # N processes share a run with --part K N (K = 0..N-1); --reverse starts at the end of the cut
  $P "$MAIN" --camera-track "$T" --track-run main --part 0 7 --stop-file "$DIR/STOP" --frames-dir "$DIR"
  $P "$MAIN" --camera-track "$T" --track-run main --part 0 7 --reverse --stop-file "$DIR/STOP" --frames-dir "$DIR"
  ```

  Existing grids are skipped, and with `--frames-dir` also run frames whose cut frames are all
  rendered. Its mist options must be the ones of the render (the defaults match).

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

The film hides them in the render only: the frames `out` 2426-2471 were rendered with
`--drop-stray-water 4` (liquid particles faster than 2 m/s and more than 4 m from bulk water are
not drawn; 8-69 particles per frame), all other frames without:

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
