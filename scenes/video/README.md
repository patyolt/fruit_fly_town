# Presentation video: shot lists and edit lists

Cameras and cuts of the showcase video (prototype recorded in the Polyscope replay; the same
cameras are meant for the Blender render). Record a shot file with
`build/dev/fft_app --replay RUN --record-shots FILE.json --video-dir DIR` (README, "Shot lists"):
every shot gives `DIR/<name>.mp4` and `DIR/<name>.camera.json` (camera position, target and
vertical field of view of every frame).

Two runs of `scenes/four_rivers_village.json` are used:
- **main run**: the 45 s story without pre-roll (the scene of commit 88151b7, 1351 frames);
- **intro run**: the first 22 s of the scene with its 18 s pre-roll (661 frames): settled, moving
  water, the flies waiting; story second s = intro-run second 18 + s.

| File | Run | What |
|---|---|---|
| `shots_main_run.json` | main | the shots of both cuts below (and alternates) |
| `shots_main_run_extra.json` | main | `Closing_in_bridge`, the longer shot of the heavy fly breaking the south-east foot bridge |
| `shots_intro_run.json` | intro | the opening shots with moving water |
| `shots_main_run_earlier_cut.json` | main | the shots of an earlier cut; the final edit uses `03_heavy_fly_tower2` from it |
| `final_cut_v3_edl.txt` | | the final edit, 82.4 s, 22 shots: one line per shot, `NAME IN OUT [FOLDER]`, seconds inside the recorded clip; `# @` lines are captions |
| `alternative_cut_v2_edl.txt` | | the alternative edit, 78.4 s, 20 shots |

In the edit lists the folder `rec_intro` means a shot of `shots_intro_run.json`,
`earlier_cut/rec` one of `shots_main_run_earlier_cut.json`, no folder one of the main-run files.
Frames in the shot files are 1-based run frames (frame = 30 x seconds + 1).
