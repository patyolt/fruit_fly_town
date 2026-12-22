#!/usr/bin/env python3
"""Join recorded shots into one video, following an edit list (scenes/video/*_edl.txt).

    python3 scripts/make_video_cut.py EDL.txt OUT.mp4 [--dir DIR] [--clean] [--camera OUT.camera.json]

The shots are the MP4s written by `fft_app --replay RUN --record-shots SHOTS.json --video-dir ...`
(docs/USER_GUIDE.md, "Shot lists"). An edit list has one line per shot, in order:

    SHOT_NAME IN OUT [FOLDER]

IN and OUT are seconds inside the recorded clip (IN included, OUT excluded, cut on whole frames),
FOLDER is where that clip was recorded, relative to --dir (default: the current directory); no
FOLDER means `rec`. A line `# @ text` gives the caption of the next shot (default: its name);
other lines starting with # are comments. Captions (shot number and text in a bar at the bottom)
are left out with --clean. --camera joins the shots' .camera.json files into one track for the
whole cut: per frame `out` (frame of the cut), `run` (`intro` for clips from a folder called
rec_intro, else `main`), `run_frame` (1-based frame of that run), `position`, `target`, `fov`.
Needs ffmpeg. Videos are 30 fps, H.264, yuv420p.
"""
import argparse
import json
import os
import subprocess

FPS = 30
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("edl")
parser.add_argument("out")
parser.add_argument("--dir", default=".")
parser.add_argument("--clean", action="store_true")
parser.add_argument("--camera")
a = parser.parse_args()

entries, caption = [], None
with open(a.edl) as f:
    for line in f:
        line = line.strip()
        if line.startswith("# @ "):
            caption = line[4:]
        if not line or line.startswith("#"):
            continue
        name, start, end, *folder = line.split()
        clip = os.path.join(a.dir, folder[0] if folder else "rec", name)
        entries.append((clip, round(float(start) * FPS), round(float(end) * FPS), caption or name.replace("_", " ")))
        caption = None

inputs, filters, track = [], [], []
for k, (clip, i, j, text) in enumerate(entries):
    inputs += ["-i", clip + ".mp4"]
    chain = "[%d:v]trim=start_frame=%d:end_frame=%d,setpts=PTS-STARTPTS" % (k, i, j)
    if not a.clean:
        text = "".join(c for c in text if c not in ":,'%\\")
        chain += (",drawbox=x=0:y=ih-40:w=iw:h=40:color=black@0.6:t=fill,drawtext=fontfile=%s:text='%02d  %s':"
                  "x=16:y=h-30:fontsize=22:fontcolor=white" % (FONT, k + 1, text))
    filters.append(chain + "[v%d]" % k)
    if a.camera:
        with open(clip + ".camera.json") as f:
            frames = json.load(f)["frames"]
        run = "intro" if os.path.basename(os.path.dirname(clip)) == "rec_intro" else "main"
        for s in frames[i:j]:
            track.append(dict(s, out=len(track), run=run))
    print("%6.2f s  %-28s clip frames %4d-%4d  (%.2f s)" % (sum(e[2] - e[1] for e in entries[:k]) / FPS,
                                                           os.path.basename(clip), i, j - 1, (j - i) / FPS))
filters.append("".join("[v%d]" % k for k in range(len(entries))) + "concat=n=%d:v=1[v]" % len(entries))
subprocess.run(["ffmpeg", "-nostdin", "-loglevel", "error", "-y", *inputs, "-filter_complex", ";".join(filters),
                "-map", "[v]", "-r", str(FPS), "-c:v", "libx264", "-crf", "18", "-pix_fmt", "yuv420p",
                "-movflags", "+faststart", a.out], check=True)
total = sum(e[2] - e[1] for e in entries)
print("%s: %d shots, %d frames, %.2f s" % (a.out, len(entries), total, total / FPS))
if a.camera:
    with open(a.camera, "w") as f:
        json.dump({"fps": FPS, "frames": track}, f)
    print("%s: %d camera frames" % (a.camera, len(track)))
