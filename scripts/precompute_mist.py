"""Build the mist grids of a run ahead of rendering, exactly as blender_import.py would (same
parameters, same cache files in <run>/mist), without loading the scene: about 1 CPU core per
process, so several can run beside the rendering Blender.

blender --background --factory-startup --python scripts/precompute_mist.py -- RUN
    --camera-track FILE --track-run intro|main [--reverse] [--part K N] [--stop-file PATH]
    [--frames-dir DIR]
    [--mist-reference RHO] [--no-mist-mask] [--mist-spread S]

Builds the grid of every run frame the camera track shows of that run, in the order of the cut;
--part K N takes every N-th of them starting at the K-th (K = 0..N-1), so N processes share the
work. Grids that exist are skipped; with --frames-dir, also the run frames whose cut frames
(cut_<out>.png) are all rendered already. A file at --stop-file stops it before its next grid.
The mist options must be the ones the render uses (the defaults are blender_import.py's).
"""
import json
import os
import sys
import time

args = sys.argv[sys.argv.index('--') + 1:]
run = args[0]
value = lambda name, default: type(default)(args[args.index(name) + 1]) if name in args else default
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import blender_spray  # noqa: E402

with open(os.path.join(run, 'scene.json')) as f:
    spacing = json.load(f)['water']['material']['smoothing_radius'] / 2
with open(args[args.index('--camera-track') + 1]) as f:
    track = [e for e in json.load(f)['frames'] if e['run'] == args[args.index('--track-run') + 1]]
outs = {}  # run frame -> the cut frames that show it, run frames in the order of the cut
for e in track:
    outs.setdefault(e['run_frame'], []).append(e['out'])
frames = list(outs)
if '--reverse' in args:  # from the end of the cut
    frames.reverse()
if '--part' in args:
    k, n = int(args[args.index('--part') + 1]), int(args[args.index('--part') + 2])
    frames = frames[k::n]
stop = value('--stop-file', '')
frames_dir = value('--frames-dir', '')

s = blender_spray.Spray.__new__(blender_spray.Spray)  # the mist part only: no Blender objects
s.water = blender_spray.WaterFile(os.path.join(run, 'water.bin'))
s.spacing = spacing
s.reference = value('--mist-reference', 10.0)
s.mask_liquid = '--no-mist-mask' not in args
s.cache_dir = os.path.join(run, 'mist')
s.spread = value('--mist-spread', 2.0) * spacing
s.voxel = spacing / 4
s.sphere_diameter = 1e-3
s.max_spheres = 32
s.q_ext = 2.0
os.makedirs(s.cache_dir, exist_ok=True)

built = 0
for frame in frames:
    if stop and os.path.exists(stop):
        print('FFT mist: stop file, stopping', flush=True)
        break
    index = frame - 1
    path = s.mist_path(index)
    if os.path.exists(path):
        continue
    if frames_dir and all(os.path.exists(os.path.join(frames_dir, 'cut_%06d.png' % o)) for o in outs[frame]):
        continue
    begin = time.time()
    p = s.water.parcels(index)
    _, _, big, counts = s.sphere_points(p)
    s.mist_grid(p, big, counts, path, s.water.liquid(index) if s.mask_liquid else None)
    built += 1
    print('FFT mist: frame %d built in %.1f s (%.1f MB)' % (frame, time.time() - begin, os.path.getsize(path) / 1e6), flush=True)
print('FFT mist: done, %d grids built' % built, flush=True)
