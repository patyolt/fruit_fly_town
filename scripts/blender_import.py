"""Build a Blender scene from one saved run (scene.json + animation.json). Started by fft_app.

blender --factory-startup --python scripts/blender_import.py -- scene.json animation.json [--render OUTDIR]
    [--frames A B] [--camera X Y Z TX TY TZ] [--samples N] [--cpu] [--sky] [--river-water]
    [--mist-reference RHO] [--no-mist-mask] [--mist-spread S] [--resolution W H] [--lens MM]
    [--optix | --cuda] [--no-gpu-denoise] [--persistent] [--fly-look plain|eyes|fruitfly]
    [--hero-fly ID] [--no-mist] [--camera-track FILE [--track-run intro|main] [--track-range A B]
    [--track-step N] [--track-reverse] [--overwrite] [--mist-only]] [--drop-stray-water R]

--frames renders only frames A..B. --camera-track renders through a camera track (e.g.
scenes/video/final_cut_v3.camera.json: frames with out, run, run_frame, position, target, fov):
for each entry of --track-run (optionally only out in A..B, every N-th), the scene is set to
run_frame, the camera placed at position looking at target with the vertical field of view fov
(degrees; the same framing at any aspect ratio's height), rendered to <OUTDIR>/cut_<out, 6
digits>.png; entries whose file exists are skipped (resume) unless --overwrite. A file STOP in
OUTDIR stops the job cleanly before its next frame; frames and mist grids get their names only
when complete, so a killed job leaves nothing half written. --track-reverse: last entry first.
--mist-only: render nothing, only build the missing mist grids of the entries still to render
(CPU only; several such jobs may run beside the rendering one). Entries may go
back in run time and repeat. animation.json is streamed (it can be GBs on one line): only the
run frames to render (--frames or the track; else all) are kept, each with every body's state
there, plus every frame's fly positions (fly_look's smoothed headings); so only those frames are
right in the timeline. Soft fruit (deformable material, e.g. the super fruit) are drawn by their
deforming surface mesh (the outer shell of fft::TetMesh::sphere, smooth, ripe pink-red), hidden
before their spawn and after being eaten. --no-mist: droplets but no mist volume (quick drafts).
--camera places a perspective camera at X Y Z looking at
TX TY TZ (the showcase otherwise uses its orthographic overview), --lens sets its focal length
(default 32 mm), in any scene (--sky too); --resolution sets the output size (default 1280 720);
--samples sets Cycles' samples (default 64). Cycles runs on the NVIDIA GPU with OptiX, or CUDA if OptiX is not
available; under WSL CUDA comes first, because OptiX fails there at render time (error 7804).
--optix / --cuda force that backend first; --cpu renders with Cycles on the CPU. The image is
denoised with OpenImageDenoise (albedo + normal passes) on the GPU when Cycles renders there,
else on the CPU; --no-gpu-denoise keeps the denoiser on the CPU. --persistent keeps static
geometry between frames (use_persistent_data, a few percent faster). The effective settings are
printed ("FFT: render settings"). Village buildings (fft::Village, materials village_*) are drawn
as one mesh per look by lake_render.build_village. Showcase water is the clear water of blender_fluid.py
(blender_look.py; --river-water keeps lake_render's teal material); --sky uses blender_fluid.py's
sun and physical sky instead of the HDRI, so water, spray and mist look as in the fluid runs.
A showcase run whose water.bin holds spray parcels (FFTWATR2) also gets droplets and mist
(blender_spray.py, with the tuned defaults of blender_fluid.py). Rendering only:
--mist-reference RHO fades dilute mist by rho_s / (rho_s + RHO) (kg/m^3, local spray mass
concentration; default 10, 0: off); no mist is drawn inside the bulk liquid (1 - liquid volume
fraction; --no-mist-mask: off); --mist-spread S
sets the width of a parcel's cloud in particle spacings (Gaussian sd S/2 spacings, default 2).
--drop-stray-water R (rendering only, default off): liquid particles in flight (above 2 m/s)
farther than R m from bulk water (a 0.5 m cell with at least 8 particles) are not drawn; for lone
particles a solver glitch threw out of the water, which would show as 25 cm blobs flying over
the scene.
--fly-look (rendering only, fly_look.py; default eyes): plain draws flies as the plain sphere with
the simulated rotation; eyes adds compound eyes and a proboscis, fruitfly a banded amber body and
folded wings, and both turn the head smoothly towards the direction of flight. --hero-fly ID gives
that one fly the fruitfly look whatever --fly-look says (the showcase's main character, fly-bazaar).

Blender only renders here; the scene is authored and simulated in C++. Objects are created
through bpy.data rather than bpy.ops, so the script works both with a Blender window and in
--background mode (operators need a UI context that does not exist yet at startup).
"""
import bisect
import json
import math
import os
import re
import sys
import time
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Vector

started = time.time()
args = sys.argv[sys.argv.index('--') + 1:]
with open(args[0]) as f:
    scene_data = json.load(f)
render_dir = args[args.index('--render') + 1] if '--render' in args else None
frame_range = (int(args[args.index('--frames') + 1]), int(args[args.index('--frames') + 2])) if '--frames' in args else None
track = None  # --camera-track: the entries of --track-run to render, in the order of the cut
if '--camera-track' in args:
    with open(args[args.index('--camera-track') + 1]) as f:
        track = json.load(f)['frames']
    if '--track-run' in args:
        track = [e for e in track if e['run'] == args[args.index('--track-run') + 1]]
    if '--track-range' in args:
        a, b = int(args[args.index('--track-range') + 1]), int(args[args.index('--track-range') + 2])
        track = [e for e in track if a <= e['out'] <= b]
    track = track[::int(args[args.index('--track-step') + 1])] if '--track-step' in args else track
    if '--track-reverse' in args:
        track = track[::-1]
    if render_dir and '--overwrite' not in args:  # resume: frames already rendered are skipped
        track = [e for e in track if not Path(render_dir, 'cut_%06d.png' % e['out']).exists()]
    if not track:
        sys.exit('FFT: no camera track frames left to render')
fly_ids = {b['id'] for b in scene_data['bodies'] if b['kind'] == 'fly'}


def read_animation(path, wanted):
    """animation.json streamed frame by frame (it can be GBs on one line), keeping only the run
    frames in `wanted` (None: all). A kept frame lists every body that changed since the kept
    frame before it (the first: since the start), with its state at that frame, so the sparse
    format holds for the kept frames alone. Also returns every frame's fly states (`flies`, for
    fly_look's smoothed headings) and the number of frames of the run (`frame_count`)."""
    decoder = json.JSONDecoder()
    cache = {'frames': [], 'flies': []}
    pending = {}  # body id -> latest state not yet in a kept frame
    with open(path) as f:
        text = ''
        while not (start := re.search(r'"frames"\s*:\s*\[', text)):
            more = f.read(1 << 20)
            if not more:
                raise ValueError('no frames in ' + str(path))
            text += more
        cache.update(json.loads(text[:start.start()].rstrip().rstrip(',') + '}'))  # header, e.g. fps
        text, at, count = text[start.end():], 0, 0
        while True:
            while at < len(text) and text[at] in ' \t\r\n,':
                at += 1
            if at < len(text) and text[at] == ']':
                break
            try:
                frame, end = decoder.raw_decode(text, at)
            except json.JSONDecodeError:  # incomplete: read on (a frame can be MBs)
                more = f.read(1 << 24)
                if not more:
                    raise
                text, at = text[at:] + more, 0
                continue
            at = end
            if at > 1 << 24:
                text, at = text[at:], 0
            count += 1
            frame.setdefault('time', frame['frame'] / cache.get('fps', 30))
            for s in frame['bodies']:
                pending[s['id']] = s
            cache['flies'].append({'frame': frame['frame'], 'time': frame['time'],
                                   'bodies': [s for s in frame['bodies'] if s['id'] in fly_ids]})
            if wanted is None or frame['frame'] in wanted:
                cache['frames'].append({'frame': frame['frame'], 'time': frame['time'],
                                        'bodies': list(pending.values()), 'soft': frame.get('soft', [])})
                pending = {}
        cache.update(json.loads('{' + (text[at + 1:] + f.read()).strip().lstrip(',')))  # trailer, e.g. module
    cache['frame_count'] = count
    return cache


wanted = None  # run frames to keep: all, --frames A..B or those of the camera track
if track:
    wanted = {e['run_frame'] for e in track}
elif frame_range:
    wanted = set(range(frame_range[0], frame_range[1] + 1))
cache = read_animation(args[1], wanted)
if not cache['frames']:
    sys.exit('FFT: none of the requested frames is in ' + args[1])
print('FFT: read %d of %d frames in %.0f s' % (len(cache['frames']), cache['frame_count'], time.time() - started), flush=True)
camera_args = [float(a) for a in args[args.index('--camera') + 1:args.index('--camera') + 7]] if '--camera' in args else None
samples = int(args[args.index('--samples') + 1]) if '--samples' in args else 64
mist_reference = float(args[args.index('--mist-reference') + 1]) if '--mist-reference' in args else 10.0
mist_spread = float(args[args.index('--mist-spread') + 1]) if '--mist-spread' in args else 2.0
resolution = (int(args[args.index('--resolution') + 1]), int(args[args.index('--resolution') + 2])) if '--resolution' in args else (1280, 720)
lens = float(args[args.index('--lens') + 1]) if '--lens' in args else 32
fly_look = args[args.index('--fly-look') + 1] if '--fly-look' in args else 'eyes'
hero_fly = args[args.index('--hero-fly') + 1] if '--hero-fly' in args else None

COLORS = {'fruit': (.8, .08, .025), 'fly': (.08, .12, .18), 'rigid': (.36, .15, .045)}

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fly_look as fly_look_module
if fly_look not in fly_look_module.LOOKS:
    sys.exit('--fly-look must be one of ' + ', '.join(fly_look_module.LOOKS))

scene = bpy.data.scenes[0]
for obj in list(bpy.data.objects):  # remove the default cube, camera and light
    bpy.data.objects.remove(obj, do_unlink=True)


def material(name, color):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.node_tree.nodes['Principled BSDF'].inputs['Base Color'].default_value = (*color, 1)
    return m


def mesh(name, build):
    """New mesh filled by build(bm), e.g. a bmesh.ops.create_* call."""
    data = bpy.data.meshes.new(name)
    bm = bmesh.new()
    build(bm)
    bm.to_mesh(data)
    bm.free()
    return data


def add_object(name, data):
    obj = bpy.data.objects.new(name, data)
    scene.collection.objects.link(obj)
    return obj


# One object per body: unit sphere (scaled by the cached radius) or unit cube (scaled by size).
# The showcase's tower bricks (bond group tower*) and village buildings (materials village_*)
# are drawn as whole meshes by lake_render, its trees (fixed bodies tree-*, the trunks) as the
# BlenderKit pine. Flies get the --fly-look mesh and, unless plain, a rotation facing their flight.
objects = {}
fly_rotations = {}  # fly id -> {frame: displayed rotation}
deformable = {name for name, m in scene_data.get('physical_materials', {}).items() if m.get('type') == 'DEFORMABLE'}
soft_bodies = [b for b in scene_data['bodies'] if b['kind'] == 'fruit' and b.get('material') in deformable]
for b in scene_data['bodies']:
    if (b.get('bond_group', '').startswith('tower') or b['id'].startswith('tree-')
            or b.get('material', '').startswith('village_') or b in soft_bodies):  # soft: drawn by its mesh
        continue
    look = 'fruitfly' if b['id'] == hero_fly else fly_look
    if b['kind'] == 'fly' and look != 'plain':
        data = fly_look_module.build_mesh(look, material)
        fly_rotations[b['id']] = fly_look_module.orientations({'fps': cache['fps'], 'frames': cache['flies']}, b['id'])
    elif b['shape'] == 'sphere':
        data = mesh(b['id'], lambda bm: bmesh.ops.create_uvsphere(bm, u_segments=32, v_segments=16, radius=1))
        for polygon in data.polygons:
            polygon.use_smooth = True
    else:
        data = mesh(b['id'], lambda bm: bmesh.ops.create_cube(bm, size=1))
    if not data.materials:
        data.materials.append(material('FFT ' + b['kind'], COLORS.get(b['kind'], COLORS['rigid'])))
    obj = add_object(b['id'], data)
    obj.rotation_mode = 'QUATERNION'
    objects[b['id']] = (obj, b)

# Key every kept frame. A sparse animation lists a body only when it changed: after a gap,
# its last state is keyed again on the frame before, so it holds still until then (only the
# kept frames are right: with --frames or --camera-track, render nothing else).
def key(obj, b, s, frame):
    obj.location = s['position']
    obj.rotation_quaternion = fly_rotations.get(b['id'], {}).get(frame, s['rotation'])
    # radius 0: eaten, or not spawned yet (spawn_time): a box is hidden by scale 0 as well
    obj.scale = (s['radius'],) * 3 if b['shape'] == 'sphere' else (b['size'] if s['radius'] > 0 else (0, 0, 0))
    for path in ('location', 'rotation_quaternion', 'scale'):
        obj.keyframe_insert(path, frame=frame)


listed = {}  # body id -> (frame, state) last keyed
for state in cache['frames']:
    for s in state['bodies']:
        if s['id'] not in objects:
            continue
        obj, b = objects[s['id']]
        last = listed.get(s['id'])
        if last and last[0] < state['frame'] - 1:
            key(obj, b, last[1], state['frame'] - 1)
        key(obj, b, s, state['frame'])
        listed[s['id']] = (state['frame'], s)

kept = [state['frame'] for state in cache['frames']]


def kept_index(frame):
    """Index of the last kept frame at or before `frame` (-1: none)."""
    return bisect.bisect_right(kept, frame) - 1


def icosphere(refinement):
    """The unit icosphere of fft::TetMesh::sphere: points and outward triangles."""
    t = (1 + 5 ** .5) / 2
    points = [Vector(p).normalized() for p in ((-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t),
                                               (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1))]
    triangles = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6),
                 (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10),
                 (8, 6, 7), (9, 8, 1)]
    for _ in range(refinement):
        middle = {}

        def midpoint(a, b):
            if (min(a, b), max(a, b)) not in middle:
                points.append((points[a] + points[b]).normalized())
                middle[min(a, b), max(a, b)] = len(points) - 1
            return middle[min(a, b), max(a, b)]
        finer = []
        for a, b, c in triangles:
            ab, bc, ca = midpoint(a, b), midpoint(b, c), midpoint(c, a)
            finer += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        triangles = finer
    return points, [f if (points[f[1]] - points[f[0]]).cross(points[f[2]] - points[f[0]]).dot(points[f[0]]) > 0
                    else f[::-1] for f in triangles]


def fruit_flesh_material():
    """A ripe pink-red fruit skin: glossy, a little translucent, faintly mottled."""
    m = bpy.data.materials.new('FFT super fruit')
    m.use_nodes = True
    nodes, links = m.node_tree.nodes, m.node_tree.links
    bsdf = nodes['Principled BSDF']
    for name, value in (('Roughness', .32), ('Subsurface Weight', .25), ('Subsurface Radius', (1, .3, .25)),
                        ('Subsurface Scale', .05), ('Coat Weight', .35), ('Coat Roughness', .12)):
        bsdf.inputs[name].default_value = value
    noise = nodes.new('ShaderNodeTexNoise')
    noise.inputs['Scale'].default_value = 3
    noise.inputs['Detail'].default_value = 4
    rest = nodes.new('ShaderNodeAttribute')  # the mesh's rest shape: the mottling moves with the skin
    rest.attribute_name = 'rest'
    links.new(rest.outputs['Vector'], noise.inputs['Vector'])
    ramp = nodes.new('ShaderNodeValToRGB')
    ramp.color_ramp.elements[0].color = (.42, .012, .05, 1)
    ramp.color_ramp.elements[1].color = (.75, .07, .16, 1)
    links.new(noise.outputs['Fac'], ramp.inputs['Fac'])
    links.new(ramp.outputs['Color'], bsdf.inputs['Base Color'])
    return m


# Soft fruit (deformable material): their surface mesh, the outer shell of fft::TetMesh::sphere,
# follows the frame's `soft` vertices; hidden in frames without them (not spawned yet, eaten).
settings = scene_data.get('settings', {})
for b in soft_bodies:
    unit, triangles = icosphere(settings.get('fruit_mesh_refinement', 1))
    first = 1 + (settings.get('fruit_mesh_layers', 3) - 1) * len(unit)  # the outer shell's vertices
    data = bpy.data.meshes.new(b['id'])
    data.from_pydata([b['radius'] * p for p in unit], [], triangles)
    data.shade_smooth()
    data.attributes.new('rest', 'FLOAT_VECTOR', 'POINT').data.foreach_set('vector', [x for p in unit for x in p])
    data.materials.append(fruit_flesh_material())
    obj = add_object(b['id'], data)
    subdivision = obj.modifiers.new('Smooth', 'SUBSURF')
    subdivision.levels, subdivision.render_levels = 1, 2
    vertices = [next((s['vertices'] for s in state['soft'] if s['id'] == b['id']), None) for state in cache['frames']]

    def update_soft(sc, *_, obj=obj, vertices=vertices, first=first, n=len(unit)):
        i = kept_index(sc.frame_current)
        v = vertices[i] if i >= 0 else None
        obj.hide_render = obj.hide_viewport = v is None
        if v is not None:
            obj.data.vertices.foreach_set('co', np.asarray(v, np.float32)[3 * first:3 * (first + n)])
            obj.data.update()
    bpy.app.handlers.frame_change_pre.append(update_soft)

# Ground, sun, camera, sky.
ground_z = scene_data.get('settings', {}).get('ground_z', 0)
showcase = scene_data.get('terrain') == 'four_rivers_v1'
if not showcase:
    ground = add_object('Ground', mesh('Ground', lambda bm: bmesh.ops.create_grid(bm, x_segments=1, y_segments=1, size=100)))
    ground.location.z = ground_z
    ground.data.materials.append(material('FFT ground', (.12, .16, .1)))

sun = add_object('Sun', bpy.data.lights.new('Sun', 'SUN'))
sun.data.energy = 3
sun.rotation_euler = (.6, .2, .8)

camera = add_object('Camera', bpy.data.cameras.new('Camera'))
camera.location = (6, -8, 5)
camera.rotation_euler = (Vector((.5, 0, 1)) - camera.location).to_track_quat('-Z', 'Y').to_euler()
scene.camera = camera

scene.world = bpy.data.worlds.new('FFT world')
scene.world.color = (.18, .22, .3)

if any(b.get('material', '').startswith('village_') for b in scene_data['bodies']):
    import lake_render
    lake_render.build_village(scene_data, cache, scene, add_object)
if showcase:
    import lake_render
    run = Path(args[1]).resolve().parent
    lake_render.build_terrain(run, scene, add_object, material, scene_data)
    lake_render.build_towers(run, add_object, scene_data, cache, scene)
    lake_render.build_trees(run, scene_data, cache, scene)
    if scene_data.get('water') and cache.get('module', 'all') in ('fluid', 'all'):
        spacing = scene_data['water']['material']['smoothing_radius'] / 2
        lake_render.animate_water(run / 'water.bin', scene, spacing, add_object, material, cache['frame_count'],
                                   stray=float(args[args.index('--drop-stray-water') + 1]) if '--drop-stray-water' in args else 0.)
        import blender_look
        if '--river-water' not in args:  # the clear water of blender_fluid.py, not the teal tint
            for m in bpy.data.materials:
                if m.name.startswith('River water'):
                    blender_look.make_clear(m)
            for name in ('Lake and rivers', 'Water surface'):  # as in blender_fluid.py: the water
                if name in bpy.data.objects:                    # casts no shadow, light reaches the bed
                    bpy.data.objects[name].visible_shadow = False
        with open(run / 'water.bin', 'rb') as f:
            has_spray = f.read(8) == b'FFTWATR2'
        if has_spray:
            import blender_spray
            spray = blender_spray.Spray(run / 'water.bin', scene, add_object, str(run / 'mist'), spacing,
                                        spread=mist_spread, anisotropy=.5, density_scale=.02,
                                        mist_reference=mist_reference, mask_liquid='--no-mist-mask' not in args,
                                        mist='--no-mist' not in args)
            bpy.app.handlers.frame_change_pre.append(spray.handler)
if '--sky' in args:  # blender_fluid.py's sun and physical sky instead of the HDRI (or the plain world)
    sun.data.angle = .05
    sun.rotation_euler = (.75, .15, .9)
    import blender_look
    blender_look.physical_sky(scene, sun)


def look_from(position, target, fov=None):
    """Perspective camera at `position` looking at `target` (z up); `fov`: vertical field of
    view in degrees (as Polyscope's), else the focal length --lens."""
    data = scene.camera.data
    data.type = 'PERSP'
    data.clip_end = 2000
    if fov is None:
        data.sensor_fit, data.lens = 'AUTO', lens
    else:  # the vertical extent fixed: the same framing at any aspect ratio's height
        data.sensor_fit = 'VERTICAL'
        data.lens = data.sensor_height / 2 / math.tan(math.radians(fov) / 2)
    scene.camera.location = position
    scene.camera.rotation_euler = (Vector(target) - Vector(position)).to_track_quat('-Z', 'Y').to_euler()


if camera_args:  # replaces lake_render's orthographic overview (showcase) or the default view
    look_from(camera_args[:3], camera_args[3:])

# Timeline and output size.
scene.render.fps = cache['fps']
if track:
    scene.frame_start, scene.frame_end = min(kept), max(kept)
    look_from(track[0]['position'], track[0]['target'], track[0]['fov'])
    if not render_dir:  # a window: show the first entry (rendering sets each frame itself)
        scene.frame_set(track[0]['run_frame'])
else:
    scene.frame_start, scene.frame_end = frame_range or (1, cache['frame_count'])
    scene.frame_set(scene.frame_start)
scene.render.resolution_x, scene.render.resolution_y = resolution

# Render engine: Cycles on the NVIDIA GPU when available, otherwise EEVEE.
# OptiX first, except under WSL, where OptiX fails at render time (error 7804) and CUDA comes first.
engines = {e.identifier for e in bpy.types.RenderSettings.bl_rna.properties['engine'].enum_items}
scene.render.engine = 'BLENDER_EEVEE_NEXT' if 'BLENDER_EEVEE_NEXT' in engines else 'BLENDER_EEVEE'
prefs = bpy.context.preferences.addons['cycles'].preferences
if '--cpu' in args:  # Cycles on the CPU, e.g. while a simulation holds the GPU's memory
    scene.render.engine = 'CYCLES'
    scene.cycles.device = 'CPU'
    scene.cycles.samples = samples
    scene.cycles.volume_bounces = 16
try:
    wsl = 'microsoft' in Path('/proc/sys/kernel/osrelease').read_text().lower()
except OSError:
    wsl = False
if '--cpu' in args:
    backends = ()
elif '--cuda' in args or (wsl and '--optix' not in args):
    backends = ('CUDA', 'OPTIX')
else:
    backends = ('OPTIX', 'CUDA')
for backend in backends:
    try:
        prefs.compute_device_type = backend
        prefs.refresh_devices()
        if any(d.type == backend for d in prefs.devices):
            for d in prefs.devices:
                d.use = d.type == backend
            scene.render.engine = 'CYCLES'
            scene.cycles.device = 'GPU'
            scene.cycles.samples = samples
            scene.cycles.volume_bounces = 16  # spray clouds are optically thick (as in blender_fluid.py)
            print('FFT: Cycles on', backend)
            break
    except (TypeError, RuntimeError):
        pass

if scene.render.engine == 'CYCLES':  # OpenImageDenoise, on the GPU when Cycles renders there
    scene.cycles.use_denoising = True
    scene.cycles.denoiser = 'OPENIMAGEDENOISE'
    scene.cycles.denoising_input_passes = 'RGB_ALBEDO_NORMAL'
    scene.cycles.denoising_prefilter = 'ACCURATE'
    if hasattr(scene.cycles, 'denoising_use_gpu'):
        scene.cycles.denoising_use_gpu = scene.cycles.device == 'GPU' and '--no-gpu-denoise' not in args
if '--persistent' in args:
    scene.render.use_persistent_data = True
c = scene.cycles
print('FFT: render settings engine', scene.render.engine, 'device', c.device, 'backend', prefs.compute_device_type,
      'samples', c.samples, 'use_denoising', c.use_denoising, 'denoiser', c.denoiser,
      'denoising_use_gpu', getattr(c, 'denoising_use_gpu', None), 'passes', c.denoising_input_passes,
      'prefilter', c.denoising_prefilter, 'use_adaptive_sampling', c.use_adaptive_sampling,
      'adaptive_threshold', c.adaptive_threshold, 'use_persistent_data', scene.render.use_persistent_data)

print('FFT: loaded', len(objects), 'bodies,', len(cache['frames']), 'frames')
if render_dir and track:  # the cut's frames of this run, each through its own camera
    print('FFT: start-up %.0f s, rendering %d camera track frames' % (time.time() - started, len(track)), flush=True)
    mist_only = '--mist-only' in args
    for e in track:
        if Path(render_dir, 'STOP').exists():  # a clean stop between frames (start again to go on)
            print('FFT: STOP file in %s, stopping before cut frame %d' % (render_dir, e['out']), flush=True)
            break
        begin = time.time()
        out = Path(render_dir, 'cut_%06d.png' % e['out'])
        if mist_only:  # only build the mist grids of the frames still to render (they are cached)
            if ('spray' in globals() and spray.style == 'mist' and not out.exists()
                    and not Path(spray.mist_path(e['run_frame'] - 1)).exists()):
                scene.frame_set(e['run_frame'])
            continue
        if out.exists() and '--overwrite' not in args:  # rendered meanwhile by another process
            continue
        scene.frame_set(e['run_frame'])
        look_from(e['position'], e['target'], e['fov'])
        part = out.with_name('part_%d_' % os.getpid() + out.name)  # complete before it gets its name
        scene.render.filepath = str(part)
        bpy.ops.render.render(write_still=True)
        os.replace(part, out)
        print('FFT: cut frame %d (%s run frame %d) in %.1f s' % (e['out'], e['run'], e['run_frame'], time.time() - begin), flush=True)
    print('FFT: rendered to', render_dir)
elif render_dir:
    print('FFT: start-up %.0f s' % (time.time() - started), flush=True)
    scene.render.filepath = render_dir.rstrip('/') + '/frame_'
    bpy.ops.render.render(animation=True)
    print('FFT: rendered to', render_dir)
