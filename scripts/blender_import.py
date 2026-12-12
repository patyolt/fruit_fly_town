"""Build a Blender scene from one saved run (scene.json + animation.json). Started by fft_app.

blender --factory-startup --python scripts/blender_import.py -- scene.json animation.json [--render OUTDIR]
    [--frames A B] [--camera X Y Z TX TY TZ] [--samples N] [--cpu] [--sky] [--river-water]
    [--mist-reference RHO] [--no-mist-mask] [--mist-spread S] [--resolution W H] [--lens MM]
    [--optix | --cuda] [--no-gpu-denoise] [--persistent] [--fly-look plain|eyes|fruitfly]
    [--hero-fly ID]

--frames renders only frames A..B; --camera places a perspective camera at X Y Z looking at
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
--fly-look (rendering only, fly_look.py; default eyes): plain draws flies as the plain sphere with
the simulated rotation; eyes adds compound eyes and a proboscis, fruitfly a banded amber body and
folded wings, and both turn the head smoothly towards the direction of flight. --hero-fly ID gives
that one fly the fruitfly look whatever --fly-look says (the showcase's main character, fly-bazaar).

Blender only renders here; the scene is authored and simulated in C++. Objects are created
through bpy.data rather than bpy.ops, so the script works both with a Blender window and in
--background mode (operators need a UI context that does not exist yet at startup).
"""
import json
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Vector

args = sys.argv[sys.argv.index('--') + 1:]
with open(args[0]) as f:
    scene_data = json.load(f)
with open(args[1]) as f:
    cache = json.load(f)
render_dir = args[args.index('--render') + 1] if '--render' in args else None
frame_range = (int(args[args.index('--frames') + 1]), int(args[args.index('--frames') + 2])) if '--frames' in args else None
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
for b in scene_data['bodies']:
    if (b.get('bond_group', '').startswith('tower') or b['id'].startswith('tree-')
            or b.get('material', '').startswith('village_')):
        continue
    look = 'fruitfly' if b['id'] == hero_fly else fly_look
    if b['kind'] == 'fly' and look != 'plain':
        data = fly_look_module.build_mesh(look, material)
        fly_rotations[b['id']] = fly_look_module.orientations(cache, b['id'])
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

# Key every cached frame. A sparse animation lists a body only when it changed: after a gap,
# its last state is keyed again on the frame before, so it holds still until then.
def key(obj, b, s, frame):
    obj.location = s['position']
    obj.rotation_quaternion = fly_rotations[b['id']][frame] if b['id'] in fly_rotations else s['rotation']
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
        lake_render.animate_water(run / 'water.bin', scene, spacing, add_object, material, len(cache['frames']))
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
                                        mist_reference=mist_reference, mask_liquid='--no-mist-mask' not in args)
            bpy.app.handlers.frame_change_pre.append(spray.handler)
if '--sky' in args:  # blender_fluid.py's sun and physical sky instead of the HDRI (or the plain world)
    sun.data.angle = .05
    sun.rotation_euler = (.75, .15, .9)
    import blender_look
    blender_look.physical_sky(scene, sun)
if camera_args:  # replaces lake_render's orthographic overview (showcase) or the default view
    scene.camera.data.type = 'PERSP'
    scene.camera.data.lens = lens
    scene.camera.data.clip_end = 2000
    scene.camera.location = camera_args[:3]
    scene.camera.rotation_euler = (Vector(camera_args[3:]) - scene.camera.location).to_track_quat('-Z', 'Y').to_euler()

# Timeline and output size.
scene.render.fps = cache['fps']
scene.frame_start, scene.frame_end = frame_range or (1, cache['frames'][-1]['frame'])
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
if render_dir:
    scene.render.filepath = render_dir.rstrip('/') + '/frame_'
    bpy.ops.render.render(animation=True)
    print('FFT: rendered to', render_dir)
