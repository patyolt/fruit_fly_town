"""Render one saved fluid run (runs/fluid/<run>/) in Blender. Started by fft_fluid_render.

blender --factory-startup --python scripts/blender_fluid.py -- RUN_DIR [--render OUTDIR] [--frames A B]
    [--camera X Y Z TX TY TZ] [--samples N] [--spray mist|water]
    [--mist-spread S] [--mist-anisotropy G] [--mist-density F] [--drop-diameter D]
    [--sky] [--sun W] [--sky-strength F]

The water surface was already reconstructed in C++ (particles -> scalar field -> marching
cubes, src/render/FluidSurface.cpp) and stored per frame in surface.bin. Here one object,
"Water", gets the mesh of the current frame from a frame-change handler, so scrubbing the
timeline and rendering an animation both show the right surface. The material is clear
water: full transmission, IOR 1.33, a light blue absorption inside. Basin and bodies come
from run.json. Objects are made through bpy.data (no operators), so this works with a
window and in --background mode. When the run has spray (water.bin, FFTWATR2), droplets and mist
are added by blender_spray.py.
"""
import json
import os
import struct
import sys

import bmesh
import bpy
import numpy as np
from mathutils import Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import blender_look  # noqa: E402  (clear water and sky, shared with blender_import.py)

args = sys.argv[sys.argv.index('--') + 1:]
run_dir = args[0]
render_dir = args[args.index('--render') + 1] if '--render' in args else None
frame_range = (int(args[args.index('--frames') + 1]), int(args[args.index('--frames') + 2])) if '--frames' in args else None
camera_args = [float(a) for a in args[args.index('--camera') + 1:args.index('--camera') + 7]] if '--camera' in args else None
samples = int(args[args.index('--samples') + 1]) if '--samples' in args else 64
spray_style = args[args.index('--spray') + 1] if '--spray' in args else 'mist'


def option(name, default):
    return float(args[args.index(name) + 1]) if name in args else default


spray_options = dict(spread=option('--mist-spread', 2.0),            # parcel cloud width, spacings
                     anisotropy=option('--mist-anisotropy', .5),    # scattering direction, -1..1
                     density_scale=option('--mist-density', .02),    # times the physical extinction
                     sphere_diameter=option('--drop-diameter', 1e-3))  # drops drawn as spheres from (m)
with open(os.path.join(run_dir, 'run.json')) as f:
    info = json.load(f)

scene = bpy.data.scenes[0]
for obj in list(bpy.data.objects):  # remove the default cube, camera and light
    bpy.data.objects.remove(obj, do_unlink=True)


# ---------------------------------------------------------------- helpers
def principled(name, color, roughness=.5):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes['Principled BSDF']
    bsdf.inputs['Base Color'].default_value = (*color, 1)
    bsdf.inputs['Roughness'].default_value = roughness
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


# ---------------------------------------------------------------- water surface per frame
class SurfaceFile:
    """surface.bin: 'FFTS', version, frame count, uint64 offset per frame; at each offset
    V, T (uint32), V * xyz float32, T * abc uint32 (docs/INTERFACES.md)."""

    def __init__(self, path):
        self.file = open(path, 'rb')
        magic, version, count = struct.unpack('<4sII', self.file.read(12))
        if magic != b'FFTS' or version != 1:
            raise RuntimeError('Not a fluid surface file: ' + path)
        self.offsets = np.frombuffer(self.file.read(8 * count), dtype='<u8')

    def __len__(self):
        return len(self.offsets)

    def read(self, index):
        self.file.seek(int(self.offsets[index]))
        vertices, triangles = struct.unpack('<II', self.file.read(8))
        xyz = np.frombuffer(self.file.read(12 * vertices), dtype='<f4')
        abc = np.frombuffer(self.file.read(12 * triangles), dtype='<u4')
        return xyz, abc


surfaces = SurfaceFile(os.path.join(run_dir, 'surface.bin'))
WATER = blender_look.clear_water_material()
water = add_object('Water', bpy.data.meshes.new('Water'))
# Without refractive caustics, Cycles would block sunlight at the water surface and leave the
# pool floor black; letting the water cast no shadow lights the floor through it.
water.visible_shadow = False
shown = {'index': None}


def surface_mesh(index):
    xyz, abc = surfaces.read(index)
    data = bpy.data.meshes.new('Water %d' % (index + 1))
    data.vertices.add(len(xyz) // 3)
    data.vertices.foreach_set('co', xyz)
    data.loops.add(len(abc))
    data.loops.foreach_set('vertex_index', abc.astype(np.int32))
    data.polygons.add(len(abc) // 3)
    data.polygons.foreach_set('loop_start', np.arange(0, len(abc), 3, dtype=np.int32))
    data.update()
    data.polygons.foreach_set('use_smooth', np.ones(len(abc) // 3, dtype=bool))
    data.materials.append(WATER)
    return data


def show_surface(scene_, *_):
    index = min(max(scene_.frame_current - 1, 0), len(surfaces) - 1)
    if shown['index'] == index:
        return
    old = water.data
    water.data = surface_mesh(index)
    if old.users == 0:
        bpy.data.meshes.remove(old)
    shown['index'] = index


bpy.app.handlers.frame_change_pre.append(show_surface)

# ---------------------------------------------------------------- spray and mist
spray = None
water_bin = os.path.join(run_dir, 'water.bin')
if os.path.exists(water_bin):
    import blender_spray
    spray = blender_spray.Spray(water_bin, scene, add_object, os.path.join(run_dir, 'mist'), info['spacing'],
                                 style=spray_style, water_material=WATER, **spray_options)
    bpy.app.handlers.frame_change_pre.append(spray.handler)

# ---------------------------------------------------------------- basin, ground, bodies
STONE = principled('FFT stone', (.55, .52, .47), .8)
for k, box in enumerate(info['solids']):
    lo, hi = Vector(box['min']), Vector(box['max'])
    obj = add_object('Basin %d' % (k + 1), mesh('Basin %d' % (k + 1), lambda bm: bmesh.ops.create_cube(bm, size=1)))
    obj.location = (lo + hi) / 2
    obj.scale = hi - lo
    obj.data.materials.append(STONE)

ground = add_object('Ground', mesh('Ground', lambda bm: bmesh.ops.create_grid(bm, x_segments=1, y_segments=1, size=20)))
ground.location.z = info.get('ground_z', 0)
ground.data.materials.append(principled('FFT ground', (.16, .2, .12), .9))

BALL = principled('FFT ball', (.85, .35, .08), .4)
bodies = []
for b in info['bodies']:
    data = mesh(b['id'], lambda bm: bmesh.ops.create_uvsphere(bm, u_segments=48, v_segments=24, radius=1))
    for polygon in data.polygons:
        polygon.use_smooth = True
    data.materials.append(BALL)
    obj = add_object(b['id'], data)
    obj.rotation_mode = 'QUATERNION'
    obj.scale = (b['radius'],) * 3
    bodies.append(obj)
for state in info['frames']:
    for obj, s in zip(bodies, state['bodies']):
        obj.location = s['position']
        obj.rotation_quaternion = s['rotation']
        obj.keyframe_insert('location', frame=state['frame'])
        obj.keyframe_insert('rotation_quaternion', frame=state['frame'])

# ---------------------------------------------------------------- light, sky, camera
sun = add_object('Sun', bpy.data.lights.new('Sun', 'SUN'))
sun.data.energy = 4
sun.data.angle = .05
sun.rotation_euler = (.75, .15, .9)

scene.world = bpy.data.worlds.new('FFT sky')
scene.world.use_nodes = True
background = scene.world.node_tree.nodes['Background']
background.inputs['Color'].default_value = (.55, .7, .9, 1)
background.inputs['Strength'].default_value = .8
if '--sky' in args:  # physical sky (sun position from the sun lamp) instead of a flat colour
    blender_look.physical_sky(scene, sun, option('--sun', 6.0), option('--sky-strength', .3))

camera = add_object('Camera', bpy.data.cameras.new('Camera'))
camera.data.lens = 32
camera.location = camera_args[:3] if camera_args else (2.4, -2.9, 1.9)
target = Vector(camera_args[3:]) if camera_args else Vector((0, 0, .35))
camera.rotation_euler = (target - camera.location).to_track_quat('-Z', 'Y').to_euler()
scene.camera = camera

# ---------------------------------------------------------------- timeline and render settings
scene.render.fps = info['fps']
scene.frame_start, scene.frame_end = 1, len(info['frames'])
if frame_range:
    scene.frame_start, scene.frame_end = frame_range
scene.render.resolution_x, scene.render.resolution_y = 1280, 720
scene.render.use_lock_interface = True  # the water mesh changes every frame
scene.frame_set(scene.frame_start)
show_surface(scene)
if spray:
    spray.show(scene.frame_current - 1)

# Cycles on the NVIDIA GPU when available (refraction needs a path tracer), else EEVEE.
# CUDA is tried first because OptiX fails (error 7804) under this WSL driver.
engines = {e.identifier for e in bpy.types.RenderSettings.bl_rna.properties['engine'].enum_items}
scene.render.engine = 'BLENDER_EEVEE_NEXT' if 'BLENDER_EEVEE_NEXT' in engines else 'BLENDER_EEVEE'
prefs = bpy.context.preferences.addons['cycles'].preferences
for backend in ('CUDA', 'OPTIX'):
    try:
        prefs.compute_device_type = backend
        prefs.refresh_devices()
        if any(d.type == backend for d in prefs.devices):
            for d in prefs.devices:
                d.use = d.type == backend
            scene.render.engine = 'CYCLES'
            scene.cycles.device = 'GPU'
            print('FFT: Cycles on', backend)
            break
    except (TypeError, RuntimeError):
        pass
if scene.render.engine == 'CYCLES':
    scene.cycles.samples = samples
    scene.cycles.volume_bounces = 16  # spray clouds are optically thick: white needs multiple scattering
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 16
    scene.cycles.transmission_bounces = 16
    scene.cycles.transparent_max_bounces = 16
    scene.cycles.caustics_reflective = False
    scene.cycles.caustics_refractive = False

print('FFT: fluid run with', len(surfaces), 'surface frames,', len(bodies), 'bodies,', len(info['solids']), 'basin boxes')
if render_dir:
    scene.render.filepath = render_dir.rstrip('/') + '/frame_'
    bpy.ops.render.render(animation=True)
    print('FFT: rendered to', render_dir)
