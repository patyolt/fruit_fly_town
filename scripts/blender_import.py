"""Build a Blender scene from a C++ scene + animation cache. Started by fft_app.

blender --python scripts/blender_import.py -- scene.json animation.json [--render OUTDIR]
Blender only renders here; the scene is authored and simulated in C++.
"""
import json
import sys
import bpy
from mathutils import Vector

args = sys.argv[sys.argv.index('--') + 1:]
scene_data = json.load(open(args[0]))
cache = json.load(open(args[1]))
render_dir = args[args.index('--render') + 1] if '--render' in args else None

COLORS = {'fruit': (.8, .08, .025), 'fly': (.08, .12, .18), 'rigid': (.36, .15, .045)}

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene


def material(name, color):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.node_tree.nodes['Principled BSDF'].inputs['Base Color'].default_value = (*color, 1)
    return m


objects = {}
for b in scene_data['bodies']:
    if b['shape'] == 'sphere':
        bpy.ops.mesh.primitive_uv_sphere_add(segments=32, ring_count=16, radius=1)
        bpy.ops.object.shade_smooth()
    else:
        bpy.ops.mesh.primitive_cube_add(size=1)
    obj = bpy.context.object
    obj.name = b['id']
    obj.rotation_mode = 'QUATERNION'
    obj.data.materials.append(material('FFT ' + b['kind'], COLORS.get(b['kind'], COLORS['rigid'])))
    objects[b['id']] = (obj, b)

for state in cache['frames']:
    for s in state['bodies']:
        obj, b = objects[s['id']]
        obj.location = s['position']
        obj.rotation_quaternion = s['rotation']
        obj.scale = (s['radius'],) * 3 if b['shape'] == 'sphere' else b['size']
        for path in ('location', 'rotation_quaternion', 'scale'):
            obj.keyframe_insert(path, frame=state['frame'])

ground_z = scene_data.get('settings', {}).get('ground_z', 0)
bpy.ops.mesh.primitive_plane_add(size=200, location=(0, 0, ground_z))
bpy.context.object.data.materials.append(material('FFT ground', (.12, .16, .1)))

bpy.ops.object.light_add(type='SUN', rotation=(.6, .2, .8))
bpy.context.object.data.energy = 3
bpy.ops.object.camera_add(location=(6, -8, 5))
camera = bpy.context.object
camera.rotation_euler = (Vector((.5, 0, 1)) - camera.location).to_track_quat('-Z', 'Y').to_euler()
scene.camera = camera
scene.world = bpy.data.worlds.new('FFT world')
scene.world.color = (.18, .22, .3)

scene.render.fps = cache['fps']
scene.frame_start, scene.frame_end = 1, cache['frames'][-1]['frame']
scene.frame_set(1)
scene.render.resolution_x, scene.render.resolution_y = 1280, 720

# Render engine: Cycles on the NVIDIA GPU when available, otherwise EEVEE.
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
            scene.cycles.samples = 32
            print('FFT: Cycles on', backend)
            break
    except (TypeError, RuntimeError):
        pass

if render_dir:
    scene.render.filepath = render_dir.rstrip('/') + '/frame_'
    bpy.ops.render.render(animation=True)
    print('FFT: rendered to', render_dir)
