"""Scene/cache interchange only. All time integration and physical interactions live in C++."""
import json
import math
import uuid
from pathlib import Path
import bpy
from mathutils import Vector

def project_root(scene):
    path=Path(bpy.path.abspath(scene.fft.project_root)).expanduser().resolve()
    if not (path/'CMakeLists.txt').is_file():
        raise RuntimeError('Select the Fruit Fly Town project directory')
    return path

def paths(scene):
    root=project_root(scene)
    directory=root/'runs'/'blender'
    directory.mkdir(parents=True,exist_ok=True)
    return root,directory/'scene.json',directory/'animation.json'

def export_scene(scene):
    root,scene_path,cache_path=paths(scene)
    bodies=[]; used=set(); material_records={}
    settings={'frames':scene.frame_end-scene.frame_start+1,'fps':scene.render.fps,
              'timestep':scene.fft.timestep,'gravity':list(scene.fft.gravity),
              'ground_z':scene.fft.ground_z,'solver_iterations':scene.fft.solver_iterations,
              'enable_fly':scene.fft.enable_fly,'enable_biting':scene.fft.enable_biting,
              'enable_fluid':False,'enable_deformable':False,'fly_force':scene.fft.fly_force,
              'bite_rate':scene.fft.bite_rate,'bite_distance':scene.fft.bite_distance}
    if abs(scene.render.fps_base-1)>1e-9:
        raise RuntimeError('Use an integer FPS with FPS base 1.0')
    if scene.frame_start!=1:
        raise RuntimeError('This cache format starts at frame 1; set timeline Start to 1')
    original=scene.frame_current
    scene.frame_set(1)
    try:
        for obj in scene.objects:
            if obj.type!='MESH' or not obj.fft.enabled:
                continue
            if obj.parent:
                raise RuntimeError(f'{obj.name}: simulated objects must have no parent; bake parent transforms first')
            if obj.rigid_body:
                raise RuntimeError(f'{obj.name}: remove Blender rigid-body simulation; C++ owns its physics')
            p=obj.fft
            if not p.body_id or p.body_id in used:
                p.body_id=str(uuid.uuid4())
            used.add(p.body_id)
            material=obj.active_material
            physical=material.fft if material else None
            if physical:
                material_records[material.name]={'type':physical.kind,'density':physical.density,
                    'friction':physical.friction,'restitution':physical.restitution,
                    'viscosity':physical.viscosity,'smoothing_radius':physical.smoothing_radius,
                    'stiffness':physical.stiffness,'damping':physical.damping}
                settings['enable_fluid'] |= physical.kind=='FLUID'
                settings['enable_deformable'] |= physical.kind=='DEFORMABLE'
            bounds=[Vector(c) for c in obj.bound_box]
            centre=Vector(tuple((max(c[i] for c in bounds)+min(c[i] for c in bounds))/2 for i in range(3)))
            if centre.length>1e-5:
                raise RuntimeError(f'{obj.name}: centre the mesh on its object origin before export')
            size=[(max(c[i] for c in bounds)-min(c[i] for c in bounds))*abs(obj.scale[i]) for i in range(3)]
            if min(size)<=0 or not all(math.isfinite(x) for x in size):
                raise RuntimeError(f'{obj.name}: collision dimensions must be positive and finite')
            if p.shape=='sphere' and max(size)-min(size)>1e-4:
                raise RuntimeError(f'{obj.name}: sphere collision requires uniform dimensions')
            record={'id':p.body_id,'name':obj.name,'kind':p.kind,'shape':p.shape,
                    'material':material.name if material else '',
                    'position':list(obj.matrix_world.translation),'rotation':list(obj.matrix_world.to_quaternion()),
                    'size':size,'radius':max(size)/2,'mass':p.mass,'fixed':p.fixed,
                    'velocity':list(p.velocity),'angular_velocity':list(p.angular_velocity),
                    'friction':physical.friction if physical else p.friction,
                    'restitution':physical.restitution if physical else p.restitution}
            p.export_radius=record['radius']; p.export_scale=obj.scale[:]
            bodies.append(record)
        if not bodies:
            raise RuntimeError('No simulated meshes. Enable Include in C++ simulation on an object.')
        scene_path.write_text(json.dumps({'schema_version':1,'settings':settings,'bodies':bodies,
            'physical_materials':material_records},indent=2),encoding='utf-8')
    finally:
        scene.frame_set(original)
    return scene_path,cache_path

def _curves(action):
    if hasattr(action,'fcurves'):
        yield from action.fcurves
    else:
        for layer in action.layers:
            for strip in layer.strips:
                if hasattr(strip,'channelbag'):
                    for slot in action.slots:
                        bag=strip.channelbag(slot)
                        if bag:
                            yield from bag.fcurves

def import_cache(scene,path=None):
    _,_,default=paths(scene)
    cache=json.loads(Path(path or default).read_text(encoding='utf-8'))
    if cache.get('schema_version')!=1 or not cache.get('frames'):
        raise RuntimeError('Unsupported or empty animation cache')
    lookup={o.fft.body_id:o for o in scene.objects if o.type=='MESH' and o.fft.enabled}
    expected=set(lookup)
    # Validate every frame before modifying any animation.
    for state in cache['frames']:
        if {b['id'] for b in state['bodies']}!=expected:
            raise RuntimeError('Cache IDs do not match this Blender scene; export and simulate again')
        for b in state['bodies']:
            if not all(math.isfinite(float(x)) for x in b['position']+b['rotation']+[b['radius']]):
                raise RuntimeError('Cache contains non-finite data')
    for obj in lookup.values():
        # Only FFT-owned transform channels are replaced; unrelated animation is preserved.
        if obj.animation_data and obj.animation_data.action:
            for curve in list(_curves(obj.animation_data.action)):
                if curve.data_path in {'location','rotation_quaternion','scale'}:
                    curve.keyframe_points.clear()
        obj.rotation_mode='QUATERNION'
    for state in cache['frames']:
        frame=state['frame']
        for b in state['bodies']:
            obj=lookup[b['id']]
            obj.location=b['position']; obj.rotation_quaternion=b['rotation']
            ratio=b['radius']/obj.fft.export_radius if obj.fft.shape=='sphere' else 1
            obj.scale=tuple(x*ratio for x in obj.fft.export_scale)
            obj.keyframe_insert('location',frame=frame,group='FFT simulation')
            obj.keyframe_insert('rotation_quaternion',frame=frame,group='FFT simulation')
            obj.keyframe_insert('scale',frame=frame,group='FFT simulation')
    for obj in lookup.values():
        for curve in _curves(obj.animation_data.action):
            if curve.data_path in {'location','rotation_quaternion','scale'}:
                for key in curve.keyframe_points:
                    key.interpolation='LINEAR'
    scene.render.fps=cache['fps']; scene.frame_start=1; scene.frame_end=cache['frames'][-1]['frame']
    scene.frame_set(1)
    scene.fft.last_cache=str(path or default)
    return len(cache['frames'])

def configure_gpu(scene,require_gpu=True):
    scene.render.engine='CYCLES'
    prefs=bpy.context.preferences.addons['cycles'].preferences
    for backend in ('OPTIX','CUDA'):
        try:
            prefs.compute_device_type=backend; prefs.refresh_devices()
            devices=[d for d in prefs.devices if d.type==backend]
            if devices:
                for device in prefs.devices:
                    device.use=device.type==backend
                scene.cycles.device='GPU'
                scene.fft.gpu_backend=backend
                scene.cycles.samples=32
                scene.cycles.use_denoising=True
                return backend
        except (TypeError,RuntimeError):
            continue
    scene.fft.gpu_backend='Unavailable'
    if require_gpu:
        raise RuntimeError('No NVIDIA OptiX/CUDA device found. Check the Windows NVIDIA driver and WSL GPU support.')
    return None
