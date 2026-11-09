"""Real Blender/C++ interchange and GPU rendering check. No CPU render fallback."""
import sys,json,os
from pathlib import Path
import bpy
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'blender_addon'))
import fruit_fly_town
if not hasattr(bpy.types.Scene,'fft'): fruit_fly_town.register()
from fruit_fly_town import bridge
scene=bpy.context.scene
assert bridge.project_root(scene)==root, 'Saved project path is not portable'
tag=os.environ.get('FFT_VALIDATION_TAG','')
(root/('runs/blender/'+tag+'validation.json')).unlink(missing_ok=True)
cache=json.loads((root/'runs/blender/animation.json').read_text())
scene.frame_set(45)
for record in cache['frames'][44]['bodies']:
    obj=next(o for o in scene.objects if o.type=='MESH' and o.fft.body_id==record['id'])
    assert (obj.location-__import__('mathutils').Vector(record['position'])).length<1e-4
    assert abs(obj.rotation_quaternion.dot(__import__('mathutils').Quaternion(record['rotation'])))>.999
backend=bridge.configure_gpu(scene,require_gpu=True)
scene.render.resolution_x=256; scene.render.resolution_y=144; scene.cycles.samples=4
scene.render.filepath=str(root/('runs/blender/'+tag+'gpu-smoke.png'))
bpy.ops.render.render(write_still=True)
report={'backend':backend,'frames':len(cache['frames']),'objects':len(cache['frames'][0]['bodies']),'render':scene.render.filepath,'pose_roundtrip':'passed'}
(root/('runs/blender/'+tag+'validation.json')).write_text(json.dumps(report,indent=2))
print('FFT_GPU_RENDER_OK',backend)
