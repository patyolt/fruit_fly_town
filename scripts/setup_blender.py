"""Run with Linux Blender --background --python scripts/setup_blender.py."""
import sys
from pathlib import Path
import bpy
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'blender_addon'))
bpy.ops.preferences.addon_enable(module='fruit_fly_town')
import fruit_fly_town
if not hasattr(bpy.types.Scene,'fft'): fruit_fly_town.register()
from fruit_fly_town import bridge,scene_tools
if not bpy.data.filepath:
    # Factory defaults are not user content; remove these only in this setup process.
    for obj in list(bpy.data.objects): bpy.data.objects.remove(obj,do_unlink=True)
scene=bpy.context.scene; scene.fft.project_root=str(root)
scene_tools.create_lab(scene)
backend=bridge.configure_gpu(scene)
bpy.ops.wm.save_userpref()
source,cache=bridge.export_scene(scene)
import subprocess
subprocess.run([str(root/'build/dev/fft_sim'),str(source),str(cache)],check=True)
bridge.import_cache(scene,cache)
scene.fft.project_root='//..'
scene.unit_settings.system='METRIC'
for screen in bpy.data.screens:
    for area in screen.areas:
        if area.type=='VIEW_3D':
            area.spaces.active.show_region_ui=True
            area.spaces.active.region_3d.view_perspective='CAMERA'
bpy.ops.wm.save_as_mainfile(filepath=str(root/'scenes/contact_lab.blend'))
print('FFT_SETUP_OK',backend)
