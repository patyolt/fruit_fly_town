import bpy
bpy.ops.preferences.addon_enable(module='fruit_fly_town')
bpy.ops.wm.save_userpref()
print('Fruit Fly Town add-on enabled')
