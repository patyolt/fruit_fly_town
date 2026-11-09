import os
from pathlib import Path
root=Path(__file__).resolve().parents[1]
directory=Path.home()/'.config/blender/5.2/scripts/addons'
directory.mkdir(parents=True,exist_ok=True)
link=directory/'fruit_fly_town'
if link.is_symlink():
    link.unlink()
if link.exists():
    raise SystemExit(f'Refusing to replace existing add-on directory: {link}')
link.symlink_to(root/'blender_addon/fruit_fly_town',target_is_directory=True)
launcher=Path.home()/'.local/bin/fruit-fly-town'
launcher.parent.mkdir(parents=True,exist_ok=True)
if launcher.exists() and not launcher.is_symlink():
    raise SystemExit(f'Refusing to replace an unrelated launcher: {launcher}')
if launcher.is_symlink(): launcher.unlink()
launcher.symlink_to(root/'scripts/open_blender.sh')
print('Installed development add-on link and fruit-fly-town launcher')

desktop=Path.home()/'.local/share/applications/fruit-fly-town.desktop'
desktop.parent.mkdir(parents=True,exist_ok=True)
desktop.write_text('[Desktop Entry]\nType=Application\nName=Fruit Fly Town\nComment=Blender scene authoring and C++ physics\nExec='+str(root/'scripts/open_blender.sh')+'\nTerminal=false\nCategories=Graphics;3DGraphics;Education;\n')
