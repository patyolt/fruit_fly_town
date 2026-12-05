"""BlenderKit startup and material acquisition for the four-river showcase."""
import json
import os
from pathlib import Path
import shutil
import tempfile
import urllib.request
import uuid

import addon_utils
import bpy

ASSETS = {
    "rock": "8226ead7-bbd6-40c7-9edf-afb048a27ec5",
    "mud": "12412678-ddd2-467d-9792-9f2e62a71a07",
    "grass": "20c71b41-b5d7-40f0-917d-36b93ce50941",
    "pavement": "fa657777-c9fd-4b6b-9788-bff024abbda3",
    "wood": "0b217ec7-8ff3-4d7f-97be-25a9681361a8",
    "stone": "2bf4075b-15ee-49d5-b9b9-d43aa3fb1c9a",
    "hdri": "d7116c15-2dfe-420f-beca-451dddfe4f54",
    "brick": "5155acdb-f4fb-43ea-8fcb-f32a02a0cf03",
    # Models: each loaded as a collection.
    "tree": "f2fe9692-6902-46ce-91a2-ce88934aad42",
    "plant": "a459e09d-fc97-4cea-ad69-1dc3e1903b81",
    "grass_patch": "be15a574-a12c-4e1b-abf9-c57be20a8898",
    "rock_water": "a7094891-62b0-4a55-801e-c9c41f69ac16",
    "rock_hill_a": "b2f6f8b2-72d3-4444-9bcf-da74d10e0417",
    "rock_hill_b": "11e7b11c-87ac-4aa0-b2da-aa3b00ced7ad",
}
MODELS = {"tree", "plant", "grass_patch", "rock_water", "rock_hill_a", "rock_hill_b"}
VERSION = "v3.21.9.261203"
ARCHIVE = f"blenderkit-{VERSION}.zip"
CACHE = Path(bpy.utils.user_resource('DATAFILES')) / "fft-blenderkit"


def download(url, path, headers=None):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        try:
            with urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": f"FruitFlyTown/BlenderKit-{VERSION}", **(headers or {})}), timeout=90) as response:
                shutil.copyfileobj(response, tmp)
            tmp.close()
            os.replace(tmp.name, path)
        finally:
            Path(tmp.name).unlink(missing_ok=True)


def enable():
    module = "bl_ext.user_default.blenderkit"
    installed = [m.__name__ for m in addon_utils.modules() if m.__name__.split('.')[-1] == 'blenderkit']
    if installed:
        module = installed[0]
    else:
        archive = Path(os.environ.get("FFT_BLENDERKIT_ZIP", Path.home() / "Downloads" / ARCHIVE))
        if not archive.is_file():
            if "FFT_BLENDERKIT_ZIP" in os.environ:
                raise FileNotFoundError(archive)
            archive = CACHE / ARCHIVE
            if not archive.exists():
                download(f"https://github.com/BlenderKit/Blendkit/releases/download/{VERSION}/{ARCHIVE}", archive)
        result = bpy.ops.extensions.package_install_files(filepath=str(archive), repo='user_default', enable_on_install=False)
        if 'FINISHED' not in result:
            raise RuntimeError(f"BlenderKit installation failed: {result}")
    if addon_utils.enable(module, default_set=True) is None:
        raise RuntimeError(f"Could not enable {module}")
    return bpy.context.preferences.addons.get(module)


def load_assets(roles=("grass", "mud", "rock", "hdri")):
    addon = enable()
    key = getattr(addon.preferences, "api_key", "") if addon else ""
    headers = {"Authorization": "Bearer " + key} if key else {}
    def metadata(url):
        with urllib.request.urlopen(urllib.request.Request(url, headers=headers), timeout=30) as f:
            return json.load(f)
    result = {}
    for role in roles:
        asset_id = ASSETS[role]
        path = CACHE / (asset_id + (".exr" if role == "hdri" else ".blend"))
        if not path.exists():
            data = metadata("https://www.blenderkit.com/api/v1/search/?query=asset_base_id:" + asset_id)
            asset = next(a for a in data["results"] if a["assetBaseId"] == asset_id)
            files = {f["fileType"]: f for f in asset["files"]}
            entry = files.get("resolution_1K") or files["blend"]
            grant = metadata(entry["downloadUrl"] + "?scene_uuid=" + str(uuid.uuid4()))
            download(grant["filePath"], path)
        if role == "hdri":
            result[role] = bpy.data.images.load(str(path), check_existing=True)
        elif role in MODELS:
            # Every object of the model, in one collection that is not linked to the scene
            # (the caller instances it).
            with bpy.data.libraries.load(str(path), link=False) as (available, requested):
                requested.objects = list(available.objects)
            collection = bpy.data.collections.new(role)
            for obj in requested.objects:
                if obj is not None and obj.type in ('MESH', 'EMPTY'):
                    collection.objects.link(obj)
            result[role] = collection
        else:
            with bpy.data.libraries.load(str(path), link=False) as (available, requested):
                names = [n for n in available.materials if not n.startswith(".")]
                if len(names) != 1:
                    raise RuntimeError(f"Expected one {role} material in {path}, found {names}")
                requested.materials = names
            result[role] = requested.materials[0]
    return result
