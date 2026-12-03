"""Render the C++ terrain mesh and particles stored in a showcase run."""
from pathlib import Path
import json
import struct

import bpy
import numpy as np
from mathutils import Vector

from lake_blenderkit import load_assets


def project_rock(rock):
    """Box-project the rock textures in metres so cliffs are not streaked by the top-down
    UVs, and darken the pale stone towards the grey-brown rock of the concept renders."""
    tree = rock.node_tree
    coords = next(n for n in tree.nodes if n.type == 'TEX_COORD')
    mapping = next(n for n in tree.nodes if n.type == 'MAPPING')
    tree.links.new(coords.outputs["Object"], mapping.inputs["Vector"])
    mapping.inputs["Scale"].default_value = [.5*v for v in mapping.inputs["Scale"].default_value]
    for node in tree.nodes:
        if node.type == 'TEX_IMAGE':
            node.projection, node.projection_blend = 'BOX', .3
    bsdf = next(n for n in tree.nodes if n.type == 'BSDF_PRINCIPLED')
    link = bsdf.inputs["Base Color"].links[0]
    tint = tree.nodes.new("ShaderNodeMix")
    tint.data_type, tint.blend_type = 'RGBA', 'MULTIPLY'
    tint.inputs["Factor"].default_value = 1
    tint.inputs["B"].default_value = (.55, .5, .43, 1)
    tree.links.new(link.from_socket, tint.inputs["A"])
    tree.links.new(tint.outputs["Result"], bsdf.inputs["Base Color"])


def build_terrain(run, scene, add_object, material):
    assets = load_assets()
    project_rock(assets["rock"])
    with (run / "terrain.json").open() as file:
        terrain = json.load(file)
    n, cell, radius = terrain["width"], terrain["cell"], terrain["radius"]
    vertices, triangles, covers = [], [], []
    for k, z in enumerate(terrain["z"]):
        j, i = divmod(k, n)
        x, y = i * cell - radius, j * cell - radius
        vertices.append((x, y, z))
        if i+1 == n or j+1 == n or (x+cell/2)**2 + (y+cell/2)**2 > (radius-cell)**2:
            continue
        triangles.extend(((k, k+1, k+n+1), (k, k+n+1, k+n)))
        covers.extend([terrain["cover"][j*(n-1)+i]] * 2)
    data = bpy.data.meshes.new("Catchment")
    data.from_pydata(vertices, [], triangles)
    for mat in (assets["grass"], assets["mud"], material("Light moss", (.19,.33,.095)), assets["rock"]):
        data.materials.append(mat)
    data.polygons.foreach_set("material_index", np.asarray(covers, dtype=np.int32))
    data.polygons.foreach_set("use_smooth", np.ones(len(covers), dtype=bool))
    uv = data.uv_layers.new(name="Terrain metres")
    uv_coords = np.asarray(vertices, dtype=np.float32)[:, :2] / 2
    uv.data.foreach_set("uv", uv_coords[np.asarray(triangles).ravel()].ravel())
    add_object("Four rivers terrain", data)
    scene.world.use_nodes = True
    nodes = scene.world.node_tree.nodes
    env = nodes.new("ShaderNodeTexEnvironment")
    env.image = assets["hdri"]
    scene.world.node_tree.links.new(env.outputs["Color"], nodes["Background"].inputs["Color"])
    # Oblique overview from the south-southeast, sized to the catchment.
    scene.camera.location = (.59*radius, -1.95*radius, 1.5*radius)
    scene.camera.rotation_euler = (Vector((-3,0,1))-scene.camera.location).to_track_quat('-Z','Y').to_euler()
    scene.camera.data.type = 'ORTHO'
    scene.camera.data.ortho_scale = 2.6*radius
    scene.camera.data.clip_end = 6*radius


def animate_water(path, scene, spacing, add_object, material, frame_count):
    # Index the existing water.bin stream once. Only the displayed frame lives in Blender.
    offsets = []
    with path.open("rb") as stream:
        if stream.read(8) != b"FFTWATR1":
            raise ValueError("Invalid water.bin header")
        end = path.stat().st_size
        while stream.tell() < end:
            n, = struct.unpack("<I", stream.read(4))
            offsets.append((stream.tell(), n))
            stream.seek(n*14, 1)
        if stream.tell() != end or len(offsets) != frame_count:
            raise ValueError("Incomplete water.bin for this animation")
    data = bpy.data.meshes.new("PBF samples")
    obj = add_object("Lake and rivers", data)
    water = material("River water", (.26,.58,.65))
    bsdf = water.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Transmission Weight"].default_value = .88
    bsdf.inputs["IOR"].default_value = 1.333
    bsdf.inputs["Roughness"].default_value = .09
    group = bpy.data.node_groups.new("Surface from PBF samples", "GeometryNodeTree")
    for direction in ("INPUT","OUTPUT"):
        group.interface.new_socket(name="Geometry", in_out=direction, socket_type="NodeSocketGeometry")
    nodes, link = group.nodes, group.links.new
    points = nodes.new("GeometryNodeMeshToPoints")
    link(nodes.new("NodeGroupInput").outputs["Geometry"], points.inputs["Mesh"])
    volume = nodes.new("GeometryNodePointsToVolume")
    volume.inputs["Resolution Mode"].default_value = 'Size'
    volume.inputs["Voxel Size"].default_value = spacing*.45
    volume.inputs["Radius"].default_value = spacing*.92
    link(points.outputs["Points"], volume.inputs["Points"])
    surface = nodes.new("GeometryNodeVolumeToMesh")
    surface.inputs["Threshold"].default_value = .18
    link(volume.outputs["Volume"], surface.inputs["Volume"])
    smooth = nodes.new("GeometryNodeSetShadeSmooth")
    link(surface.outputs["Mesh"], smooth.inputs["Geometry"])
    assign = nodes.new("GeometryNodeSetMaterial")
    assign.inputs["Material"].default_value = water
    link(smooth.outputs["Geometry"], assign.inputs["Geometry"])
    link(assign.outputs["Geometry"], nodes.new("NodeGroupOutput").inputs["Geometry"])
    obj.modifiers.new("Water surface", 'NODES').node_group = group
    def update(current):
        index = max(0, min(len(offsets)-1, current.frame_current-1))
        offset, n = offsets[index]
        with path.open("rb") as stream:
            stream.seek(offset)
            xyz = np.fromfile(stream, dtype="<f4", count=3*n)
        data.clear_geometry()
        data.vertices.add(n)
        data.vertices.foreach_set("co", xyz)
        data.update()
    scene.render.use_lock_interface = True
    bpy.app.handlers.frame_change_pre.append(update)
    update(scene)
