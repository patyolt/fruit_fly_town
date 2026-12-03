"""Render the C++ terrain mesh and particles stored in a showcase run."""
from pathlib import Path
import json
import struct

import bpy
import numpy as np
from mathutils import Vector

from lake_blenderkit import load_assets


def metric_coordinates(tree, seen=None):
    """Make every texture of a downloaded material repeat in world metres: UV and Generated
    coordinates (Generated stretches one image over the whole terrain) become Object / 2,
    the same tiling as the old top-down UVs. Recurses into node groups once each."""
    seen = set() if seen is None else seen
    for node in list(tree.nodes):
        if node.type == 'GROUP' and node.node_tree and node.node_tree.name not in seen:
            seen.add(node.node_tree.name)
            metric_coordinates(node.node_tree, seen)
        if node.type != 'TEX_COORD':
            continue
        scaled = tree.nodes.new("ShaderNodeVectorMath")
        scaled.operation = 'SCALE'
        scaled.inputs["Scale"].default_value = .5
        tree.links.new(node.outputs["Object"], scaled.inputs[0])
        for name in ("UV", "Generated"):
            for link in list(node.outputs[name].links):
                tree.links.new(scaled.outputs["Vector"], link.to_socket)


def shader_group(tree, source):
    """Add the downloaded material's top-level shader group (grass, mud) with its settings."""
    original = next(n for n in source.node_tree.nodes if n.type == 'GROUP')
    group = tree.nodes.new("ShaderNodeGroup")
    group.node_tree = original.node_tree
    for socket, value in zip(group.inputs, original.inputs):
        if hasattr(socket, "default_value") and not value.is_linked:
            socket.default_value = value.default_value
    return group.outputs["Shader"]


def rock_shader(tree, rock, coords):
    """The BlenderKit stone images, box-projected in metres (cliffs are not streaked) and
    darkened from the pale stone towards the grey-brown rock of the concept renders."""
    images = {n.image.name: n.image for n in rock.node_tree.nodes if n.type == 'TEX_IMAGE' and n.image}
    image = lambda suffix: next(img for name, img in images.items() if name.endswith(suffix))
    scaled = tree.nodes.new("ShaderNodeVectorMath")
    scaled.operation = 'SCALE'
    scaled.inputs["Scale"].default_value = .5
    tree.links.new(coords.outputs["Object"], scaled.inputs[0])
    def texture(suffix, colour=True):
        node = tree.nodes.new("ShaderNodeTexImage")
        node.image, node.projection, node.projection_blend = image(suffix), 'BOX', .3
        if not colour:
            node.image.colorspace_settings.name = 'Non-Color'
        tree.links.new(scaled.outputs["Vector"], node.inputs["Vector"])
        return node.outputs["Color"]
    bsdf = tree.nodes.new("ShaderNodeBsdfPrincipled")
    tint = tree.nodes.new("ShaderNodeMix")
    tint.data_type, tint.blend_type = 'RGBA', 'MULTIPLY'
    tint.inputs["Factor"].default_value = 1
    tint.inputs["B"].default_value = (.55, .5, .43, 1)
    tree.links.new(texture("_diffuse.jpg"), tint.inputs["A"])
    tree.links.new(tint.outputs["Result"], bsdf.inputs["Base Color"])
    tree.links.new(texture("_smooth.jpg", False), bsdf.inputs["Roughness"])
    normal = tree.nodes.new("ShaderNodeNormalMap")
    tree.links.new(texture("_diffuse_normals.jpg", False), normal.inputs["Color"])
    tree.links.new(normal.outputs["Normal"], bsdf.inputs["Normal"])
    return bsdf.outputs["BSDF"]


def moss_shader(tree, coords):
    """Light, slightly mottled moss (procedural: no moss asset was requested)."""
    noise = tree.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 6
    noise.inputs["Detail"].default_value = 8
    tree.links.new(coords.outputs["Object"], noise.inputs["Vector"])
    ramp = tree.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].color = (.035, .07, .012, 1)  # linear: dark olive
    ramp.color_ramp.elements[1].color = (.12, .2, .04, 1)     # to light moss
    tree.links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    bump = tree.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = .4
    tree.links.new(noise.outputs["Fac"], bump.inputs["Height"])
    bsdf = tree.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Roughness"].default_value = .85
    tree.links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])
    tree.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    return bsdf.outputs["BSDF"]


def terrain_material(assets):
    """One material for the whole catchment: grass, moss, mud and rock blended by the
    per-vertex cover weights (attribute "cover": r mud, g moss, b rock), with a noisy
    smoothstep so boundaries fade over a few metres instead of following the cells."""
    for role in ("grass", "mud"):
        metric_coordinates(assets[role].node_tree)
    mat = bpy.data.materials.new("Catchment ground")
    mat.use_nodes = True
    tree = mat.node_tree
    tree.nodes.remove(tree.nodes["Principled BSDF"])
    coords = tree.nodes.new("ShaderNodeTexCoord")
    cover = tree.nodes.new("ShaderNodeAttribute")
    cover.attribute_name = "cover"
    split = tree.nodes.new("ShaderNodeSeparateColor")
    tree.links.new(cover.outputs["Color"], split.inputs["Color"])
    noise = tree.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = .4
    noise.inputs["Detail"].default_value = 6
    tree.links.new(coords.outputs["Object"], noise.inputs["Vector"])
    def weight(channel):
        jitter = tree.nodes.new("ShaderNodeMath")
        jitter.operation = 'MULTIPLY_ADD'  # w + (noise - .5) * .7
        tree.links.new(noise.outputs["Fac"], jitter.inputs[0])
        jitter.inputs[1].default_value = .7
        jitter.inputs[2].default_value = -.35
        add = tree.nodes.new("ShaderNodeMath")
        tree.links.new(split.outputs[channel], add.inputs[0])
        tree.links.new(jitter.outputs["Value"], add.inputs[1])
        edge = tree.nodes.new("ShaderNodeMapRange")
        edge.interpolation_type = 'SMOOTHSTEP'
        edge.inputs["From Min"].default_value, edge.inputs["From Max"].default_value = .3, .7
        tree.links.new(add.outputs["Value"], edge.inputs["Value"])
        return edge.outputs["Result"]
    shader = shader_group(tree, assets["grass"])
    for channel, layer in (("Green", moss_shader(tree, coords)),
                           ("Red", shader_group(tree, assets["mud"])),
                           ("Blue", rock_shader(tree, assets["rock"], coords))):
        mix = tree.nodes.new("ShaderNodeMixShader")
        tree.links.new(weight(channel), mix.inputs["Fac"])
        tree.links.new(shader, mix.inputs[1])
        tree.links.new(layer, mix.inputs[2])
        shader = mix.outputs["Shader"]
    tree.links.new(shader, tree.nodes["Material Output"].inputs["Surface"])
    return mat


def cover_weights(cover, n):
    """Per-vertex weights of mud, moss and rock from the per-cell cover: the four cells
    around each vertex averaged, then three 3 x 3 blurs (a fade of about 2-3 m)."""
    cells = np.asarray(cover, dtype=np.int32).reshape(n-1, n-1)
    out = np.ones((n, n, 4), dtype=np.float32)
    for channel, kind in enumerate((1, 2, 3)):
        w = np.pad((cells == kind).astype(np.float32), 1, mode='edge')
        w = (w[:-1, :-1] + w[1:, :-1] + w[:-1, 1:] + w[1:, 1:]) / 4
        for _ in range(3):
            p = np.pad(w, 1, mode='edge')
            w = sum(p[a:a+n, b:b+n] for a in range(3) for b in range(3)) / 9
        out[:, :, channel] = w
    return out.reshape(-1, 4)


def build_terrain(run, scene, add_object, material):
    assets = load_assets()
    with (run / "terrain.json").open() as file:
        terrain = json.load(file)
    n, cell, radius = terrain["width"], terrain["cell"], terrain["radius"]
    vertices, triangles = [], []
    for k, z in enumerate(terrain["z"]):
        j, i = divmod(k, n)
        x, y = i * cell - radius, j * cell - radius
        vertices.append((x, y, z))
        if i+1 == n or j+1 == n or (x+cell/2)**2 + (y+cell/2)**2 > (radius-cell)**2:
            continue
        triangles.extend(((k, k+1, k+n+1), (k, k+n+1, k+n)))
    data = bpy.data.meshes.new("Catchment")
    data.from_pydata(vertices, [], triangles)
    data.materials.append(terrain_material(assets))
    data.polygons.foreach_set("use_smooth", np.ones(len(triangles), dtype=bool))
    weights = data.color_attributes.new("cover", 'FLOAT_COLOR', 'POINT')
    weights.data.foreach_set("color", cover_weights(terrain["cover"], n).ravel())
    uv = data.uv_layers.new(name="Terrain metres")
    uv_coords = np.asarray(vertices, dtype=np.float32)[:, :2] / 2
    uv.data.foreach_set("uv", uv_coords[np.asarray(triangles).ravel()].ravel())
    add_object("Four rivers terrain", data)
    # The HDRI lights the scene but is not seen: camera rays get a plain light backdrop.
    scene.world.use_nodes = True
    world = scene.world.node_tree
    env = world.nodes.new("ShaderNodeTexEnvironment")
    env.image = assets["hdri"]
    world.links.new(env.outputs["Color"], world.nodes["Background"].inputs["Color"])
    plain = world.nodes.new("ShaderNodeBackground")
    plain.inputs["Color"].default_value = (.62, .64, .67, 1)
    path = world.nodes.new("ShaderNodeLightPath")
    mix = world.nodes.new("ShaderNodeMixShader")
    world.links.new(path.outputs["Is Camera Ray"], mix.inputs["Fac"])
    world.links.new(world.nodes["Background"].outputs["Background"], mix.inputs[1])
    world.links.new(plain.outputs["Background"], mix.inputs[2])
    world.links.new(mix.outputs["Shader"], world.nodes["World Output"].inputs["Surface"])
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
