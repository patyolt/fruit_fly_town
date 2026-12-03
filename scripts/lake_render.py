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
    # Large-scale tint variation (weathered grey-brown to darker bands) over 5-20 m.
    patches = tree.nodes.new("ShaderNodeTexNoise")
    patches.inputs["Scale"].default_value = .12
    patches.inputs["Detail"].default_value = 4
    tree.links.new(coords.outputs["Object"], patches.inputs["Vector"])
    shade = tree.nodes.new("ShaderNodeValToRGB")
    shade.color_ramp.elements[0].color = (.17, .155, .135, 1)
    shade.color_ramp.elements[1].color = (.34, .31, .26, 1)
    tree.links.new(patches.outputs["Fac"], shade.inputs["Fac"])
    tree.links.new(shade.outputs["Color"], tint.inputs["B"])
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
    # Cells are kept by their centre, so the outline is a staircase: pull the outermost
    # vertices radially onto one circle for a clean disc edge (elevations unchanged).
    edge = radius - cell
    for k, (x, y, z) in enumerate(vertices):
        r = (x*x + y*y) ** .5
        if r > edge:
            vertices[k] = (x*edge/r, y*edge/r, z)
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


def box_mesh(name, centres, sizes, rotations):
    """One mesh of oriented boxes (N centres, full sizes, 3x3 rotations), with UVs in
    metres along each face (u along the face's longer side, e.g. the wood grain) and a
    per-face random 'tone' that is constant over each box."""
    n = len(centres)
    corner = np.array([[x, y, z] for z in (0, 1) for y in (0, 1) for x in (0, 1)], np.float32) - .5
    local = corner[None] * sizes[:, None]                     # (n, 8, 3)
    vertices = centres[:, None] + np.einsum('nij,nkj->nki', rotations, local)
    faces = np.array([[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]])
    axes = ((0, 1), (0, 1), (0, 2), (0, 2), (1, 2), (1, 2))
    polygons = (faces[None] + 8 * np.arange(n)[:, None, None]).reshape(-1, 4)
    uv = np.empty((n, 6, 4, 2), np.float32)
    for f, (a, b) in enumerate(axes):
        u, v = local[:, faces[f], a], local[:, faces[f], b]   # (n, 4)
        swap = (sizes[:, b] > sizes[:, a])[:, None]
        uv[:, f, :, 0], uv[:, f, :, 1] = np.where(swap, v, u), np.where(swap, u, v)
    data = bpy.data.meshes.new(name)
    data.vertices.add(8 * n)
    data.vertices.foreach_set('co', vertices.astype(np.float32).ravel())
    data.loops.add(4 * len(polygons))
    data.loops.foreach_set('vertex_index', polygons.astype(np.int32).ravel())
    data.polygons.add(len(polygons))
    data.polygons.foreach_set('loop_start', np.arange(0, 4 * len(polygons), 4, dtype=np.int32))
    data.update(calc_edges=True)
    data.uv_layers.new(name='Metres').data.foreach_set('uv', uv.ravel())
    tone = data.attributes.new('tone', 'FLOAT', 'FACE')
    tone.data.foreach_set('value', np.repeat(np.random.default_rng(7).random(n, dtype=np.float32), 6))
    data.validate()
    return data


def brick_material():
    """Fired clay bricks: each brick its own shade of red-brown, mottled, slightly rough."""
    mat = bpy.data.materials.new('Tower brick')
    mat.use_nodes = True
    tree = mat.node_tree
    bsdf = tree.nodes['Principled BSDF']
    tone = tree.nodes.new('ShaderNodeAttribute')
    tone.attribute_type, tone.attribute_name = 'GEOMETRY', 'tone'
    ramp = tree.nodes.new('ShaderNodeValToRGB')
    ramp.color_ramp.elements[0].color = (.16, .05, .03, 1)
    ramp.color_ramp.elements[1].color = (.36, .14, .07, 1)
    ramp.color_ramp.elements.new(.8).color = (.28, .17, .11, 1)
    tree.links.new(tone.outputs['Fac'], ramp.inputs['Fac'])
    uv = tree.nodes.new('ShaderNodeUVMap')
    noise = tree.nodes.new('ShaderNodeTexNoise')
    noise.inputs['Scale'].default_value = 40
    noise.inputs['Detail'].default_value = 8
    tree.links.new(uv.outputs['UV'], noise.inputs['Vector'])
    mottle = tree.nodes.new('ShaderNodeMix')
    mottle.data_type, mottle.blend_type = 'RGBA', 'MULTIPLY'
    mottle.inputs['Factor'].default_value = .45
    tree.links.new(ramp.outputs['Color'], mottle.inputs['A'])
    tree.links.new(noise.outputs['Color'], mottle.inputs['B'])
    tree.links.new(mottle.outputs['Result'], bsdf.inputs['Base Color'])
    bsdf.inputs['Roughness'].default_value = .85
    bump = tree.nodes.new('ShaderNodeBump')
    bump.inputs['Strength'].default_value = .25
    bump.inputs['Distance'].default_value = .003
    tree.links.new(noise.outputs['Fac'], bump.inputs['Height'])
    tree.links.new(bump.outputs['Normal'], bsdf.inputs['Normal'])
    return mat


def wood_material(assets):
    """The BlenderKit wood, its textures repeating along the metre UVs of each timber."""
    wood = assets['wood']
    for node in wood.node_tree.nodes:
        if node.type == 'TEX_COORD':
            for name in ('Generated', 'Object'):
                for link in list(node.outputs[name].links):
                    wood.node_tree.links.new(node.outputs['UV'], link.to_socket)
    return wood


def is_tower_body(body):
    """A brick or timber of the physical tower houses (fft: "towers": true)."""
    return body.get('bond_group', '').startswith('tower')


def quaternion_matrices(q):
    """(n, 4) quaternions w, x, y, z -> (n, 3, 3) rotation matrices."""
    w, x, y, z = np.asarray(q, np.float64).T
    return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
                     2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                     2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1).reshape(-1, 3, 3).astype(np.float32)


def animate_tower_bodies(scene_data, cache, scene, add_object):
    """The physical towers: every brick and timber a rigid body of the run. One mesh for the
    bricks and one for the timber; each frame moves the boxes the (sparse) animation lists."""
    groups = {'tower_brick': [], 'tower_wood': []}
    for b in scene_data['bodies']:
        if is_tower_body(b):
            groups['tower_wood' if b.get('material') == 'tower_wood' else 'tower_brick'].append(b)
    slot = {}
    meshes = []
    for name, bodies in groups.items():
        if not bodies:
            continue
        for k, b in enumerate(bodies):
            slot[b['id']] = (len(meshes), k)
        centres = np.array([b['position'] for b in bodies], np.float32)
        rotations = np.array([b['rotation'] for b in bodies], np.float64)
        sizes = np.array([b['size'] for b in bodies], np.float32)
        data = box_mesh(name, centres, sizes, quaternion_matrices(rotations))
        data.materials.append(brick_material() if name == 'tower_brick' else wood_material(load_assets(('wood',))))
        add_object('Tower bricks' if name == 'tower_brick' else 'Tower timber', data)
        meshes.append({'data': data, 'centres': centres, 'rotations': rotations, 'sizes': sizes,
                       'start': (centres.copy(), rotations.copy())})
    # Per frame: the tower bodies it lists (mesh, box, position, rotation).
    changes = [[(*slot[s['id']], s['position'], s['rotation']) for s in state['bodies'] if s['id'] in slot]
               for state in cache['frames']]
    if not any(changes[1:]):
        return
    corner = np.array([[x, y, z] for z in (0, 1) for y in (0, 1) for x in (0, 1)], np.float32) - .5
    shown = [0]  # index of the frame the meshes show

    def update(sc):
        f = max(0, min(len(changes) - 1, sc.frame_current - 1))
        if f < shown[0]:  # back in time: from the start again
            for m in meshes:
                m['centres'][:], m['rotations'][:] = m['start']
            shown[0] = 0
        moved = set()
        for g in range(shown[0] + 1, f + 1):
            for m, k, p, q in changes[g]:
                meshes[m]['centres'][k], meshes[m]['rotations'][k] = p, q
                moved.add(m)
        shown[0] = f
        for m in moved:
            mesh = meshes[m]
            local = corner[None] * mesh['sizes'][:, None]
            vertices = mesh['centres'][:, None] + np.einsum('nij,nkj->nki', quaternion_matrices(mesh['rotations']), local)
            mesh['data'].vertices.foreach_set('co', vertices.astype(np.float32).ravel())
            mesh['data'].update()

    bpy.app.handlers.frame_change_pre.append(update)
    update(scene)


def build_towers(run, add_object, scene_data=None, cache=None, scene=None):
    """The tower houses of a showcase run: physical (rigid bodies of the run, animated) when
    the scene lists them, otherwise the static model of towers.json."""
    if scene_data and any(is_tower_body(b) for b in scene_data['bodies']):
        animate_tower_bodies(scene_data, cache, scene, add_object)
        return
    path = run / 'towers.json'
    if not path.exists():
        return
    with path.open() as file:
        towers = json.load(file)
    bricks = np.asarray(towers['bricks'], np.float32).reshape(-1, 7)
    yaw = bricks[:, 6]
    c, s = np.cos(yaw), np.sin(yaw)
    z, o = np.zeros_like(yaw), np.ones_like(yaw)
    rz = np.stack([c, -s, z, s, c, z, z, z, o], 1).reshape(-1, 3, 3)
    data = box_mesh('Tower bricks', bricks[:, :3], bricks[:, 3:6], rz)
    data.materials.append(brick_material())
    add_object('Tower bricks', data)
    timber = np.asarray(towers['timber'], np.float32).reshape(-1, 9)
    def axis(angle, i, j):
        c, s = np.cos(angle), np.sin(angle)
        m = np.tile(np.eye(3, dtype=np.float32), (len(angle), 1, 1))
        m[:, i, i], m[:, i, j], m[:, j, i], m[:, j, j] = c, -s, s, c
        return m
    rotation = axis(timber[:, 8], 0, 1) @ axis(timber[:, 7], 2, 0) @ axis(timber[:, 6], 1, 2)  # XYZ Euler
    data = box_mesh('Tower timber', timber[:, :3], timber[:, 3:6], rotation)
    data.materials.append(wood_material(load_assets(('wood',))))
    add_object('Tower timber', data)
