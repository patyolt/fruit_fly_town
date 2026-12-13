"""Render the C++ terrain mesh and particles stored in a showcase run."""
from pathlib import Path
import bisect
import json
import struct

import bpy
import numpy as np
from mathutils import Vector

from lake_blenderkit import load_assets


def world_coordinates(tree, metres):
    """Object coordinates in units of `metres`, slightly warped by a 25 m noise (up to
    about 1.5 m) so a repeating texture shows no straight rows from a distance."""
    coords = tree.nodes.new("ShaderNodeTexCoord")
    warp = tree.nodes.new("ShaderNodeTexNoise")
    warp.inputs["Scale"].default_value = .04
    warp.inputs["Detail"].default_value = 2
    tree.links.new(coords.outputs["Object"], warp.inputs["Vector"])
    centred = tree.nodes.new("ShaderNodeVectorMath")
    centred.operation = 'MULTIPLY_ADD'  # (noise - .5) * 3
    tree.links.new(warp.outputs["Color"], centred.inputs[0])
    centred.inputs[1].default_value = (3, 3, 3)
    centred.inputs[2].default_value = (-1.5, -1.5, -1.5)
    moved = tree.nodes.new("ShaderNodeVectorMath")
    tree.links.new(coords.outputs["Object"], moved.inputs[0])
    tree.links.new(centred.outputs["Vector"], moved.inputs[1])
    scaled = tree.nodes.new("ShaderNodeVectorMath")
    scaled.operation = 'SCALE'
    scaled.inputs["Scale"].default_value = 1 / metres
    tree.links.new(moved.outputs["Vector"], scaled.inputs[0])
    return scaled.outputs["Vector"]


def metric_coordinates(tree, seen=None):
    """Make every texture of a downloaded material repeat in world metres: UV and Generated
    coordinates (Generated stretches one image over the whole terrain) become warped
    Object / 2, the same tiling as the old top-down UVs. Recurses into node groups once each."""
    seen = set() if seen is None else seen
    for node in list(tree.nodes):
        if node.type == 'GROUP' and node.node_tree and node.node_tree.name not in seen:
            seen.add(node.node_tree.name)
            metric_coordinates(node.node_tree, seen)
        if node.type != 'TEX_COORD' or not (node.outputs["UV"].links or node.outputs["Generated"].links):
            continue
        scaled = world_coordinates(tree, 2)
        for name in ("UV", "Generated"):
            for link in list(node.outputs[name].links):
                tree.links.new(scaled, link.to_socket)


# The BlenderKit grass (two Poliigon grass textures): about 1.2 and 1.7 m per repeat, with
# its own anti-tiling (random rotation and offset of each repeat) switched on.
GRASS = {"Texture 1 Scale": 1.6, "Texture 2 Scale": 1.2,
         "Texture 1 Mosaic Rotation": 1, "Texture 1 Mosaic Noise": .6,
         "Texture 2 Mosaic Rotation": 1, "Texture 2 Mosaic Noise": .6}


def shader_group(tree, source, settings=None):
    """Add the downloaded material's top-level shader group (grass, mud) with its settings,
    overridden by `settings` (input name -> value)."""
    original = next(n for n in source.node_tree.nodes if n.type == 'GROUP')
    group = tree.nodes.new("ShaderNodeGroup")
    group.node_tree = original.node_tree
    for socket, value in zip(group.inputs, original.inputs):
        if hasattr(socket, "default_value") and not value.is_linked:
            socket.default_value = value.default_value
    for name, value in (settings or {}).items():
        group.inputs[name].default_value = value
    return group.outputs["Shader"]


def images_of(material):
    """name -> image of every image texture in a material, node groups included."""
    found = {}
    def walk(tree):
        for n in tree.nodes:
            if n.type == 'TEX_IMAGE' and n.image:
                found[n.image.name] = n.image
            elif n.type == 'GROUP' and n.node_tree:
                walk(n.node_tree)
    walk(material.node_tree)
    return found


def image_layer(tree, material, maps, metres, tint=None):
    """Colour, roughness and normal sockets from a downloaded material's images,
    box-projected in metres (so cliffs are not streaked). `maps`: colour, roughness
    ('smooth' maps are inverted) and normal image-name suffixes. `tint` multiplies the
    colour (an RGBA socket). Against visible tiling the colour is a noisy blend of two
    samplings: the image at `metres` and the image 1.37 times larger, turned by 37 degrees.
    Layers are blended into one Principled BSDF (blend_layers): a BSDF per layer exceeds
    Cycles' 64 closures per shader."""
    images = images_of(material)
    image = lambda suffix: next(img for name, img in images.items() if name.endswith(suffix))
    coords = world_coordinates(tree, metres)
    turned = tree.nodes.new("ShaderNodeVectorRotate")
    turned.rotation_type, turned.inputs["Angle"].default_value = 'Z_AXIS', .65
    shrunk = tree.nodes.new("ShaderNodeVectorMath")
    shrunk.operation = 'SCALE'
    shrunk.inputs["Scale"].default_value = 1 / 1.37
    tree.links.new(coords, shrunk.inputs[0])
    tree.links.new(shrunk.outputs["Vector"], turned.inputs["Vector"])
    def texture(suffix, colour=True, vector=coords):
        node = tree.nodes.new("ShaderNodeTexImage")
        node.image, node.projection, node.projection_blend = image(suffix), 'BOX', .3
        if not colour:
            node.image.colorspace_settings.name = 'Non-Color'
        tree.links.new(vector, node.inputs["Vector"])
        return node.outputs["Color"]
    blend = tree.nodes.new("ShaderNodeTexNoise")
    blend.inputs["Scale"].default_value = 1 / (3 * metres)
    tree.links.new(coords, blend.inputs["Vector"])
    both = tree.nodes.new("ShaderNodeMix")
    both.data_type = 'RGBA'
    steep = tree.nodes.new("ShaderNodeMapRange")
    steep.inputs["From Min"].default_value, steep.inputs["From Max"].default_value = .4, .6
    tree.links.new(blend.outputs["Fac"], steep.inputs["Value"])
    tree.links.new(steep.outputs["Result"], both.inputs["Factor"])
    tree.links.new(texture(maps["colour"]), both.inputs["A"])
    tree.links.new(texture(maps["colour"], vector=turned.outputs["Vector"]), both.inputs["B"])
    colour = both.outputs["Result"]
    if tint is not None:
        mix = tree.nodes.new("ShaderNodeMix")
        mix.data_type, mix.blend_type = 'RGBA', 'MULTIPLY'
        mix.inputs["Factor"].default_value = 1
        tree.links.new(colour, mix.inputs["A"])
        tree.links.new(tint, mix.inputs["B"])
        colour = mix.outputs["Result"]
    rough = texture(maps["roughness"], False)
    if "smooth" in maps["roughness"]:
        invert = tree.nodes.new("ShaderNodeInvert")
        tree.links.new(rough, invert.inputs["Color"])
        rough = invert.outputs["Color"]
    normal = tree.nodes.new("ShaderNodeNormalMap")
    tree.links.new(texture(maps["normal"], False), normal.inputs["Color"])
    return colour, rough, normal.outputs["Normal"]


def blend_layers(tree, under, over, factor):
    """Layer `over` on `under` (colour, roughness, normal) by the `factor` socket."""
    out = []
    for kind, a, b in zip(('RGBA', 'RGBA', 'VECTOR'), under, over):
        mix = tree.nodes.new("ShaderNodeMix")
        mix.data_type = kind
        tree.links.new(factor, mix.inputs["Factor"])
        tree.links.new(a, mix.inputs["A"] if kind == 'RGBA' else mix.inputs[4])
        tree.links.new(b, mix.inputs["B"] if kind == 'RGBA' else mix.inputs[5])
        out.append(mix.outputs["Result"] if kind == 'RGBA' else mix.outputs[1])
    return out


def layer_shader(tree, layer):
    """One Principled BSDF from a layer's colour, roughness and normal."""
    bsdf = tree.nodes.new("ShaderNodeBsdfPrincipled")
    for socket, name in zip(layer, ("Base Color", "Roughness", "Normal")):
        tree.links.new(socket, bsdf.inputs[name])
    return bsdf.outputs["BSDF"]


def patches(tree, scale, dark, light):
    """A colour that varies between `dark` and `light` over patches of about 1/scale m."""
    coords = tree.nodes.new("ShaderNodeTexCoord")
    noise = tree.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = scale
    noise.inputs["Detail"].default_value = 4
    tree.links.new(coords.outputs["Object"], noise.inputs["Vector"])
    ramp = tree.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].color = dark
    ramp.color_ramp.elements[1].color = light
    tree.links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    return ramp.outputs["Color"]


def rock_shader(tree, rock):
    """The BlenderKit rock (cliffs, rock outcrops, the waterfall lip): 4 m per repeat,
    weathered from grey to grey-brown over 10-20 m."""
    tint = patches(tree, .08, (.28, .26, .23, 1), (.5, .46, .4, 1))
    return image_layer(tree, rock, {"colour": "_diffuse.jpg", "roughness": "_smooth.jpg",
                                     "normal": "_diffuse_normals.jpg"}, 4, tint)


def stone_shader(tree, stone):
    """The BlenderKit stone, for the stones on the river banks: 1.5 m per repeat."""
    return image_layer(tree, stone, {"colour": "stone-137_diffuse.jpg", "roughness": "_roughness.jpg",
                                      "normal": "stone-137_normal.jpg"}, 1.5)


def moss_shader(tree, grass):
    """Light moss on the river banks: the grass images, 0.8 m per repeat, lighter and
    yellower, mottled olive to light green over about 0.7 m (no moss asset was requested)."""
    tint = patches(tree, 1.5, (.75, .95, .35, 1), (1.55, 1.65, .6, 1))
    return image_layer(tree, grass, {"colour": "Grass_09_baseColor.jpg", "roughness": "Grass_09_roughness.jpg",
                                      "normal": "Grass_09_normal.jpg"}, .8, tint)


def terrain_material(assets):
    """One material for the whole catchment: grass, moss, mud and rock blended by the
    per-vertex cover weights (attribute "cover": r mud, g moss, b rock), with a noisy
    smoothstep so boundaries fade over a few metres instead of following the cells.
    Stones are scattered through the moss of the banks."""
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
    def weight(channel, low=.3, high=.7, jitter_size=.7):
        jitter = tree.nodes.new("ShaderNodeMath")
        jitter.operation = 'MULTIPLY_ADD'  # w + (noise - .5) * jitter_size
        tree.links.new(noise.outputs["Fac"], jitter.inputs[0])
        jitter.inputs[1].default_value = jitter_size
        jitter.inputs[2].default_value = -jitter_size / 2
        add = tree.nodes.new("ShaderNodeMath")
        tree.links.new(split.outputs[channel], add.inputs[0])
        tree.links.new(jitter.outputs["Value"], add.inputs[1])
        edge = tree.nodes.new("ShaderNodeMapRange")
        edge.interpolation_type = 'SMOOTHSTEP'
        edge.inputs["From Min"].default_value, edge.inputs["From Max"].default_value = low, high
        tree.links.new(add.outputs["Value"], edge.inputs["Value"])
        return edge.outputs["Result"]
    # Banks: light moss with irregular stones of 0.2-0.8 m (Voronoi cells, their outline
    # roughened by a fine noise) in about a fifth of it.
    rough = tree.nodes.new("ShaderNodeTexNoise")
    rough.inputs["Scale"].default_value = 3
    rough.inputs["Detail"].default_value = 3
    tree.links.new(coords.outputs["Object"], rough.inputs["Vector"])
    bent = tree.nodes.new("ShaderNodeVectorMath")
    bent.operation = 'MULTIPLY_ADD'
    tree.links.new(rough.outputs["Color"], bent.inputs[0])
    bent.inputs[1].default_value = (.35, .35, .35)
    tree.links.new(coords.outputs["Object"], bent.inputs[2])
    spots = tree.nodes.new("ShaderNodeTexVoronoi")
    spots.inputs["Scale"].default_value = 1.6
    spots.inputs["Randomness"].default_value = 1
    tree.links.new(bent.outputs["Vector"], spots.inputs["Vector"])
    size = tree.nodes.new("ShaderNodeMath")  # each cell its own stone size, some none
    size.operation = 'MULTIPLY_ADD'
    tree.links.new(spots.outputs["Color"], size.inputs[0])
    size.inputs[1].default_value, size.inputs[2].default_value = .5, -.18
    edge = tree.nodes.new("ShaderNodeMath")
    edge.operation = 'SUBTRACT'
    tree.links.new(size.outputs["Value"], edge.inputs[0])
    tree.links.new(spots.outputs["Distance"], edge.inputs[1])
    stones = tree.nodes.new("ShaderNodeMapRange")
    stones.inputs["Value"].default_value = 0
    tree.links.new(edge.outputs["Value"], stones.inputs["Value"])
    stones.inputs["From Min"].default_value, stones.inputs["From Max"].default_value = 0, .04
    moss_w, mud_w, rock_w = weight("Green", .3, .7, .7), weight("Red", .12, .3, .2), weight("Blue", .3, .7, .7)
    road_w = cover.outputs["Alpha"]  # roads between the houses (the cover's alpha)
    # Image layers in one BSDF: moss with stones, rock over them, the BlenderKit concrete
    # pavement (grass in its joints, 2.5 m per repeat) over everything on the roads.
    ground = blend_layers(tree, moss_shader(tree, assets["grass"]), stone_shader(tree, assets["stone"]),
                          stones.outputs["Result"])
    ground = blend_layers(tree, ground, rock_shader(tree, assets["rock"]), rock_w)
    ground = blend_layers(tree, ground, image_layer(tree, assets["pavement"], {
        "colour": "_Albedo.jpg", "roughness": "_Roughness.jpg", "normal": "_Normal.jpg"}, 2.5), road_w)
    # Mud reaches about a metre past the wet bed, so a muddy strip shows at the waterline
    # between the water and the moss (a lower threshold, with less jitter so no mud
    # appears away from the rivers); rock and roads lie over the mud, moss under it.
    dry = tree.nodes.new("ShaderNodeMath")  # 1 - mud
    dry.operation = 'SUBTRACT'
    dry.inputs[0].default_value = 1
    tree.links.new(mud_w, dry.inputs[1])
    moss_dry = tree.nodes.new("ShaderNodeMath")  # moss * (1 - mud)
    moss_dry.operation = 'MULTIPLY'
    tree.links.new(moss_w, moss_dry.inputs[0])
    tree.links.new(dry.outputs["Value"], moss_dry.inputs[1])
    cover_w = moss_dry.outputs["Value"]
    for w in (rock_w, road_w):
        top = tree.nodes.new("ShaderNodeMath")
        top.operation = 'MAXIMUM'
        tree.links.new(cover_w, top.inputs[0])
        tree.links.new(w, top.inputs[1])
        cover_w = top.outputs["Value"]
    muddy = tree.nodes.new("ShaderNodeMixShader")
    tree.links.new(mud_w, muddy.inputs["Fac"])
    tree.links.new(shader_group(tree, assets["grass"], GRASS), muddy.inputs[1])
    tree.links.new(shader_group(tree, assets["mud"]), muddy.inputs[2])
    final = tree.nodes.new("ShaderNodeMixShader")
    tree.links.new(cover_w, final.inputs["Fac"])
    tree.links.new(muddy.outputs["Shader"], final.inputs[1])
    tree.links.new(layer_shader(tree, ground), final.inputs[2])
    tree.links.new(final.outputs["Shader"], tree.nodes["Material Output"].inputs["Surface"])
    return mat


def segment_distance(points, a, b):
    """Distance of each of `points` (n, 2) to the segment a-b."""
    a, b = np.asarray(a, np.float64), np.asarray(b, np.float64)
    d = b - a
    t = np.clip(((points - a) @ d) / max(d @ d, 1e-12), 0, 1)
    return np.linalg.norm(points - (a + t[:, None] * d), axis=1)


def road_weights(scene_data, points, width=3.5, wet=None):
    """Per-point road weight (1 on a road, 0 off it, a 0.5 m soft edge): roads of `width`
    along the shortest network joining the houses on the meadow (towers west of x = 0), and
    the scene's "roads" (polylines with their own widths; round joints, as the distance to
    the nearest segment). A scene with its own "roads" gets no automatic network: its roads
    are the whole road system. `wet`: points never paved (the river beds and the lake)."""
    centres = {}
    for b in scene_data.get("bodies", []) if scene_data else []:
        if b.get("bond_group", "").startswith("tower"):
            centres.setdefault(b["bond_group"], []).append(b["position"][:2])
    houses = [np.mean(v, axis=0) for v in centres.values()]
    houses = [h for h in houses if h[0] < 0]
    weight = np.zeros(len(points), np.float32)
    segments = []  # (a, b, width)
    if len(houses) >= 2 and not (scene_data and "roads" in scene_data):
        linked = [0]  # Prim's minimum spanning tree
        while len(linked) < len(houses):
            a, b = min(((a, b) for a in linked for b in range(len(houses)) if b not in linked),
                       key=lambda ab: np.linalg.norm(houses[ab[0]] - houses[ab[1]]))
            linked.append(b)
            segments.append((houses[a], houses[b], width))
    for road in scene_data.get("roads", []) if scene_data else []:
        pts = road["points"]
        for a, b in zip(pts[:-1], pts[1:]):
            segments.append((a, b, road.get("width", 3.5)))
    for a, b, w in segments:
        lo = np.minimum(a, b) - w / 2 - 1
        hi = np.maximum(a, b) + w / 2 + 1
        near = np.all((points >= lo) & (points <= hi), axis=1)
        distance = segment_distance(points[near], a, b)
        weight[near] = np.maximum(weight[near], np.clip((w / 2 + .25 - distance) / .5, 0, 1))
    if wet is not None:
        weight[wet] = 0
    return weight


def wet_vertices(cover, n):
    """Vertices touching a mud cell (the wet beds and the waterline), as a flat mask."""
    mud = np.pad(np.asarray(cover, np.int32).reshape(n - 1, n - 1) == 1, 1)
    return (mud[:-1, :-1] | mud[1:, :-1] | mud[:-1, 1:] | mud[1:, 1:]).ravel()


def bilinear(grid, u, v):
    """grid[v, u] interpolated at fractional indices (clamped to the grid)."""
    n = grid.shape[0]
    u, v = min(max(u, 0), n - 1.001), min(max(v, 0), n - 1.001)
    i, j = int(u), int(v)
    a, b = u - i, v - j
    return float((1-a)*(1-b)*grid[j, i] + a*(1-b)*grid[j, i+1] + (1-a)*b*grid[j+1, i] + a*b*grid[j+1, i+1])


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


def build_terrain(run, scene, add_object, material, scene_data=None):
    assets = load_assets(("grass", "mud", "rock", "pavement", "hdri"))
    assets["stone"] = stone_asset()
    with (run / "terrain.json").open() as file:
        terrain = json.load(file)
    n, cell, radius = terrain["width"], terrain["cell"], terrain["radius"]
    heights = np.asarray(terrain["z"], np.float64).reshape(n, n)
    vertices, quads = [], []
    for k, z in enumerate(terrain["z"]):
        j, i = divmod(k, n)
        x, y = i * cell - radius, j * cell - radius
        vertices.append((x, y, z))
        if i+1 == n or j+1 == n or (x+cell/2)**2 + (y+cell/2)**2 > (radius-cell)**2:
            continue
        quads.append((k, k+1, k+n+1, k+n))
    # Cells are kept by their centre, so the outline is a staircase: pull the outermost
    # vertices radially onto one circle for a clean disc edge, with the height of the
    # terrain where they land (keeping their own heights left a sawtooth rim on slopes).
    edge = radius - cell
    for k, (x, y, z) in enumerate(vertices):
        r = (x*x + y*y) ** .5
        if r > edge:
            x, y = x*edge/r, y*edge/r
            vertices[k] = (x, y, bilinear(heights, (x + radius) / cell, (y + radius) / cell))
    data = bpy.data.meshes.new("Catchment")
    data.from_pydata(vertices, [], quads)
    data.materials.append(terrain_material(assets))
    data.polygons.foreach_set("use_smooth", np.ones(len(quads), dtype=bool))
    weights = data.color_attributes.new("cover", 'FLOAT_COLOR', 'POINT')
    colours = cover_weights(terrain["cover"], n)
    colours[:, 3] = road_weights(scene_data, np.asarray(vertices)[:, :2], wet=wet_vertices(terrain["cover"], n))
    weights.data.foreach_set("color", colours.ravel())
    uv = data.uv_layers.new(name="Terrain metres")
    uv_coords = np.asarray(vertices, dtype=np.float32)[:, :2] / 2
    uv.data.foreach_set("uv", uv_coords[np.asarray(quads).ravel()].ravel())
    terrain_object = add_object("Four rivers terrain", data)
    # Smooth surface for rendering only: one Catmull-Clark level rounds the 0.5 m facets
    # (heights move by a few centimetres; the simulation keeps the heightfield).
    build_grass(terrain_object, terrain, scene_data, colours[:, 3], scene)
    build_rocks(terrain, scene)
    smooth = terrain_object.modifiers.new("Smooth", 'SUBSURF')
    smooth.levels, smooth.render_levels = 0, 1
    smooth.boundary_smooth = 'PRESERVE_CORNERS'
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


def bulk_water(xyz, reach, cell=.5, few=8):
    """Mask of the liquid particles within `reach` (m, per axis) of bulk water: a cell of `cell` m
    holding at least `few` particles. The others are stray particles far from any water (thrown
    out by a solver glitch; drawn they are 25 cm blobs flying over the scene)."""
    index = np.floor(xyz / cell).astype(np.int64)
    low = index.min(0)
    shape = index.max(0) - low + 1
    key = np.ravel_multi_index((index - low).T, shape)
    cells, counts = np.unique(key, return_counts=True)
    bulk = np.stack(np.unravel_index(cells[counts >= few], shape), 1) + low
    if not len(bulk):
        return np.ones(len(xyz), bool)
    r = int(np.ceil(reach / cell))
    low = bulk.min(0) - r
    shape = bulk.max(0) + r + 1 - low
    near = np.zeros(shape, bool)
    near[tuple((bulk - low).T)] = True
    for axis in range(3):  # grow the bulk cells by r cells along every axis
        grown = near.copy()
        for s in range(1, r + 1):
            a, b = [slice(None)] * 3, [slice(None)] * 3
            a[axis], b[axis] = slice(s, None), slice(None, -s)
            grown[tuple(a)] |= near[tuple(b)]
            grown[tuple(b)] |= near[tuple(a)]
        near = grown
    local = index - low
    inside = ((local >= 0) & (local < shape)).all(1)
    keep = np.zeros(len(xyz), bool)
    keep[inside] = near[tuple(local[inside].T)]
    return keep


def animate_water(path, scene, spacing, add_object, material, frame_count, stray=0.0):
    """stray > 0: liquid particles in flight (above 2 m/s) farther than that (m) from bulk water
    are not drawn."""
    # Index the existing water.bin stream once. Only the displayed frame lives in Blender.
    offsets = []
    with path.open("rb") as stream:
        magic = stream.read(8)
        if magic not in (b"FFTWATR1", b"FFTWATR2"):
            raise ValueError("Invalid water.bin header")
        end = path.stat().st_size
        while stream.tell() < end:
            n, = struct.unpack("<I", stream.read(4))
            offsets.append((stream.tell(), n))
            stream.seek(n*14, 1)
            if magic == b"FFTWATR2":  # then the spray parcels of the frame, 22 bytes each
                k, = struct.unpack("<I", stream.read(4))
                stream.seek(k*22, 1)
        if stream.tell() != end or len(offsets) != frame_count:
            raise ValueError("Incomplete water.bin for this animation")
    water = material("River water", (.26,.58,.65))
    bsdf = water.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Transmission Weight"].default_value = .88
    bsdf.inputs["IOR"].default_value = 1.333
    bsdf.inputs["Roughness"].default_value = .09
    surface_path = path.parent / "surface.bin"
    if surface_path.exists():
        animate_surface(surface_path, scene, add_object, water, frame_count)
        return
    data = bpy.data.meshes.new("PBF samples")
    obj = add_object("Lake and rivers", data)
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
            speed = np.fromfile(stream, dtype="u1", count=n)
        if stray > 0:  # far from bulk water and in flight (above 2 m/s; the speed byte is 8/255 m/s)
            keep = bulk_water(xyz.reshape(-1, 3), stray) | (speed <= 2 * 255 / 8)
            if not keep.all():
                print("FFT water: frame %d, %d stray particles not drawn" % (index + 1, n - keep.sum()), flush=True)
                xyz = xyz.reshape(-1, 3)[keep].ravel()
                n = len(xyz) // 3
        data.clear_geometry()
        data.vertices.add(n)
        data.vertices.foreach_set("co", xyz)
        data.update()
    scene.render.use_lock_interface = True
    bpy.app.handlers.frame_change_pre.append(update)
    update(scene)


def animate_surface(path, scene, add_object, water, frame_count):
    """The water surface meshes that fft_surface wrote (surface.bin, docs/INTERFACES.md): each
    timeline frame only loads its mesh, instead of rebuilding it from the particles."""
    with path.open("rb") as stream:
        if stream.read(4) != b"FFTS":
            raise ValueError("Invalid surface.bin header")
        version, count = struct.unpack("<II", stream.read(8))
        offsets = np.fromfile(stream, dtype="<u8", count=count)
    if version != 1 or count != frame_count:
        raise ValueError("surface.bin does not match this animation")
    data = bpy.data.meshes.new("Water surface")
    data.materials.append(water)
    add_object("Lake and rivers", data)

    def update(current):
        index = max(0, min(count-1, current.frame_current-1))
        with path.open("rb") as stream:
            stream.seek(int(offsets[index]))
            v, t = struct.unpack("<II", stream.read(8))
            xyz = np.fromfile(stream, dtype="<f4", count=3*v)
            corners = np.fromfile(stream, dtype="<u4", count=3*t)
        data.clear_geometry()
        data.vertices.add(v)
        data.vertices.foreach_set("co", xyz)
        data.loops.add(3*t)
        data.loops.foreach_set("vertex_index", corners.astype(np.int32))
        data.polygons.add(t)
        data.polygons.foreach_set("loop_start", np.arange(0, 3*t, 3, dtype=np.int32))
        data.update()
        data.shade_smooth()
    scene.render.use_lock_interface = True
    bpy.app.handlers.frame_change_pre.append(update)
    update(scene)


def box_mesh(name, centres, sizes, rotations, flat=False):
    """One mesh of oriented boxes (N centres, full sizes, 3x3 rotations), with UVs in
    metres along each face (u along the face's longer side, e.g. the wood grain) and a
    per-face random 'tone' that is constant over each box. Its 8 corners per box are shared
    by the faces, so smooth shading rounds each box (the towers' bricks); `flat`: flat faces."""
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
    if flat:
        data.polygons.foreach_set('use_smooth', np.zeros(len(polygons), bool))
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


def animate_box_bodies(groups, cache, scene, add_object):
    """Rigid boxes of a run drawn as merged meshes: `groups` maps an object name to (bodies,
    material) or (bodies, material, flat), one mesh per group (box_mesh); each frame moves the
    boxes the (sparse) animation lists."""
    slot = {}
    meshes = []
    for name, (bodies, material, *flat) in groups.items():
        if not bodies:
            continue
        for k, b in enumerate(bodies):
            slot[b['id']] = (len(meshes), k)
        centres = np.array([b['position'] for b in bodies], np.float32)
        rotations = np.array([b['rotation'] for b in bodies], np.float64)
        sizes = np.array([b['size'] for b in bodies], np.float32)
        data = box_mesh(name, centres, sizes, quaternion_matrices(rotations), *flat)
        data.materials.append(material)
        add_object(name, data)
        meshes.append({'data': data, 'centres': centres, 'rotations': rotations, 'sizes': sizes,
                       'start': (centres.copy(), rotations.copy())})
    # Per cached frame (all, or only those blender_import kept: each lists what changed since
    # the one before): its number and the bodies it lists (mesh, box, position, rotation).
    numbers = [state['frame'] for state in cache['frames']]
    changes = [[(*slot[s['id']], s['position'], s['rotation']) for s in state['bodies'] if s['id'] in slot]
               for state in cache['frames']]
    if not any(changes):
        return
    corner = np.array([[x, y, z] for z in (0, 1) for y in (0, 1) for x in (0, 1)], np.float32) - .5
    shown = [-1]  # index of the cached frame the meshes show (-1: the scene's start)

    def update(sc):
        f = bisect.bisect_right(numbers, sc.frame_current) - 1  # the last cached frame up to now
        moved = set()
        if f < shown[0]:  # back in time: from the start again
            for m in meshes:
                m['centres'][:], m['rotations'][:] = m['start']
            moved = set(range(len(meshes)))
            shown[0] = -1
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


def animate_tower_bodies(scene_data, cache, scene, add_object):
    """The physical towers: every brick and timber a rigid body of the run. One mesh for the
    bricks and one for the timber."""
    bricks = [b for b in scene_data['bodies'] if is_tower_body(b) and b.get('material') != 'tower_wood']
    timber = [b for b in scene_data['bodies'] if is_tower_body(b) and b.get('material') == 'tower_wood']
    animate_box_bodies({'Tower bricks': (bricks, brick_material()),
                        'Tower timber': (timber, blenderkit_wood(download=True) if timber else None)},
                       cache, scene, add_object)


def village_look(body):
    """The look of a village building's part (fft::Village: material village_*, id
    "<group>-<look>-<k>"): brick, plaster, timber, roof, stone, slab or lantern; else None."""
    if not body.get('material', '').startswith('village_'):
        return None
    return body['id'].split('-')[-2]


def tone_ramp(tree, colours):
    """Each box its own colour: the mesh's per-box 'tone' through a ramp of (position, RGBA)."""
    tone = tree.nodes.new('ShaderNodeAttribute')
    tone.attribute_type, tone.attribute_name = 'GEOMETRY', 'tone'
    ramp = tree.nodes.new('ShaderNodeValToRGB')
    ramp.color_ramp.elements[0].position, ramp.color_ramp.elements[0].color = colours[0]
    ramp.color_ramp.elements[1].position, ramp.color_ramp.elements[1].color = colours[-1]
    for position, colour in colours[1:-1]:
        ramp.color_ramp.elements.new(position).color = colour
    tree.links.new(tone.outputs['Fac'], ramp.inputs['Fac'])
    return tone.outputs['Fac'], ramp.outputs['Color']


def multiply(tree, a, b, factor=1.0):
    mix = tree.nodes.new('ShaderNodeMix')
    mix.data_type, mix.blend_type = 'RGBA', 'MULTIPLY'
    mix.inputs['Factor'].default_value = factor
    tree.links.new(a, mix.inputs['A'])
    tree.links.new(b, mix.inputs['B'])
    return mix.outputs['Result']


def plank_material(name, colours, roughness=.65, grain=1.0, specular=.5):
    """Procedural timber along the box UVs (metres, u along the longer side, the grain): wavy
    growth rings in bands across v, fine streaks, each box its own shade (`colours`: tone ramp)."""
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    tree = mat.node_tree
    bsdf = tree.nodes['Principled BSDF']
    tone, colour = tone_ramp(tree, colours)
    uv = tree.nodes.new('ShaderNodeUVMap')
    offset = tree.nodes.new('ShaderNodeVectorMath')  # a different piece of the trunk per box
    offset.operation = 'MULTIPLY_ADD'
    tree.links.new(tone, offset.inputs[0])
    offset.inputs[1].default_value = (17.3, 5.1, 3.7)
    tree.links.new(uv.outputs['UV'], offset.inputs[2])
    stretch = tree.nodes.new('ShaderNodeMapping')  # long along the grain
    stretch.inputs['Scale'].default_value = (.08, 1, 1)
    tree.links.new(offset.outputs['Vector'], stretch.inputs['Vector'])
    rings = tree.nodes.new('ShaderNodeTexWave')
    rings.wave_type, rings.bands_direction = 'BANDS', 'Y'
    rings.inputs['Scale'].default_value = 3.5 * grain
    rings.inputs['Distortion'].default_value = 6
    rings.inputs['Detail'].default_value = 3
    tree.links.new(stretch.outputs['Vector'], rings.inputs['Vector'])
    streak = tree.nodes.new('ShaderNodeTexNoise')
    streak.inputs['Scale'].default_value = 60 * grain
    streak.inputs['Detail'].default_value = 6
    tree.links.new(stretch.outputs['Vector'], streak.inputs['Vector'])
    grain_mix = tree.nodes.new('ShaderNodeMix')
    grain_mix.data_type = 'FLOAT'
    grain_mix.inputs['Factor'].default_value = .5
    tree.links.new(rings.outputs['Fac'], grain_mix.inputs[2])
    tree.links.new(streak.outputs['Fac'], grain_mix.inputs[3])
    shade = tree.nodes.new('ShaderNodeMapRange')
    shade.inputs['To Min'].default_value, shade.inputs['To Max'].default_value = .62, 1.12
    tree.links.new(grain_mix.outputs[0], shade.inputs['Value'])
    shaded = tree.nodes.new('ShaderNodeMix')
    shaded.data_type, shaded.blend_type = 'RGBA', 'MULTIPLY'
    shaded.inputs['Factor'].default_value = 1
    tree.links.new(colour, shaded.inputs['A'])
    tree.links.new(shade.outputs['Result'], shaded.inputs['B'])
    tree.links.new(shaded.outputs['Result'], bsdf.inputs['Base Color'])
    bsdf.inputs['Roughness'].default_value = roughness
    bsdf.inputs['Specular IOR Level'].default_value = specular
    bump = tree.nodes.new('ShaderNodeBump')
    bump.inputs['Strength'].default_value = .3
    bump.inputs['Distance'].default_value = .002
    tree.links.new(grain_mix.outputs[0], bump.inputs['Height'])
    tree.links.new(bump.outputs['Normal'], bsdf.inputs['Normal'])
    return mat


def plaster_material():
    """Whitewashed lime plaster: off-white, faintly clouded, rough, a slightly uneven surface."""
    mat = bpy.data.materials.new('Village plaster')
    mat.use_nodes = True
    tree = mat.node_tree
    bsdf = tree.nodes['Principled BSDF']
    coords = tree.nodes.new('ShaderNodeTexCoord')
    cloud = tree.nodes.new('ShaderNodeTexNoise')
    cloud.inputs['Scale'].default_value = .9
    cloud.inputs['Detail'].default_value = 6
    tree.links.new(coords.outputs['Object'], cloud.inputs['Vector'])
    ramp = tree.nodes.new('ShaderNodeValToRGB')
    ramp.color_ramp.elements[0].position, ramp.color_ramp.elements[0].color = .35, (.60, .56, .48, 1)
    ramp.color_ramp.elements[1].position, ramp.color_ramp.elements[1].color = .7, (.78, .74, .65, 1)
    tree.links.new(cloud.outputs['Fac'], ramp.inputs['Fac'])
    tree.links.new(ramp.outputs['Color'], bsdf.inputs['Base Color'])
    bsdf.inputs['Roughness'].default_value = .92
    fine = tree.nodes.new('ShaderNodeTexNoise')
    fine.inputs['Scale'].default_value = 25
    fine.inputs['Detail'].default_value = 8
    tree.links.new(coords.outputs['Object'], fine.inputs['Vector'])
    bump = tree.nodes.new('ShaderNodeBump')
    bump.inputs['Strength'].default_value = .2
    bump.inputs['Distance'].default_value = .004
    tree.links.new(fine.outputs['Fac'], bump.inputs['Height'])
    tree.links.new(bump.outputs['Normal'], bsdf.inputs['Normal'])
    return mat


def stone_asset():
    """The BlenderKit stone, loaded once for the terrain's banks and the village: a second
    load would rename its images (.001), which the image lookups match by name."""
    stone = bpy.data.materials.get('FFT stone asset')
    if stone is None:
        stone = load_assets(('stone',))['stone']
        stone.name = 'FFT stone asset'
    return stone


def stone_material(name, metres, tint):
    """The BlenderKit stone on the box UVs (metres; each block a different part of the image),
    tinted per block between the colours of `tint` (tone ramp)."""
    images = images_of(stone_asset())
    image = lambda suffix: next(img for n, img in images.items() if n.endswith(suffix))
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    tree = mat.node_tree
    bsdf = tree.nodes['Principled BSDF']
    tone, colour = tone_ramp(tree, tint)
    uv = tree.nodes.new('ShaderNodeUVMap')
    coords = tree.nodes.new('ShaderNodeVectorMath')
    coords.operation = 'MULTIPLY_ADD'
    tree.links.new(tone, coords.inputs[0])
    coords.inputs[1].default_value = (7.31, 3.17, 0)
    scaled = tree.nodes.new('ShaderNodeVectorMath')
    scaled.operation = 'SCALE'
    scaled.inputs['Scale'].default_value = 1 / metres
    tree.links.new(uv.outputs['UV'], scaled.inputs[0])
    tree.links.new(scaled.outputs['Vector'], coords.inputs[2])
    def texture(suffix, colour=True):
        node = tree.nodes.new('ShaderNodeTexImage')
        node.image = image(suffix)
        if not colour:
            node.image.colorspace_settings.name = 'Non-Color'
        tree.links.new(coords.outputs['Vector'], node.inputs['Vector'])
        return node.outputs['Color']
    tree.links.new(multiply(tree, texture('stone-137_diffuse.jpg'), colour), bsdf.inputs['Base Color'])
    tree.links.new(texture('_roughness.jpg', False), bsdf.inputs['Roughness'])
    normal = tree.nodes.new('ShaderNodeNormalMap')
    normal.inputs['Strength'].default_value = .5
    tree.links.new(texture('stone-137_normal.jpg', False), normal.inputs['Color'])
    tree.links.new(normal.outputs['Normal'], bsdf.inputs['Normal'])
    return mat


def lantern_material():
    """A lantern: warm glass glowing with a modest light."""
    mat = bpy.data.materials.new('Village lantern')
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes['Principled BSDF']
    bsdf.inputs['Base Color'].default_value = (.35, .2, .06, 1)
    bsdf.inputs['Roughness'].default_value = .3
    for name in ('Emission Color', 'Emission'):
        if name in bsdf.inputs:
            bsdf.inputs[name].default_value = (1, .62, .28, 1)
            break
    bsdf.inputs['Emission Strength'].default_value = 6
    return mat


def cached(role):
    """Is the BlenderKit asset already on this machine (no download needed)?"""
    from lake_blenderkit import ASSETS, CACHE
    return (CACHE / (ASSETS[role] + '.blend')).exists()


_wood = []


def blenderkit_wood(download=False):
    """The BlenderKit wood of the towers (wood_material), loaded once; it is downloaded if
    `download` (showcase runs), else used only when already cached. None if unavailable."""
    if not _wood:
        try:
            if download or cached('wood'):
                _wood.append(wood_material(load_assets(('wood',))))
        except Exception as error:  # offline or no BlenderKit: the procedural timber
            print('FFT: BlenderKit wood unavailable:', error)
        if not _wood:
            _wood.append(None)
    return _wood[0]


def weathered(wood, name):
    """A copy of `wood` with its colour greyed and darkened (weathered roof boards)."""
    mat = wood.copy()
    mat.name = name
    tree = mat.node_tree
    for bsdf in [n for n in tree.nodes if n.type == 'BSDF_PRINCIPLED']:
        socket = bsdf.inputs['Base Color']
        grey = tree.nodes.new('ShaderNodeHueSaturation')
        grey.inputs['Saturation'].default_value = .3
        grey.inputs['Value'].default_value = .2
        if socket.links:
            tree.links.new(socket.links[0].from_socket, grey.inputs['Color'])
        else:
            grey.inputs['Color'].default_value = socket.default_value
        tree.links.new(grey.outputs['Color'], socket)
        bsdf.inputs['Roughness'].default_value = .85
        for link in list(bsdf.inputs['Roughness'].links):
            tree.links.remove(link)
    return mat


def village_material(look, showcase=False):
    if look == 'brick':
        return brick_material()
    if look == 'plaster':
        return plaster_material()
    if look == 'timber':
        wood = blenderkit_wood(download=showcase)
        if wood:
            return wood
        return plank_material('Village timber', [(0, (.075, .035, .016, 1)), (.6, (.12, .06, .027, 1)), (1, (.10, .06, .035, 1))],
                              specular=.3)
    if look == 'roof':  # weathered dark boards: the timber's wood, greyer and darker
        wood = blenderkit_wood(download=showcase)
        if wood:
            return weathered(wood, 'Village roof')
        return plank_material('Village roof', [(0, (.035, .03, .026, 1)), (.5, (.065, .052, .042, 1)), (1, (.09, .075, .06, 1))],
                              roughness=.9, grain=1.4, specular=.15)
    if look == 'stone':  # warm grey sandstone ashlar
        return stone_material('Village stone', 1.2, [(0, (.80, .72, .62, 1)), (.5, (.95, .87, .75, 1)), (1, (.86, .83, .78, 1))])
    if look == 'slab':
        return stone_material('Village slab', 2.0, [(0, (.55, .52, .48, 1)), (1, (.72, .67, .60, 1))])
    if look == 'lantern':
        return lantern_material()
    return brick_material()


def build_village(scene_data, cache, scene, add_object):
    """The village buildings and props of a run (fft::Village): one mesh per look, animated
    like the tower bodies."""
    groups = {}
    for b in scene_data['bodies']:
        look = village_look(b)
        if look == 'plaster':  # drawn 12 mm larger: the plaster covers the 1 cm joints of its infill;
            # across the wall (its 0.18 m side) a little thicker the lower it is, so rows' faces are
            # not coplanar and no row's edge shades the row below
            extra = .0003 * (-b['position'][2] % 12)
            b = dict(b, size=[x + (.012 + extra if abs(x - .18) < 1e-6 else .012) for x in b['size']])
        if look:
            groups.setdefault(look, []).append(b)
    showcase = scene_data.get('terrain') == 'four_rivers_v1'
    if groups:
        # Bricks rounded like the towers' bricks, everything else with flat faces.
        animate_box_bodies({'Village ' + look: (bodies, village_material(look, showcase), look != 'brick')
                            for look, bodies in groups.items()}, cache, scene, add_object)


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
    data.materials.append(blenderkit_wood(download=True))
    add_object('Tower timber', data)


def model_parts(role):
    """A downloaded model as a collection to instance, without its own ground disc, and its
    rendered objects' bounds (min, max). Mesh objects instanced by its geometry nodes (and
    nothing else) stay as sources but are not drawn themselves."""
    model = load_assets((role,))[role]
    for obj in model.objects:
        if obj.type != 'MESH':
            continue
        ground = [i for i, m in enumerate(obj.data.materials) if m and m.name == 'ground']
        if ground:
            import bmesh
            bm = bmesh.new()
            bm.from_mesh(obj.data)
            bmesh.ops.delete(bm, geom=[f for f in bm.faces if f.material_index == ground[0]], context='FACES')
            bm.to_mesh(obj.data)
            bm.free()
    drawn = [o for o in model.objects if o.type == 'MESH' and not o.hide_render]
    corners = np.array([o.matrix_world @ Vector(c) for o in drawn for c in o.bound_box])
    return model, corners.min(axis=0), corners.max(axis=0)


def build_trees(run, scene_data, cache, scene):
    """The pines: fixed rigid bodies of the scene with ids tree-* (their box is the trunk,
    from the ground to where the crown starts, 45% of the tree's height). The model is scaled
    to that height, turned like the body and stood on the trunk's base."""
    trees = [b for b in scene_data['bodies'] if b['id'].startswith('tree-')]
    if not trees:
        return
    model, low, high = model_parts('tree')
    for obj in model.objects:
        if obj.type == 'MESH' and obj.name.lower().startswith(('pine_needle', 'dead_needle')):
            obj.hide_render = True  # needle sources, instanced by the pine's geometry nodes
    height = high[2] - low[2]
    for b in trees:
        tree = bpy.data.objects.new(f"Pine {b['id']}", None)
        tree.instance_type, tree.instance_collection = 'COLLECTION', model
        x, y, z = b['position']
        tree.location = (x, y, z - b['size'][2] / 2 - low[2])
        tree.rotation_mode = 'QUATERNION'
        tree.rotation_quaternion = b['rotation']
        tree.scale = (b['size'][2] / .45 / height,) * 3
        scene.collection.objects.link(tree)
    print("FFT: trees", len(trees))


def grass_fields(terrain, scene_data, roads):
    """Per-vertex weights for the 3D grass (render only): 'lawn' is 1 on open grass at least
    ~8 m from any river, bank, rock or road, ~32 m from the tower houses, 3 m from village
    buildings and 0.6 m from village props, falling to 0 at those edges; 'edge' marks the
    0.5-8 m band next to them, where the wild grass clumps grow."""
    n, cell, radius = terrain["width"], terrain["cell"], terrain["radius"]
    bare = np.asarray(terrain["cover"], np.int32).reshape(n - 1, n - 1) != 0
    bare = np.pad(bare, 1, mode='edge')
    bare = bare[:-1, :-1] | bare[1:, :-1] | bare[:-1, 1:] | bare[1:, 1:]   # vertex grid
    bare |= roads.reshape(n, n) > .05
    distance = np.where(bare, 0., 99.)
    grown = bare.copy()
    for k in range(1, 25):  # distance to bare ground in cells (8-neighbour dilation), up to 12 m
        p = np.pad(grown, 1)
        grown = grown | p[:-2, 1:-1] | p[2:, 1:-1] | p[1:-1, :-2] | p[1:-1, 2:] | p[:-2, :-2] | p[2:, 2:] | p[:-2, 2:] | p[2:, :-2]
        distance[grown & (distance == 99.)] = k * cell
    j, i = np.mgrid[0:n, 0:n]
    x, y = i * cell - radius, j * cell - radius
    houses = {}
    for b in scene_data.get("bodies", []) if scene_data else []:
        if b.get("bond_group", "").startswith("tower"):
            houses.setdefault(b["bond_group"], []).append(b["position"][:2])
    town = np.full((n, n), 99.)
    for v in houses.values():
        c = np.mean(v, axis=0)
        town = np.minimum(town, np.hypot(x - c[0], y - c[1]))
    smooth = lambda v: np.clip(v, 0, 1) ** 2 * (3 - 2 * np.clip(v, 0, 1))
    away = smooth((town - 22) / 10) * (np.hypot(x, y) < radius - 2)
    # Village buildings (bond groups house*) clear the grass up to 2-3 m from their walls,
    # props (prop*: wells, stalls, fences, lamps, bridges) only up to 0.3-0.6 m.
    house, prop = village_distance(scene_data, x, y, "house"), village_distance(scene_data, x, y, "prop")
    away *= smooth((house - 2) / 1) * smooth((prop - .3) / .3)
    lawn = smooth((distance - 1) / 7) * away
    edge = smooth((distance - .5) / 1.5) * (1 - smooth((distance - 6) / 3)) * smooth((town - 18) / 6)
    edge *= smooth((house - 1.5) / 1) * smooth((prop - .3) / .3)
    return lawn.ravel().astype(np.float32), edge.ravel().astype(np.float32), distance.ravel()


def village_distance(scene_data, x, y, prefix, reach=4.0):
    """Distance of the grid points (x, y) to the footprints of the village buildings whose
    bond group starts with `prefix`: each group's oriented bounding rectangle (turned like
    most of its boxes), up to `reach` m (99 beyond)."""
    out = np.full(x.shape, 99.)
    groups = {}
    for b in (scene_data or {}).get("bodies", []):
        if b.get("bond_group", "").startswith(prefix) and b.get("material", "").startswith("village_"):
            groups.setdefault(b["bond_group"], []).append(b)
    if not groups:
        return out
    cell, x0, y0, n = x[0, 1] - x[0, 0], x[0, 0], y[0, 0], x.shape[0]
    unit = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) / 2
    for bodies in groups.values():
        r = quaternion_matrices([b.get("rotation", [1, 0, 0, 0]) for b in bodies])
        corners = np.concatenate([(unit * np.asarray(b["size"])) @ m.T + b["position"] for b, m in zip(bodies, r)])[:, :2]
        yaw = np.arctan2(r[:, 1, 0], r[:, 0, 0])  # each box's x axis; the group's mean modulo 90 degrees
        yaw = np.angle(np.exp(4j * yaw).sum()) / 4
        axis, normal = np.array([np.cos(yaw), np.sin(yaw)]), np.array([-np.sin(yaw), np.cos(yaw)])
        u, v = corners @ axis, corners @ normal
        lo, hi = corners.min(axis=0) - reach, corners.max(axis=0) + reach
        i0, i1 = max(int((lo[0] - x0) / cell), 0), min(int((hi[0] - x0) / cell) + 2, n)
        j0, j1 = max(int((lo[1] - y0) / cell), 0), min(int((hi[1] - y0) / cell) + 2, n)
        if i0 >= i1 or j0 >= j1:
            continue
        px, py = x[j0:j1, i0:i1], y[j0:j1, i0:i1]
        pu, pv = px * axis[0] + py * axis[1], px * normal[0] + py * normal[1]
        du = np.maximum(np.maximum(u.min() - pu, pu - u.max()), 0)
        dv = np.maximum(np.maximum(v.min() - pv, pv - v.max()), 0)
        d = np.hypot(du, dv)
        out[j0:j1, i0:i1] = np.minimum(out[j0:j1, i0:i1], np.where(d < reach, d, 99.))
    return out


def lawn_node_group(clusters):
    """Geometry nodes: blade clusters of the BlenderKit garden grass scattered over the faces
    by the 'lawn' weight (up to 10 per m2), patchy where the weight is low (a 2-6 m noise must
    beat 1 - lawn), turned at random and scaled 2-3 times (about 20-30 cm tall)."""
    g = bpy.data.node_groups.new("Lawn scatter", 'GeometryNodeTree')
    g.interface.new_socket("Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
    g.interface.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    nodes, links = g.nodes, g.links
    gin, gout = nodes.new("NodeGroupInput"), nodes.new("NodeGroupOutput")
    weight = nodes.new("GeometryNodeInputNamedAttribute")
    weight.data_type = 'FLOAT'
    weight.inputs["Name"].default_value = "lawn"
    noise = nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = .25
    noise.inputs["Detail"].default_value = 3
    gap = nodes.new("ShaderNodeMath")  # noise - (1 - lawn) * .8
    gap.operation = 'MULTIPLY_ADD'
    links.new(weight.outputs["Attribute"], gap.inputs[0])
    gap.inputs[1].default_value, gap.inputs[2].default_value = .8, -.8
    patchy = nodes.new("ShaderNodeMath")
    patchy.operation = 'ADD'
    links.new(noise.outputs["Fac"], patchy.inputs[0])
    links.new(gap.outputs["Value"], patchy.inputs[1])
    edge = nodes.new("ShaderNodeMapRange")
    edge.inputs["From Min"].default_value, edge.inputs["From Max"].default_value = .45, .55
    edge.inputs["To Max"].default_value = 10
    links.new(patchy.outputs["Value"], edge.inputs["Value"])
    density = nodes.new("ShaderNodeMath")
    density.operation = 'MULTIPLY'
    links.new(edge.outputs["Result"], density.inputs[0])
    links.new(weight.outputs["Attribute"], density.inputs[1])
    scatter = nodes.new("GeometryNodeDistributePointsOnFaces")
    scatter.distribute_method = 'RANDOM'
    links.new(gin.outputs[0], scatter.inputs["Mesh"])
    links.new(density.outputs["Value"], scatter.inputs["Density"])
    info = nodes.new("GeometryNodeCollectionInfo")
    info.inputs["Collection"].default_value = clusters
    info.inputs["Separate Children"].default_value = True
    info.inputs["Reset Children"].default_value = True
    pick = nodes.new("FunctionNodeRandomValue")
    pick.data_type = 'INT'
    pick.inputs["Min"].default_value, pick.inputs["Max"].default_value = 0, len(clusters.objects) - 1
    turn = nodes.new("FunctionNodeRandomValue")
    turn.data_type = 'FLOAT'
    turn.inputs["Min"].default_value, turn.inputs["Max"].default_value = 0, 6.283
    turn.inputs["Seed"].default_value = 1
    angle = nodes.new("ShaderNodeCombineXYZ")
    links.new(turn.outputs["Value"], angle.inputs["Z"])
    size = nodes.new("FunctionNodeRandomValue")
    size.data_type = 'FLOAT'
    size.inputs["Min"].default_value, size.inputs["Max"].default_value = 2, 3
    size.inputs["Seed"].default_value = 2
    place = nodes.new("GeometryNodeInstanceOnPoints")
    links.new(scatter.outputs["Points"], place.inputs["Points"])
    links.new(info.outputs[0], place.inputs["Instance"])
    place.inputs["Pick Instance"].default_value = True
    links.new(pick.outputs["Value"], place.inputs["Instance Index"])
    links.new(angle.outputs["Vector"], place.inputs["Rotation"])
    links.new(size.outputs["Value"], place.inputs["Scale"])
    links.new(place.outputs["Instances"], gout.inputs[0])
    return g


def build_grass(terrain_object, terrain, scene_data, roads, scene, seed=5):
    """The 3D grass, rendering only (it has no effect on the simulation): the garden-grass
    blade clusters scattered by geometry nodes on open grass away from the houses, and wild
    grass clumps in the band where the grass thins out towards water, rock and roads."""
    lawn, edge, distance = grass_fields(terrain, scene_data, roads)
    data = terrain_object.data
    for name, values in (("lawn", lawn), ("edge", edge)):
        a = data.attributes.new(name, 'FLOAT', 'POINT')
        a.data.foreach_set("value", values)
    plant = load_assets(("plant",))["plant"]
    clusters = bpy.data.collections.new("Lawn clusters")
    for obj in plant.objects:
        # The cluster makers: an empty mesh whose geometry nodes grow a tuft of blades.
        if obj.name.startswith("Garden Grass") and obj.name != "Garden Grass Free" and \
                any(m.type == 'NODES' for m in obj.modifiers):
            clusters.objects.link(obj)
    # The blades' olive and straw tones read as dead grass from afar: fresher greens.
    leaf = bpy.data.materials.get("Grass_Leaf")
    if leaf:
        for node in leaf.node_tree.nodes:
            if node.type == 'VALTORGB' and node.name in ("Color Ramp", "Color Ramp.001"):
                for e, c in zip(node.color_ramp.elements, ((.08, .22, .03, 1), (.16, .34, .05, 1), (.12, .3, .04, 1))):
                    e.color = c
    lawn_object = bpy.data.objects.new("Lawn", data)
    lawn_object.modifiers.new("Lawn", 'NODES').node_group = lawn_node_group(clusters)
    scene.collection.objects.link(lawn_object)
    # Wild grass clumps: a few per 100 m2 in the edge band, rarely out on the open grass.
    patch, low, high = model_parts("grass_patch")
    n, cell, radius = terrain["width"], terrain["cell"], terrain["radius"]
    heights = np.asarray(terrain["z"], np.float64).reshape(n, n)
    rng = np.random.default_rng(seed)
    count = 0
    for _ in range(60000):
        p = rng.uniform(-radius, radius, 2)
        k = int(round((p[1] + radius) / cell)) * n + int(round((p[0] + radius) / cell))
        if np.hypot(*p) > radius - 3 or not 0 <= k < n * n or rng.random() > .04 * edge[k] + .004 * lawn[k]:
            continue
        clump = bpy.data.objects.new(f"Wild grass {count}", None)
        clump.instance_type, clump.instance_collection = 'COLLECTION', patch
        clump.location = (p[0], p[1], bilinear(heights, (p[0] + radius) / cell, (p[1] + radius) / cell) - .05)
        clump.rotation_euler = (0, 0, rng.uniform(0, 2 * np.pi))
        clump.scale = (rng.uniform(.7, 1.3),) * 3
        scene.collection.objects.link(clump)
        count += 1
    print("FFT: grass clumps", count, "lawn vertices", int((lawn > .01).sum()))


def build_rocks(terrain, scene, seed=3):
    """The boulders sculpted into the terrain (terrain.json 'rocks': x, y, z0, a, b, c, yaw,
    kind; the heightfield already carries them, so every solver collides with them): a rock
    model drawn over each ellipsoid bump, its longer side along a, from z0 to just above
    z0 + c. Kind 0 (waterside) uses the mossy rock set, kind 1 (hillside) the two other sets."""
    rocks = terrain.get("rocks", [])
    if not rocks:
        return
    sets = {0: ["rock_water"], 1: ["rock_hill_a", "rock_hill_b"]}
    meshes = {}
    for kind, roles in sets.items():
        meshes[kind] = []
        for role in roles:
            for obj in load_assets((role,))[role].objects:
                if obj.type == 'MESH' and len(obj.data.polygons):
                    v = np.array([p.co for p in obj.data.vertices])
                    meshes[kind].append((obj.data, v.min(axis=0), v.max(axis=0)))
    rng = np.random.default_rng(seed)
    for k, (x, y, z0, a, b, c, yaw, kind) in enumerate(rocks):
        data, low, high = meshes[int(kind)][rng.integers(len(meshes[int(kind)]))]
        size = high - low
        turn = yaw + (np.pi / 2 if size[1] > size[0] else 0)  # the model's longer side along a
        sx, sy = (size[0], size[1]) if size[0] >= size[1] else (size[1], size[0])
        scale = (2.1 * a / sx, 2.1 * b / sy, 1.08 * c / size[2])
        if size[1] > size[0]:
            scale = (scale[1], scale[0], scale[2])
        rock = bpy.data.objects.new(f"Rock {k}", data)
        rock.scale = scale
        rock.rotation_euler = (0, 0, turn + rng.choice([0, np.pi]))
        # Centre of the model's footprint over (x, y), its bottom at z0.
        centre = Vector(((low[0] + high[0]) / 2 * scale[0], (low[1] + high[1]) / 2 * scale[1], low[2] * scale[2]))
        centre.rotate(rock.rotation_euler)
        rock.location = Vector((x, y, z0)) - centre
        scene.collection.objects.link(rock)
    print("FFT: rocks", len(rocks))
