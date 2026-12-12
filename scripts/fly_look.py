"""How flies look in Blender (rendering only; in the simulation a fly stays a rigid sphere).

build_mesh(look, material) gives one mesh per look in the unit-sphere frame (body radius 1,
local +X forward, +Z up; blender_import.py scales it by the keyed radius):
  plain     the plain sphere of blender_import.py (not built here),
  eyes      the dark body with two glossy brick-red compound eyes on the front and a small
            dark proboscis low on the front,
  fruitfly  an amber body with dark bands on the rear half, the same eyes and proboscis and
            two translucent wings folded back over the rear (static).
orientations(cache, body_id) gives the displayed rotation per frame: the head turns towards
the direction of flight at most TURN_RATE_MAX, with time constant TURN_TAU, and banks into turns.
"""
import math

import bmesh
import bpy
from mathutils import Matrix, Quaternion, Vector

LOOKS = ('plain', 'eyes', 'fruitfly')
TURN_TAU = .12                     # s: the heading closes the gap to the target at angle / TURN_TAU ...
TURN_RATE_MAX = math.radians(540)  # rad/s: ... but at most this fast (a half turn takes about 0.4 s)
MIN_SPEED = .25                    # m/s: slower flies keep their previous target direction
MAX_ELEVATION = math.radians(50)   # the head points at most this far up or down
BANK_PER_YAW_RATE = .12            # s: roll (rad) per yaw rate (rad/s) ...
BANK_MAX = math.radians(20)        # ... at most this

EYE_RADIUS = .5      # compound eyes: spheres sunk into the body so they protrude EYE_PROTRUSION
EYE_PROTRUSION = .18
EYE_AZIMUTH = math.radians(40)    # left/right of the forward axis
EYE_ELEVATION = math.radians(14)  # above the equator


def _sphere(bm, center, radius, index, scale=(1, 1, 1), segments=(32, 16)):
    """Adds a (scaled) UV sphere to bm whose faces use material slot `index`."""
    matrix = Matrix.Translation(center) @ Matrix.Diagonal((*scale, 1))
    geom = bmesh.ops.create_uvsphere(bm, u_segments=segments[0], v_segments=segments[1], radius=radius, matrix=matrix)
    for f in {f for v in geom['verts'] for f in v.link_faces}:
        f.material_index, f.smooth = index, True


def _wing(bm, side, index):
    """Adds one folded wing (side +1 left, -1 right): a thin membrane, rounded at the tip and
    narrowing to the root, on top slightly behind the centre, swept back, spread and raised."""
    length, width, n = 1.3, .5, 24
    outline = []  # (along, across) from the root, across > 0 towards the leading (outer) edge
    for i in range(n + 1):
        t = math.pi * i / n
        along = length * (1 - math.cos(t)) / 2
        outline.append((along, width / 2 * math.sin(t) * (1 - .3 * math.cos(t))))
    outline += [(a, -c * .6) for a, c in reversed(outline[1:-1])]  # the trailing edge is less curved
    root = Vector((-.12, side * .14, .98))
    spread, droop, dihedral = math.radians(16), math.radians(16), math.radians(-10)
    rotation = (Matrix.Rotation(side * -spread, 3, 'Z') @ Matrix.Rotation(-droop, 3, 'Y')
                @ Matrix.Rotation(side * dihedral, 3, 'X'))
    verts = [bm.verts.new(root + rotation @ Vector((-a, side * c, 0))) for a, c in outline]
    face = bm.faces.new(verts)
    face.material_index, face.smooth = index, False


def _principled(name, color, roughness, **inputs):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes['Principled BSDF']
    bsdf.inputs['Base Color'].default_value = (*color, 1)
    bsdf.inputs['Roughness'].default_value = roughness
    for key, value in inputs.items():
        if key in bsdf.inputs:
            bsdf.inputs[key].default_value = value
    return m, bsdf


def _eye_material():
    """Glossy brick red with a fine facet bump (object space, so it scales with the fly)."""
    m, bsdf = _principled('Fly eye', (.42, .045, .03), .28, **{'Coat Weight': .6, 'Coat Roughness': .08})
    if len(m.node_tree.nodes) > 2:
        return m
    nodes, links = m.node_tree.nodes, m.node_tree.links
    coords = nodes.new('ShaderNodeTexCoord')
    facets = nodes.new('ShaderNodeTexVoronoi')
    facets.feature = 'DISTANCE_TO_EDGE'
    facets.inputs['Scale'].default_value = 28
    bump = nodes.new('ShaderNodeBump')
    bump.inputs['Strength'].default_value = .25
    bump.inputs['Distance'].default_value = .01
    links.new(coords.outputs['Object'], facets.inputs['Vector'])
    links.new(facets.outputs['Distance'], bump.inputs['Height'])
    links.new(bump.outputs['Normal'], bsdf.inputs['Normal'])
    return m


def _ramp(nodes, links, socket, start, end):
    """0 at `start`, 1 at `end` (smooth), clamped: a Map Range node fed by `socket`."""
    ramp = nodes.new('ShaderNodeMapRange')
    ramp.interpolation_type = 'SMOOTHSTEP'
    ramp.inputs['From Min'].default_value, ramp.inputs['From Max'].default_value = start, end
    links.new(socket, ramp.inputs['Value'])
    return ramp.outputs['Result']


def _math(nodes, links, operation, a, b=None):
    node = nodes.new('ShaderNodeMath')
    node.operation = operation
    for i, value in enumerate((a, b)):
        if isinstance(value, (int, float)):
            node.inputs[i].default_value = value
        elif value is not None:
            links.new(value, node.inputs[i])
    return node.outputs[0]


BODY_COLOR = (.42, .22, .065)   # amber (linear)
BAND_COLOR = (.045, .022, .01)  # dark brown


def _banded_body_material():
    """Amber with three dark bands across the back of the rear half (object space: the bands
    sit at x = -0.38, -0.6, -0.82 of the radius, fade out on the underside)."""
    m, bsdf = _principled('Fly body banded', BODY_COLOR, .4, **{'Coat Weight': .3, 'Coat Roughness': .15})
    if len(m.node_tree.nodes) > 2:
        return m
    nodes, links = m.node_tree.nodes, m.node_tree.links
    xyz = nodes.new('ShaderNodeSeparateXYZ')
    links.new(nodes.new('ShaderNodeTexCoord').outputs['Object'], xyz.inputs['Vector'])
    wave = _math(nodes, links, 'COSINE', _math(nodes, links, 'MULTIPLY', _math(nodes, links, 'ADD', xyz.outputs['X'], .38),
                                                2 * math.pi / .22))
    band = _ramp(nodes, links, wave, .05, .3)
    rear = _math(nodes, links, 'MULTIPLY', _ramp(nodes, links, xyz.outputs['X'], -.24, -.3),
                 _ramp(nodes, links, xyz.outputs['X'], -.93, -.88))
    back = _ramp(nodes, links, xyz.outputs['Z'], -.45, -.05)
    mask = _math(nodes, links, 'MULTIPLY', _math(nodes, links, 'MULTIPLY', band, rear), back)
    mix = nodes.new('ShaderNodeMix')
    mix.data_type = 'RGBA'
    mix.inputs['A'].default_value = (*BODY_COLOR, 1)
    mix.inputs['B'].default_value = (*BAND_COLOR, 1)
    links.new(mask, mix.inputs['Factor'])
    links.new(mix.outputs['Result'], bsdf.inputs['Base Color'])
    return m


def _wing_material():
    """A thin clear membrane: mostly transparent, glossy, faintly grey with thin-film colours."""
    m, bsdf = _principled('Fly wing', (.75, .78, .8), .12, **{'Alpha': .38, 'Thin Film Thickness': 450,
                                                               'Thin Film IOR': 1.5})
    if hasattr(m, 'surface_render_method'):
        m.surface_render_method = 'BLENDED'
    return m


def build_mesh(look, material):
    """The fly mesh of `look` ('eyes' or 'fruitfly'); `material(name, color)` is blender_import's
    plain material (the body of 'eyes' is today's fly material)."""
    name = 'Fly ' + look
    if name in bpy.data.meshes:
        return bpy.data.meshes[name]
    bm = bmesh.new()
    _sphere(bm, Vector(), 1, 0, segments=(48, 24))
    d = 1 + EYE_PROTRUSION - EYE_RADIUS
    for side in (1, -1):
        direction = Vector((math.cos(EYE_ELEVATION) * math.cos(EYE_AZIMUTH), side * math.cos(EYE_ELEVATION) * math.sin(EYE_AZIMUTH),
                            math.sin(EYE_ELEVATION)))
        _sphere(bm, d * direction, EYE_RADIUS, 1, scale=(.9, 1, 1.08))
    _sphere(bm, Vector((.9, 0, -.36)), .13, 2, scale=(1.1, .8, 1.25), segments=(16, 8))  # proboscis
    if look == 'fruitfly':
        for side in (1, -1):
            _wing(bm, side, 3)
    data = bpy.data.meshes.new(name)
    bm.to_mesh(data)
    bm.free()
    body = material('FFT fly', (.08, .12, .18)) if look == 'eyes' else _banded_body_material()
    data.materials.append(body)
    data.materials.append(_eye_material())
    data.materials.append(_principled('Fly proboscis', (.025, .02, .018), .5)[0])
    if look == 'fruitfly':
        data.materials.append(_wing_material())
    return data


def _clamp_elevation(v):
    horizontal = math.hypot(v.x, v.y)
    if horizontal < 1e-9:
        return Vector((1, 0, 0))  # straight up or down: no heading, use +X
    elevation = max(-MAX_ELEVATION, min(MAX_ELEVATION, math.atan2(v.z, horizontal)))
    return Vector((v.x / horizontal * math.cos(elevation), v.y / horizontal * math.cos(elevation), math.sin(elevation)))


def orientations(cache, body_id, substeps=8):
    """Displayed rotation (w, x, y, z) of fly `body_id` per frame number, from the cached
    positions only. Sparse animations: a frame that does not list the fly keeps its last state.
    `cache` needs every frame up to the last one shown (blender_import passes all the run's
    frames, each with only the flies' states)."""
    frames, times, positions = [], [], []
    for state in cache['frames']:
        s = next((s for s in state['bodies'] if s['id'] == body_id), None)
        if s is not None:
            position = Vector(s['position'])
        elif positions:
            position = positions[-1]
        else:
            continue
        frames.append(state['frame'])
        times.append(state.get('time', state['frame'] / cache['fps']))
        positions.append(position)
    n = len(frames)
    if n == 0:
        return {}
    velocities = []  # central differences, one-sided at the ends
    for i in range(n):
        a, b = max(i - 1, 0), min(i + 1, n - 1)
        dt = times[b] - times[a]
        velocities.append((positions[b] - positions[a]) / dt if dt > 0 else Vector())
    targets, target = [], None
    for v in velocities:
        if v.length > MIN_SPEED:
            target = _clamp_elevation(v)
        targets.append(target)
    first = next((t for t in targets if t is not None), Vector((1, 0, 0)))
    heading, result, previous_q, yaw_rate = first.copy(), {}, None, 0.0
    for i in range(n):
        target = targets[i] or first
        if i > 0:
            dt = (times[i] - times[i - 1]) / substeps
            yaw_before = math.atan2(heading.y, heading.x)
            for _ in range(substeps):
                angle = heading.angle(target, 0.0)
                if angle < 1e-9:
                    break
                axis = heading.cross(target)
                if axis.length < 1e-9:  # exactly opposite: turn about the vertical
                    axis = Vector((0, 0, 1))
                step = min(angle, min(TURN_RATE_MAX, angle / TURN_TAU) * dt)
                heading = _clamp_elevation(Quaternion(axis.normalized(), step) @ heading)
            yaw = math.atan2(heading.y, heading.x) - yaw_before
            yaw_rate = math.remainder(yaw, 2 * math.pi) / (times[i] - times[i - 1]) if times[i] > times[i - 1] else 0.0
        x = heading.normalized()
        y = Vector((0, 0, 1)).cross(x).normalized()
        z = x.cross(y)
        bank = max(-BANK_MAX, min(BANK_MAX, BANK_PER_YAW_RATE * yaw_rate))  # turning left: left side down
        q = Matrix((x, y, z)).transposed().to_quaternion() @ Quaternion((1, 0, 0), -bank)
        if previous_q is not None and q.dot(previous_q) < 0:
            q.negate()
        previous_q = q
        result[frames[i]] = tuple(q)
    return result
