"""Spray and mist of a run in Blender, from water.bin (FFTWATR2, docs/INTERFACES.md).

Used by blender_fluid.py (fluid lab runs) and lake_render.py (fft_app runs). The solver exports
spray parcels: position, droplet diameter d, number of droplets w, speed and kind. Here:

  - Large droplets (d >= sphere_diameter) are drawn as individual smooth refractive spheres of
    their true radius d/2 (a point cloud, rendered by Cycles as spheres), up to max_spheres per
    parcel, spread over the parcel's extent (it stands for a cloud about one particle spacing wide).
  - Everything else, the mist and the droplets beyond that cap, is a volume that scatters light:
    its extinction coefficient is the droplets' optical cross-section per volume,
    sigma_ext = Q_ext * sum w pi d^2 / 4 / V (1/m, Q_ext = 2 for droplets much larger than the
    wavelength), splatted on a voxel grid, smoothed with a Gaussian over the parcel extent and written as one
    OpenVDB file per frame. The volume material is white and only scatters (forward peaked, as
    droplets do), it does not reflect. Two smooth rendering-only factors may multiply it (both off
    by default; the physics and the grid's integral without them are unchanged):
      - mist_reference rho*: rho_s / (rho_s + rho*), rho_s the local spray mass concentration
        (kg/m^3, the same splat and blur), so dilute spray fades out without a threshold;
      - mask_liquid: (1 - c_l) clipped to [0, 1], c_l the liquid volume fraction (liquid particles'
        rest volumes, blurred over half a spacing), so no mist is drawn inside the bulk liquid.

All of it follows the timeline through a frame-change handler, like the water surface.
"""
import os
import struct
import time

import bpy
import numpy as np

KIND_DROPLETS, KIND_MIST = 1, 2


class WaterFile:
    """water.bin: 'FFTWATR1' or 'FFTWATR2', then per frame: uint32 n, n * xyz float32, n speed uint8,
    n density error int8; FFTWATR2 then: uint32 k, k * xyz float32, k diameter float32,
    k droplets float32, k speed uint8, k kind uint8."""

    def __init__(self, path):
        self.file = open(path, 'rb')
        magic = self.file.read(8)
        if magic not in (b'FFTWATR1', b'FFTWATR2'):
            raise RuntimeError('Not a water frame file: ' + path)
        self.version = int(magic[-1:])
        size = os.fstat(self.file.fileno()).st_size
        self.offsets, at = [], 8
        while at + 4 <= size:
            self.file.seek(at)
            n, = struct.unpack('<I', self.file.read(4))
            end = at + 4 + 14 * n
            if self.version == 2:
                if end + 4 > size:
                    break
                self.file.seek(end)
                k, = struct.unpack('<I', self.file.read(4))
                end += 4 + 22 * k
            if end > size:
                break
            self.offsets.append(at)
            at = end

    def __len__(self):
        return len(self.offsets)

    def liquid(self, index):
        """Liquid particle positions of frame `index` (n x 3 float32)."""
        self.file.seek(self.offsets[index])
        n, = struct.unpack('<I', self.file.read(4))
        return np.frombuffer(self.file.read(12 * n), '<f4').reshape(-1, 3)

    def parcels(self, index):
        """Spray parcels of frame `index`: dict of numpy arrays (empty for FFTWATR1)."""
        empty = {'xyz': np.zeros((0, 3), 'f4'), 'diameter': np.zeros(0, 'f4'), 'droplets': np.zeros(0, 'f4'),
                 'speed': np.zeros(0, 'f4'), 'kind': np.zeros(0, 'u1')}
        if self.version < 2:
            return empty
        self.file.seek(self.offsets[index])
        n, = struct.unpack('<I', self.file.read(4))
        self.file.seek(14 * n, 1)
        k, = struct.unpack('<I', self.file.read(4))
        raw = self.file.read(22 * k)
        xyz = np.frombuffer(raw, '<f4', 3 * k, 0).reshape(-1, 3)
        return {'xyz': xyz,
                'diameter': np.frombuffer(raw, '<f4', k, 12 * k),
                'droplets': np.frombuffer(raw, '<f4', k, 16 * k),
                'speed': np.frombuffer(raw, 'u1', k, 20 * k) * .1,
                'kind': np.frombuffer(raw, 'u1', k, 21 * k)}


def droplet_material():
    """Clear water droplets: full transmission, IOR 1.333, smooth."""
    m = bpy.data.materials.get('FFT droplet') or bpy.data.materials.new('FFT droplet')
    m.use_nodes = True
    bsdf = m.node_tree.nodes['Principled BSDF']
    bsdf.inputs['Base Color'].default_value = (1, 1, 1, 1)
    bsdf.inputs['Roughness'].default_value = 0
    bsdf.inputs['IOR'].default_value = 1.333
    bsdf.inputs['Transmission Weight'].default_value = 1
    return m


def mist_material(anisotropy=.85, density_scale=1.0, color=(1, 1, 1)):
    """White mist: scattering only (no absorption, no emission), density = the grid's extinction
    times density_scale (1 = the droplets' physical cross-section)."""
    m = bpy.data.materials.get('FFT mist') or bpy.data.materials.new('FFT mist')
    m.use_nodes = True
    nodes, links = m.node_tree.nodes, m.node_tree.links
    for node in list(nodes):
        if node.type != 'OUTPUT_MATERIAL':
            nodes.remove(node)
    scatter = nodes.new('ShaderNodeVolumeScatter')
    scatter.inputs['Color'].default_value = (*color, 1)
    scatter.inputs['Anisotropy'].default_value = anisotropy
    attribute = nodes.new('ShaderNodeAttribute')
    attribute.attribute_name = 'density'
    scale = nodes.new('ShaderNodeMath')
    scale.operation = 'MULTIPLY'
    scale.inputs[1].default_value = density_scale
    links.new(attribute.outputs['Fac'], scale.inputs[0])
    links.new(scale.outputs['Value'], scatter.inputs['Density'])
    links.new(scatter.outputs['Volume'], nodes['Material Output'].inputs['Volume'])
    return m


def point_cloud_modifier(obj, material):
    """Geometry nodes: the object's vertices become points with the radius attribute 'radius'."""
    group = bpy.data.node_groups.new('FFT droplets', 'GeometryNodeTree')
    group.interface.new_socket('Geometry', in_out='INPUT', socket_type='NodeSocketGeometry')
    group.interface.new_socket('Geometry', in_out='OUTPUT', socket_type='NodeSocketGeometry')
    nodes, links = group.nodes, group.links
    source, sink = nodes.new('NodeGroupInput'), nodes.new('NodeGroupOutput')
    to_points = nodes.new('GeometryNodeMeshToPoints')
    radius = nodes.new('GeometryNodeInputNamedAttribute')
    radius.data_type = 'FLOAT'
    radius.inputs['Name'].default_value = 'radius'
    set_material = nodes.new('GeometryNodeSetMaterial')
    set_material.inputs['Material'].default_value = material
    links.new(source.outputs[0], to_points.inputs['Mesh'])
    links.new(radius.outputs['Attribute'], to_points.inputs['Radius'])
    links.new(to_points.outputs['Points'], set_material.inputs['Geometry'])
    links.new(set_material.outputs['Geometry'], sink.inputs[0])
    modifier = obj.modifiers.new('FFT droplets', 'NODES')
    modifier.node_group = group


class Spray:
    def __init__(self, water_path, scene, add_object, cache_dir, spacing, sphere_diameter=1e-3, max_spheres=32,
                 voxel=None, extinction_efficiency=2.0, style='mist', water_material=None,
                 spread=1.0, anisotropy=.85, density_scale=1.0, mist_color=(1, 1, 1), mist_reference=0.0,
                 mask_liquid=False, mist=True):
        """style 'mist': droplets and mist as described above. style 'water': every parcel is one
        sphere holding the parcel's liquid volume (diameter d w^(1/3)) with water_material (the
        liquid's own material), and no mist volume. mist_reference (kg/m^3, 0: off) and
        mask_liquid: the rendering-only factors above. mist=False: no mist volume (quick drafts;
        the droplets beyond max_spheres per parcel are then not drawn)."""
        self.water = WaterFile(water_path)
        self.spacing = spacing
        self.reference = mist_reference
        self.mask_liquid = mask_liquid
        self.scene = scene
        self.cache_dir = cache_dir
        self.style = style if style == 'water' or mist else 'droplets'
        self.spread = spread * spacing     # extent of the cloud a parcel stands for
        self.voxel = voxel or spacing / 4  # mist grid
        self.sphere_diameter = sphere_diameter
        self.max_spheres = max_spheres
        self.q_ext = extinction_efficiency
        self.droplets = add_object('Droplets', bpy.data.meshes.new('Droplets'))
        point_cloud_modifier(self.droplets, water_material if style == 'water' else droplet_material())
        self.droplets.visible_shadow = False  # like the water surface (no caustics)
        if self.style == 'mist':
            os.makedirs(cache_dir, exist_ok=True)
            self.mist_data = bpy.data.volumes.new('Mist')
            self.mist = add_object('Mist', self.mist_data)
            self.mist_data.materials.append(mist_material(anisotropy, density_scale, mist_color))
        self.shown = None

    # ---- droplets drawn as spheres
    def sphere_points(self, p):
        big = (p['kind'] == KIND_DROPLETS) & (p['diameter'] >= self.sphere_diameter)
        counts = np.minimum(np.ceil(p['droplets'][big]).astype(int), self.max_spheres)
        if counts.sum() == 0:
            return np.zeros((0, 3), 'f4'), np.zeros(0, 'f4'), big, counts
        centres = np.repeat(p['xyz'][big], counts, axis=0)
        radii = np.repeat(.5 * p['diameter'][big], counts)
        rng = np.random.default_rng(12345)  # same jitter every frame for the same parcel order
        offset = rng.normal(size=centres.shape)
        offset *= self.spread * rng.random((len(centres), 1)) ** (1 / 3) / np.linalg.norm(offset, axis=1, keepdims=True)
        points = centres + offset
        single = np.repeat(p['droplets'][big] < 1.5, counts)  # a parcel of one drop: at its centre
        points[single] = centres[single]
        return points.astype('f4'), radii.astype('f4'), big, counts

    def set_droplets(self, points, radii):
        data = bpy.data.meshes.new('Droplets')
        data.vertices.add(len(points))
        data.vertices.foreach_set('co', points.ravel())
        attribute = data.attributes.new('radius', 'FLOAT', 'POINT')
        attribute.data.foreach_set('value', radii)
        old = self.droplets.data
        self.droplets.data = data
        if old.users == 0:
            bpy.data.meshes.remove(old)

    def mist_path(self, index):
        """The cached mist grid of frame index (0-based)."""
        return os.path.join(self.cache_dir, 'mist_s%.3g_d%.3g%s%s_%04d.vdb' % (
            self.spread, self.sphere_diameter, '_r%.3g' % self.reference if self.reference > 0 else '',
            '_m' if self.mask_liquid else '', index + 1))

    # ---- mist volume from the droplets that are not drawn as spheres
    def mist_grid(self, p, big, counts, path, liquid=None):
        import openvdb
        d = p['diameter'].astype('f8')
        cross = self.q_ext * np.pi / 4 * d ** 2  # m^2 per droplet
        number = p['droplets'].astype('f8').copy()
        number[np.flatnonzero(big)] -= counts  # those are drawn as spheres
        number = np.clip(number, 0, None)
        weight = number * cross  # extinction cross-section of the parcel, m^2
        mass = number * 1000 * np.pi / 6 * d ** 3  # kg of drops in the volume (for rho_s)
        keep = weight > 0
        grid = openvdb.FloatGrid()
        grid.name = 'density'
        totals = np.zeros(3)  # integral of sigma: physical, with rho_s / (rho_s + rho*), and masked
        if keep.any():
            # Sparse: spray spreads over metres, a dense box around it all does not fit in memory.
            # The grid is filled in tiles of 32^3 voxels, only those near parcels; each tile is
            # splatted and blurred with a margin that covers the blur's reach, so the tiles agree.
            v = self.voxel
            voxel = p['xyz'][keep].astype('f8') / v
            weight, mass = weight[keep], mass[keep]
            # Gaussian of standard deviation spread/2 as three box filters of half-width r per axis
            # (variance r(r+1) voxels^2), mass preserving; reach 3r voxels (+1 for the splat)
            r = max(1, int(round(np.sqrt(.25 + (self.spread / 2 / v) ** 2) - .5)))
            size, margin = 32, 3 * r + 2
            mask = self.mask_liquid and liquid is not None and len(liquid) > 0
            if mask:  # liquid volume fraction, blurred over half a spacing; bucketed by tile
                rl = max(1, int(round(np.sqrt(.25 + (self.spacing / 2 / v) ** 2) - .5)))
                lvox = liquid.astype('f8') / v
                ltile = np.floor(lvox / size).astype(np.int64)
                lkey = ((ltile[:, 0] + (1 << 20)) << 42) | ((ltile[:, 1] + (1 << 20)) << 21) | (ltile[:, 2] + (1 << 20))
                order = np.argsort(lkey, kind='stable')
                lkeys, lstart = np.unique(lkey[order], return_index=True)
                lend = np.append(lstart[1:], len(order))
            tiles = set()
            for corner in np.array(np.meshgrid((-margin, margin), (-margin, margin), (-margin, margin))).T.reshape(-1, 3):
                tiles.update(map(tuple, np.floor((voxel + corner) / size).astype(int)))
            for tile in tiles:
                origin = np.array(tile) * size - margin
                near = np.all((voxel >= origin - 1) & (voxel < origin + size + 2 * margin), axis=1)
                if not near.any():
                    continue
                n = size + 2 * margin
                density = self.blurred_splat(voxel[near] - origin, weight[near], n, r) / v ** 3
                inner = density[margin:-margin, margin:-margin, margin:-margin]
                totals[0] += inner.sum() * v ** 3
                if self.reference > 0:  # smooth, no threshold: rho_s / (rho_s + rho*)
                    rho = self.blurred_splat(voxel[near] - origin, mass[near], n, r)[margin:-margin, margin:-margin, margin:-margin] / v ** 3
                    inner = inner * (rho / (rho + self.reference))
                totals[1] += inner.sum() * v ** 3
                if mask:
                    pick = []
                    for dt in np.array(np.meshgrid((-1, 0, 1), (-1, 0, 1), (-1, 0, 1))).T.reshape(-1, 3):
                        t = np.array(tile) + dt
                        q = ((t[0] + (1 << 20)) << 42) | ((t[1] + (1 << 20)) << 21) | (t[2] + (1 << 20))
                        i = np.searchsorted(lkeys, q)
                        if i < len(lkeys) and lkeys[i] == q:
                            pick.append(order[lstart[i]:lend[i]])
                    if pick:
                        lv = lvox[np.concatenate(pick)]
                        lv = lv[np.all((lv >= origin - 1) & (lv < origin + n + 1), axis=1)]
                        if len(lv):
                            volume = self.spacing ** 3  # rest volume of a liquid particle
                            fraction = self.blurred_splat(lv - origin, np.full(len(lv), volume), n, rl)[margin:-margin, margin:-margin, margin:-margin] / v ** 3
                            inner = inner * np.clip(1 - fraction, 0, 1)
                totals[2] += inner.sum() * v ** 3
                if inner.max() > 0:
                    grid.copyFromArray(inner.astype('f4'), ijk=tuple(int(c) for c in origin + margin))
            grid.transform = openvdb.createLinearTransform(voxelSize=v)
        openvdb.write(path + '.part', grids=[grid])  # complete before it gets its name: a stopped or a
        os.replace(path + '.part', path)             # second process never leaves or reads half a grid
        print('FFT spray: mist cross-section %.4g m^2, with rho_s / (rho_s + %.3g) %.4g, masked %.4g'
              % (totals[0], self.reference, totals[1], totals[2]))

    @staticmethod
    def blurred_splat(f, weight, n, r):
        """Trilinear splat of weights at voxel coordinates f into an n^3 block, then the blur
        (zero outside the block). Points whose splat falls outside the block are clipped."""
        density = np.zeros((n + 1,) * 3, 'f8')  # +1: the upper corner of points at the edge
        i0 = np.floor(f).astype(int)
        t = f - i0
        for dx in (0, 1):
            for dy in (0, 1):
                for dz in (0, 1):
                    w = (t[:, 0] if dx else 1 - t[:, 0]) * (t[:, 1] if dy else 1 - t[:, 1]) * (t[:, 2] if dz else 1 - t[:, 2])
                    idx = (i0[:, 0] + dx, i0[:, 1] + dy, i0[:, 2] + dz)
                    ok = np.all((np.stack(idx, 1) >= 0) & (np.stack(idx, 1) <= n), axis=1)
                    np.add.at(density, tuple(a[ok] for a in idx), (w * weight)[ok])
        density = density[:n, :n, :n]
        for axis in range(3):
            for _ in range(3):
                total = np.cumsum(np.pad(density, [(r + 1, r) if a == axis else (0, 0) for a in range(3)]), axis)
                density = (np.take(total, range(2 * r + 1, total.shape[axis]), axis)
                           - np.take(total, range(0, total.shape[axis] - 2 * r - 1), axis)) / (2 * r + 1)
        return density

    def show(self, index):
        index = min(max(index, 0), len(self.water) - 1)
        if self.shown == index:
            return
        p = self.water.parcels(index)
        if self.style == 'water':
            radii = .5 * p['diameter'] * np.cbrt(p['droplets'])
            self.set_droplets(np.ascontiguousarray(p['xyz'], 'f4'), radii.astype('f4'))
            self.shown = index
            print('FFT spray: frame %d, %d parcels as water' % (index + 1, len(radii)))
            return
        points, radii, big, counts = self.sphere_points(p)
        self.set_droplets(points, radii)
        if self.style == 'droplets':
            self.shown = index
            print('FFT spray: frame %d, %d parcels, %d drop spheres, no mist' % (index + 1, len(p['diameter']), len(points)))
            return
        # the grid depends on the spread and the sphere cut, so they are in the cache name
        path = self.mist_path(index)
        if not os.path.exists(path):
            begin = time.time()
            self.mist_grid(p, big, counts, path, self.water.liquid(index) if self.mask_liquid else None)
            print('FFT spray: mist of frame %d built in %.1f s (%.1f MB)' % (index + 1, time.time() - begin,
                                                                          os.path.getsize(path) / 1e6), flush=True)
        self.mist_data.grids.unload()  # free the previous frame's grid (else memory grows per frame)
        self.mist_data.filepath = path
        self.mist_data.grids.load()
        self.shown = index
        print('FFT spray: frame %d, %d parcels, %d drop spheres' % (index + 1, len(p['diameter']), len(points)))

    def handler(self, scene_, *_):
        self.show(scene_.frame_current - 1)
