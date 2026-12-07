"""The water look shared by blender_fluid.py (fluid runs) and blender_import.py (the showcase):
clear water and the physical sky, so both render water, spray and mist the same way."""
import math

import bpy
from mathutils import Vector


def clear_water_material():
    """Clear water: refracting surface plus a little blue absorption in the volume, so thin
    water (jets, sheets, shallows) stays clear and only depth tints it."""
    return make_clear(bpy.data.materials.get('FFT water') or bpy.data.materials.new('FFT water'))


def make_clear(m):
    """Give the existing material m the clear-water settings (used where a material is already
    wired into geometry nodes, e.g. the showcase's 'River water')."""
    m.use_nodes = True
    nodes, links = m.node_tree.nodes, m.node_tree.links
    bsdf = nodes['Principled BSDF']
    bsdf.inputs['Base Color'].default_value = (.92, .97, 1, 1)
    bsdf.inputs['Roughness'].default_value = .02
    bsdf.inputs['IOR'].default_value = 1.33
    for name in ('Transmission Weight', 'Transmission'):  # Blender 4+ / older
        if name in bsdf.inputs:
            bsdf.inputs[name].default_value = 1
            break
    if not any(n.type == 'VOLUME_ABSORPTION' for n in nodes):
        absorption = nodes.new('ShaderNodeVolumeAbsorption')
        absorption.inputs['Color'].default_value = (.55, .82, .92, 1)
        absorption.inputs['Density'].default_value = 1.5
        links.new(absorption.outputs['Volume'], nodes['Material Output'].inputs['Volume'])
    if hasattr(m, 'use_raytrace_refraction'):  # EEVEE fallback
        m.use_raytrace_refraction = True
    return m


def physical_sky(scene, sun, sun_energy=6.0, strength=.3):
    """A new world: physical sky with the sun at the sun lamp's direction (the lamp lights
    the scene, the sky has no disc), at `strength`."""
    sun.data.energy = sun_energy
    scene.world = bpy.data.worlds.new('FFT sky')
    scene.world.use_nodes = True
    background = scene.world.node_tree.nodes['Background']
    sky = scene.world.node_tree.nodes.new('ShaderNodeTexSky')
    for kind in ('MULTIPLE_SCATTERING', 'NISHITA', 'HOSEK_WILKIE'):
        try:
            sky.sky_type = kind
            break
        except TypeError:
            pass
    direction = sun.rotation_euler.to_matrix() @ Vector((0, 0, 1))  # towards the sun
    if hasattr(sky, 'sun_direction'):
        sky.sun_direction = direction
    if hasattr(sky, 'sun_elevation'):
        sky.sun_elevation = math.asin(max(direction.z, 0.05))
        sky.sun_rotation = math.atan2(direction.x, direction.y)
    if hasattr(sky, 'sun_disc'):
        sky.sun_disc = False
    scene.world.node_tree.links.new(sky.outputs['Color'], background.inputs['Color'])
    background.inputs['Strength'].default_value = strength
