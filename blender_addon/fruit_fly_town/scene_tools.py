"""Scene authoring helpers; no physics integration here."""
import math
import bpy
from mathutils import Vector

def material(name,color,friction=.5):
    m=bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.diffuse_color=(*color,1); m.use_nodes=True
    m.node_tree.nodes.get('Principled BSDF').inputs['Base Color'].default_value=(*color,1)
    m.fft.friction=friction
    return m

def body(name,kind,shape,location,size,mat,mass=1,fixed=False):
    if shape=='sphere':
        bpy.ops.mesh.primitive_uv_sphere_add(segments=24,ring_count=12,radius=size[0]/2,location=location)
    else:
        bpy.ops.mesh.primitive_cube_add(size=1,location=location)
    obj=bpy.context.object; obj.name=name
    if shape=='box': obj.scale=size
    obj.data.materials.append(mat)
    obj.fft.enabled=True; obj.fft.kind=kind; obj.fft.shape=shape; obj.fft.mass=mass; obj.fft.fixed=fixed
    return obj

def create_lab(scene):
    # A separate collection; never clear the user's existing scene.
    collection=bpy.data.collections.new('FFT Contact Laboratory')
    scene.collection.children.link(collection)
    old_layer=bpy.context.view_layer.active_layer_collection
    bpy.context.view_layer.active_layer_collection=bpy.context.view_layer.layer_collection.children[collection.name]
    wood=material('FFT Wood',(.36,.15,.045),.6)
    fruit=material('FFT Fruit',(.8,.08,.025),.3); fruit.fft.restitution=.45
    fly=material('FFT Fly',(.08,.12,.18),.2)
    body('FFT Plank','rigid','box',(2,0,1),(1.8,.3,.15),wood)
    body('FFT Fruit','fruit','sphere',(0,0,2),(.6,.6,.6),fruit,.5)
    body('FFT Fly','fly','sphere',(-1,0,1.5),(.16,.16,.16),fly,.03)
    bpy.ops.mesh.primitive_plane_add(size=200,location=(0,0,scene.fft.ground_z-.01))
    ground=bpy.context.object; ground.name='FFT Ground (visual; physics uses ground Z)'
    ground.data.materials.append(material('FFT Ground',(.12,.16,.1)))
    bpy.ops.object.light_add(type='AREA',location=(2,-3,7))
    bpy.context.object.data.energy=1100; bpy.context.object.data.shape='DISK'; bpy.context.object.data.size=5
    bpy.ops.object.camera_add(location=(6,-8,5))
    camera=bpy.context.object; camera.name='FFT Camera'
    camera.rotation_euler=(Vector((.5,0,1))-camera.location).to_track_quat('-Z','Y').to_euler()
    scene.camera=camera
    scene.world=scene.world or bpy.data.worlds.new('FFT World'); scene.world.use_nodes=True
    scene.world.node_tree.nodes['Background'].inputs['Color'].default_value=(.18,.22,.3,1)
    scene.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.4
    scene.render.fps=30; scene.frame_start=1; scene.frame_end=90
    scene.render.resolution_x=1280; scene.render.resolution_y=720; scene.render.resolution_percentage=100
    bpy.context.view_layer.active_layer_collection=old_layer

def create_town_blockout(scene):
    wood=material('FFT Wood',(.36,.15,.045),.6)
    # 30 oriented box colliders. Visual blockout only until box-box manifolds are implemented.
    for building in range(2):
        for level in range(5):
            for k in range(3):
                obj=body(f'Town {building} plank {level}-{k}','rigid','box',
                    (building*3+k*.35,2,level*.18+.1),(1.8,.22,.16),wood)
                if level%2: obj.rotation_euler.z=math.pi/2
