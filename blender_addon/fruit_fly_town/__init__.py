bl_info={"name":"Fruit Fly Town — C++ Simulation","author":"Fruit Fly Town / Group R","version":(0,1,0),"blender":(4,2,0),"location":"3D View > Sidebar > Fruit Fly Town","category":"Physics"}
import subprocess
from pathlib import Path
import bpy
from bpy.props import BoolProperty,FloatProperty,FloatVectorProperty,IntProperty,StringProperty,EnumProperty,PointerProperty
from . import bridge,scene_tools

DEFAULT_ROOT=str(Path(__file__).resolve().parents[2])
class FFTSceneProperties(bpy.types.PropertyGroup):
    project_root:StringProperty(name='Project directory',subtype='DIR_PATH',options={'PATH_SUPPORTS_BLEND_RELATIVE'},default=DEFAULT_ROOT)
    timestep:FloatProperty(name='Physics timestep',default=1/120,min=.000001,max=.1,precision=5)
    gravity:FloatVectorProperty(name='Gravity (m/s²)',size=3,default=(0,0,-9.81))
    ground_z:FloatProperty(name='Ground height',default=0)
    solver_iterations:IntProperty(name='Contact iterations',default=8,min=1,max=100)
    enable_fly:BoolProperty(name='Fly steering',default=True)
    enable_biting:BoolProperty(name='Fruit biting',default=True)
    fly_force:FloatProperty(name='Maximum fly thrust (N)',default=2,min=0)
    bite_rate:FloatProperty(name='Bite radius rate (m/s)',default=.06,min=0)
    bite_distance:FloatProperty(name='Bite reach (m)',default=.15,min=0)
    gpu_backend:StringProperty(name='GPU backend',default='Not configured')
    last_cache:StringProperty(subtype='FILE_PATH')
    task_status:StringProperty(default='Ready')
    is_running:BoolProperty(default=False,options={'SKIP_SAVE'})
class FFTObjectProperties(bpy.types.PropertyGroup):
    enabled:BoolProperty(name='Include in C++ simulation',default=False)
    body_id:StringProperty(name='Stable ID')
    kind:EnumProperty(name='Role',items=[('rigid','Rigid body','Plank or obstacle'),('fruit','Fruit','Shrinks when bitten'),('fly','Fly','Bounded-thrust steering')],default='rigid')
    shape:EnumProperty(name='Collider',items=[('box','Box','Oriented box'),('sphere','Sphere','Uniform sphere')],default='box')
    fixed:BoolProperty(name='Static body',default=False)
    mass:FloatProperty(name='Mass (kg)',default=1,min=.000001)
    friction:FloatProperty(name='Friction',default=.5,min=0)
    restitution:FloatProperty(name='Restitution',default=.2,min=0,max=1)
    velocity:FloatVectorProperty(name='Initial velocity (m/s)',size=3)
    angular_velocity:FloatVectorProperty(name='Initial angular velocity (rad/s)',size=3)
    export_radius:FloatProperty(default=1,options={'HIDDEN'})
    export_scale:FloatVectorProperty(size=3,default=(1,1,1),options={'HIDDEN'})
class FFTMaterialProperties(bpy.types.PropertyGroup):
    kind:EnumProperty(name='Physical model',items=[('RIGID','Rigid','Baseline'),('FLUID','Fluid / PBF','Extension scaffold; not implemented'),('DEFORMABLE','Deformable','Extension scaffold; not implemented')])
    density:FloatProperty(name='Density (kg/m³)',default=700,min=.000001)
    friction:FloatProperty(name='Friction',default=.5,min=0)
    restitution:FloatProperty(name='Restitution',default=.2,min=0,max=1)
    viscosity:FloatProperty(name='Viscosity',default=.01,min=0)
    smoothing_radius:FloatProperty(name='Kernel radius',default=.1,min=.000001)
    stiffness:FloatProperty(name='Stiffness',default=1000,min=.000001)
    damping:FloatProperty(name='Damping',default=.1,min=0)

class FFT_OT_lab(bpy.types.Operator):
    bl_idname='fft.create_lab'; bl_label='Create contact laboratory'; bl_options={'REGISTER','UNDO'}
    def execute(self,context):
        scene_tools.create_lab(context.scene); return {'FINISHED'}
class FFT_OT_town(bpy.types.Operator):
    bl_idname='fft.create_town'; bl_label='Add 30-plank town blockout'; bl_options={'REGISTER','UNDO'}
    def execute(self,context):
        scene_tools.create_town_blockout(context.scene)
        self.report({'WARNING'},'Blockout only: box-box and sphere-box contacts are not implemented yet')
        return {'FINISHED'}
class FFT_OT_export(bpy.types.Operator):
    bl_idname='fft.export_scene'; bl_label='Export C++ scene'
    def execute(self,context):
        try:
            path,_=bridge.export_scene(context.scene); self.report({'INFO'},str(path)); return {'FINISHED'}
        except Exception as e:
            self.report({'ERROR'},str(e)); return {'CANCELLED'}
class FFT_OT_import(bpy.types.Operator):
    bl_idname='fft.import_cache'; bl_label='Load simulated animation'
    def execute(self,context):
        try:
            frames=bridge.import_cache(context.scene); self.report({'INFO'},f'Loaded {frames} frames'); return {'FINISHED'}
        except Exception as e:
            self.report({'ERROR'},str(e)); return {'CANCELLED'}

class BackgroundJob:
    def begin(self,context,command,root,on_success=None):
        scene=context.scene
        if scene.fft.is_running:
            self.report({'ERROR'},'Another Fruit Fly Town job is running'); return {'CANCELLED'}
        logpath=root/'runs'/'blender'/'task.log'; logpath.parent.mkdir(parents=True,exist_ok=True)
        self.log=logpath.open('w'); self.process=subprocess.Popen(command,cwd=root,stdout=self.log,stderr=subprocess.STDOUT)
        self.done=on_success; self.scene=scene; self.logpath=logpath
        scene.fft.is_running=True; scene.fft.task_status=f'Running; log: {logpath}'
        self.timer=context.window_manager.event_timer_add(.25,window=context.window)
        context.window_manager.modal_handler_add(self); return {'RUNNING_MODAL'}
    def modal(self,context,event):
        if event.type=='ESC':
            self.process.terminate(); self.process.wait(timeout=5)
        if event.type not in {'ESC','TIMER'}: return {'PASS_THROUGH'}
        code=self.process.poll()
        if code is None: return {'PASS_THROUGH'}
        context.window_manager.event_timer_remove(self.timer); self.log.close(); self.scene.fft.is_running=False
        if code:
            self.scene.fft.task_status=f'Failed ({code}); see {self.logpath}'
            self.report({'ERROR'},self.scene.fft.task_status); return {'CANCELLED'}
        try:
            if self.done: self.done()
            self.scene.fft.task_status='Completed'; self.report({'INFO'},'Fruit Fly Town job completed')
            return {'FINISHED'}
        except Exception as e:
            self.scene.fft.task_status=str(e); self.report({'ERROR'},str(e)); return {'CANCELLED'}
class FFT_OT_build(BackgroundJob,bpy.types.Operator):
    bl_idname='fft.build'; bl_label='Build C++ engines'
    def execute(self,context):
        try:
            root=bridge.project_root(context.scene)
            return self.begin(context,['bash',str(root/'scripts'/'build.sh')],root)
        except Exception as e:
            self.report({'ERROR'},str(e)); return {'CANCELLED'}
class FFT_OT_run(BackgroundJob,bpy.types.Operator):
    bl_idname='fft.run'; bl_label='Simulate in C++ and load result'
    def execute(self,context):
        try:
            root=bridge.project_root(context.scene); scene_path,cache=bridge.export_scene(context.scene)
            executable=root/'build'/'dev'/'fft_sim'
            if not executable.is_file(): raise RuntimeError('Build C++ engines first')
            return self.begin(context,[str(executable),str(scene_path),str(cache),'all'],root,
                lambda:bridge.import_cache(self.scene,cache))
        except Exception as e:
            self.report({'ERROR'},str(e)); return {'CANCELLED'}
class FFT_OT_debug(bpy.types.Operator):
    bl_idname='fft.debug'; bl_label='Open Polyscope debug viewer'
    def execute(self,context):
        try:
            root=bridge.project_root(context.scene); scene_path,_=bridge.export_scene(context.scene)
            executable=root/'build'/'dev'/'fft_debug'
            if not executable.is_file(): raise RuntimeError('Build the dev preset first')
            subprocess.Popen([str(executable),str(scene_path)],cwd=root)
            return {'FINISHED'}
        except Exception as e:
            self.report({'ERROR'},str(e)); return {'CANCELLED'}
class FFT_OT_gpu(bpy.types.Operator):
    bl_idname='fft.gpu'; bl_label='Configure RTX / Cycles'
    def execute(self,context):
        try:
            backend=bridge.configure_gpu(context.scene)
            bpy.ops.wm.save_userpref()
            self.report({'INFO'},f'Cycles GPU: {backend}'); return {'FINISHED'}
        except Exception as e:
            self.report({'ERROR'},str(e)); return {'CANCELLED'}

class FFT_PT_main(bpy.types.Panel):
    bl_label='Fruit Fly Town'; bl_idname='FFT_PT_main'; bl_space_type='VIEW_3D'; bl_region_type='UI'; bl_category='Fruit Fly Town'
    def draw(self,context):
        layout=self.layout; p=context.scene.fft
        layout.prop(p,'project_root'); layout.label(text='Physics: C++ / Scene and render: Blender')
        layout.label(text='Baseline: ground + sphere contacts only',icon='INFO')
        layout.operator('fft.create_lab'); layout.operator('fft.create_town')
        layout.prop(p,'timestep'); layout.prop(p,'gravity'); layout.prop(p,'ground_z'); layout.prop(p,'solver_iterations')
        layout.prop(p,'enable_fly'); layout.prop(p,'fly_force'); layout.prop(p,'enable_biting'); layout.prop(p,'bite_rate'); layout.prop(p,'bite_distance')
        layout.label(text='Duration / FPS: use Blender timeline and Output')
        col=layout.column(); col.enabled=not p.is_running
        col.operator('fft.build'); col.operator('fft.export_scene'); col.operator('fft.run'); col.operator('fft.import_cache'); col.operator('fft.debug')
        layout.operator('fft.gpu'); layout.label(text=f'Cycles device: {p.gpu_backend}')
        layout.label(text=p.task_status)
class FFT_PT_object(bpy.types.Panel):
    bl_label='C++ Physics Body'; bl_idname='FFT_PT_object'; bl_space_type='PROPERTIES'; bl_region_type='WINDOW'; bl_context='physics'
    @classmethod
    def poll(cls,context): return context.object and context.object.type=='MESH'
    def draw(self,context):
        p=context.object.fft; self.layout.prop(p,'enabled')
        if p.enabled:
            for name in ('kind','shape','fixed','mass','friction','restitution','velocity','angular_velocity'):
                self.layout.prop(p,name)
            self.layout.label(text='Assigned material overrides friction/restitution')
class FFT_PT_material(bpy.types.Panel):
    bl_label='C++ Physical Material'; bl_idname='FFT_PT_material'; bl_space_type='PROPERTIES'; bl_region_type='WINDOW'; bl_context='material'
    @classmethod
    def poll(cls,context): return context.material is not None
    def draw(self,context):
        p=context.material.fft; self.layout.prop(p,'kind')
        for name in ('density','friction','restitution'): self.layout.prop(p,name)
        self.layout.label(text='Density is metadata; body mass is explicit')
        if p.kind=='FLUID':
            self.layout.label(text='PBF solver is not implemented yet',icon='ERROR')
            self.layout.prop(p,'viscosity'); self.layout.prop(p,'smoothing_radius')
        elif p.kind=='DEFORMABLE':
            self.layout.label(text='Deformation solver is not implemented yet',icon='ERROR')
            self.layout.prop(p,'stiffness'); self.layout.prop(p,'damping')

classes=(FFTSceneProperties,FFTObjectProperties,FFTMaterialProperties,FFT_OT_lab,FFT_OT_town,FFT_OT_export,FFT_OT_import,FFT_OT_build,FFT_OT_run,FFT_OT_debug,FFT_OT_gpu,FFT_PT_main,FFT_PT_object,FFT_PT_material)
def register():
    for cls in classes: bpy.utils.register_class(cls)
    bpy.types.Scene.fft=PointerProperty(type=FFTSceneProperties)
    bpy.types.Object.fft=PointerProperty(type=FFTObjectProperties)
    bpy.types.Material.fft=PointerProperty(type=FFTMaterialProperties)
def unregister():
    del bpy.types.Scene.fft; del bpy.types.Object.fft; del bpy.types.Material.fft
    for cls in reversed(classes): bpy.utils.unregister_class(cls)
