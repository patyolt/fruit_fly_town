"""Validate real GUI operators through Blender's own API, then leave the scene open."""
import json,traceback,time
from pathlib import Path
import bpy,gpu
root=Path(__file__).resolve().parents[1]
state={'started':False,'time':time.monotonic()}
def check():
    try:
        scene=bpy.context.scene
        if not state['started']:
            assert not bpy.app.background
            renderer=gpu.platform.renderer_get()
            assert renderer
            result=bpy.ops.fft.run()
            assert 'RUNNING_MODAL' in result,result
            state['started']=True
            state['renderer']=renderer
            return .5
        if scene.fft.is_running:
            assert time.monotonic()-state['time']<60,'Simulation operator timed out'
            return .5
        assert scene.fft.task_status=='Completed',scene.fft.task_status
        result=bpy.ops.fft.debug()
        assert 'FINISHED' in result,result
        report={'gui_operator':'passed','viewport_renderer':state['renderer'],'debug_operator':'launched','status':scene.fft.task_status}
        (root/'runs/blender/gui-validation.json').write_text(json.dumps(report,indent=2))
        print('FFT_GUI_OPERATORS_OK',report,flush=True)
    except Exception as error:
        (root/'runs/blender/gui-validation.json').write_text(json.dumps({'error':str(error)}))
        traceback.print_exc()
    return None
bpy.app.timers.register(check,first_interval=3)
