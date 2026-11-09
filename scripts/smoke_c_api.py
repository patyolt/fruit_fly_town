import ctypes,json
from pathlib import Path
root=Path(__file__).resolve().parents[1]
lib=ctypes.CDLL(str(root/'build/dev/libfruit_fly_town.so'))
lib.fft_run_module.argtypes=[ctypes.c_char_p,ctypes.c_char_p,ctypes.c_char_p,ctypes.c_void_p,ctypes.c_size_t]
lib.fft_run_module.restype=ctypes.c_int
for module in ('rigid','fly','fruit','all'):
    out=root/'runs'/f'c-api-{module}.json'; error=ctypes.create_string_buffer(1024)
    result=lib.fft_run_module(module.encode(),str(root/'scenes/contact_lab.json').encode(),str(out).encode(),error,len(error))
    assert result==0,error.value
    assert len(json.loads(out.read_text())['frames'])==90
error=ctypes.create_string_buffer(128)
assert lib.fft_run_module(b'fluid',str(root/'scenes/contact_lab.json').encode(),b'/tmp/no-fake-fluid.json',error,len(error))!=0
assert b'not implemented' in error.value
print('C ABI: four modules passed, unfinished fluid rejected correctly')
