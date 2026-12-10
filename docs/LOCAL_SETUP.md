# Verified setup on this computer (9 November 2026)

Location: `~/fruit-fly-town`, Ubuntu 26.04 WSL.
Blender 5.2.3 LTS, GCC 15.2, CMake 4.2.3, Ninja and ccache.
GPU: RTX 2060 SUPER, Windows NVIDIA driver 610.88.

Start with `build/dev/fft_app`, `~/.local/bin/fruit-fly-town` or the desktop entry.
Blender is not needed unless you pick it as the renderer.

`fft_app` and the Blender it launches use Mesa D3D12 on the NVIDIA adapter and X11
(Wayland crashes on this setup). This is set only for these processes.
Cycles uses CUDA (blender_import.py puts it first under WSL): OptiX initialization fails with
error 7804 on this WSL driver.
If no GPU is found the Blender script falls back to EEVEE.
