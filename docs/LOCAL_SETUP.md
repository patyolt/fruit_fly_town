# Verified setup on this computer — 9 November 2026

Location: `~/fruit-fly-town`, Ubuntu 26.04 WSL.
Blender 5.2.3 LTS, GCC 15.2, CMake 4.2.3, Ninja and ccache.
GPU: RTX 2060 SUPER, Windows NVIDIA driver 610.88.

Verified: six CTest suites natively, with ASan/UBSan, and in Docker; four C ABI
simulation modes; 90-frame Blender export/C++/import pose round trip; actual Cycles
GPU renders natively and in Docker; Blender GUI simulation/import operator and
Polyscope launch. Runtime evidence is under `runs/blender/` and is intentionally
not committed (it is regenerated locally).

Cycles uses CUDA on this WSL driver. OptiX initialization reports error 7804, so the
project selects CUDA explicitly. CPU rendering is not substituted silently.
The viewport uses Mesa D3D12 on the NVIDIA adapter. The launcher forces X11 via
`WAYLAND_DISPLAY=""` and OpenGL because the Wayland path crashes on this setup.
This only changes the project launch environment, not system-wide graphics settings.

Start from WSL with `~/.local/bin/fruit-fly-town` or the Fruit Fly Town desktop entry.
Blender: N sidebar > Fruit Fly Town. VS Code: open this folder in WSL, then F5 for the
Polyscope lab. The portable Docker dev container is headless; its optional render
profile uses the NVIDIA container runtime and has also rendered successfully here.
