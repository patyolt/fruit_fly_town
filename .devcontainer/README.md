The portable dev container is headless by default: use it for solver work and tests.
The primary Blender + Polyscope GUI runs natively in WSL, using the same source tree.
This avoids hardcoded Windows/Ubuntu display socket mounts for teammates on other OSes.
For GPU rendering in Docker, use the optional compose render profile and a working
NVIDIA container runtime / Docker Desktop WSL GPU integration. Ordinary C++ tests need no GPU.
