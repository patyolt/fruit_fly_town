#!/usr/bin/env bash
# One-time setup on Ubuntu / WSL: packages, CUDA compiler, Blender, then build.
set -euo pipefail
cd "$(dirname "$0")/.."

sudo apt-get update
sudo apt-get install -y \
  build-essential cmake ninja-build ccache gdb ffmpeg \
  libeigen3-dev nlohmann-json3-dev \
  libglfw3-dev libgl1-mesa-dev libglu1-mesa-dev \
  libx11-dev libxcursor-dev libxi-dev libxinerama-dev libxrandr-dev \
  libwayland-dev libxkbcommon-dev wayland-protocols libdecor-0-dev \
  libsm6 libxrender1 libxxf86vm1 libegl1 libopengl0 libdbus-1-3 libxfixes3 libxext6 \
  xz-utils curl ca-certificates python3-venv

# CUDA compiler, runtime and Thrust for the GPU fluid solver (Ubuntu multiverse, ~150 MB).
# The GPU itself comes from the Windows NVIDIA driver (WSL) or the Linux driver. Without
# an NVIDIA GPU the code still builds with CUDA and the fluid simply runs on the CPU.
sudo apt-get install -y cuda-nvcc-13-1 cuda-cudart-dev-13-1 cuda-cccl-13-1

bash scripts/install_blender.sh
bash scripts/build.sh dev --no-tests  # the programs only; `bash scripts/build.sh` also runs the tests
