#!/usr/bin/env bash
# One-time setup on Ubuntu 24.04 (native Linux with an NVIDIA driver, or WSL).
# Differences from bootstrap_wsl.sh (Ubuntu 26.04):
#   - Ubuntu 24.04 ships GLFW 3.3, the project needs 3.4: built from source into ~/.local.
#   - The CUDA compiler is not in Ubuntu 24.04's repositories: it comes from NVIDIA's apt
#     repository. CUDA_VERSION must not be newer than what `nvidia-smi` reports
#     ("CUDA Version: 13.0" with driver 580), so the default is 13-0.
set -euo pipefail
cd "$(dirname "$0")/.."
CUDA_VERSION="${CUDA_VERSION:-13-0}"
GLFW_VERSION=3.4

sudo apt-get update
sudo apt-get install -y \
  build-essential cmake ninja-build ccache gdb curl ca-certificates unzip ffmpeg \
  libeigen3-dev nlohmann-json3-dev \
  libgl1-mesa-dev libglu1-mesa-dev \
  libx11-dev libxcursor-dev libxi-dev libxinerama-dev libxrandr-dev \
  libwayland-dev libxkbcommon-dev wayland-protocols libdecor-0-dev \
  libsm6 libxrender1 libxxf86vm1 libegl1 libopengl0 libdbus-1-3 libxfixes3 libxext6 \
  xz-utils python3-venv

# CUDA compiler, runtime and Thrust from NVIDIA's repository (~200 MB, /usr/local/cuda).
# Skip with SKIP_CUDA=1; without it the fluid and TLED solvers run on the CPU only.
if [[ "${SKIP_CUDA:-0}" != 1 ]]; then
  if ! dpkg -s cuda-keyring >/dev/null 2>&1; then
    tmp="$(mktemp -d)"
    curl -fL https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb \
      -o "$tmp/cuda-keyring.deb"
    sudo dpkg -i "$tmp/cuda-keyring.deb"
    rm -rf "$tmp"
    sudo apt-get update
  fi
  sudo apt-get install -y "cuda-nvcc-$CUDA_VERSION" "cuda-cudart-dev-$CUDA_VERSION" "cuda-cccl-$CUDA_VERSION"
fi

# GLFW 3.4 into ~/.local (no sudo; CMake finds it there because ~/.local/bin is on PATH).
if [[ ! -f "$HOME/.local/lib/cmake/glfw3/glfw3ConfigVersion.cmake" ]] ||
   ! grep -q "\"$GLFW_VERSION" "$HOME/.local/lib/cmake/glfw3/glfw3ConfigVersion.cmake"; then
  tmp="$(mktemp -d)"
  curl -fL "https://github.com/glfw/glfw/releases/download/$GLFW_VERSION/glfw-$GLFW_VERSION.zip" -o "$tmp/glfw.zip"
  unzip -q "$tmp/glfw.zip" -d "$tmp"
  cmake -S "$tmp/glfw-$GLFW_VERSION" -B "$tmp/build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$HOME/.local" -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DGLFW_BUILD_EXAMPLES=OFF -DGLFW_BUILD_TESTS=OFF -DGLFW_BUILD_DOCS=OFF
  cmake --build "$tmp/build"
  cmake --install "$tmp/build"
  rm -rf "$tmp"
fi

bash scripts/install_blender.sh
bash scripts/build.sh dev --no-tests  # the programs only; `bash scripts/build.sh` also runs the tests
