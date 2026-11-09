#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
sudo apt-get update
sudo apt-get install -y build-essential cmake ninja-build ccache gdb libeigen3-dev nlohmann-json3-dev   libglfw3-dev libgl1-mesa-dev libglu1-mesa-dev libx11-dev libxcursor-dev libxi-dev   libxinerama-dev libxrandr-dev libwayland-dev libxkbcommon-dev wayland-protocols   libdecor-0-dev libsm6 libxrender1 libxxf86vm1 libegl1 libopengl0 libdbus-1-3   libxfixes3 libxext6 xz-utils curl ca-certificates python3-venv
bash scripts/install_blender.sh
bash scripts/build.sh
python3 scripts/install_addon.py
"$HOME/.local/bin/blender" --background --factory-startup --python-exit-code 1 --python scripts/setup_blender.py
