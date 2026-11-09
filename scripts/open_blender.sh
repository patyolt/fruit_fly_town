#!/usr/bin/env bash
set -euo pipefail
script="$(readlink -f "${BASH_SOURCE[0]}")"
root="$(cd "$(dirname "$script")/.." && pwd)"
blender="${BLENDER_BIN:-$HOME/.local/bin/blender}"
if [[ ! -x "$blender" ]]; then blender="$(command -v blender)"; fi
if [[ ! -f "$root/scenes/contact_lab.blend" ]]; then
  "$blender" --background --factory-startup --python-exit-code 1 --python "$root/scripts/setup_blender.py"
fi
if [[ -n "${WSL_DISTRO_NAME:-}" ]]; then
  export GALLIUM_DRIVER=d3d12
  export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
  export WAYLAND_DISPLAY=""
fi
exec "$blender" --gpu-backend opengl "$root/scenes/contact_lab.blend" "$@"
