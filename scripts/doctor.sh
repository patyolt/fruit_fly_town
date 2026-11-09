#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
printf 'Project: %s\n' "$root"
cmake --version | head -n1
g++ --version | head -n1
"$HOME/.local/bin/blender" --version | head -n1
nvidia-smi --query-gpu=name,driver_version --format=csv,noheader
test -x "$root/build/dev/fft_sim"
test -x "$root/build/dev/fft_debug"
test -L "$HOME/.config/blender/5.2/scripts/addons/fruit_fly_town"
cat "$root/runs/blender/validation.json"
