#!/usr/bin/env bash
set -euo pipefail
version=5.2.3
archive="blender-$version-linux-x64.tar.xz"
mkdir -p "$HOME/opt" "$HOME/.local/bin"
cd "$HOME/opt"
if [[ ! -x "blender-$version-linux-x64/blender" ]]; then
  curl -fL --retry 2 "https://download.blender.org/release/Blender5.2/$archive" -o "$archive"
  echo "78486c018b4443efe5e75ab54c290ed8c15abafd249b862c2c9ce2530a918eec  $archive" | sha256sum -c -
  tar -xf "$archive"
fi
ln -sfn "$HOME/opt/blender-$version-linux-x64/blender" "$HOME/.local/bin/blender"
