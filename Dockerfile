# Native WSL setup is the primary GUI workflow. Docker provides matching team/CI tools.
FROM ubuntu:26.04 AS dev
ENV DEBIAN_FRONTEND=noninteractive CCACHE_DIR=/home/dev/.cache/ccache
RUN apt-get update && apt-get install -y --no-install-recommends build-essential cmake ninja-build ccache gdb libeigen3-dev nlohmann-json3-dev libglfw3-dev libgl1-mesa-dev libglu1-mesa-dev libx11-dev libxcursor-dev libxi-dev libxinerama-dev libxrandr-dev libwayland-dev libxkbcommon-dev wayland-protocols libdecor-0-dev libsm6 libxrender1 libxxf86vm1 libegl1 libopengl0 libdbus-1-3 libxfixes3 libxext6 xz-utils curl ca-certificates python3 python3-venv && rm -rf /var/lib/apt/lists/*
# Ubuntu's image reserves UID 1000 for ubuntu. Reuse it to match WSL bind-mount ownership.
RUN usermod -l dev ubuntu && groupmod -n dev ubuntu && usermod -d /home/dev -m dev
RUN mkdir -p /workspaces/fruit-fly-town/build /home/dev/.cache/ccache && chown -R dev:dev /workspaces /home/dev/.cache
USER dev
WORKDIR /workspaces/fruit-fly-town
CMD ["bash"]

FROM dev AS blender
USER root
ARG BLENDER_VERSION=5.2.3
RUN curl -fL --retry 2 https://download.blender.org/release/Blender5.2/blender-${BLENDER_VERSION}-linux-x64.tar.xz -o /tmp/blender.tar.xz \
 && echo "78486c018b4443efe5e75ab54c290ed8c15abafd249b862c2c9ce2530a918eec  /tmp/blender.tar.xz" | sha256sum -c - \
 && tar -xf /tmp/blender.tar.xz -C /opt && rm /tmp/blender.tar.xz \
 && ln -s /opt/blender-${BLENDER_VERSION}-linux-x64/blender /usr/local/bin/blender
USER dev
ENV NVIDIA_VISIBLE_DEVICES=all NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics
CMD ["blender"]
