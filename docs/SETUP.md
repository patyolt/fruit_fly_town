# Set up Fruit Fly Town

Use **64-bit x86 Ubuntu 24.04 or 26.04**, a normal account with `sudo` and
an internet connection. The viewer build includes the scene editor and the
labs, which are separate programs for testing water and soft bodies. Their
windows need a desktop with OpenGL. **Headless** means without a window.
For simulation and tests alone, use the [headless build](#headless-build).

A **scene** is a JSON file with the starting conditions. A **run** is the
sequence of frames computed from it. A **replay** shows those frames again.
Use the small test scenes below to check the installation. Our main scene,
`scenes/four_rivers_village.json`, needs about six hours and 65 GB for a
complete run on our laptop. [Open it paused](../README.md#the-full-village)
to inspect the rivers, houses, market and towers.

## 1. Check your machine

In an Ubuntu terminal, check the release and free space.

```bash
cat /etc/os-release
df -h "$HOME"
```

Allow roughly **8–10 GB free** for packages, downloads and the build. On Ubuntu 24.04
the viewer build took about 943 MB, or 2.2 GB including tests. Blender takes
another 1.2 GB plus a 368 MB archive. CUDA compiler packages add roughly 150–200 MB of downloads.
The [full village and film](../README.md#the-full-village) need much more space.

**With NVIDIA on native Ubuntu**, install the driver through Additional Drivers if
needed. Run `nvidia-smi` and check that it lists the GPU. CUDA is the NVIDIA toolkit for computing on the GPU.
Use a driver compatible with the toolkit below. The default build targets RTX 20, 30, 40 and 50 series.

**Without NVIDIA**, use the CPU. The same small scenes and tests work. CUDA
accelerates the water solver and the explicit soft-body solver in the labs.
You can skip Blender and CUDA entirely with the [manual setup](#manual-setup).

### Windows with WSL 2

- Use an Ubuntu 24.04 or 26.04 distribution under WSL 2. In PowerShell,
  `wsl --list --verbose` shows the installed distributions and their WSL version.
  If needed, `wsl --install -d Ubuntu-24.04` installs Ubuntu 24.04.
- For GPU acceleration, install or update the **Windows** NVIDIA driver.
  **Do not install a Linux NVIDIA driver inside WSL.** Check `nvidia-smi`
  inside Ubuntu. The CUDA compiler belongs inside Ubuntu.
- WSLg displays Linux windows on Windows. Run `wsl --update` in PowerShell
  if WSLg is missing. In the Ubuntu terminal, `echo "$DISPLAY"` should print a
  display name. Keep the project under `~` in Linux for faster builds and file I/O.
- Run the remaining commands **inside Ubuntu**, following its release number.

## 2. Get the project

If you already have this repository, open a terminal in its root directory
(the folder with `CMakeLists.txt`) and skip to [step 3](#3-run-one-setup-script).
For a fresh clone, use the GitHub account invited to the private repository.

```bash
sudo apt-get update
sudo apt-get install -y git
cd ~
git clone https://github.com/patyolt/fruit_fly_town_hand_in.git
cd fruit_fly_town_hand_in
```

Polyscope is included. There are no submodules to fetch. Run all project
commands from this directory.

## 3. Run one setup script

Choose **one** command. Use the same script on native Linux and WSL.
Despite its name, `bootstrap_wsl.sh` is the Ubuntu 26.04 installer for both.

| Ubuntu | Command |
|---|---|
| 24.04 with NVIDIA | `bash scripts/bootstrap_ubuntu2404.sh` |
| 24.04 without NVIDIA | `SKIP_CUDA=1 bash scripts/bootstrap_ubuntu2404.sh` |
| 26.04 with or without NVIDIA | `bash scripts/bootstrap_wsl.sh` |

The scripts use `sudo` for system packages. They install the C++ toolchain,
CMake, Ninja, ccache, GDB, Eigen, nlohmann JSON, graphics libraries, Python
venv support and FFmpeg. They install Blender 5.2.3 under `~/opt` and create
or replace the `~/.local/bin/blender` symlink. Then they run `bash scripts/build.sh dev --no-tests`
to build the programs. You can run the test suite separately below.

The build script uses up to one compile job per 2 GB of RAM, limited by the
number of available cores. To set your own limit, put `JOBS=4` before the
setup or build command.

- **24.04** ships GLFW 3.3. The script builds the required GLFW 3.4 in `~/.local`.
  By default it adds NVIDIA's Ubuntu package repository and installs the CUDA
  13.0 compiler, runtime development files and C++ headers. `SKIP_CUDA=1`
  skips that installation. CMake can still detect an existing toolkit.
  To select 13.1 on a compatible machine, prefix the command with `CUDA_VERSION=13-1`.
- **26.04** uses the packaged GLFW and installs CUDA 13.1 from Ubuntu's
  multiverse component even on a CPU machine. The solver falls back to the CPU
  when no GPU is available.

## 4. Check the result

TLED is the explicit soft-body solver. Look for `Fluid and TLED solvers: CPU and GPU` or `Fluid and TLED solvers: CPU only`
during configuration. The first message confirms that the GPU code was built.
The following checks use the viewer build. The editor and `fft_sim` read
the same scene format. `scenes/box_tower.json` has six bricks and a ball.
The first command computes the four seconds of motion without a window.
The second opens the same starting scene in Polyscope, the 3D viewer.
Skip the second command if you have no display.

```bash
build/dev/fft_sim scenes/box_tower.json all
build/dev/fft_app scenes/box_tower.json
```

The first command prints `Saved run to` followed by a folder under `runs/`
with `scene.json` and `animation.json`. Only `fft_sim` uses `FFT_RUNS_DIR`
to change the output location. It needs a scene path. With no arguments
it prints usage. The editor starts paused. **Play** starts continuous motion,
**Step** advances one frame and **Reset** returns to the start. Press **Play**
and look for the impact about a second in. With no file `fft_app` opens
`scenes/contact_lab.json`, a plank, a fruit and a fly.

The water check uses a different format. `scenes/fountain_ball_h10.json`
is a fluid scene with a ball beside a jet. Passing it to `fft_fluid_render`
starts a headless calculation. No button press or Blender installation is
needed. Without a file the same executable opens a window with a **Scene**
menu and a **Simulate** button.

```bash
build/dev/fft_fluid_render scenes/fountain_ball_h10.json --seconds 0.1
```

Expect four frames, 6,144 water particles and either `GPU (CUDA)` or
`CPU (OpenMP)`. This run goes under `runs/fluid/` even when `FFT_RUNS_DIR`
is set. See [scene files by program](USER_GUIDE.md#scene-files-by-program)
before changing the examples. The wrong reader may reject the file or
quietly load the ball without any water.

For Blender commands, put the installed executable on the search path.
Repeat the export in new terminals if needed.

```bash
export PATH="$HOME/.local/bin:$PATH"
blender --version
```

Expect Blender 5.2.3. Continue with the [viewer examples](../README.md#what-to-run).

### Run the tests

`bash scripts/build.sh` builds the tests and `fft_spray_study`, which measures
how water breaks into drops (spray). The script then runs CTest.
Look for this line near the end.

```text
100% tests passed, 0 tests failed out of 21
```

Afterwards, use `ctest --preset dev` to repeat just the tests, or
`bash scripts/build.sh --no-tests` to rebuild only the programs.

## Manual setup

### Headless build

Start here if you want to install packages yourself. The core needs a C++20
compiler, CMake 3.22 or later, Ninja, Eigen 3.4 and nlohmann JSON 3.10 or later.

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake ninja-build libeigen3-dev nlohmann-json3-dev
```

For a CPU build without graphics, configure and build below. The final
command computes the six-brick tower test and prints its output folder.

```bash
cmake --preset headless -DFFT_CUDA=OFF
bash scripts/build.sh headless
build/headless/fft_sim scenes/box_tower.json all
```

This preset builds `fft_sim`, `fft_surface` (water meshes for saved runs)
and `fft_spray_study` (water breakup experiments). The editor and labs,
including `fft_fluid_render` in command-line mode, need the viewer build.
To replay a saved editor run on a desktop, use the [viewer instructions](../README.md#replay-a-saved-run).

### Viewer build

Install the core packages above, then the window and graphics libraries.
FFmpeg records MP4 files. The DejaVu font is for the optional captioned edit.

```bash
sudo apt-get install -y curl ca-certificates unzip pkg-config ffmpeg fonts-dejavu-core \
  libgl1-mesa-dev libglu1-mesa-dev libegl-dev libx11-dev libxcursor-dev \
  libxi-dev libxinerama-dev libxrandr-dev libwayland-dev libxkbcommon-dev \
  wayland-protocols libdecor-0-dev
```

Put the local install directory on the search path so CMake can find GLFW.

```bash
export PATH="$HOME/.local/bin:$PATH"
```

On **26.04**, run `sudo apt-get install -y libglfw3-dev`.
On **24.04**, build GLFW 3.4 locally.

```bash
work=$(mktemp -d)
curl -fL https://github.com/glfw/glfw/releases/download/3.4/glfw-3.4.zip -o "$work/glfw.zip"
unzip -q "$work/glfw.zip" -d "$work"
cmake -S "$work/glfw-3.4" -B "$work/build" -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$HOME/.local" \
  -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DGLFW_BUILD_EXAMPLES=OFF \
  -DGLFW_BUILD_TESTS=OFF -DGLFW_BUILD_DOCS=OFF
cmake --build "$work/build" --parallel 4
cmake --install "$work/build"
```

For a CPU viewer, build now. For GPU support install CUDA first as described below.

```bash
cmake --preset dev -DFFT_CUDA=OFF
bash scripts/build.sh
```

### Optional CUDA

On **24.04**, add NVIDIA's repository and install CUDA 13.0. If `cuda-keyring`
is already installed, start at `sudo apt-get update`.

```bash
keydir=$(mktemp -d)
curl -fL https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb \
  -o "$keydir/cuda-keyring.deb"
sudo dpkg -i "$keydir/cuda-keyring.deb"
sudo apt-get update
sudo apt-get install -y cuda-nvcc-13-0 cuda-cudart-dev-13-0 cuda-cccl-13-0
```

On **26.04**, use Ubuntu's packages.

```bash
sudo apt-get install -y cuda-nvcc-13-1 cuda-cudart-dev-13-1 cuda-cccl-13-1
```

Then configure and build. For a headless GPU build, change `dev` to `headless`
in both commands.

```bash
cmake --preset dev -DFFT_CUDA=ON -U CMAKE_CUDA_COMPILER
bash scripts/build.sh dev
```

### Optional Blender

```bash
sudo apt-get install -y curl ca-certificates xz-utils libsm6 libxrender1 libxxf86vm1 \
  libegl1 libopengl0 libdbus-1-3 libxfixes3 libxext6
bash scripts/install_blender.sh
export PATH="$HOME/.local/bin:$PATH"
blender --version
```

The installer verifies the archive checksum before extraction. To use an existing
installation, set `BLENDER_BIN` to the executable's full path for the editor and
make sure the same `blender` is on your `PATH` for terminal commands.
The first four-rivers render also downloads [BlenderKit assets](USER_GUIDE.md#showcase-assets).
Simulation and Polyscope replay work offline.

## Docker

With Docker Compose installed, choose one of the following from the project root.
The image includes the CUDA compiler. Both services build and test without a GUI.
Build files and ccache use Docker volumes.

```bash
docker compose run --rm dev
docker compose --profile gpu run --rm gpu
```

The second command requires GPU passthrough via the NVIDIA Container Toolkit on
Linux or GPU support in Docker Desktop with WSL 2.

## Troubleshooting

- **CMake finds GLFW 3.3 or cannot find GLFW.** On 24.04 check for
  `~/.local/lib/cmake/glfw3/glfw3ConfigVersion.cmake`. If present, run
  `cmake --preset dev -Dglfw3_DIR="$HOME/.local/lib/cmake/glfw3"`, then `bash scripts/build.sh --no-tests`.
  Otherwise follow the GLFW build above.
- **CUDA compiler missing or too old for architecture 120.** Use the toolkit
  for your release above or explicitly select `-DFFT_CUDA=OFF` as in the CPU build.
  After installing CUDA, repeat the GPU configuration command to clear the
  previous compiler detection.
- **No window under WSL.** Check WSLg and `DISPLAY` first. The editor uses X11
  with Mesa D3D12 under WSL. For a Blender window launched by hand, try
  `WAYLAND_DISPLAY= blender --gpu-backend opengl` if Wayland crashes.
- **Blender fails with OptiX error 7804 under WSL.** The scene importer tries
  CUDA first under WSL. For manual renders add `--cuda` after the importer
  arguments, or `--cpu` for Cycles on the CPU. If the editor started Blender,
  check `blender.log` in the run folder.
