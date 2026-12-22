cmake_minimum_required(VERSION 3.22...4.2)
project(FruitFlyTown VERSION 0.1.0 LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
option(FFT_BUILD_VIEWER "Build the Polyscope scene editor (fft_app)" ON)
include(CTest)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(nlohmann_json 3.10 REQUIRED)
find_program(CCACHE_PROGRAM ccache)
if(CCACHE_PROGRAM)
  set(CMAKE_CXX_COMPILER_LAUNCHER ${CCACHE_PROGRAM})
endif()
# One class per file: each solver, material, agent and interaction is its own .hpp/.cpp.
add_library(fft_core STATIC
  src/model/LakeTerrain.cpp src/model/TowerTown.cpp src/model/Village.cpp src/model/Body.cpp src/model/Scene.cpp src/model/Simulation.cpp src/model/SoftFruits.cpp src/model/SceneWater.cpp
  src/materials/RigidMaterial.cpp src/materials/FluidMaterial.cpp src/materials/DeformableMaterial.cpp
  src/materials/HyperelasticMaterial.cpp
  src/model/TetMesh.cpp src/model/DeformableBody.cpp src/model/DeformableSimulation.cpp
  src/interactions/DeformableContact.cpp
  src/solvers/RigidBodySolver.cpp src/solvers/BondNetwork.cpp src/solvers/BoxContact.cpp src/solvers/FluidSolver.cpp src/solvers/DeformableSolver.cpp src/solvers/TledSolver.cpp
  src/agents/FlyController.cpp src/interactions/FruitInteraction.cpp
  src/io/SceneIO.cpp
  src/model/FluidSimulation.cpp src/model/FountainEmitter.cpp src/io/FluidSceneIO.cpp src/io/FluidRun.cpp src/io/WaterFrames.cpp
  src/render/FluidSurface.cpp)
target_include_directories(fft_core PUBLIC include)
# Water surface for Blender: the header-only, public-domain marching cubes (and the glm
# headers it uses) from the Polyscope source snapshot; no Polyscope library is linked.
target_include_directories(fft_core SYSTEM PRIVATE
  third_party/polyscope/deps/MarchingCubeCpp/include third_party/polyscope/deps/glm)
target_link_libraries(fft_core PUBLIC Eigen3::Eigen nlohmann_json::nlohmann_json)
# The fluid solver runs its per-particle loops on all cores when OpenMP is available.
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
  target_link_libraries(fft_core PUBLIC OpenMP::OpenMP_CXX)
endif()
target_compile_options(fft_core PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wall -Wextra -Wpedantic>)

# GPU fluid solver: built when a CUDA compiler is found (scripts/bootstrap_wsl.sh and the
# Dockerfile install it). Without one everything still builds and the fluid runs on the CPU.
option(FFT_CUDA "Build the CUDA fluid solver when a CUDA compiler is available" ON)
if(FFT_CUDA)
  if(NOT DEFINED CMAKE_CUDA_COMPILER AND NOT DEFINED ENV{CUDACXX})
    foreach(candidate /usr/local/cuda/bin/nvcc /usr/local/cuda-13.1/bin/nvcc /usr/lib/cuda/bin/nvcc)
      if(EXISTS ${candidate})
        set(CMAKE_CUDA_COMPILER ${candidate})
        break()
      endif()
    endforeach()
  endif()
  include(CheckLanguage)
  check_language(CUDA)
endif()
if(FFT_CUDA AND CMAKE_CUDA_COMPILER)
  if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES 75 86 89 120)  # RTX 20xx (Turing), 30xx (Ampere), 40xx (Ada), 50xx (Blackwell)
  endif()
  enable_language(CUDA)
  set(CMAKE_CUDA_STANDARD 20)
  find_package(CUDAToolkit REQUIRED)
  target_sources(fft_core PRIVATE src/solvers/FluidGpu.cu src/solvers/TledGpu.cu)
  set_target_properties(fft_core PROPERTIES CUDA_ARCHITECTURES "${CMAKE_CUDA_ARCHITECTURES}")
  target_compile_definitions(fft_core PRIVATE FFT_CUDA)
  target_link_libraries(fft_core PUBLIC CUDA::cudart)
  message(STATUS "Fluid and TLED solvers: CPU and GPU (CUDA ${CMAKE_CUDA_COMPILER_VERSION})")
else()
  message(STATUS "Fluid and TLED solvers: CPU only (no CUDA compiler found; see scripts/bootstrap_wsl.sh)")
endif()
add_executable(fft_sim apps/simulate.cpp)
target_link_libraries(fft_sim PRIVATE fft_core)
target_compile_definitions(fft_sim PRIVATE FFT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_executable(fft_spray_study apps/spray_study.cpp)  # spray drag/breakup/energy study (docs/validation/spray_drag)
target_link_libraries(fft_spray_study PRIVATE fft_core)
target_compile_definitions(fft_spray_study PRIVATE FFT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")  # scenes/ for curvature-scenes
add_executable(fft_surface apps/surface.cpp)  # surface.bin for an fft_sim run (rendering only)
target_link_libraries(fft_surface PRIVATE fft_core)
if(FFT_BUILD_VIEWER)
  # bootstrap_ubuntu2404.sh installs GLFW 3.4 here; on a new account ~/.local/bin is not on PATH yet.
  list(APPEND CMAKE_PREFIX_PATH "$ENV{HOME}/.local")
  find_package(glfw3 3.4 REQUIRED)
  # Same Polyscope source snapshot as PBS26. Defining glfw first prevents its older vendored GLFW.
  add_subdirectory(third_party/polyscope EXCLUDE_FROM_ALL)
  # Avoid huge debug information for dependencies; keep symbols in our simulation and viewer.
  foreach(dep polyscope imgui glad stb glm)
    if(TARGET ${dep})
      target_compile_options(${dep} PRIVATE -g0)
    endif()
  endforeach()
  # Scene editor + renderer selection (Polyscope live or Blender).
  add_executable(fft_app apps/fruit_fly_town.cpp)
  target_link_libraries(fft_app PRIVATE fft_core polyscope)
  target_compile_definitions(fft_app PRIVATE FFT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  # Fluid lab: Position Based Fluids fountain shown live in Polyscope.
  add_executable(fft_fluid apps/fluid_lab.cpp)
  target_link_libraries(fft_fluid PRIVATE fft_core polyscope)
  target_compile_definitions(fft_fluid PRIVATE FFT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  # Fluid renderer: simulate fluid scenes as saved runs, replay them, render them in Blender
  # with a reconstructed water surface (also usable without a window).
  add_executable(fft_fluid_render apps/fluid_render.cpp)
  target_link_libraries(fft_fluid_render PRIVATE fft_core polyscope)
  target_compile_definitions(fft_fluid_render PRIVATE FFT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  # Deformable labs (corotational implicit FEM or TLED): a sphere on the ground (impact, a
  # heavy weight, plasticity) and a sphere dropped into the PBF basin.
  add_executable(fft_deform apps/deform_lab.cpp)
  target_link_libraries(fft_deform PRIVATE fft_core polyscope)
  target_compile_definitions(fft_deform PRIVATE FFT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  add_executable(fft_deform_fluid apps/deform_fluid_lab.cpp)
  target_link_libraries(fft_deform_fluid PRIVATE fft_core polyscope)
  target_compile_definitions(fft_deform_fluid PRIVATE FFT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
endif()
# Everything except the tests and the validation studies (scripts/build.sh --no-tests).
add_custom_target(programs DEPENDS fft_sim fft_surface)
if(FFT_BUILD_VIEWER)
  add_dependencies(programs fft_app fft_fluid fft_fluid_render fft_deform fft_deform_fluid)
endif()
if(BUILD_TESTING)
  foreach(module towers lake_scale village village_terrain bonds rigid fly fruit io materials fluid spray coupling surface deformable deformable_fluid tled soft_terrain super_fruit)
    add_executable(test_${module} tests/test_${module}.cpp)
    target_link_libraries(test_${module} PRIVATE fft_core)
    add_test(NAME ${module} COMMAND test_${module})
  endforeach()
  add_executable(test_town tests/test_town.cpp)  # the whole scene (scenes/town_test.json)
  target_link_libraries(test_town PRIVATE fft_core)
  target_compile_definitions(test_town PRIVATE FFT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  add_test(NAME town COMMAND test_town)
  add_executable(test_spawn tests/test_spawn.cpp)  # Body::spawn_time (also scenes/town_test.json)
  target_link_libraries(test_spawn PRIVATE fft_core)
  target_compile_definitions(test_spawn PRIVATE FFT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  add_test(NAME spawn COMMAND test_spawn)
endif()
