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
  src/model/Body.cpp src/model/Scene.cpp src/model/Simulation.cpp
  src/materials/RigidMaterial.cpp src/materials/FluidMaterial.cpp src/materials/DeformableMaterial.cpp
  src/solvers/RigidBodySolver.cpp src/solvers/FluidSolver.cpp src/solvers/DeformableSolver.cpp
  src/agents/FlyController.cpp src/interactions/FruitInteraction.cpp
  src/io/SceneIO.cpp)
target_include_directories(fft_core PUBLIC include)
target_link_libraries(fft_core PUBLIC Eigen3::Eigen nlohmann_json::nlohmann_json)
# The fluid solver runs its per-particle loops on all cores when OpenMP is available.
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
  target_link_libraries(fft_core PUBLIC OpenMP::OpenMP_CXX)
endif()
target_compile_options(fft_core PRIVATE -Wall -Wextra -Wpedantic)
add_executable(fft_sim apps/simulate.cpp)
target_link_libraries(fft_sim PRIVATE fft_core)
target_compile_definitions(fft_sim PRIVATE FFT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
if(FFT_BUILD_VIEWER)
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
endif()
if(BUILD_TESTING)
  foreach(module rigid fly fruit io materials fluid)
    add_executable(test_${module} tests/test_${module}.cpp)
    target_link_libraries(test_${module} PRIVATE fft_core)
    add_test(NAME ${module} COMMAND test_${module})
  endforeach()
endif()
