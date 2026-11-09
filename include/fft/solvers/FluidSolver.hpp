#pragma once
#include "fft/model/Scene.hpp"
namespace fft { class FluidSolver { public: void step(Scene& scene, double dt) const; }; }
