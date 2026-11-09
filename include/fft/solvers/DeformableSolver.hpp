#pragma once
#include "fft/model/Scene.hpp"
namespace fft { class DeformableSolver { public: void step(Scene& scene, double dt) const; }; }
