#pragma once
#include "fft/model/Scene.hpp"
#include <string>
namespace fft { class Simulation { public: explicit Simulation(Scene scene,std::string module="all"); void advance(double); Scene world; private: std::string module_; }; }
