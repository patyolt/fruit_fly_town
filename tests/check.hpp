#pragma once
#include <stdexcept>
#include <cmath>
inline void require(bool value,const char* text) { if(!value) throw std::runtime_error(text); }
inline bool near(double a,double b,double eps=1e-6) { return std::abs(a-b)<eps; }
