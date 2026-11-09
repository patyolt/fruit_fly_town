#pragma once
#include <cmath>
#include <stdexcept>

// A failed require() throws, which makes the test program exit non-zero for ctest.
inline void require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

inline bool near(double a, double b, double tolerance = 1e-6) { return std::abs(a - b) < tolerance; }
