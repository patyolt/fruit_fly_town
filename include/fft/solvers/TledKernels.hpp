#pragma once
// Total Lagrangian explicit dynamics (TLED) FEM, after NiftySim (Johnsen, Taylor et al.,
// "NiftySim: a GPU-based nonlinear finite element package for simulation of soft tissue
// biomechanics", Int J CARS 10:1077-1095, 2015). Written once and run both on the CPU
// (TledSolver, double) and on the GPU (TledGpu, float, one CUDA kernel per loop).
//
// The two loops of the paper's Algorithm 1:
//  - per element: deformation gradient F = I + sum_i U_i dh_i (eq. 6) from the precomputed
//    reference shape-function derivatives dh, second Piola-Kirchhoff stress S of a
//    hyperelastic model (appendix, eqs. 27-35; Prony-series visco-hyperelasticity, eqs. 30-31),
//    element nodal forces f = V dh S F^T (eq. 8), stored per element (GPU layout of Fig. 6, no
//    atomics);
//  - per node: gather the forces of the node's elements, effective load R_eff = R_ext - R_int,
//    explicit central difference (eqs. 10-11) or explicit Newmark (eq. 12) update with the
//    lumped mass M and the mass-proportional damping D = alpha_D M.
// The nodal-averaged pressure tetrahedron (Joldes et al. 2009) adds one element loop (J) and
// one node loop (volume-weighted average of J) before the force loop.
#include <cmath>

#ifndef FFT_HD
#ifdef __CUDACC__
#define FFT_HD __host__ __device__
#else
#define FFT_HD
#endif
#endif

namespace fft::tled {

// ---------------------------------------------------------------- 3x3 algebra (row major)
template <class T>
struct M3 {
  T m[9];
  FFT_HD T& operator()(int r, int c) { return m[3 * r + c]; }
  FFT_HD T operator()(int r, int c) const { return m[3 * r + c]; }
};
template <class T>
FFT_HD inline M3<T> identity() {
  return {{1, 0, 0, 0, 1, 0, 0, 0, 1}};
}
template <class T>
FFT_HD inline M3<T> zero() {
  return {{0, 0, 0, 0, 0, 0, 0, 0, 0}};
}
template <class T>
FFT_HD inline M3<T> operator+(const M3<T>& a, const M3<T>& b) {
  M3<T> r;
  for (int k = 0; k < 9; ++k) r.m[k] = a.m[k] + b.m[k];
  return r;
}
template <class T>
FFT_HD inline M3<T> operator-(const M3<T>& a, const M3<T>& b) {
  M3<T> r;
  for (int k = 0; k < 9; ++k) r.m[k] = a.m[k] - b.m[k];
  return r;
}
template <class T>
FFT_HD inline M3<T> operator*(T s, const M3<T>& a) {
  M3<T> r;
  for (int k = 0; k < 9; ++k) r.m[k] = s * a.m[k];
  return r;
}
template <class T>
FFT_HD inline M3<T> operator*(const M3<T>& a, const M3<T>& b) {
  M3<T> r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) r(i, j) = a(i, 0) * b(0, j) + a(i, 1) * b(1, j) + a(i, 2) * b(2, j);
  return r;
}
template <class T>
FFT_HD inline M3<T> transpose(const M3<T>& a) {
  return {{a.m[0], a.m[3], a.m[6], a.m[1], a.m[4], a.m[7], a.m[2], a.m[5], a.m[8]}};
}
template <class T>
FFT_HD inline T trace(const M3<T>& a) {
  return a.m[0] + a.m[4] + a.m[8];
}
template <class T>
FFT_HD inline T determinant(const M3<T>& a) {
  return a(0, 0) * (a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1)) - a(0, 1) * (a(1, 0) * a(2, 2) - a(1, 2) * a(2, 0)) +
         a(0, 2) * (a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0));
}
template <class T>
FFT_HD inline M3<T> inverse(const M3<T>& a) {
  M3<T> r;
  r(0, 0) = a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1);
  r(0, 1) = a(0, 2) * a(2, 1) - a(0, 1) * a(2, 2);
  r(0, 2) = a(0, 1) * a(1, 2) - a(0, 2) * a(1, 1);
  r(1, 0) = a(1, 2) * a(2, 0) - a(1, 0) * a(2, 2);
  r(1, 1) = a(0, 0) * a(2, 2) - a(0, 2) * a(2, 0);
  r(1, 2) = a(0, 2) * a(1, 0) - a(0, 0) * a(1, 2);
  r(2, 0) = a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0);
  r(2, 1) = a(0, 1) * a(2, 0) - a(0, 0) * a(2, 1);
  r(2, 2) = a(0, 0) * a(1, 1) - a(0, 1) * a(1, 0);
  return T(1) / determinant(a) * r;
}

// ---------------------------------------------------------------- constitutive models
enum Model : int { kNeoHookean = 0, kPolynomial = 1, kArrudaBoyce = 2, kTransverselyIsotropic = 3 };
constexpr int kMaxPronyTerms = 2;

// Strain energy Psi(C) = Psi_iso(I1b, I2b, I4b) + Psi_vol(J) (eq. 28), C = F^T F, J = det F,
// Cb = J^-2/3 C, I1b = tr Cb, I2b = ((tr Cb)^2 - tr Cb^2) / 2, I4b = a0 . Cb a0.
template <class T>
struct Material {
  int model = kNeoHookean;
  T mu = 0, kappa = 0;                         // initial shear and bulk moduli (Pa)
  T c10 = 0, c01 = 0, c20 = 0, c11 = 0, c02 = 0;  // polynomial (eq. 33), Pa
  T invD1 = 0, invD2 = 0;                      // polynomial volumetric terms 1/D_i (Pa)
  T lockingStretch = 3;                        // Arruda-Boyce lambda_m (eq. 34)
  T eta = 0;                                   // transversely isotropic fibre stiffness (eq. 35), Pa
  T a0[3] = {0, 0, 1};                         // preferred (fibre) direction, unit
  // Prony series alpha(t) = alpha_inf + sum alpha_i exp(-t / tau_i) (eq. 31), separately for
  // the isochoric and the volumetric stress; alpha_inf = 1 - sum alpha_i.
  int isoTerms = 0, volTerms = 0;
  T isoAlpha[kMaxPronyTerms] = {}, isoTau[kMaxPronyTerms] = {};
  T volAlpha[kMaxPronyTerms] = {}, volTau[kMaxPronyTerms] = {};
  FFT_HD int viscousTerms() const { return isoTerms + volTerms; }
};

template <class T>
struct Invariants {
  T J, I1, I2, I4, I1b, I2b, I4b, Jm23;  // Jm23 = J^-2/3
};
template <class T>
FFT_HD inline Invariants<T> invariants(const M3<T>& C, T J, const Material<T>& m) {
  Invariants<T> v;
  v.J = J;
  v.Jm23 = pow(J > T(0) ? J : T(1e-12), T(-2) / T(3));
  v.I1 = trace(C);
  v.I2 = T(.5) * (v.I1 * v.I1 - trace(C * C));
  const T* a = m.a0;
  v.I4 = 0;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) v.I4 += a[i] * C(i, j) * a[j];
  v.I1b = v.Jm23 * v.I1;
  v.I2b = v.Jm23 * v.Jm23 * v.I2;
  v.I4b = v.Jm23 * v.I4;
  return v;
}

// Arruda-Boyce constants C_1..C_5 of eq. 34.
template <class T>
FFT_HD inline T arrudaBoyceC(int i) {
  const T c[5] = {T(1) / 2, T(1) / 20, T(11) / 1050, T(19) / 7000, T(519) / 673750};
  return c[i];
}

// dPsi_iso/dI1b, dPsi_iso/dI2b, dPsi_iso/dI4b and dPsi_vol/dJ.
template <class T>
FFT_HD inline void energyDerivatives(const Invariants<T>& v, const Material<T>& m, T& psi1, T& psi2, T& psi4,
                                     T& psiJ) {
  psi1 = psi2 = psi4 = 0;
  T J = v.J;
  switch (m.model) {
    case kPolynomial: {
      T a = v.I1b - 3, b = v.I2b - 3, j = J - 1;
      psi1 = m.c10 + 2 * m.c20 * a + m.c11 * b;
      psi2 = m.c01 + m.c11 * a + 2 * m.c02 * b;
      psiJ = 2 * m.invD1 * j + 4 * m.invD2 * j * j * j;
      return;
    }
    case kArrudaBoyce: {
      T lm2 = m.lockingStretch * m.lockingStretch, scale = 1, power = 1;  // lambda_m^(2-2i), I1b^(i-1)
      for (int i = 1; i <= 5; ++i) {
        psi1 += m.mu * i * arrudaBoyceC<T>(i - 1) * power / scale;
        power *= v.I1b;
        scale *= lm2;
      }
      T Jc = J > T(1e-6) ? J : T(1e-6);
      psiJ = m.kappa / 2 * (Jc - 1 / Jc);
      return;
    }
    case kTransverselyIsotropic:
      psi1 = m.mu / 2;
      psi4 = m.eta * (v.I4b - 1);
      psiJ = m.kappa * (J - 1);
      return;
    default:  // neo-Hookean
      psi1 = m.mu / 2;
      psiJ = m.kappa * (J - 1);
  }
}

// Strain energy density Psi (J/m^3) of the elastic model (eqs. 32-35).
template <class T>
FFT_HD inline T strainEnergy(const M3<T>& F, const Material<T>& m) {
  M3<T> C = transpose(F) * F;
  Invariants<T> v = invariants(C, determinant(F), m);
  T J = v.J, a = v.I1b - 3;
  switch (m.model) {
    case kPolynomial: {
      T b = v.I2b - 3, j = J - 1;
      return m.c10 * a + m.c01 * b + m.c20 * a * a + m.c11 * a * b + m.c02 * b * b + m.invD1 * j * j +
             m.invD2 * j * j * j * j;
    }
    case kArrudaBoyce: {
      T sum = 0, lm2 = m.lockingStretch * m.lockingStretch, scale = 1, power = v.I1b, three = 3;
      for (int i = 1; i <= 5; ++i) {
        sum += arrudaBoyceC<T>(i - 1) / scale * (power - three);
        power *= v.I1b;
        three *= 3;
        scale *= lm2;
      }
      T Jc = J > T(1e-6) ? J : T(1e-6);
      return m.mu * sum + m.kappa / 2 * ((Jc * Jc - 1) / 2 - log(Jc));
    }
    case kTransverselyIsotropic: {
      T f = v.I4b - 1;
      return m.mu / 2 * a + m.eta / 2 * f * f + m.kappa / 2 * (J - 1) * (J - 1);
    }
    default:
      return m.mu / 2 * a + m.kappa / 2 * (J - 1) * (J - 1);
  }
}

// Elastic second Piola-Kirchhoff stress S = 2 dPsi/dC (eq. 27), split into its isochoric and
// volumetric parts (each has its own relaxation function in the visco-hyperelastic models):
//   S_iso = 2 [psi1 dI1b/dC + psi2 dI2b/dC + psi4 dI4b/dC],  S_vol = psiJ J C^-1, with
//   dI1b/dC = J^-2/3 (I - I1/3 C^-1),  dI2b/dC = J^-4/3 (I1 I - C - 2/3 I2 C^-1),
//   dI4b/dC = J^-2/3 (a0 a0^T - I4/3 C^-1).
template <class T>
FFT_HD inline void elasticStress(const M3<T>& F, const Material<T>& m, M3<T>& Siso, M3<T>& Svol) {
  M3<T> C = transpose(F) * F;
  Invariants<T> v = invariants(C, determinant(F), m);
  T psi1, psi2, psi4, psiJ;
  energyDerivatives(v, m, psi1, psi2, psi4, psiJ);
  M3<T> Ci = inverse(C), I = identity<T>();
  Siso = (2 * psi1 * v.Jm23) * (I - (v.I1 / 3) * Ci);
  if (psi2 != T(0)) Siso = Siso + (2 * psi2 * v.Jm23 * v.Jm23) * (v.I1 * I - C - (T(2) / 3 * v.I2) * Ci);
  if (psi4 != T(0)) {
    M3<T> aa;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) aa(i, j) = m.a0[i] * m.a0[j];
    Siso = Siso + (2 * psi4 * v.Jm23) * (aa - (v.I4 / 3) * Ci);
  }
  Svol = (psiJ * v.J) * Ci;
}

// Visco-hyperelastic stress (eqs. 30-31): S = int_0^t alpha(t - s) dS_e/ds ds for each part.
// With alpha = 1 - sum_i alpha_i (1 - exp(-t/tau_i)) this is S = S_e - sum_i alpha_i q_i,
// where the state q_i follows dq_i/dt = (S_e - q_i) / tau_i (q_i = 0 at rest). One backward
// Euler step per time step: q_i <- (dt S_e + tau_i q_i) / (dt + tau_i). The state q (9 values
// per term, isochoric terms first) is only advanced when `advance` is true.
template <class T>
FFT_HD inline M3<T> stress(const M3<T>& F, const Material<T>& m, T dt, T* q, bool advance) {
  M3<T> Siso, Svol;
  elasticStress(F, m, Siso, Svol);
  M3<T> S = Siso + Svol;
  for (int k = 0; k < m.viscousTerms(); ++k) {
    bool iso = k < m.isoTerms;
    T alpha = iso ? m.isoAlpha[k] : m.volAlpha[k - m.isoTerms];
    T tau = iso ? m.isoTau[k] : m.volTau[k - m.isoTerms];
    const M3<T>& Se = iso ? Siso : Svol;
    T* qk = q + 9 * k;
    for (int c = 0; c < 9; ++c) {
      T value = advance ? (dt * Se.m[c] + tau * qk[c]) / (dt + tau) : qk[c];
      if (advance) qk[c] = value;
      S.m[c] -= alpha * value;
    }
  }
  return S;
}

// ---------------------------------------------------------------- mesh and per-element loop
// Precomputed reference data (shared by the CPU and the GPU). dh: the 4 shape-function
// gradients dh_i/dX of each element (12 values); nodeStart/nodeElements: for node n the
// entries nodeStart[n] .. nodeStart[n+1]-1 of nodeElements are (element, local vertex) pairs,
// the look-up table of the paper's Fig. 6.
template <class T>
struct Mesh {
  int elementCount = 0, nodeCount = 0;
  const int* tets = nullptr;          // 4 node ids per element
  const T* dh = nullptr;              // 12 per element
  const T* volume = nullptr;          // reference volume per element
  const T* nodeVolume = nullptr;      // sum of V_e / 4 over the node's elements
  const int* nodeStart = nullptr;     // nodeCount + 1
  const int* nodeElements = nullptr;  // 2 per entry: element, local vertex
};

// Deformation gradient F = sum_i x_i dh_i^T (= I + sum_i U_i dh_i^T, eq. 6).
template <class T>
FFT_HD inline M3<T> deformationGradient(int e, const Mesh<T>& mesh, const T* x) {
  M3<T> F = zero<T>();
  for (int i = 0; i < 4; ++i) {
    const T* p = x + 3 * mesh.tets[4 * e + i];
    const T* g = mesh.dh + 12 * e + 3 * i;
    for (int a = 0; a < 3; ++a)
      for (int b = 0; b < 3; ++b) F(a, b) += p[a] * g[b];
  }
  return F;
}

// Nodal-averaged pressure tet, first loop: J of each element.
template <class T>
FFT_HD inline void elementJacobian(int e, const Mesh<T>& mesh, const T* x, T* elementJ) {
  elementJ[e] = determinant(deformationGradient(e, mesh, x));
}

// Second loop: nodal J = volume-weighted average of the J of the node's elements.
template <class T>
FFT_HD inline void nodalJacobian(int n, const Mesh<T>& mesh, const T* elementJ, T* nodeJ) {
  T sum = 0;
  for (int k = mesh.nodeStart[n]; k < mesh.nodeStart[n + 1]; ++k) {
    int e = mesh.nodeElements[2 * k];
    sum += mesh.volume[e] / 4 * elementJ[e];
  }
  nodeJ[n] = sum / mesh.nodeVolume[n];
}

// Element internal forces f = V dh S F^T (eq. 8), written to the element's own 4 x 3 slot of
// `forces` (no atomics). With nodeJ (averaged-pressure tet), the volumetric part of F is
// replaced by the element mean of the nodal J: F~ = (J~ / J)^(1/3) F.
template <class T>
FFT_HD inline void elementForces(int e, const Mesh<T>& mesh, const T* x, const T* nodeJ, const Material<T>& m, T dt,
                                 T* visco, bool advance, T* forces) {
  M3<T> F = deformationGradient(e, mesh, x);
  if (nodeJ) {
    const int* t = mesh.tets + 4 * e;
    T averaged = (nodeJ[t[0]] + nodeJ[t[1]] + nodeJ[t[2]] + nodeJ[t[3]]) / 4;
    T J = determinant(F);
    if (J > T(0) && averaged > T(0)) F = cbrt(averaged / J) * F;
  }
  M3<T> S = stress(F, m, dt, visco + 9 * m.viscousTerms() * e, advance);
  M3<T> FS = F * S;  // f_i = V F S dh_i
  T V = mesh.volume[e];
  for (int i = 0; i < 4; ++i) {
    const T* g = mesh.dh + 12 * e + 3 * i;
    for (int a = 0; a < 3; ++a) forces[12 * e + 3 * i + a] = V * (FS(a, 0) * g[0] + FS(a, 1) * g[1] + FS(a, 2) * g[2]);
  }
}

// Node loop, gather: R_int of node n (sum over its elements' slots).
template <class T>
FFT_HD inline void gatherForce(int n, const Mesh<T>& mesh, const T* forces, T* out) {
  out[0] = out[1] = out[2] = 0;
  for (int k = mesh.nodeStart[n]; k < mesh.nodeStart[n + 1]; ++k) {
    const T* f = forces + 12 * mesh.nodeElements[2 * k] + 3 * mesh.nodeElements[2 * k + 1];
    out[0] += f[0], out[1] += f[1], out[2] += f[2];
  }
}

// ---------------------------------------------------------------- time integration (per node)
// Central difference method (eqs. 10-11) for one node with lumped mass m and D = alpha_D m:
//   U_n+1 = A R_eff + B U_n + C U_n-1,  A = 1 / (D/(2 dt) + M/dt^2),
//   B = 2 M/dt^2 A,  C = (D/(2 dt) - M/dt^2) A.
// B + C = 1, so the update holds for positions as well as for displacements. U_n-1 = x - dt v
// with v the half-step velocity (x_n - x_n-1) / dt that the body stores.
template <class T>
FFT_HD inline void centralDifference(T mass, T alphaD, T dt, const T* x, const T* v, const T* rEff, T* xNew) {
  T d = alphaD * mass / (2 * dt), md = mass / (dt * dt);
  T A = 1 / (d + md), B = 2 * md * A, C = (d - md) * A;
  for (int a = 0; a < 3; ++a) xNew[a] = A * rEff[a] + B * x[a] + C * (x[a] - dt * v[a]);
}

// Explicit Newmark (eq. 12): acceleration and velocity at step n from R_eff(U_n), then U_n+1.
// v and acc hold U'_n-1 and U''_n-1 on entry and U'_n and U''_n on return.
template <class T>
FFT_HD inline void explicitNewmark(T mass, T alphaD, T dt, const T* x, T* v, T* acc, const T* rEff, T* xNew) {
  for (int a = 0; a < 3; ++a) {
    T aNew = (rEff[a] / mass - alphaD * v[a] - alphaD * dt / 2 * acc[a]) / (1 + alphaD * dt / 2);
    v[a] += dt / 2 * (aNew + acc[a]);
    acc[a] = aNew;
    xNew[a] = x[a] + dt * v[a] + dt * dt / 2 * aNew;
  }
}
}  // namespace fft::tled
