// Quantitative study of the spray model's drag, fragmentation and energy budget (no rendering).
// Prints markdown tables. Usage: fft_spray_study [experiment ...] [--gpu]
// Experiments: decay terminal breakup vacuum timestep shielding jet pool fountain resolution sizes
// cause tension curvature ground-normals (or one part: curvature-clusters, curvature-blobs, curvature-scenes)
// (default: all). docs/validation/spray_drag/README.md describes them and keeps the results.
#include "fft/io/FluidSceneIO.hpp"
#include "fft/model/FluidSimulation.hpp"
#include "fft/model/FountainEmitter.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

using fft::FluidSolver;
using fft::Vec3;
namespace L = fft::pbf;

namespace {
constexpr double kRhoW = 1000, kRhoA = 1.2, kMuA = 1.8e-5, kSigma = .072;
const Vec3 kGravity(0, 0, -9.81);
bool gpu = false;

// ------------------------------------------------------------------ reference physics (double)
double dragFactor(double re) { return re < 1000 ? 1 + .15 * std::pow(re, .687) : .44 / 24 * re; }
// k = |a| / |U| for one sphere: 18 mu f / (rho_w d^2) = (3 rho_a C_D / (4 rho_w d)) |U|
double dragRate(double u, double d) { return 18 * kMuA * dragFactor(kRhoA * u * d / kMuA) / (kRhoW * d * d); }
double dragC(double u, double d) {  // C in a = -(C / r) |U| U
  double re = kRhoA * u * d / kMuA, cd = 24 / re * dragFactor(re);
  return 3 * kRhoA * cd / (8 * kRhoW);
}
// Speed and distance after time T from U0 (no gravity), RK4 with steps far below 1/k.
std::pair<double, double> referenceDecay(double d, double u0, double T) {
  double u = u0, x = 0, t = 0;
  auto f = [&](double s) { return -dragRate(s, d) * s; };
  while (t < T) {
    double h = std::min(T - t, .01 / dragRate(u, d));
    double k1 = f(u), k2 = f(u + .5 * h * k1), k3 = f(u + .5 * h * k2), k4 = f(u + h * k3);
    x += h * (u + h * (k1 + k2 + k3) / 6);  // third-order accurate distance, enough here
    u += h * (k1 + 2 * k2 + 2 * k3 + k4) / 6;
    t += h;
  }
  return {u, x};
}
double terminalSpeed(double d) {  // k(U) U = g (1 - rho_a / rho_w)
  double lo = 0, hi = 50, g = 9.81 * (1 - kRhoA / kRhoW);
  for (int it = 0; it < 200; ++it) {
    double mid = .5 * (lo + hi);
    (dragRate(mid, d) * mid < g ? lo : hi) = mid;
  }
  return .5 * (lo + hi);
}
double splashSize(double u) {  // K = We Oh^-0.4 = 657 at impact speed u
  double lo = 1e-7, hi = 1;
  for (int it = 0; it < 200; ++it) {
    double d = std::sqrt(lo * hi), we = kRhoW * u * u * d / kSigma, oh = 1e-3 / std::sqrt(kRhoW * kSigma * d);
    (we * std::pow(oh, -.4) > 657 ? hi : lo) = d;
  }
  return std::sqrt(lo * hi);
}

// ------------------------------------------------------------------ helpers
std::unique_ptr<FluidSolver> makeSolver(double h = .1) {
  fft::FluidMaterial m;
  m.smoothing_radius = h;
  auto s = std::make_unique<FluidSolver>(m, gpu ? FluidSolver::Device::Gpu : FluidSolver::Device::Cpu);
  s->spray.enabled = true;
  s->spray.ledger = true;
  return s;
}
void noBreakup(FluidSolver& s) { s.spray.weberCritical = 1e30, s.spray.splashCritical = 1e30; }


struct Spray {
  double mass = 0, liquid = 0, droplets = 0, d32 = 0, dMin = 1e9, dMax = 0, area = 0, kinetic = 0, mist = 0;
  size_t parcels = 0;
  Vec3 momentum = Vec3::Zero(), meanVelocity = Vec3::Zero(), meanPosition = Vec3::Zero();
  std::vector<double> bins;  // spray mass per size bin
};
const std::vector<double> kEdges = {0, 10e-6, 20e-6, 50e-6, 100e-6, 200e-6, 500e-6, 1e-3, 2e-3, 5e-3, 1};
Spray collect(const FluidSolver& s) {
  Spray r;
  r.bins.assign(kEdges.size() - 1, 0);
  double d3 = 0, d2 = 0;
  for (size_t i = 0; i < s.size(); ++i) {
    double m = s.masses()[i];
    Vec3 v = s.velocities()[i];
    if (s.isActive(i)) {
      r.liquid += m, r.momentum += m * v, r.kinetic += .5 * m * v.squaredNorm();
      continue;
    }
    if (!s.isSpray(i)) continue;
    double d = s.diameters()[i], n = m / (kRhoW * M_PI / 6 * d * d * d);
    r.mass += m, ++r.parcels, r.momentum += m * v, r.kinetic += .5 * m * v.squaredNorm();
    r.meanVelocity += m * v, r.meanPosition += m * s.positions()[i];
    r.droplets += n, d3 += n * d * d * d, d2 += n * d * d, r.area += n * M_PI * d * d;
    r.dMin = std::min(r.dMin, d), r.dMax = std::max(r.dMax, d);
    if (s.isMist(i)) r.mist += m;
    for (size_t b = 0; b + 1 < kEdges.size(); ++b)
      if (d >= kEdges[b] && d < kEdges[b + 1]) r.bins[b] += m;
  }
  if (r.mass > 0) r.meanVelocity /= r.mass, r.meanPosition /= r.mass;
  r.d32 = d2 > 0 ? d3 / d2 : 0;
  return r;
}
double ledger(const FluidSolver& s, int k) { return s.sprayLedger().empty() ? 0 : s.sprayLedger()[k]; }
Vec3 ledger3(const FluidSolver& s, int k) { return {ledger(s, k), ledger(s, k + 1), ledger(s, k + 2)}; }
double reservoir(const FluidSolver& s) {
  double e = 0;
  for (size_t i = 0; i < s.size(); ++i)
    if (s.isActive(i) || s.isSpray(i)) e += s.reservoirs()[i];
  return e;
}
// Reservoir closure: change of sum E_b minus the booked flows, relative to the inputs.
double closure(const FluidSolver& s, double e0) {
  double in = ledger(s, L::kAeroInput) + ledger(s, L::kLiquidImpactInput) + ledger(s, L::kSolidImpactInput) + ledger(s, L::kSplashInput);
  double out = ledger(s, L::kRelaxed) + ledger(s, L::kSurfaceSpent) + ledger(s, L::kKineticSpent) + ledger(s, L::kReservoirRemoved);
  return (reservoir(s) - e0 - (in - out)) / std::max(in, 1e-30);
}
std::string histogram(const Spray& r) {
  std::string out;
  char buffer[32];
  for (double b : r.bins) {
    std::snprintf(buffer, sizeof buffer, "%s%.0f", out.empty() ? "" : "/", r.mass > 0 ? 100 * b / r.mass : 0.0);
    out += buffer;
  }
  return out;
}
void ledgerTable(const char* title, const std::vector<std::pair<std::string, const FluidSolver*>>& runs,
                 const std::vector<double>& e0) {
  std::printf("\n%s (J unless noted)\n\n| quantity |", title);
  for (auto& r : runs) std::printf(" %s |", r.first.c_str());
  std::printf("\n|---|");
  for (size_t k = 0; k < runs.size(); ++k) std::printf("---|");
  std::printf("\n");
  const std::pair<const char*, int> rows[] = {
      {"drag work", L::kDragWork}, {"aero input (eta_a)", L::kAeroInput}, {"liquid impact input", L::kLiquidImpactInput},
      {"solid impact input", L::kSolidImpactInput}, {"splash input", L::kSplashInput}, {"relaxed", L::kRelaxed},
      {"surface spent", L::kSurfaceSpent}, {"child kinetic spent", L::kKineticSpent}, {"reservoir removed", L::kReservoirRemoved},
      {"surface uncharged (d_max)", L::kSurfaceUncharged}, {"surface freed", L::kSurfaceFreed},
      {"velocity reassignment KE", L::kReassignKinetic}, {"shed mass, air target (kg)", L::kShedAeroMass},
      {"shed mass, impact target (kg)", L::kShedImpactMass}, {"whole detachments (kg)", L::kDetachMass},
      {"parcel breakups by air (count)", L::kBreakAeroCount}, {"parcel breakups by impact (count)", L::kBreakImpactCount},
      {"breakups at min_diameter (count)", L::kFloorCount}, {"liquid KE change by PBF/solids/XSPH", L::kPbfKinetic},
      {"liquid KE lost by PBF/solids/XSPH (losers only)", L::kPbfLoss}};
  for (auto [name, k] : rows) {
    std::printf("| %s |", name);
    for (auto& r : runs) std::printf(" %.4g |", ledger(*r.second, k));
    std::printf("\n");
  }
  std::printf("| reservoir now |");
  for (auto& r : runs) std::printf(" %.4g |", reservoir(*r.second));
  std::printf("\n| closure residual (rel. to inputs) |");
  for (size_t k = 0; k < runs.size(); ++k) std::printf(" %.1e |", closure(*runs[k].second, e0[k]));
  std::printf("\n");
}

// ------------------------------------------------------------------ experiments
// 1. Velocity decay of single droplets (no gravity, no breakup) against the quadrature of
//    dU/dt = -k(U) U; with C_D = 0.44 (Re > 1000) also against U0 / (1 + a U0 t).
void decay() {
  std::printf("\n## Velocity decay (no gravity, breakup off, dt = 1/240 s)\n\n");
  std::printf("| d | U0 | Re0 | C (a = C/r U^2) | k0 dt | t | U sim | U ref | rel. err | x sim | x ref |\n|---|---|---|---|---|---|---|---|---|---|---|\n");
  for (double d : {10e-6, 50e-6, 200e-6, 1e-3, 4e-3})
    for (double u0 : {1.0, 10.0, 30.0}) {
      auto s = makeSolver();
      noBreakup(*s);
      s->addParcel({0, 0, 100}, {u0, 0, 0}, 1e-6, d);
      double dt = 1.0 / 240, t = 0;
      for (double T : {.05, .25, 1.0}) {
        while (t < T - 1e-9) s->step(dt, Vec3::Zero()), t += dt;
        Spray r = collect(*s);
        auto [u, x] = referenceDecay(d, u0, T);
        double us = r.meanVelocity.x(), xs = r.meanPosition.x();
        std::printf("| %.0f um | %.0f | %.3g | %.3g | %.3g | %.2f | %.5g | %.5g | %.1e | %.4g | %.4g |\n", d * 1e6, u0,
                    kRhoA * u0 * d / kMuA, dragC(u0, d), dragRate(u0, d) * dt, T, us, u, (us - u) / std::max(u, 1e-12), xs, x);
      }
    }
  // Newton regime check of the reference itself
  double d = 4e-3, u0 = 30, a = 3 * kRhoA * .44 / (4 * kRhoW * d), T = .25;
  std::printf("\nNewton check (4 mm, 30 m/s, C_D = 0.44 while Re > 1000): U0/(1+a U0 T) = %.4f, quadrature %.4f m/s\n",
              u0 / (1 + a * u0 * T), referenceDecay(d, u0, T).first);
}

// 2. Terminal velocity from rest under gravity vs Schiller-Naumann and Gunn & Kinzer (1949).
void terminal() {
  std::printf("\n## Terminal velocity (gravity, breakup on, 5 s)\n\n| d | sim | Schiller-Naumann | Gunn-Kinzer | We at v_t |\n|---|---|---|---|---|\n");
  std::vector<std::pair<double, double>> gk = {{.1e-3, .27}, {.5e-3, 2.06}, {1e-3, 4.03}, {2e-3, 6.49}, {3e-3, 8.06}, {5e-3, 9.09}};
  for (auto [d, measured] : gk) {
    auto s = makeSolver();
    s->addFreeSlots(16);
    s->addParcel({0, 0, 500}, Vec3::Zero(), 1e-6, d);
    for (int n = 0; n < 1200; ++n) s->step(1.0 / 240, kGravity);
    Spray r = collect(*s);
    double vt = terminalSpeed(d);
    std::printf("| %.1f mm | %.3f | %.3f | %.2f | %.2f |\n", d * 1e3, -r.meanVelocity.z(), vt, measured, kRhoA * vt * vt * d / kSigma);
  }
}

// 3. Aerodynamic breakup in isolation: one parcel moving through still air, no gravity, no solids.
struct BreakupResult {
  Spray end;
  double d32At[4];
  double dropletsAt[4];
  double uAt[4];
};
void breakupRun(FluidSolver& s, double d0, double u0, double mass, double dt, double T, BreakupResult& out) {
  s.addFreeSlots(1024);
  s.addParcel({0, 0, 100}, {u0, 0, 0}, mass, d0);
  const double marks[4] = {.01, .05, .2, T};
  double t = 0;
  for (int k = 0; k < 4; ++k) {
    while (t < marks[k] - 1e-9) s.step(dt, Vec3::Zero()), t += dt;
    Spray r = collect(s);
    out.d32At[k] = r.d32, out.dropletsAt[k] = r.droplets, out.uAt[k] = r.meanVelocity.norm();
  }
  out.end = collect(s);
}
void breakup() {
  std::printf("\n## Aerodynamic breakup in isolation (no gravity, still air, dt = 1/240 s, 1 s)\n\n");
  std::printf("d_stable(U) = We_c sigma / (rho_a U^2); Pilch-Erdman t_b = 5 d sqrt(rho_w/rho_a) / U.\n\n");
  std::printf("| parcel | d0 | U0 | We0 | d_st(U0) | t_b | d32 @10ms | @50ms | @200ms | @1s | U @1s | d_st(U@1s) | droplets 0 -> 1s | d_min | parcels | size bins %% (<10,20,50,100,200,500um,1,2,5,>5mm) | drag work / KE0 | aero input / KE0 | surface spent / KE0 |\n");
  std::printf("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
  std::vector<std::pair<std::string, std::unique_ptr<FluidSolver>>> keep;
  for (double mass : {1e-4, .5})
    for (double d0 : {2e-3, 4e-3, 8e-3})
      for (double u0 : {10.0, 20.0, 30.0, 50.0}) {
        auto s = makeSolver();
        BreakupResult r;
        breakupRun(*s, d0, u0, mass, 1.0 / 240, 1, r);
        double we = kRhoA * u0 * u0 * d0 / kSigma, ke = .5 * mass * u0 * u0, n0 = mass / (kRhoW * M_PI / 6 * d0 * d0 * d0);
        std::printf("| %s | %.0f mm | %.0f | %.0f | %.2f mm | %.2f ms | %.3g mm | %.3g mm | %.3g mm | %.3g mm | %.2f | %.2f mm | %.3g -> %.3g | %.3g um | %zu | %s | %.3f | %.2e | %.2e |\n",
                    mass > .01 ? "dense 0.5 kg" : "dilute 0.1 g", d0 * 1e3, u0, we, 12 * kSigma / (kRhoA * u0 * u0) * 1e3,
                    5 * d0 * std::sqrt(kRhoW / kRhoA) / u0 * 1e3, r.d32At[0] * 1e3, r.d32At[1] * 1e3, r.d32At[2] * 1e3,
                    r.d32At[3] * 1e3, r.uAt[3], 12 * kSigma / (kRhoA * r.uAt[3] * r.uAt[3]) * 1e3, n0, r.dropletsAt[3],
                    r.end.dMin * 1e6, r.end.parcels, histogram(r.end).c_str(), ledger(*s, L::kDragWork) / ke,
                    ledger(*s, L::kAeroInput) / ke, ledger(*s, L::kSurfaceSpent) / ke);
        if (d0 == 4e-3 && u0 == 30) keep.push_back({mass > .01 ? "dense 4mm 30m/s" : "dilute 4mm 30m/s", std::move(s)});
      }
  std::vector<std::pair<std::string, const FluidSolver*>> runs;
  for (auto& k : keep) runs.push_back({k.first, k.second.get()});
  ledgerTable("Energy ledger, 4 mm at 30 m/s", runs, {0, 0});
  // momentum: total change = drag impulse (no gravity)
  for (auto& k : keep) {
    Spray r = collect(*k.second);
    double m = k.first[0] == 'd' && k.first[1] == 'e' ? .5 : 1e-4;
    Vec3 dp = r.momentum - m * Vec3(30, 0, 0), impulse = ledger3(*k.second, L::kDragImpulse);
    std::printf("%s: mass %.9g kg (start %.9g), momentum change %.6g N s, booked drag impulse %.6g N s, residual %.1e\n",
                k.first.c_str(), r.mass + r.liquid, m, dp.x(), impulse.x(), (dp - impulse).norm() / std::max(impulse.norm(), 1e-30));
    double surface = kSigma * r.area, surface0 = kSigma * 6 * m / (kRhoW * 4e-3);
    std::printf("   surface energy %.5g J (start %.5g): change %.5g vs spent %.5g + uncharged %.5g - freed %.5g = %.5g\n", surface,
                surface0, surface - surface0, ledger(*k.second, L::kSurfaceSpent), ledger(*k.second, L::kSurfaceUncharged),
                ledger(*k.second, L::kSurfaceFreed),
                ledger(*k.second, L::kSurfaceSpent) + ledger(*k.second, L::kSurfaceUncharged) - ledger(*k.second, L::kSurfaceFreed));
  }
}

// 4. Vacuum: no air, so no drag and no aerodynamic energy.
void vacuum() {
  auto s = makeSolver();
  s->spray.airDensity = 0, s->spray.airViscosity = 0;
  BreakupResult r;
  breakupRun(*s, 4e-3, 30, 1e-4, 1.0 / 240, 1, r);
  std::printf("\n## Vacuum (4 mm, 30 m/s, 1 s): d32 %.3g mm, parcels %zu, speed %.4f m/s, drag work %.3g J, aero input %.3g J, breakups %g\n",
              r.end.d32 * 1e3, r.end.parcels, r.uAt[3], ledger(*s, L::kDragWork), ledger(*s, L::kAeroInput),
              ledger(*s, L::kBreakAeroCount) + ledger(*s, L::kBreakImpactCount));
}

// 5. Timestep sensitivity of the isolated breakup.
void timestep() {
  std::printf("\n## Timestep sensitivity (4 mm, 30 m/s, 1 s)\n\n| parcel | dt | d32 @10ms | @50ms | @200ms | @1s | U @1s | droplets @1s | aero input / KE0 |\n|---|---|---|---|---|---|---|---|---|\n");
  for (double mass : {1e-4, .5})
    for (double steps : {120.0, 240.0, 480.0, 960.0}) {
      auto s = makeSolver();
      BreakupResult r;
      breakupRun(*s, 4e-3, 30, mass, 1 / steps, 1, r);
      std::printf("| %s | 1/%.0f | %.3g mm | %.3g mm | %.3g mm | %.3g mm | %.2f | %.4g | %.2e |\n", mass > .01 ? "dense" : "dilute", steps,
                  r.d32At[0] * 1e3, r.d32At[1] * 1e3, r.d32At[2] * 1e3, r.d32At[3] * 1e3, r.uAt[3], r.dropletsAt[3],
                  ledger(*s, L::kAeroInput) / (.5 * mass * 900));
    }
}

// 6. Dense parcel vs the same mass spread over parcels far apart: drag work and deceleration.
void shielding() {
  std::printf("\n## Dense parcel vs dilute parcels (1 mm droplets, 10 m/s, breakup off, 0.2 s)\n\n");
  std::printf("| layout | alpha_w (kernel) | mass loading rho_w alpha / rho_a | U @0.2s | U single droplet ref | drag work / KE0 |\n|---|---|---|---|---|---|\n");
  for (double mass : {1e-5, 1e-3, .05, .5}) {
    auto s = makeSolver();
    noBreakup(*s);
    s->addParcel({0, 0, 100}, {10, 0, 0}, mass, 1e-3);
    s->step(1.0 / 240, Vec3::Zero());
    double alpha = s->densities()[0] / kRhoW;  // spray density = all water around it (kernel)
    for (int n = 1; n < 48; ++n) s->step(1.0 / 240, Vec3::Zero());
    Spray r = collect(*s);
    std::printf("| one parcel %.0e kg | %.3g | %.3g | %.4f | %.4f | %.4f |\n", mass, alpha, kRhoW * alpha / kRhoA, r.meanVelocity.x(),
                referenceDecay(1e-3, 10, .2).first, ledger(*s, L::kDragWork) / (.5 * mass * 100));
  }
}

// Dense parcels: every droplet of a parcel sees the free air. How dense is the spray actually?
// alpha = kernel volume fraction of all water at the parcel, phi = rho_w alpha / (rho_a (1 - alpha))
// the mass loading of its air, X = 3/4 C_D alpha / (1 - alpha) h / d the drag optical depth of a
// cloud of size h (X > 1: the droplets inside shield each other and drag their air along, as far
// as their momentum allows: the cloud air reaches at most phi / (1 + phi) of their speed).
void cloudReport(const char* name, const FluidSolver& s, double h) {
  std::vector<std::pair<double, double>> X, A;  // (value, mass)
  double total = 0, above1 = 0, above10 = 0, loaded = 0;
  for (size_t i = 0; i < s.size(); ++i) {
    if (!s.isSpray(i)) continue;
    double m = s.masses()[i], d = s.diameters()[i], u = s.velocities()[i].norm();
    double alpha = std::min(s.densities()[i] / kRhoW, .9), re = std::max(kRhoA * u * d / kMuA, 1e-3);
    double cd = 24 / re * dragFactor(re), x = .75 * cd * alpha / (1 - alpha) * h / d, phi = kRhoW * alpha / (kRhoA * (1 - alpha));
    X.push_back({x, m}), A.push_back({alpha, m});
    total += m, above1 += x > 1 ? m : 0, above10 += x > 10 ? m : 0, loaded += phi > 1 ? m : 0;
  }
  if (total <= 0) return;
  auto quantile = [&](std::vector<std::pair<double, double>> v, double q) {
    std::sort(v.begin(), v.end());
    double acc = 0;
    for (auto& e : v)
      if ((acc += e.second) >= q * total) return e.first;
    return v.back().first;
  };
  std::printf("| %s | %.3g / %.3g / %.3g | %.3g / %.3g / %.3g | %.2f | %.2f | %.2f |\n", name, quantile(A, .1), quantile(A, .5),
              quantile(A, .9), quantile(X, .1), quantile(X, .5), quantile(X, .9), loaded / total, above1 / total, above10 / total);
}
const char* kCloudHeader =
    "\n| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |\n|---|---|---|---|---|---|\n";

// Liquid scenes: report conversion, sizes and the ledger.
void liquidReport(const char* name, FluidSolver& s, double before, double e0) {
  Spray r = collect(s);
  std::printf("| %s | %.4g | %.3g | %.3g | %.3g | %.3g mm | %.3g um | %zu | %s | %.4g | %.4g | %.4g | %.4g | %.1e | %.1e |\n", name,
              r.liquid + r.mass, (r.mass) / (r.liquid + r.mass), r.mist / std::max(r.mass, 1e-30), r.droplets, r.d32 * 1e3,
              r.dMin * 1e6, r.parcels, histogram(r).c_str(), ledger(s, L::kShedAeroMass), ledger(s, L::kShedImpactMass),
              ledger(s, L::kDetachMass), ledger(s, L::kBreakAeroCount) + ledger(s, L::kBreakImpactCount),
              (s.sprayStats().total() - before) / before, closure(s, e0));
}
const char* kLiquidHeader =
    "| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n";

// A column of n x n particles stretched by a velocity ramp. 3 x 3 (one particle around the axis)
// is below what PBF resolves: whether it beads or dilutes is decided by the cohesion term, which
// is scaled with (dt / dt_ref)^3 (FluidSolver::Tuning), so its spray depends strongly on dt; wider
// columns do not (docs/validation/spray_drag/README.md, "Stretched jet").
void jet() {
  std::printf("\n## Stretched jet in still air (8-16 m/s, no gravity, 0.2 s)\n\n%s", kLiquidHeader);
  for (int half : {1, 2, 3})
    for (double steps : {240.0, 480.0, 960.0}) {
      auto s = makeSolver(.1);
      s->addFreeSlots(20000);
      double sp = s->particleSpacing();
      for (double x = 0; x < 1; x += sp)
        for (int y = -half; y <= half; ++y)
          for (int z = -half; z <= half; ++z) s->addParticle({x, y * sp, 50 + z * sp}, {8 + 8 * x, 0, 0});
      double before = s->sprayStats().total();
      for (int n = 0; n < int(.2 * steps + .5); ++n) s->step(1 / steps, Vec3::Zero());
      char name[64];
      std::snprintf(name, sizeof name, "%dx%d jet h=0.1 dt=1/%.0f", 2 * half + 1, 2 * half + 1, steps);
      liquidReport(name, *s, before, 0);
    }
}
void addPool(FluidSolver& s, double depth) {
  s.setGround(0);
  s.addSolid({{-0.4, -0.4, 0}, {0.4, 0.4, 0.15}});
  s.addSolid({{-0.4, -0.4, 0.15}, {-0.25, 0.4, 0.8}});
  s.addSolid({{0.25, -0.4, 0.15}, {0.4, 0.4, 0.8}});
  s.addSolid({{-0.25, -0.4, 0.15}, {0.25, -0.25, 0.8}});
  s.addSolid({{-0.25, 0.25, 0.15}, {0.25, 0.4, 0.8}});
  double sp = s.particleSpacing();
  for (double x = -0.25 + sp / 2; x < 0.25; x += sp)
    for (double y = -0.25 + sp / 2; y < 0.25; y += sp)
      for (double z = 0.15 + sp / 2; z < 0.15 + depth; z += sp) s.addParticle({x, y, z});
}
void pool() {
  std::printf("\n## Jet into a pool (5 m/s down, 1 s, h = 0.1)\n\n%s", kLiquidHeader);
  for (double speed : {5.0, 10.0}) {
    auto s = makeSolver();
    addPool(*s, .1);
    s->addFreeSlots(4000);
    double before = 0, sp = s->particleSpacing();
    for (int n = 0; n < 240; ++n) {
      if (n < 60 && n % 2 == 0)
        for (double x = -.05; x <= .05; x += sp)
          for (double y = -.05; y <= .05; y += sp) s->addParticle({x, y, .7}, {0, 0, -speed});
      if (n == 59) before = s->sprayStats().total();
      s->step(1.0 / 240, kGravity);
    }
    char name[64];
    std::snprintf(name, sizeof name, "%s, %.0f m/s jet", gpu ? "GPU" : "CPU", speed);
    liquidReport(name, *s, before, 0);
    if (speed == 10) {
      ledgerTable("Energy ledger, jet into a pool at 10 m/s", {{name, s.get()}}, {0});
      std::printf("%s", kCloudHeader);
      cloudReport(name, *s, .1);
      std::printf("\n%s", kLiquidHeader);
    }
  }
}
// Closed fountain (drain + pump) at h = 0.1 and 0.05, 3 s.
void fountain(bool resolution) {
  std::printf("\n## Closed fountain (3 s)\n\n%s", kLiquidHeader);
  std::vector<double> hs = resolution ? std::vector<double>{.1, .05} : std::vector<double>{.1};
  for (double h : hs)
    for (double speed : {3.0, 6.0}) {
      auto s = makeSolver(h);
      s->setGround(0);
      s->addSolid({{-0.4, -0.4, 0}, {-0.05, 0.4, 0.15}});
      s->addSolid({{0.05, -0.4, 0}, {0.4, 0.4, 0.15}});
      s->addSolid({{-0.4, -0.4, 0.15}, {-0.25, 0.4, 0.8}});
      s->addSolid({{0.25, -0.4, 0.15}, {0.4, 0.4, 0.8}});
      s->addSolid({{-0.25, -0.4, 0.15}, {0.25, -0.25, 0.8}});
      s->addSolid({{-0.25, 0.25, 0.15}, {0.25, 0.4, 0.8}});
      s->setDrain({{-0.05, -0.4, -1}, {0.05, 0.4, 0.1}});
      double sp = s->particleSpacing();
      for (double x = -0.25 + sp / 2; x < 0.25; x += sp)
        for (double y = -0.25 + sp / 2; y < 0.25; y += sp)
          for (double z = 0.15 + sp / 2; z < 0.3; z += sp) s->addParticle({x, y, z});
      s->addFreeSlots(size_t(4000 * std::pow(.1 / h, 3)));
      double before = s->sprayStats().total();
      fft::Fountain jet;
      jet.nozzle = {0, 0, .45}, jet.speed = speed, jet.radius = .05;
      fft::FountainEmitter pump(jet, sp);
      for (int n = 0; n < 720; ++n) {
        pump.update(*s, 1.0 / 240);
        s->step(1.0 / 240, kGravity);
      }
      char name[64];
      std::snprintf(name, sizeof name, "%s h=%.2f %.0f m/s", gpu ? "GPU" : "CPU", h, speed);
      liquidReport(name, *s, before, 0);
      if (h == .1 && speed == 6) ledgerTable("Energy ledger, closed fountain h = 0.1, 6 m/s, 3 s", {{name, s.get()}}, {0});
      if (speed == 6) {
        std::printf("%s", kCloudHeader);
        cloudReport(name, *s, h);
        std::printf("\n%s", kLiquidHeader);
      }
    }
}

// 8. Which pathway makes the spray: the same jet into a pool with the impact energy (eta_c) and/or
//    the impact-sized targets (K_crit) switched off. Diagnostic only, not a calibration.
void cause() {
  std::printf("\n## Cause: jet into a pool with pathways switched off (1 s, h = 0.1)\n\n%s", kLiquidHeader);
  for (double speed : {6.0, 15.0})
    for (int variant = 0; variant < 4; ++variant) {
      auto s = makeSolver();
      if (variant & 1) s->spray.collisionEfficiency = 0;
      if (variant & 2) s->spray.splashCritical = 1e30;
      addPool(*s, .1);
      s->addFreeSlots(4000);
      double before = 0, sp = s->particleSpacing();
      for (int n = 0; n < 240; ++n) {
        if (n < 60 && n % 2 == 0)
          for (double x = -.05; x <= .05; x += sp)
            for (double y = -.05; y <= .05; y += sp) s->addParticle({x, y, .7}, {0, 0, -speed});
        if (n == 59) before = s->sprayStats().total();
        s->step(1.0 / 240, kGravity);
      }
      const char* names[] = {"all on", "eta_c = 0", "no impact targets", "eta_c = 0, no impact targets"};
      char name[96];
      std::snprintf(name, sizeof name, "%s %.0f m/s, %s", gpu ? "GPU" : "CPU", speed, names[variant]);
      liquidReport(name, *s, before, 0);
    }
}

// 7. Size scales at the speeds of our scenes (analytic, from the model's own closures).
void sizes() {
  std::printf("\n## Droplet size scales vs relative / impact speed\n\n");
  std::printf("| U m/s | d_stable (We_c=12) | t_b of d_max drop (PE, T=5) | d_energy, eta_a of 1/2 U^2 | d_splash (K=657) | d_energy, eta_c of 1/2 U^2 | tau_p(d_splash) | stop dist. d_splash | tau_p(20um) | stop dist. 20um |\n|---|---|---|---|---|---|---|---|---|---|\n");
  for (double u : {2.0, 5.0, 10.0, 15.0, 20.0, 30.0}) {
    double dst = 12 * kSigma / (kRhoA * u * u), dsp = splashSize(u);
    double de = 6 * kSigma / (kRhoW * .01 * .5 * u * u), dc = 6 * kSigma / (kRhoW * .05 * .5 * u * u);
    auto tau = [](double d) { return kRhoW * d * d / (18 * kMuA); };
    double stopSplash = referenceDecay(dsp, u, 5).second, stop20 = referenceDecay(20e-6, u, 5).second;
    std::printf("| %.0f | %.3g mm | %.3g ms | %.3g mm | %.3g um | %.3g um | %.3g ms | %.3g m | %.3g ms | %.3g m |\n", u, dst * 1e3,
                5 * 8.1e-3 * std::sqrt(kRhoW / kRhoA) / u * 1e3, de * 1e3, dsp * 1e6, dc * 1e6, tau(dsp) * 1e3, stopSplash,
                tau(20e-6) * 1e3, stop20);
  }
}
}  // namespace

// 9. Surface tension (CSF, SprayKernels S2) on sparse and resolved liquid: each case runs twice,
//    sigma on and sigma ~ 0 (vacuum, no gravity, no breakup), so the difference is the tension's
//    own effect. kappa_eff = |dv| m / (dt sigma A) is the curvature the kick implies; a closed free
//    surface should get no net force (net / sum: share of the per-particle forces that does not
//    cancel), and its kinetic energy can only come from surface energy sigma dA.
void tension() {
  const double kDt = 1.0 / 240;
  std::printf("\n## Surface tension on sparse and resolved liquid (vacuum, no gravity)\n");
  auto make = [](double sigma, bool ground) {
    auto s = makeSolver(.1);
    noBreakup(*s);
    s->spray.airViscosity = 0, s->spray.airDensity = 0;
    s->spray.surfaceTension = sigma;
    s->spray.curvatureBound = 0;  // the estimator as it is, without the bound (see curvature())
    if (ground) s->setGround(0);
    return s;
  };
  std::printf("\nFirst kick of a pair (applied in step 2), h = 0.1 (spacing 0.05 m):\n\n"
              "| pair | separation / spacing | kick dv (m/s) | kappa_eff (1/m) | 2/R of the pair's sphere | A / (pi d^2) | net / sum |\n|---|---|---|---|---|---|---|\n");
  for (bool ground : {false, true})
    for (double f : {.0005, .002, .01, .05, .1, .25, .5, 1.0, 1.5}) {
      auto on = make(.072, ground), off = make(1e-12, ground);
      double sp = on->particleSpacing(), z = ground ? sp / 2 : 50;
      for (auto* s : {on.get(), off.get()}) s->addParticle({0, 0, z}), s->addParticle({f * sp, 0, z});
      for (int n = 0; n < 2; ++n) on->step(kDt, Vec3::Zero()), off->step(kDt, Vec3::Zero());
      double kick = 0, kappa = 0, area = 0;
      Vec3 net = Vec3::Zero();
      double sum = 0;
      for (size_t i = 0; i < 2; ++i) {
        Vec3 dv = on->velocities()[i] - off->velocities()[i];
        double m = on->particleMass();
        kick = std::max(kick, dv.norm());
        area = std::max<double>(area, on->exposedAreas()[i]);
        if (on->exposedAreas()[i] > 0) kappa = std::max(kappa, dv.norm() * m / (kDt * .072 * on->exposedAreas()[i]));
        net += m * dv, sum += m * dv.norm();
      }
      double d = on->diameters()[0], R = std::cbrt(2.0) * d / 2;
      std::printf("| %s | %.4g | %.3g | %.3g | %.3g | %.2f | %.2f |\n", ground ? "on the ground" : "in the air", f, kick, kappa,
                  2 / R, area / (M_PI * d * d), sum > 0 ? net.norm() / sum : 0);
    }
  std::printf("\nResolved blobs, 0.5 s (net momentum and kinetic energy that sigma adds; sigma dA released):\n\n"
              "| blob | particles | net / sum of tension impulses | KE(sigma) - KE(0) (J) | sigma (A0 - A) (J) | max kick (m/s) |\n|---|---|---|---|---|---|\n");
  auto blob = [](FluidSolver& s, int shape) {
    double sp = s.particleSpacing();
    int count = 0;
    for (int i = -6; i <= 6; ++i)
      for (int j = -6; j <= 6; ++j)
        for (int k = -6; k <= 6; ++k) {
          Vec3 o = sp * Vec3(i, j, k);
          bool in = shape == 0 ? o.norm() <= .15 : shape == 1 ? std::max({std::abs(o.x()), std::abs(o.y()), std::abs(o.z())}) <= .1
                                                              : std::pow(o.x() / .25, 2) + std::pow(o.y() / .1, 2) + std::pow(o.z() / .1, 2) <= 1;
          if (in) s.addParticle(Vec3(0, 0, 50) + o), ++count;
        }
    return count;
  };
  // Long run: momentum (no external force: PBF and XSPH conserve it pairwise, so the total is
  // what the tension adds) and E = KE + sigma A, which only dissipation should change.
  // The lattice start is not at rest density: PBF releases that first (tens of J), so E is
  // measured from 0.5 s on, after it has settled.
  std::vector<std::string> longRows;
  const char* blobNames[] = {"ball R = 0.15 m", "cube 0.2 m", "ellipsoid 0.5 x 0.2 x 0.2 m"};
  for (int shape = 0; shape < 3; ++shape) {
    double pMax[2] = {0, 0}, e0 = 0, eMax = 0, eEnd = 0, keEnd = 0;
    for (int run = 0; run < 2; ++run) {
      auto s = make(run == 0 ? .072 : 1e-12, false);
      blob(*s, shape);
      double mass = 0;
      for (int n = 0; n < int(2.5 / kDt); ++n) {
        s->step(kDt, Vec3::Zero());
        double ke = 0, area = 0;
        Vec3 p = Vec3::Zero();
        mass = 0;
        for (size_t i = 0; i < s->size(); ++i) {
          ke += .5 * s->masses()[i] * s->velocities()[i].squaredNorm(), area += s->exposedAreas()[i];
          p += s->masses()[i] * s->velocities()[i], mass += s->masses()[i];
        }
        pMax[run] = std::max(pMax[run], p.norm() / mass);
        if (run == 1) continue;
        double e = ke + .072 * area, t = (n + 1) * kDt;
        if (n + 1 == int(.5 / kDt)) e0 = e, eMax = e;
        if (t > .5) eMax = std::max(eMax, e);
        eEnd = e, keEnd = ke;
      }
    }
    char row[256];
    std::snprintf(row, sizeof row, "| %s | %.4g | %.4g | %.4g | %.3g | %.3g | %.3g |\n", blobNames[shape], e0, eMax, eEnd, keEnd, pMax[0], pMax[1]);
    longRows.push_back(row);
  }
  for (int shape = 0; shape < 3; ++shape) {
    auto on = make(.072, false), off = make(1e-12, false);
    double sp = on->particleSpacing();
    int count = 0;
    for (auto* s : {on.get(), off.get()}) {
      count = 0;
      for (int i = -6; i <= 6; ++i)
        for (int j = -6; j <= 6; ++j)
          for (int k = -6; k <= 6; ++k) {
            Vec3 o = sp * Vec3(i, j, k);
            bool in = shape == 0 ? o.norm() <= .15 : shape == 1 ? std::max({std::abs(o.x()), std::abs(o.y()), std::abs(o.z())}) <= .1
                                                                : std::pow(o.x() / .25, 2) + std::pow(o.y() / .1, 2) + std::pow(o.z() / .1, 2) <= 1;
            if (in) s->addParticle(Vec3(0, 0, 50) + o), ++count;
          }
    }
    double a0 = 0, impulse = 0, kick = 0;
    Vec3 net = Vec3::Zero();
    on->step(kDt, Vec3::Zero()), off->step(kDt, Vec3::Zero());
    for (size_t i = 0; i < on->size(); ++i) a0 += on->exposedAreas()[i];
    std::vector<Vec3> prevOn = on->velocities(), prevOff = off->velocities();
    for (int n = 1; n < int(.5 / kDt); ++n) {
      on->step(kDt, Vec3::Zero()), off->step(kDt, Vec3::Zero());
      for (size_t i = 0; i < on->size(); ++i) {
        Vec3 dv = (on->velocities()[i] - prevOn[i]) - (off->velocities()[i] - prevOff[i]);
        net += on->masses()[i] * dv, impulse += on->masses()[i] * dv.norm(), kick = std::max(kick, dv.norm());
      }
      prevOn = on->velocities(), prevOff = off->velocities();
    }
    double a1 = 0, keOn = 0, keOff = 0;
    for (size_t i = 0; i < on->size(); ++i) {
      a1 += on->exposedAreas()[i];
      keOn += .5 * on->masses()[i] * on->velocities()[i].squaredNorm();
      keOff += .5 * off->masses()[i] * off->velocities()[i].squaredNorm();
    }
    const char* names[] = {"ball R = 0.15 m", "cube 0.2 m", "ellipsoid 0.5 x 0.2 x 0.2 m"};
    std::printf("| %s | %d | %.3g | %.3g | %.3g | %.3g |\n", names[shape], count, impulse > 0 ? net.norm() / impulse : 0, keOn - keOff,
                .072 * (a0 - a1), kick);
  }
  std::printf("\nSame blobs, 2.5 s: E = KE + sigma A (J) at 0.5 s (settled), its maximum after that and at the end;\n"
              "largest centre-of-mass speed |P| / M (m/s) with sigma and with sigma ~ 0 (PBF alone):\n\n"
              "| blob | E at 0.5 s | E max after | E end | KE end | max |P|/M, sigma | max |P|/M, sigma ~ 0 |\n|---|---|---|---|---|---|---|\n");
  for (auto& r : longRows) std::printf("%s", r.c_str());
}

// 10. The curvature bound |kappa| <= C_kappa / h (Spray::curvatureBound; C_kappa = 0: none).
//     Read from the tension itself (tensionAccelerations, a = -sigma kappa A n / m, applied in the
//     next step as v += dt a): kappa = |a| m / (sigma A), kick = |a| dt, net = |sum m a| / sum m |a|,
//     and the work W = sum 1/2 m (|v + dt a|^2 - |v|^2) the kicks do (vacuum, no gravity, no breakup).
namespace {
const double kBounds[] = {0, 2, 4, 6.45};
std::unique_ptr<FluidSolver> tensionSolver(double h, double sigma, double bound, bool ground) {
  auto s = makeSolver(h);
  noBreakup(*s);
  s->spray.airViscosity = 0, s->spray.airDensity = 0;
  s->spray.surfaceTension = sigma, s->spray.curvatureBound = bound;
  if (ground) s->setGround(0);
  return s;
}
double totalArea(const FluidSolver& s) {
  double a = 0;
  for (size_t i = 0; i < s.size(); ++i)
    if (s.isActive(i)) a += s.exposedAreas()[i];
  return a;
}
std::string boundName(double bound) {
  char b[16];
  std::snprintf(b, sizeof b, "%.3g", bound);
  return bound > 0 ? b : "none";
}
// What the tension does in one step (read after the step; applied in the next).
struct TensionStep {
  double kappa = 0, kick = 0, work = 0, net = 0, at = 0, surface = 0;
};
TensionStep tensionStep(const FluidSolver& s, double dt, double sigma, double bound) {
  TensionStep r;
  Vec3 net = Vec3::Zero();
  double sum = 0, limit = bound > 0 ? bound / (2 * s.particleSpacing()) : 1e30;
  for (size_t i = 0; i < s.size(); ++i) {
    if (!s.isActive(i)) continue;
    auto t = s.tensionAccelerations()[i];
    Vec3 a(t.x, t.y, t.z), v = s.velocities()[i];
    double m = s.masses()[i], A = s.exposedAreas()[i];
    net += m * a, sum += m * a.norm();
    r.kick = std::max(r.kick, a.norm() * dt);
    r.work += .5 * m * ((v + dt * a).squaredNorm() - v.squaredNorm());
    if (A <= 0) continue;
    double kappa = a.norm() * m / (sigma * A);
    r.kappa = std::max(r.kappa, kappa), ++r.surface;
    if (kappa >= .99 * limit) ++r.at;
  }
  r.net = sum > 0 ? net.norm() / sum : 0;
  return r;
}
// Pairs, triangles and tetrahedra of side f spacings, f from 5e-4 to 1, for 0.25 s.
void sparseClusters() {
  std::printf("\n### Sparse clusters (0.25 s; maxima over sides 0.0005-1 spacing)\n\n"
              "W = work of the tension kicks over the run, against the surface energy sigma A the cluster has in step 1;\n"
              "net = |sum m a| / sum m |a| (largest of any step).\n\n"
              "| cluster | where | h | dt | C_kappa | C_kappa / h (1/m) | max kappa (1/m) | max kick (m/s) | max W (J) | max W / (sigma A) | max net |\n"
              "|---|---|---|---|---|---|---|---|---|---|---|\n");
  const char* names[] = {"pair", "triangle", "tetrahedron"};
  // The CPU (slow for these tiny systems) only cross-checks h = 0.1, dt = 1/240; --gpu sweeps h and dt.
  std::vector<double> hs = gpu ? std::vector<double>{.1, .05} : std::vector<double>{.1};
  std::vector<double> stepRates = gpu ? std::vector<double>{240, 960} : std::vector<double>{240};
  for (int shape = 0; shape < 3; ++shape)
    for (bool ground : {false, true})
      for (double h : hs)
        for (double steps : stepRates)
          for (double bound : kBounds) {
            double dt = 1 / steps, kappaMax = 0, kickMax = 0, workMax = 0, ratioMax = 0, netMax = 0;
            for (double f : {.0005, .002, .01, .05, .1, .25, .5, 1.0}) {
              auto s = tensionSolver(h, kSigma, bound, ground);
              double sp = s->particleSpacing(), a = f * sp, z = ground ? sp / 2 : 50;
              std::vector<Vec3> points = {{0, 0, 0}, {a, 0, 0}};
              if (shape >= 1) points.push_back({a / 2, a * std::sqrt(3.0) / 2, 0});
              if (shape == 2) points.push_back({a / 2, a * std::sqrt(3.0) / 6, a * std::sqrt(2.0 / 3)});
              for (const Vec3& p : points) s->addParticle(p + Vec3(0, 0, z));
              double area = 0, work = 0;
              for (int n = 0, count = int(.25 * steps + .5); n < count; ++n) {
                s->step(dt, Vec3::Zero());
                if (n == 0) area = totalArea(*s);
                TensionStep t = tensionStep(*s, dt, kSigma, bound);
                kappaMax = std::max(kappaMax, t.kappa), kickMax = std::max(kickMax, t.kick), netMax = std::max(netMax, t.net);
                work += t.work;
              }
              workMax = std::max(workMax, work);
              if (area > 0) ratioMax = std::max(ratioMax, work / (kSigma * area));
            }
            std::printf("| %s | %s | %.2f | 1/%.0f | %s | %.3g | %.3g | %.3g | %.3g | %.3g | %.2g |\n", names[shape], ground ? "ground" : "air", h,
                        steps, boundName(bound).c_str(), bound > 0 ? bound / h : 0.0, kappaMax, kickMax, workMax, ratioMax, netMax);
          }
}
int addBlob(FluidSolver& s, int shape) {
  double sp = s.particleSpacing();
  int count = 0, r = int(std::ceil(.25 / sp));
  for (int i = -r; i <= r; ++i)
    for (int j = -r; j <= r; ++j)
      for (int k = -r; k <= r; ++k) {
        Vec3 o = sp * Vec3(i, j, k);
        bool in = shape == 0 ? o.norm() <= .15 : shape == 1 ? std::max({std::abs(o.x()), std::abs(o.y()), std::abs(o.z())}) <= .1
                                                            : std::pow(o.x() / .25, 2) + std::pow(o.y() / .1, 2) + std::pow(o.z() / .1, 2) <= 1;
        if (in) s.addParticle(Vec3(0, 0, 50) + o), ++count;
      }
  return count;
}
// Resolved blobs at sigma = 0.072 (0.5 s): does the bound change what the tension does?
void resolvedBlobs() {
  std::printf("\n### Resolved blobs (sigma = 0.072, 0.5 s, dt = 1/240)\n\n"
              "at bound: surface particles with kappa >= 0.99 C_kappa / h in step 1 / all surface particles; kappa 1st: largest in step 1;\n"
              "W = work of the tension kicks; sigma (A1 - A) = surface energy released (A1 after step 1).\n\n"
              "| blob | h | particles | C_kappa | at bound | kappa 1st (1/m) | max kappa (1/m) | max kick (m/s) | max net | W (J) | sigma (A1 - A) (J) |\n"
              "|---|---|---|---|---|---|---|---|---|---|---|\n");
  const char* names[] = {"ball R = 0.15 m", "cube 0.2 m", "ellipsoid 0.5 x 0.2 x 0.2 m"};
  const double dt = 1.0 / 240;
  for (int shape = 0; shape < 3; ++shape)
    for (double h : {.1, .05})
      for (double bound : kBounds) {
        auto s = tensionSolver(h, kSigma, bound, false);
        int count = addBlob(*s, shape);
        double a1 = 0, work = 0, kappa = 0, kick = 0, net = 0;
        TensionStep first;
        for (int n = 0; n < int(.5 / dt); ++n) {
          s->step(dt, Vec3::Zero());
          TensionStep t = tensionStep(*s, dt, kSigma, bound);
          if (n == 0) a1 = totalArea(*s), first = t;
          kappa = std::max(kappa, t.kappa), kick = std::max(kick, t.kick), net = std::max(net, t.net), work += t.work;
        }
        std::printf("| %s | %.2f | %d | %s | %.0f / %.0f | %.3g | %.3g | %.3g | %.2g | %.3g | %.3g |\n", names[shape], h, count, boundName(bound).c_str(),
                    first.at, first.surface, first.kappa, kappa, kick, net, work, kSigma * (a1 - totalArea(*s)));
      }
}
// Legitimate tension: an ellipsoid with sigma x 100 (capillary time ~0.4 s) relaxes towards a
// ball; a bound that suppresses resolved tension slows that. Axis ratio = sqrt(<x^2> / <y^2>).
void capillaryRelaxation() {
  std::printf("\n### Capillary relaxation of the ellipsoid 0.5 x 0.2 x 0.2 m, sigma = 7.2 N/m (x 100)\n\n"
              "Axis ratio sqrt(<x^2> / <y^2>) (2.5 at the start, 1 for a ball); sigma ~ 0 gives the PBF-only reference.\n\n"
              "| h | dt | C_kappa | 0.25 s | 0.5 s | 1 s | 1.5 s |\n|---|---|---|---|---|---|---|\n");
  for (double h : {.1, .05})
    for (double steps : {240.0, 960.0})
      for (double bound : {-1.0, 0.0, 2.0, 4.0, 6.45}) {
        auto s = tensionSolver(h, bound < 0 ? 1e-12 : 7.2, std::max(bound, 0.0), false);
        addBlob(*s, 2);
        std::string row;
        int count = int(1.5 * steps + .5);
        for (int n = 1; n <= count; ++n) {
          s->step(1 / steps, Vec3::Zero());
          double t = n / steps;
          if (std::abs(t - .25) > .5 / steps && std::abs(t - .5) > .5 / steps && std::abs(t - 1) > .5 / steps && n != count) continue;
          Vec3 c = Vec3::Zero();
          double m = 0, xx = 0, yy = 0;
          for (size_t i = 0; i < s->size(); ++i) c += s->masses()[i] * s->positions()[i], m += s->masses()[i];
          c /= m;
          for (size_t i = 0; i < s->size(); ++i) {
            Vec3 d = s->positions()[i] - c;
            xx += s->masses()[i] * d.x() * d.x(), yy += s->masses()[i] * d.y() * d.y();
          }
          char cell[32];
          std::snprintf(cell, sizeof cell, " %.3f |", std::sqrt(xx / yy));
          row += cell;
        }
        std::printf("| %.2f | 1/%.0f | %s |%s\n", h, steps,
                    bound < 0 ? "sigma ~ 0" : boundName(bound).c_str(), row.c_str());
      }
}
// The scenes: does the bound change the energy that reaches the fragmentation reservoir?
// Kicks = liquid particles per second whose velocity changes by more than 1 m/s beyond gravity in one step.
void sceneEnergy() {
  std::printf("\n### Scenes and the stretched jet, without and with the bound\n\n"
              "| run | C_kappa | spray mass fraction | droplets | liquid impact input (J) | solid impact input (J) | aero input (J) | splash input (J) | surface spent (J) | kicks > 1 m/s per s | max liquid speed (m/s) |\n"
              "|---|---|---|---|---|---|---|---|---|---|---|\n");
  auto report = [](const char* name, double bound, FluidSolver& s, double kicks, double seconds, double vmax) {
    Spray r = collect(s);
    std::printf("| %s | %s | %.3g | %.3g | %.4g | %.4g | %.4g | %.4g | %.4g | %.3g | %.3g |\n", name, boundName(bound).c_str(),
                r.mass / std::max(r.mass + r.liquid, 1e-30), r.droplets, ledger(s, L::kLiquidImpactInput), ledger(s, L::kSolidImpactInput),
                ledger(s, L::kAeroInput), ledger(s, L::kSplashInput), ledger(s, L::kSurfaceSpent), kicks / seconds, vmax);
  };
  auto watch = [](FluidSolver& s, const Vec3& g, double dt, std::vector<Vec3>& prev, std::vector<char>& wasLiquid, double& kicks, double& vmax) {
    for (size_t i = 0; i < s.size() && i < prev.size(); ++i) {
      if (!s.isActive(i)) continue;
      double v = s.velocities()[i].norm();
      vmax = std::max(vmax, v);
      if (wasLiquid[i] && (s.velocities()[i] - prev[i] - dt * g).norm() > 1) ++kicks;
    }
    prev = s.velocities();
    wasLiquid.assign(s.size(), 0);
    for (size_t i = 0; i < s.size(); ++i) wasLiquid[i] = s.isActive(i);
  };
  for (const char* file : {"fountain_spray.json", "waterfall_spray.json"})
    for (double bound : {0.0, 6.45}) {
      fft::FluidScene scene = fft::loadFluidScene(std::string(FFT_SOURCE_DIR) + "/scenes/" + file);
      scene.spray.curvatureBound = bound;
      scene.spray.ledger = true;
      fft::FluidSimulation sim(scene, gpu ? FluidSolver::Device::Gpu : FluidSolver::Device::Cpu);
      const double seconds = 4;
      std::vector<Vec3> prev;
      std::vector<char> wasLiquid;
      double kicks = 0, vmax = 0;
      while (sim.time() < seconds - 1e-9) {
        sim.step();
        if (sim.time() > 1) watch(*sim.solver, scene.gravity, scene.timestep, prev, wasLiquid, kicks, vmax);
        else prev = sim.solver->velocities(), wasLiquid.assign(sim.solver->size(), 0);
      }
      char name[96];
      std::snprintf(name, sizeof name, "%s %s, 4 s (kicks from 1 s)", gpu ? "GPU" : "CPU", file);
      report(name, bound, *sim.solver, kicks, seconds - 1, vmax);
    }
  for (int half : {1, 2})
    for (double steps : {240.0, 960.0})
      for (double bound : {0.0, 6.45}) {
        auto s = makeSolver(.1);
        s->spray.curvatureBound = bound;
        s->addFreeSlots(20000);
        double sp = s->particleSpacing();
        for (double x = 0; x < 1; x += sp)
          for (int y = -half; y <= half; ++y)
            for (int z = -half; z <= half; ++z) s->addParticle({x, y * sp, 50 + z * sp}, {8 + 8 * x, 0, 0});
        std::vector<Vec3> prev = s->velocities();
        std::vector<char> wasLiquid(s->size(), 1);
        double kicks = 0, vmax = 0;
        for (int n = 0; n < int(.2 * steps + .5); ++n) {
          s->step(1 / steps, Vec3::Zero());
          watch(*s, Vec3::Zero(), 1 / steps, prev, wasLiquid, kicks, vmax);
        }
        char name[96];
        std::snprintf(name, sizeof name, "%dx%d jet h=0.1 dt=1/%.0f, 0.2 s", 2 * half + 1, 2 * half + 1, steps);
        report(name, bound, *s, kicks, .2, vmax);
      }
}
// 11. Surface normals at the ground and the terrain: stationary liquid on flat ground, on flat
//     terrain and on a 20 degree terrain slope, with gravity and spray on, with the tension force
//     and without it (C_kappa = 1e-9: kappa ~ 0, sigma unchanged for the breakup criteria).
//     net = |tangential (normal) part of sum m a_tension| / sum m |a_tension| (largest of any step;
//     the normal part pushes into the solid or lifts off it),
//     moved = |com displacement| with tension (gravity slides the liquid down the slope),
//     drift = |com displacement with - without tension| (gravity's own motion cancels),
//     spurious = largest |v_i - v_com| in the last 0.5 s, W = work of the tension kicks,
//     reservoir = energy booked into the fragmentation reservoir (impacts + aero).
const char* kGroundShapes[] = {"single", "pair", "triangle", "tetrahedron", "cap R=0.15", "slab 3 layers", "cube 0.2"};
std::vector<Vec3> groundCluster(int shape, double sp) {  // local frame: x, y along the surface, z >= 0 above it
  std::vector<Vec3> p;
  if (shape <= 3) {
    p.push_back({0, 0, 0});
    if (shape >= 1) p.push_back({sp, 0, 0});
    if (shape >= 2) p.push_back({sp / 2, sp * std::sqrt(3.0) / 2, 0});
    if (shape == 3) p.push_back({sp / 2, sp * std::sqrt(3.0) / 6, sp * std::sqrt(2.0 / 3)});
    return p;
  }
  int r = int(std::ceil(.25 / sp));
  for (int i = -r; i <= r; ++i)
    for (int j = -r; j <= r; ++j)
      for (int k = 0; k <= 2 * r; ++k) {
        Vec3 o = sp * Vec3(i, j, k);
        bool in = shape == 4 ? o.norm() <= .15 : shape == 5 ? k < 3 && std::max(std::abs(o.x()), std::abs(o.y())) <= .2
                                                            : std::max(std::abs(o.x()), std::abs(o.y())) <= .1 && o.z() <= .2;
        if (in) p.push_back(o);
      }
  return p;
}
struct GroundRun {
  double net = 0, netNormal = 0, spurious = 0, work = 0, area = 0, reservoirIn = 0, spray = 0, liquid = 0;
  Vec3 com = Vec3::Zero();
};
// surface 0: ground z = 0; 1: flat terrain; 2: terrain sloping 20 degrees along x.
GroundRun groundRun(int surface, int shape, double h, double steps, double sigma, bool tension, double seconds) {
  auto s = makeSolver(h);
  s->spray.surfaceTension = sigma;
  if (!tension) s->spray.curvatureBound = 1e-9;
  s->addFreeSlots(2000);
  double angle = surface == 2 ? 20 * M_PI / 180 : 0, sp = s->particleSpacing();
  if (surface == 0) s->setGround(0);
  else {
    const int width = 81;
    const double cell = .25, origin = -10;
    std::vector<float> heights(width * width);
    for (int j = 0; j < width; ++j)
      for (int i = 0; i < width; ++i) heights[j * width + i] = float(std::tan(angle) * (origin + i * cell));
    s->setHeightfield(heights, width, origin, cell);
  }
  Vec3 t(std::cos(angle), 0, std::sin(angle)), n(-std::sin(angle), 0, std::cos(angle)), y(0, 1, 0);
  for (const Vec3& o : groundCluster(shape, sp)) s->addParticle(o.x() * t + o.y() * y + (o.z() + sp / 2) * n);
  auto centre = [&] {
    Vec3 c = Vec3::Zero(), v = Vec3::Zero();
    double m = 0;
    for (size_t i = 0; i < s->size(); ++i)
      if (s->isActive(i) || s->isSpray(i)) c += s->masses()[i] * s->positions()[i], v += s->masses()[i] * s->velocities()[i], m += s->masses()[i];
    return m > 0 ? std::make_pair(c / m, v / m) : std::make_pair(c, v);
  };
  GroundRun r;
  Vec3 start = centre().first;
  double mass = 0;
  for (size_t i = 0; i < s->size(); ++i) mass += s->isActive(i) ? s->masses()[i] : 0;
  double dt = 1 / steps;
  int count = int(seconds * steps + .5);
  for (int k = 0; k < count; ++k) {
    s->step(dt, kGravity);
    if (k == 0) r.area = totalArea(*s);
    Vec3 net = Vec3::Zero();
    double sum = 0;
    for (size_t i = 0; i < s->size(); ++i) {
      if (!s->isActive(i)) continue;
      auto a = s->tensionAccelerations()[i];
      Vec3 ai(a.x, a.y, a.z), v = s->velocities()[i];
      double m = s->masses()[i];
      net += m * ai, sum += m * ai.norm();
      r.work += .5 * m * ((v + dt * ai).squaredNorm() - v.squaredNorm());
    }
    double normal = net.dot(n);
    net -= normal * n;
    if (sum > 0) r.net = std::max(r.net, net.norm() / sum), r.netNormal = std::max(r.netNormal, std::abs(normal) / sum);
    if (k * dt >= seconds - .5) {
      Vec3 vc = centre().second;
      for (size_t i = 0; i < s->size(); ++i)
        if (s->isActive(i)) r.spurious = std::max(r.spurious, (s->velocities()[i] - vc).norm());
    }
  }
  r.com = centre().first - start;
  r.reservoirIn = ledger(*s, L::kLiquidImpactInput) + ledger(*s, L::kSolidImpactInput) + ledger(*s, L::kAeroInput);
  Spray sp2 = collect(*s);
  r.spray = sp2.mass / std::max(sp2.mass + sp2.liquid, 1e-30);
  r.liquid = sp2.liquid / mass;
  return r;
}
void groundNormals() {
  std::printf("\n## Surface normals at the ground and the terrain (1 s, gravity, spray on)\n\n"
              "| surface | cluster | h | dt | sigma | A step 1 (m^2) | max net tangential | max net normal | moved (m) | drift (m) | spurious (m/s) | spurious, no tension | W (J) | reservoir in (J) | reservoir in, no tension | spray fraction | liquid at end |\n"
              "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
  const char* surfaces[] = {"ground", "terrain flat", "terrain 20 deg"};
  std::vector<double> hs = gpu ? std::vector<double>{.1, .05} : std::vector<double>{.1};
  std::vector<double> stepRates = gpu ? std::vector<double>{240, 960} : std::vector<double>{240};
  for (int surface = 0; surface < 3; ++surface)
    for (int shape = 0; shape < 7; ++shape)
      for (double h : hs)
        for (double steps : stepRates)
          for (double sigma : shape == 6 ? std::vector<double>{kSigma, 100 * kSigma} : std::vector<double>{kSigma}) {
            if (!gpu && shape >= 4 && surface == 1) continue;  // CPU: the resolved shapes on ground and slope only
            GroundRun on = groundRun(surface, shape, h, steps, sigma, true, 1), off = groundRun(surface, shape, h, steps, sigma, false, 1);
            std::printf("| %s | %s | %.2f | 1/%.0f | %.3g | %.4g | %.3g | %.3g | %.3g | %.3g | %.3g | %.3g | %.3g | %.3g | %.3g | %.3g | %.3g |\n", surfaces[surface],
                        kGroundShapes[shape], h, steps, sigma, on.area, on.net, on.netNormal, on.com.norm(), (on.com - off.com).norm(), on.spurious, off.spurious, on.work,
                        on.reservoirIn, off.reservoirIn, on.spray, on.liquid);
          }
}
void curvature(const std::string& part) {
  std::printf("\n## Curvature bound |kappa| <= C_kappa / h\n");
  if (part.empty() || part == "clusters") sparseClusters();
  if (part.empty() || part == "blobs") resolvedBlobs(), capillaryRelaxation();
  if (part.empty() || part == "scenes") sceneEnergy();
}
}  // namespace

int main(int argc, char** argv) {
  std::setvbuf(stdout, nullptr, _IONBF, 0);
  std::vector<std::string> wanted;
  for (int k = 1; k < argc; ++k) {
    if (!std::strcmp(argv[k], "--gpu")) gpu = true;
    else wanted.push_back(argv[k]);
  }
  if (gpu && !FluidSolver::gpuAvailable()) {
    std::printf("No GPU\n");
    return 1;
  }
  auto run = [&](const char* name) { return wanted.empty() || std::find(wanted.begin(), wanted.end(), name) != wanted.end(); };
  std::printf("# Spray study (%s)\n", gpu ? "GPU" : "CPU");
  if (run("sizes")) sizes();
  if (run("decay")) decay();
  if (run("terminal")) terminal();
  if (run("vacuum")) vacuum();
  if (run("breakup")) breakup();
  if (run("timestep")) timestep();
  if (run("shielding")) shielding();
  if (run("jet")) jet();
  if (run("pool")) pool();
  if (run("fountain")) fountain(false);
  if (run("resolution")) fountain(true);
  if (run("cause")) cause();
  if (run("tension")) tension();
  if (run("curvature")) curvature("");
  if (run("ground-normals")) groundNormals();
  for (const char* part : {"clusters", "blobs", "scenes"})
    if (std::find(wanted.begin(), wanted.end(), std::string("curvature-") + part) != wanted.end()) curvature(part);
  return 0;
}
