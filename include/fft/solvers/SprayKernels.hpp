#pragma once
// Breakup of the PBF liquid into spray and mist, and its return (FluidSolver::Spray), written
// once for the CPU and the GPU like FluidKernels.hpp. These phases run after the PBF step
// (after commit), on the committed positions and this step's neighbour lists.
//
// Model (docs/USER_GUIDE.md, "Spray and mist"):
//  - Every particle carries a fragmentation reservoir E_b (J). It is fed by the kinetic energy
//    the air drag takes out of its relative motion (eta_a, in predict) and by impacts (eta_c:
//    the speed lost against solids, and the approach speed of liquid neighbours), and decays with
//    t_relax. Energy is only ever spent on new surface sigma dA and on the children's relative
//    kinetic energy, never taken from the absolute motion.
//  - Breakup needs a physical trigger: the aerodynamic Weber number We_a = rho_a U^2 d / sigma
//    above We_crit, or the impact parameter K = We_impact Oh^-0.4 above K_crit (splash).
//  - Liquid: an exposed particle in a thin region (rho / rho_0 < splitDensity, or, since PBF
//    cohesion keeps even a thinning jet near rest density, an exposed area A > splitExposure
//    pi d^2: a ligament or sheet one or two particles thick) with a trigger detaches as one spray parcel when E_b pays the new surface sigma (pi d^2 - A).
//  - A parcel stands for w = m / (rho_w pi d^3 / 6) equal droplets. Breakup into N equal
//    children costs w sigma pi d^2 (N^(1/3) - 1), so N <= N_max = (1 + E_b / (w sigma pi d^2))^3;
//    N is also limited to what the trigger needs (the size that is stable again). The parcel
//    then splits once in space (two numerical parcels, x +- dx e, v +- L dx e) while slots and
//    the minimum parcel mass allow; otherwise only d shrinks and w grows.
//  - Return: a parcel touching or inside the liquid deposits its mass and momentum into the
//    liquid around it, spread with the kernel weights (an energetic impact splashes back a
//    fraction of it in finer droplets); detached water leaves with the local liquid velocity;
//    droplets wet solids and stop sliding along them; parcels
//    collide and coalesce (O'Rourke: collision kernel pi (r_i + r_j)^2 |v_i - v_j| E), merge
//    numerically when close, calm and alike, and a dense, calm parcel of at least half a
//    liquid mass becomes liquid again (hysteresis: splitDensity < mergeDensity).
// Mass and momentum are conserved by every operation (deposits are summed with fixed-point
// atomics, so the order of the threads does not matter).
#include "fft/solvers/FluidKernels.hpp"

namespace fft::pbf {

constexpr float kPi = 3.14159265358979f;
constexpr float kSurfaceThreshold = .1f;  // |grad c| h below this counts as interior

FFT_HD inline float waterDiameter(const Params& c, float mass) { return cbrtf(6 * mass / (kPi * c.restDensity)); }
FFT_HD inline float dropletMass(const Params& c, float diameter) { return c.restDensity * kPi / 6 * diameter * diameter * diameter; }
// K = We Oh^-0.4 (Mundo et al. 1995 splash parameter) for an impact at `speed`.
FFT_HD inline float splashParameter(const Params& c, float speed2, float diameter) {
  float weber = c.restDensity * speed2 * diameter / c.surfaceTension;
  float ohnesorge = c.waterViscosity / sqrtf(c.restDensity * c.surfaceTension * diameter);
  return weber * powf(ohnesorge, -.4f);
}
FFT_HD inline float unitHash(uint32_t a, uint32_t b, uint32_t step) {
  uint32_t h = a * 0x9E3779B1u ^ (b + 0x7F4A7C15u) * 0x85EBCA77u ^ step * 0xC2B2AE3Du;
  h ^= h >> 15, h *= 0x2C1B3C6Du, h ^= h >> 12, h *= 0x297A2D39u, h ^= h >> 15;
  return (h >> 8) * (1.0f / 16777216.0f);
}
FFT_HD inline int takeSlot(const Params& c) {
  if (!c.freeList) return -1;
#ifdef __CUDA_ARCH__
  int k = atomicAdd(c.freeTaken, 1);
#else
  int k = __atomic_fetch_add(c.freeTaken, 1, __ATOMIC_RELAXED);
#endif
  return k < c.freeCount ? c.freeList[k] : -1;
}

// The colour gradient of a solid half-space with c = 1 whose plane is |d| from the particle, the
// continuum limit of the wall particles' sum: int_solid grad W dV = -n_solid int_plane W dA
// (divergence theorem; n_solid points out of the solid), and for the spiky kernel
// int_plane W dA = 2 pi int_|d|^h W(r) r dr = 30/h^6 (h a^4 / 4 - a^5 / 5), a = h - |d|.
// Returns that magnitude; grad c points into the solid.
FFT_HD inline float halfSpaceColour(const Params& c, float d) {
  float a = c.h - fabsf(d);
  if (a <= 0) return 0;
  return (-2 * kPi / 3) * c.spikyFactor * a * a * a * a * (c.h / 4 - a / 5);  // spikyFactor = -45 / (pi h^6)
}

// S1. grad c of the liquid colour field (c = 1 in liquid, walls, bodies, the ground and the
//     terrain; 0 in air) and the exposed area A_i = areaScale |grad c| V_i, with rest volumes
//     V = m / rho_0 (the thin density at the surface would count its volume twice). The ground and
//     the terrain (locally its triangle's plane) enter as solid half-spaces (halfSpaceColour), as
//     the wall particles make the basin boxes look: a solid surface is not an interface. Implicit
//     wetting assumption: the solid counts as liquid, so a free surface that meets it is seen to
//     continue along it (at the contact line n turns towards the solid's normal, the wetting
//     side); liquid-solid and solid-air carry no area and there is no contact-line force. Used
//     for n and A only: mass, density, pressure and momentum never see the half-spaces.
FFT_HD inline void surfaceNormal(int i, Water w, Wall wall, Bodies b, const Params& c) {
  if (w.state[i] != kActive) return;
  F3 xi = w.x[i], g = {0, 0, 0};
  for (int n = 0; n < w.neighbourCount[i]; ++n) {
    int j = w.neighbours[i * kMaxNeighbours + n];
    if (w.state[j] != kActive) continue;
    g += (w.mass[j] / c.restDensity) * spikyGradient(c, xi - w.x[j]);
  }
  for (int n = 0; n < w.wallCount[i]; ++n)
    g += (c.mass / c.restDensity) * spikyGradient(c, xi - wall.x[w.walls[i * kMaxNeighbours + n]]);
  for (int n = 0; n < w.bodyCount[i]; ++n) {
    int k = w.bodyNeighbours[i * kMaxNeighbours + n];
    g += (b.weight[k] / c.restDensity) * spikyGradient(c, xi - b.x[k]);
  }
  g.z -= halfSpaceColour(c, xi.z - c.groundZ);
  F3 tn;
  float depth;  // signed distance below the terrain plane (radius 0)
  if (terrainContact(c, xi, tn, depth, 0)) g = g - halfSpaceColour(c, depth) * tn;
  float length = sqrtf(dot(g, g));
  w.normal[i] = g;
  w.area[i] = length * c.h < kSurfaceThreshold ? 0 : c.areaScale * length * w.mass[i] / c.restDensity;
}

// S2. Surface tension (CSF): F_i = sigma kappa A_i n_in, with the curvature kappa = div n_out
//     from the surface neighbours only, normalised by their spread (a sphere gives 2/R), bounded
//     by |kappa| <= C_kappa / h (the sphere of one particle).
//     Also impacts: the reservoir gains eta_c of the kinetic energy the PBF constraints and the
//     solids actually took from the particle this step (updateVelocity, kept in lambda). u = the
//     fastest approach of a liquid neighbour closer than one spacing is kept as the impact speed
//     with which shed water is thrown out (paid from the reservoir, S3).
FFT_HD inline void surfaceForces(int i, Water w, const Params& c) {
  if (w.state[i] != kActive) return;
  F3 xi = w.x[i], vi = w.v[i];
  float approach = 0, curl = 0, spread = 0, contact2 = 4 * c.radius * c.radius;
  F3 ni = {0, 0, 0};
  float weight = w.mass[i] * poly6(c, 0);  // local liquid velocity (kernel average, see S3)
  F3 momentum = weight * vi;
  bool surface = w.area[i] > 0;
  if (surface) ni = (-1 / sqrtf(dot(w.normal[i], w.normal[i]))) * w.normal[i];  // outward
  for (int n = 0; n < w.neighbourCount[i]; ++n) {
    int j = w.neighbours[i * kMaxNeighbours + n];
    if (w.state[j] != kActive) continue;
    F3 r = w.x[j] - xi, grad = spikyGradient(c, xi - w.x[j]);
    float volume = w.mass[j] / w.density[j], r2 = dot(r, r);
    float wj = w.mass[j] * poly6(c, r2);
    weight += wj, momentum += wj * w.v[j];
    if (r2 < contact2 && r2 > 1e-12f) approach = fmaxf(approach, -dot(w.v[j] - vi, r) / sqrtf(r2));
    if (!surface || w.area[j] <= 0) continue;
    F3 nj = (-1 / sqrtf(dot(w.normal[j], w.normal[j]))) * w.normal[j];
    curl += volume * dot(nj - ni, grad);
    spread += volume * dot(w.x[j] - xi, grad);
  }
  w.dp[i] = (1 / weight) * momentum;
  float impactInput = c.collisionEfficiency * w.lambda[i];
  w.energy[i] += impactInput;
  book(c, kLiquidImpactInput, impactInput);
  w.impact[i] = fmaxf(w.impact[i], approach * approach);
  // |kappa| <= C_kappa / h (Spray::curvatureBound): with one or two surface neighbours curl / spread
  // is unbounded (1e5 1/m for a close pair). Bounding kappa, not the force, keeps F = -sigma kappa A n:
  // a pair still gets equal and opposite forces.
  float curvature = spread > 1e-6f ? fminf(fmaxf(2 * curl / spread, -c.maxCurvature), c.maxCurvature) : 0;
  w.tension[i] = surface ? (-c.surfaceTension * curvature * w.area[i] / w.mass[i]) * ni : F3{0, 0, 0};
}

// The energy reservoir decays with t_relax (deformation energy dissipated by viscosity).
FFT_HD inline void relaxEnergy(int i, Water w, const Params& c) {
  float kept = w.energy[i] * expf(-c.dt / c.relaxTime);
  book(c, kRelaxed, w.energy[i] - kept);
  w.energy[i] = kept;
}
// New surface energy of `mass` kg of water as droplets of diameter d: 6 sigma m / (rho_w d).
FFT_HD inline float surfaceOf(const Params& c, float mass, float d) { return 6 * c.surfaceTension * mass / (c.restDensity * d); }

// A parcel touched a solid this step (its impact speed was measured there).
FFT_HD inline bool onSolid(int i, Water w) { return w.impact[i] > 0; }
FFT_HD inline F3 unit(F3 v, F3 fallback) {
  float l = sqrtf(dot(v, v));
  return l > 1e-12f ? (1 / l) * v : fallback;
}

// Target droplet diameter of a breakup: the size that is stable again in the air stream
// (We_a = We_crit: d = We_crit sigma / (rho_a U^2)) and after the impact (K = K_crit, with
// K ~ d^1.2 at the same speed); d itself if neither trigger holds. Never below minDiameter.
// cause: 0 no trigger, 1 the air set the target, 2 an impact did; +4 if min_diameter raised it.
FFT_HD inline float breakupTarget(const Params& c, F3 v, float impact2, float d, int& cause) {
  F3 u = v - c.airVelocity;
  float u2 = dot(u, u), target = d;
  cause = 0;
  if (c.airDensity * u2 * d / c.surfaceTension > c.weberCritical)
    target = c.weberCritical * c.surfaceTension / (c.airDensity * u2), cause = 1;
  float splash = splashParameter(c, impact2, d);
  if (splash > c.splashCritical) {
    float impactTarget = d * powf(c.splashCritical / splash, 1 / 1.2f);
    if (impactTarget < target) target = impactTarget, cause = 2;
  }
  if (cause && target < c.minDiameter) cause += 4;
  return fminf(d, fmaxf(target, c.minDiameter));
}
// New surface energy per kg of water turned into droplets of diameter d: 6 sigma / (rho_w d).
FFT_HD inline float surfacePerMass(const Params& c, float d) { return 6 * c.surfaceTension / (c.restDensity * d); }

// S3. Liquid -> spray: an exposed particle in a thin region with a breakup trigger sheds the
//     mass its reservoir can turn into droplets of the target size (at most maxShed of it) as a
//     new parcel, one spacing outside its surface. Impacts throw it out with restitution times
//     the impact speed (momentum conserved: the particle recoils); its relative kinetic energy is
//     paid from the reservoir too. A particle that would be left lighter than half a liquid
//     mass detaches as a whole when the reservoir pays its new surface sigma (pi d^2 - A).
//     The target size is the aerodynamic one only: a bulk PBF particle is not a drop, and the
//     splash parameter K ~ d^1.2 with its equivalent diameter (6 cm at h = 0.1) is crossed by any
//     approach above 0.2 m/s, while the K target (the drop that would just not splash) does not
//     depend on d at all (42 um at 15 m/s). Impacts still feed the reservoir and set how fast shed
//     water is thrown out; parcels (real drops) splash with K (S4b).
//     Shed water leaves with the local liquid velocity (kernel average over the particle and
//     its liquid neighbours), not with the particle's own: a single PBF particle can carry a
//     brief position-correction spike (e.g. where the pump inserts water) that its neighbours
//     smooth out within a few steps, and a droplet must not keep it as ballistic speed. The
//     relative kinetic energy of child and parent, from this and from the throw, is paid from the
//     reservoir (scaled down to what it holds), so detachment creates no energy. That fluctuation's
//     momentum stays in the liquid (the parent, or the neighbours on a whole detachment, which
//     only dissipates), so momentum is still conserved exactly. The local velocity is measured in
//     S2 (kept in dp, free after the PBF iterations), before any particle here changes (Jacobi).
FFT_HD inline void depositAround(int i, Water w, const Params& c, float mass, F3 momentum, int nearest);
FFT_HD inline void detachLiquid(int i, Water w, const Params& c) {
  if (w.state[i] != kActive) return;
  relaxEnergy(i, w, c);
  float d = w.diameter[i], m = w.mass[i];
  bool thin = w.density[i] < c.splitDensity * c.restDensity || w.area[i] > c.splitExposure * kPi * d * d;
  if (w.area[i] <= 0 || !thin) return;
  int cause;
  float target = breakupTarget(c, w.v[i], 0, d, cause);
  if (!(target < .99f * d)) return;
  target = fminf(target, c.maxDiameter);  // the trigger is unchanged; shed droplets are <= d_max
  float perMass = surfacePerMass(c, target);
  float shed = fminf(w.energy[i] / perMass, c.maxShed * m);
  if (m - shed < .5f * c.mass) {
    float cost = fmaxf(0, c.surfaceTension * (kPi * d * d - w.area[i]));
    if (w.energy[i] < cost) return;
    w.energy[i] -= cost;
    F3 local = w.dp[i], jump = w.v[i] - local;
    book(c, kSurfaceSpent, cost), book(c, kDetachMass, m);
    book(c, kReassignKinetic, -.5f * m * dot(jump, jump));  // to first order: the jump goes to the neighbours
    if (d > c.maxDiameter) book(c, kSurfaceUncharged, surfaceOf(c, m, c.maxDiameter) - surfaceOf(c, m, d));
    depositAround(i, w, c, 0, m * (w.v[i] - local), i);
    w.v[i] = w.vNew[i] = local;
    w.state[i] = kSpray;
    w.diameter[i] = fminf(d, c.maxDiameter);  // a particle larger than d_max leaves as d_max drops
    w.denseTime[i] = 0;
    w.partner[i] = -1;
    return;
  }
  if (shed < c.minParcelMass) return;
  int k = takeSlot(c);
  if (k < 0) return;
  w.energy[i] -= shed * perMass;
  book(c, kSurfaceSpent, shed * perMass), book(c, (cause & 3) == 1 ? kShedAeroMass : kShedImpactMass, shed);
  F3 out = unit(-1.0f * w.normal[i], F3{0, 0, 1});
  float rest = m - shed;
  // Child minus parent velocity: the local velocity's offset from the particle's own, scaled by
  // m / rest so the parent keeps the momentum the child does not take, plus the throw.
  F3 own = w.v[i], throwOut = (c.restitution * sqrtf(w.impact[i])) * out;
  F3 relative = (m / rest) * (w.dp[i] - own) + throwOut;
  float reduced = shed * rest / m, kinetic = .5f * reduced * dot(relative, relative);
  if (kinetic > fmaxf(w.energy[i], 0)) relative = sqrtf(fmaxf(w.energy[i], 0) / kinetic) * relative, kinetic = fmaxf(w.energy[i], 0);
  w.energy[i] -= kinetic;
  book(c, kKineticSpent, kinetic);
  // centre of mass keeps moving with `own`: m own = rest v_parent + shed v_child
  w.v[i] = w.vNew[i] = own - (shed / m) * relative;
  w.mass[i] = rest;
  w.diameter[i] = waterDiameter(c, rest);
  w.x[k] = w.p[k] = w.x[i] + (2 * c.radius) * out;
  w.v[k] = w.vNew[k] = own + (rest / m) * relative;
  w.mass[k] = shed, w.diameter[k] = target, w.energy[k] = 0;
  w.denseTime[k] = 0, w.partner[k] = -1, w.impact[k] = 0, w.area[k] = 0;
  w.density[k] = 0;
  w.state[k] = kSpray;
}

// Velocity gradient L = sum_j V_j (v_j - v_i) (x) grad W over the liquid neighbours (row major).
FFT_HD inline int velocityGradient(int i, Water w, const Params& c, float L[9]) {
  for (int a = 0; a < 9; ++a) L[a] = 0;
  int count = 0;
  for (int n = 0; n < w.neighbourCount[i]; ++n) {
    int j = w.neighbours[i * kMaxNeighbours + n];
    if (w.state[j] != kActive) continue;
    F3 grad = spikyGradient(c, w.x[i] - w.x[j]), dv = w.v[j] - w.v[i];
    float volume = w.mass[j] / w.density[j];
    float a[3] = {dv.x, dv.y, dv.z}, g[3] = {grad.x, grad.y, grad.z};
    for (int r = 0; r < 3; ++r)
      for (int s = 0; s < 3; ++s) L[3 * r + s] += volume * a[r] * g[s];
    ++count;
  }
  return count;
}
FFT_HD inline F3 times(const float M[9], F3 v) {
  return {M[0] * v.x + M[1] * v.y + M[2] * v.z, M[3] * v.x + M[4] * v.y + M[5] * v.z, M[6] * v.x + M[7] * v.y + M[8] * v.z};
}
// A unit vector across u (any, if u = 0).
FFT_HD inline F3 across(F3 u) {
  F3 a = fabsf(u.z) < .9f * sqrtf(dot(u, u)) ? cross(u, F3{0, 0, 1}) : cross(u, F3{1, 0, 0});
  return unit(a, F3{1, 0, 0});
}

// Breakup of parcel i towards droplets of diameter `target` (no smaller than minDiameter),
// limited by the reservoir; returns true if its droplets broke. With a free slot and enough
// mass the parcel also splits in space into two parcels at x +- dx e with velocities
// v +- L dx e (e: direction of strongest stretching, or across the air flow); their relative
// kinetic energy is paid from the reservoir too (scaled down if it is not enough).
FFT_HD inline bool breakParcel(int i, Water w, const Params& c, float target) {
  float d = w.diameter[i];
  target = fmaxf(target, c.minDiameter);
  if (!(target < d * .99f)) return false;
  float count = w.mass[i] / dropletMass(c, d);  // droplets in the parcel
  // children per droplet: a mean over the parcel's w droplets (w is not an integer either), so
  // not rounded up: fragments are never smaller than the target.
  float ratio = d / target, needed = ratio * ratio * ratio;
  float affordable = 1 + w.energy[i] / (count * c.surfaceTension * kPi * d * d);
  float children = fminf(fminf(needed, affordable * affordable * affordable), float(c.maxChildren));
  if (children < 1.03f) return false;  // (d shrinks by at least 1%, as the target test above)
  float growth = cbrtf(children);
  w.energy[i] -= count * c.surfaceTension * kPi * d * d * (growth - 1);
  book(c, kSurfaceSpent, count * c.surfaceTension * kPi * d * d * (growth - 1));
  w.diameter[i] = d / growth;
  if (w.mass[i] < 2 * c.minParcelMass) return true;
  int k = takeSlot(c);
  if (k < 0) return true;
  float L[9];
  bool stretched = velocityGradient(i, w, c, L) > 0;
  F3 e = across(w.v[i] - c.airVelocity);
  if (stretched) {  // power iteration on D = (L + L^T)/2 + |L| I (largest stretching direction)
    float D[9], norm = 0;
    for (int a = 0; a < 9; ++a) norm += L[a] * L[a];
    for (int r = 0; r < 3; ++r)
      for (int s = 0; s < 3; ++s) D[3 * r + s] = .5f * (L[3 * r + s] + L[3 * s + r]) + (r == s ? sqrtf(norm) : 0);
    for (int it = 0; it < 8; ++it) e = unit(times(D, e), e);
  }
  float dx = .5f * c.radius;
  F3 dv = stretched ? times(L, dx * e) : F3{0, 0, 0};
  float half = .5f * w.mass[i], kinetic = half * dot(dv, dv);  // 2 x 1/2 (m/2) |dv|^2
  if (kinetic > fmaxf(w.energy[i], 0)) dv = sqrtf(fmaxf(w.energy[i], 0) / kinetic) * dv, kinetic = fmaxf(w.energy[i], 0);
  w.energy[i] = .5f * (w.energy[i] - kinetic);
  book(c, kKineticSpent, kinetic);
  w.mass[i] = half;
  F3 x = w.x[i], v = w.v[i];
  w.x[k] = w.p[k] = x - dx * e;
  w.v[k] = w.vNew[k] = v - dv;
  w.x[i] = w.p[i] = x + dx * e;
  w.v[i] = w.vNew[i] = v + dv;
  w.mass[k] = half, w.diameter[k] = w.diameter[i], w.energy[k] = w.energy[i];
  w.denseTime[k] = 0, w.partner[k] = -1, w.impact[k] = 0, w.area[k] = 0;
  w.density[k] = w.density[i];
  w.state[k] = kSpray;
  return true;
}

// Mass and momentum that parcel i gives to the liquid, spread over its liquid neighbours with
// the kernel weights (one particle taking a whole parcel at once would push its neighbours away).
FFT_HD inline void depositAround(int i, Water w, const Params& c, float mass, F3 momentum, int nearest) {
  float total = 0;
  for (int n = 0; n < w.neighbourCount[i]; ++n) {
    int j = w.neighbours[i * kMaxNeighbours + n];
    if (w.state[j] != kActive) continue;
    F3 r = w.x[i] - w.x[j];
    total += poly6(c, dot(r, r));
  }
  for (int n = 0; n < w.neighbourCount[i] && total > 0; ++n) {
    int j = w.neighbours[i * kMaxNeighbours + n];
    if (w.state[j] != kActive) continue;
    F3 r = w.x[i] - w.x[j];
    float share = poly6(c, dot(r, r)) / total;
    if (share <= 0) continue;
    atomicAddFixed(w.deposit + 4 * j, share * mass);
    atomicAddFixed(w.deposit + 4 * j + 1, share * momentum);
  }
  if (total > 0) return;
  atomicAddFixed(w.deposit + 4 * nearest, mass);
  atomicAddFixed(w.deposit + 4 * nearest + 1, momentum);
}

// S4a. What a spray parcel sees around it, before any parcel changes (Jacobi): the liquid
//      density at its place (kept in lambda), the density of all water, liquid and spray (kept
//      in density: alpha_w = density / rho_w), the nearest liquid particle (kept in partner, its
//      squared distance in dp.y) and the relative kinetic energy per mass k_rel (kept in dp.x).
FFT_HD inline void gatherParcel(int i, Water w, const Params& c) {
  if (w.state[i] != kSpray) return;
  F3 xi = w.x[i], vi = w.v[i];
  float self = w.mass[i] * poly6(c, 0), liquid = 0, all = self, nearest2 = 1e30f;
  int nearest = -1;
  F3 momentum = self * vi;
  for (int n = 0; n < w.neighbourCount[i]; ++n) {
    int j = w.neighbours[i * kMaxNeighbours + n];
    if (w.state[j] != kActive && w.state[j] != kSpray) continue;
    F3 r = xi - w.x[j];
    float r2 = dot(r, r), mw = w.mass[j] * poly6(c, r2);
    all += mw, momentum += mw * w.v[j];
    if (w.state[j] != kActive) continue;
    liquid += mw;
    if (r2 < nearest2) nearest2 = r2, nearest = j;
  }
  F3 mean = (1 / all) * momentum, own = vi - mean;
  float spread = self * dot(own, own);
  for (int n = 0; n < w.neighbourCount[i]; ++n) {
    int j = w.neighbours[i * kMaxNeighbours + n];
    if (w.state[j] != kActive && w.state[j] != kSpray) continue;
    F3 r = xi - w.x[j], dv = w.v[j] - mean;
    spread += w.mass[j] * poly6(c, dot(r, r)) * dot(dv, dv);
  }
  w.lambda[i] = liquid;
  w.density[i] = all;
  w.partner[i] = nearest;
  w.dp[i].x = .5f * spread / all;
  w.dp[i].y = nearest2;
}

// S4b. One spray parcel: deposition into the liquid (or a splash), return to the liquid from a
//      dense calm cloud (state kJoining until takeDeposits), and breakup by the air or by an
//      impact on a solid.
FFT_HD inline void updateParcel(int i, Water w, const Params& c) {
  if (w.state[i] != kSpray) return;
  relaxEnergy(i, w, c);
  F3 xi = w.x[i], vi = w.v[i];
  // Largest droplet: a parcel of droplets above d_max splits into droplets of d_max (same mass
  // and velocity, so mass and momentum are unchanged; only the droplet count grows).
  if (w.diameter[i] > c.maxDiameter) {
    book(c, kSurfaceUncharged, surfaceOf(c, w.mass[i], c.maxDiameter) - surfaceOf(c, w.mass[i], w.diameter[i]));
    w.diameter[i] = c.maxDiameter;
  }
  float mi = w.mass[i], d = w.diameter[i];
  int nearest = w.partner[i];
  w.partner[i] = -1;
  // Deposition: inside the liquid's surface layer or touching a liquid particle (half a spacing
  // is its radius), unless it is moving away from the liquid.
  F3 relative = nearest >= 0 ? vi - w.v[nearest] : F3{0, 0, 0};
  F3 normal = nearest >= 0 ? unit(xi - w.x[nearest], F3{0, 0, 1}) : F3{0, 0, 1};
  float touch = c.radius + .5f * d;
  bool inside = w.lambda[i] > c.contactDensity * c.restDensity || w.dp[i].y < touch * touch;
  if (nearest >= 0 && inside && dot(relative, normal) < .01f) {
    float approach = fmaxf(0, -dot(relative, normal));
    // A splash throws back the mass its energy (reservoir + eta_c of the impact energy) turns
    // into droplets of the splash size, at most ejectFraction; the rest joins the liquid.
    float splash = splashParameter(c, approach * approach, d), kept = 0, target = d, energy = w.energy[i];
    if (splash > c.splashCritical) {
      energy += c.collisionEfficiency * .5f * mi * approach * approach;
      target = fminf(fminf(d, c.maxDiameter), fmaxf(d * powf(c.splashCritical / splash, 1 / 1.2f), c.minDiameter));
      kept = fminf(energy / surfacePerMass(c, target), c.ejectFraction * mi);
    }
    if (kept < 1e-3f * mi || kept < 1e-6f * c.mass) {
      book(c, kReservoirRemoved, w.energy[i]);
      depositAround(i, w, c, mi, mi * vi, nearest);
      w.state[i] = kFree;
      return;
    }
    depositAround(i, w, c, mi - kept, (mi - kept) * vi, nearest);
    w.mass[i] = kept;
    w.diameter[i] = target;
    book(c, kSplashInput, energy - w.energy[i]), book(c, kSurfaceSpent, kept * surfacePerMass(c, target));
    w.energy[i] = energy - kept * surfacePerMass(c, target);
    // The thrown-back droplets leave with the normal speed reversed (restitution e); the deposit
    // carries mi - kept at vi, the liquid particle takes the rest of the momentum change.
    F3 bounced = w.v[nearest] + relative + ((1 + c.restitution) * approach) * normal;
    depositAround(i, w, c, 0, kept * (vi - bounced), nearest);
    w.v[i] = w.vNew[i] = bounced;
    return;
  }
  // Return from a dense, calm cloud (needs at least half a liquid particle's mass).
  bool dense = w.density[i] > c.mergeDensity * c.restDensity && w.dp[i].x < c.mergeEnergy;
  w.denseTime[i] = dense ? w.denseTime[i] + c.dt : 0;
  if (mi >= .5f * c.mass && (w.denseTime[i] > c.mergeTime || (onSolid(i, w) && w.dp[i].x < c.mergeEnergy))) {
    w.state[i] = kJoining;  // (a film on a solid that has gathered half a liquid mass too)
    return;
  }
  // Breakup: by the air (down to the stable size We_crit sigma / (rho_a U^2)) or by an impact
  // on a solid (down to the size whose K is critical again: K ~ d^1.2 at the same speed).
  if (splashParameter(c, w.impact[i], d) > c.splashCritical) {
    w.energy[i] += c.collisionEfficiency * .5f * mi * w.impact[i];
    book(c, kSolidImpactInput, c.collisionEfficiency * .5f * mi * w.impact[i]);
  }
  int cause;
  float target = breakupTarget(c, vi, w.impact[i], d, cause);
  if (breakParcel(i, w, c, target) && c.ledger) {
    book(c, (cause & 3) == 1 ? kBreakAeroCount : kBreakImpactCount, 1.0);
    if (cause & 4) book(c, kFloorCount, 1.0);
  }
}

// Numerical merging of two parcels is allowed when they are close, calm and alike.
// On a solid (both touching one this step: impact > 0) droplets have wetted it and form a film:
// any two within h merge, whatever their sizes.
FFT_HD inline bool mergeable(int i, int j, Water w, const Params& c) {
  F3 r = w.x[i] - w.x[j], dv = w.v[i] - w.v[j];
  float ratio = w.diameter[i] / w.diameter[j];
  if (.5f * dot(dv, dv) >= c.mergeEnergy || w.mass[i] + w.mass[j] > c.mass) return false;
  if (onSolid(i, w) && onSolid(j, w)) return true;
  return dot(r, r) < c.mergeDistance * c.mergeDistance && ratio < 2 && ratio > .5f;
}
// Mean collisions per step of one droplet of parcel a with the droplets of parcel b around it.
FFT_HD inline float collisions(int a, int b, Water w, const Params& c) {
  F3 r = w.x[a] - w.x[b], dv = w.v[a] - w.v[b];
  float reach = .5f * (w.diameter[a] + w.diameter[b]);
  float numberDensity = w.mass[b] / dropletMass(c, w.diameter[b]) * poly6(c, dot(r, r));
  return numberDensity * kPi * reach * reach * sqrtf(dot(dv, dv)) * c.coalescenceEfficiency * c.dt;
}

// S5. Each parcel picks one partner: a mergeable neighbour (the nearest), else the one it most
//     likely collides with.
FFT_HD inline void choosePartner(int i, Water w, const Params& c) {
  if (w.state[i] != kSpray) return;
  int best = -1;
  float score = 0;
  for (int n = 0; n < w.neighbourCount[i]; ++n) {
    int j = w.neighbours[i * kMaxNeighbours + n];
    if (w.state[j] != kSpray) continue;
    F3 r = w.x[i] - w.x[j];
    float s = mergeable(i, j, w, c) ? 1e6f / (1e-9f + dot(r, r)) : collisions(i, j, w, c);
    if (s > score) score = s, best = j;
  }
  w.partner[i] = best;
}

// S6. Mutual partners act once (the lower index): numerical merge, or coalescence with the
//     probability 1 - exp(-collisions) (O'Rourke: each droplet of the parcel with fewer droplets
//     absorbs one droplet of the other). The surface energy freed is dissipated.
FFT_HD inline void pairUp(int i, Water w, const Params& c) {
  if (w.state[i] != kSpray) return;
  int j = w.partner[i];
  if (j < 0 || j <= i || w.state[j] != kSpray || w.partner[j] != i) return;
  if (mergeable(i, j, w, c)) {
    float mi = w.mass[i], mj = w.mass[j], m = mi + mj;
    float count = mi / dropletMass(c, w.diameter[i]) + mj / dropletMass(c, w.diameter[j]);
    w.x[i] = w.p[i] = (1 / m) * (mi * w.x[i] + mj * w.x[j]);
    w.v[i] = w.vNew[i] = (1 / m) * (mi * w.v[i] + mj * w.v[j]);
    w.mass[i] = m;
    float before = surfaceOf(c, mi, w.diameter[i]) + surfaceOf(c, mj, w.diameter[j]);
    w.diameter[i] = cbrtf(6 * m / (kPi * c.restDensity * count));
    book(c, kSurfaceFreed, before - surfaceOf(c, m, w.diameter[i]));
    w.energy[i] += w.energy[j];
    w.denseTime[i] = fminf(w.denseTime[i], w.denseTime[j]);
    w.state[j] = kFree;
    return;
  }
  int a = i, b = j;
  if (w.mass[a] / dropletMass(c, w.diameter[a]) > w.mass[b] / dropletMass(c, w.diameter[b])) a = j, b = i;
  float chance = 1 - expf(-collisions(a, b, w, c));
  if (unitHash(uint32_t(i), uint32_t(j), c.stepIndex) >= chance) return;
  float da = w.diameter[a], db = w.diameter[b];
  float moved = fminf(w.mass[a] / dropletMass(c, da) * dropletMass(c, db), w.mass[b]);
  w.v[a] = w.vNew[a] = (1 / (w.mass[a] + moved)) * (w.mass[a] * w.v[a] + moved * w.v[b]);
  float before = surfaceOf(c, w.mass[a], da) + surfaceOf(c, moved, db);
  w.mass[a] += moved;
  w.diameter[a] = fminf(cbrtf(da * da * da + db * db * db), c.maxDiameter);  // above d_max: more, smaller drops
  book(c, kSurfaceFreed, before - surfaceOf(c, w.mass[a], w.diameter[a]));
  book(c, kReservoirRemoved, w.energy[b] * moved / w.mass[b]);
  w.energy[b] *= 1 - moved / w.mass[b];
  w.mass[b] -= moved;
  if (w.mass[b] <= 1e-6f * c.mass) {  // all of b's droplets were taken (its leftover goes to a)
    book(c, kSurfaceFreed, surfaceOf(c, w.mass[b], db) - surfaceOf(c, w.mass[b], w.diameter[a]));
    book(c, kReservoirRemoved, w.energy[b]);
    w.energy[b] = 0;
    w.v[a] = w.vNew[a] = (1 / (w.mass[a] + w.mass[b])) * (w.mass[a] * w.v[a] + w.mass[b] * w.v[b]);
    w.mass[a] += w.mass[b];
    w.state[b] = kFree;
  }
}

// S7. Liquid takes the deposited mass and momentum; a particle heavier than two liquid masses
//     splits into two halves (half a spacing apart along its surface normal) if a slot is free.
//     Liquid that appears here (a rejoining parcel, a split half) is moved out of the solids by
//     its own contact radius, half a spacing: a parcel rests only its droplet radius (mm) above
//     the ground. This runs after commit, so x is the next step's start: moving x and p together
//     and keeping v leaves nothing that PBF would turn into a velocity (it used to: v = dz/dt,
//     5 m/s at h = 0.1). The lift changes only the potential energy, m g dz (~0.01 J).
FFT_HD inline void placeLiquid(int i, Water w, const Params& c, F3 x) { w.x[i] = w.p[i] = keepOutOfSolids(c, x); }
FFT_HD inline void takeDeposits(int i, Water w, const Params& c) {
  if (w.state[i] == kJoining) {
    w.state[i] = kActive;
    placeLiquid(i, w, c, w.x[i]);
    w.diameter[i] = waterDiameter(c, w.mass[i]);
    w.area[i] = 0, w.tension[i] = {0, 0, 0}, w.normal[i] = {0, 0, 0}, w.lambda[i] = 0;
    w.denseTime[i] = 0;
    return;
  }
  // (a neighbour that detached in the same phase as a deposit to it takes it as a parcel)
  if (w.state[i] != kActive && w.state[i] != kSpray) return;
  long long* sum = w.deposit + 4 * i;
  if (sum[0] == 0 && sum[1] == 0 && sum[2] == 0 && sum[3] == 0) return;
  float dm = float(double(sum[0]) / kFixedScale);
  F3 dp = fromFixed(sum + 1);
  sum[0] = sum[1] = sum[2] = sum[3] = 0;
  float m = w.mass[i] + dm;
  w.v[i] = w.vNew[i] = (1 / m) * (w.mass[i] * w.v[i] + dp);
  w.mass[i] = m;
  if (w.state[i] == kSpray) return;  // the parcel keeps its droplet size
  w.diameter[i] = waterDiameter(c, m);
  if (m <= 2 * c.mass) return;
  int k = takeSlot(c);
  if (k < 0) return;
  F3 e = unit(w.normal[i], F3{0, 0, 1});
  F3 x = w.x[i];
  float half = .5f * m;
  w.mass[i] = w.mass[k] = half;
  w.diameter[i] = w.diameter[k] = waterDiameter(c, half);
  w.energy[i] *= .5f;
  w.energy[k] = w.energy[i];
  placeLiquid(i, w, c, x + (.5f * c.radius) * e);
  placeLiquid(k, w, c, x - (.5f * c.radius) * e);
  w.v[k] = w.vNew[k] = w.v[i];
  w.density[k] = w.density[i];
  w.area[k] = 0, w.impact[k] = 0, w.normal[k] = {0, 0, 0}, w.tension[k] = {0, 0, 0};
  w.denseTime[k] = 0, w.partner[k] = -1, w.lambda[k] = 0;
  w.state[k] = kActive;
}
}  // namespace fft::pbf
