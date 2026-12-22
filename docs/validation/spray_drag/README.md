# Spray drag, fragmentation and energy budget: audit and validation

Question: does too little aerodynamic deceleration of small droplets cause the excessive
fragmentation into fine mist, and is the breakup model's energy accounting consistent?

Short answer: **no, and mostly yes.** The drag law was already the requested one and decelerated
small droplets too *strongly*, not too weakly. The reservoir bookkeeping closes to 1e-8. Pure
aerodynamic breakup already limited itself in the original code. The mist comes from the
**impact pathway of bulk liquid**. That pathway's energy input is estimated from neighbour
approach speeds rather than taken from kinetic energy that was actually lost. Its target size is
set by K_crit at that speed, which is independent of the parcel size and reaches mist sizes
above ~13 m/s. This iteration fixed the drag integration and the aerodynamic reservoir input. The
second iteration corrected the impact pathway (section "Impact corrections"): no mist remains.

Build the study with `bash scripts/build.sh`. The setup scripts skip this target.
Run `build/dev/fft_spray_study sizes` for droplet size scales, or omit `sizes` to
run all experiments. Add `--gpu` to use CUDA. The raw outputs below cover
successive versions of the model.
`baseline_cpu.md`, `baseline_gpu.md`, `baseline_cause.md` (original model plus diagnostics only),
`corrected_cpu.md`, `corrected_gpu.md` (drag fixed), `impact_corrected_cpu.md`,
`impact_corrected_gpu.md` (impact pathway fixed), `jet_*.md` (stretched jet), `tension_*.md`
(surface tension on sparse and resolved liquid), `curvature_*.md` (the curvature bound),
`ground_normals_*.md` (surface normals at the ground and the terrain).
`tests/test_spray.cpp` checks 11–12 keep the main results as regression tests; check 13 the
rejoin fix, check 14 the curvature bound, check 15 the normals at the ground and the terrain.

## Method

The baseline is the original solver with diagnostics added and no physics changed. The only
exception is the drained-water reservoir fix in finding 6, which is negligible here. The
diagnostics are an optional ledger, `FluidSolver::Spray::ledger` / `sprayLedger()`, indexed by
`pbf::Ledger` in `FluidKernels.hpp`. It books every reservoir change where it happens:

- inputs: aerodynamic, liquid–liquid impact, solid impact, splash;
- spending: relaxation, surface, child kinetic energy, removal with water;
- surface: uncharged (d_max) and freed (coalescence);
- kinetic energy from velocity reassignment;
- mass shed per trigger, breakups per trigger and breakups at `min_diameter`;
- the drag and body impulses;
- the liquid kinetic-energy change made by the PBF constraints, solids and XSPH.

The reservoir closure is `ΔΣE_b − (inputs − spending)`. In every run it is below 3e-8 of the
inputs (column *reservoir closure*).

## 1. Drag law and multiplicity (no change needed)

`FluidKernels.hpp`, `sphereDragRate`: k = 18 μ_a f(Re) / (ρ_w d²), with f = 1 + 0.15 Re^0.687
below Re = 1000 and f = 0.44 Re / 24 above (Schiller–Naumann). The acceleration is −k U.
Rewritten, a = −(3 ρ_a C_D / (4 ρ_w d)) |U| U = −(C/r)|U| U with C = 3 ρ_a C_D(Re) / (8 ρ_w).
`d = w.diameter` is the diameter of **one** droplet of the parcel. A parcel of w droplets has w×
the drag and w× the mass, so its rate is the droplet's: multiplicity is consistent. Drag is
applied once, in `predict`, so nothing is counted twice. The study prints C per case. At Re > 1000
the quadrature reference reproduces U₀/(1 + aU₀t) exactly (4 mm, 30 m/s: 17.2166 m/s).

## 2. Drag integration (fixed)

Original: k frozen at the step's start speed, exact exponential over dt, then p = x + dt·v_end,
and later v = (p − x)/dt. It is unconditionally stable (10 µm droplets have k·dt = 15–29), but:

| problem | example (dt = 1/240) | original | corrected | reference |
|---|---|---|---|---|
| position advanced with the end velocity | 10 µm from 10 m/s: distance | **0.00 mm** | 2.37 mm | 2.36 mm |
| | 50 µm from 30 m/s: distance | 19.6 mm | 84.6 mm | 84.2 mm |
| frozen k (quadratic drag decays as 1/(1+kt)) | 50 µm from 30 m/s: U at 50 ms | −45 % | +0.25 % | |
| | 200 µm from 30 m/s: U at 50 ms | −6.4 % | +0.2 % | |
| v = (p − x)/dt in float far from the origin | 1 mm terminal velocity at z ≈ 500 m | 3.655 m/s (−5.6 %) | 3.871 m/s | 3.873 m/s (S–N) |

Corrected scheme (`predict`):
- Substeps keep k·τ·(d ln k / d ln U) ≤ 0.2, at most 64 per step.
- Within each substep a predictor–corrector evaluates k at the substep's mean speed |∫U|/τ.
- U' = −kU + g is integrated exactly: U₁ = e^{−kτ}U₀ + τφ₁g and ∫U = τφ₁U₀ + τ²φ₂g.
- A parcel moves by ∫U. Its end velocity is kept (stored prediction in `dp`; `updateVelocity`
  only adds what a solid did to p).
- Liquid keeps p = x + dt·v (PBF).

Terminal velocities now match Schiller–Naumann to 0.05 %. Against Gunn & Kinzer the sphere law
is 4–8 % low below 1 mm and 7–22 % high from 2 mm up (drops flatten). Stopping distances of mist
are now right: 20 µm stops within 2–19 mm at 2–30 m/s, with τ_p = 1.2 ms. Momentum change equals
the booked drag impulse to 3e-8 (originally 1.6e-6).

## 3. Energy taken by the drag (fixed)

Drag work per substep, W = m (g·∫U − ½(|U₁|² − |U₀|²)) ≥ 0. Without gravity this is
½m(U₀² − U₁²); gravity's work g·∫U is separate. Test 11 checks W against ½mΔU² to 1e-3. The
original used ½m(|U₀ + g dt|² − |U_end|²), which is the same to first order. It neither created
nor double-counted energy: breakup never takes energy from the absolute motion, only from E_b.

The original reservoir input was η_a W at **any** Weber number. That includes drops falling at
terminal velocity (drag work = m g v_t from potential energy) and fragments already stable at
their speed. Corrected:

ΔE_b = η_a (1 − We_c / We)₊ W, with We = ρ_a U² d / σ at the substep's start.

Below We_c the aerodynamic load is balanced elastically by surface tension, so nothing can
accumulate towards breakup. At We ≫ We_c this is the Pilch–Erdman calibration of η_a unchanged:
the shed surface per kg, 6ρ_aU²/(ρ_w We_c)(1 − We_c/We), carries the same factor, so the breakup
time stays 8d/(η_a We_c C_D U). There is no new parameter. Results:

- vacuum: 0 J;
- subcritical 4 mm at 5 m/s: drag work 2.6e-4 J, input 0 (originally 2.6e-6 J);
- a 2 mm drop at 20 m/s (We = 13.3, ~5 % above critical) no longer breaks. Drag brings it below
  We_c in ~13 ms, before the Pilch–Erdman breakup time of 14 ms. It used to break into 1.59 mm.

## 4. Self-limiting aerodynamic fragmentation (already present)

Isolated parcels, no gravity, 2–8 mm at 10–50 m/s (table "Aerodynamic breakup"):

- d₃₂ stops at about d_stable(U₀) = We_c σ / (ρ_a U₀²) within 10–50 ms and never decreases
  afterwards, in both models. 4 mm at 30 m/s: d_st = 0.80 mm; original 0.83 mm, corrected 1.05 mm,
  because the drop slows while it gathers energy.
- d_min ≥ 0.3 mm in every case. `min_diameter` (10 µm) was never reached
  (`breakups at min_diameter` = 0).
- Aerodynamic input over 1 s: original ≈ 1e-2 of KE₀; corrected ≈ 1e-3 (most drag work happens
  after the fragments are stable).
- Timestep 1/120 to 1/960: final d₃₂ 0.91–1.05 mm (corrected), 0.83–1.0 mm (original).

So the cascade the hypothesis feared (more fragments → more drag work → more breakup) does not
happen. The breakup target is the size that is stable at the current speed, and the speed only
falls.

## 5. Bulk liquid and impacts: the actual cause (corrected in the second iteration)

Fountain 6 m/s, h = 0.1, 3 s, original model:

| reservoir source | J |
|---|---|
| aerodynamic (η_a W) | 4.0 (corrected model: 0.06–0.10) |
| liquid–liquid impact, S2 | **133.6** |
| parcels on solids | 7.2 |
| splash on liquid | 7.5 |
| kinetic energy created by velocity reassignment (unpaid) | **+76** (other runs +19 … +80) |

Liquid → spray in the same run: 52 kg shed with an *impact*-sized target, 4.9 kg with an
aerodynamic one, and 34 kg of whole particles detached. There were 678 parcel breakups by impact
and 16 by air.

Causal test (jet into a pool, `cause`, original and corrected alike): with η_c = 0 the jet makes
**no** spray at 6 or 15 m/s. Without impact-sized targets, the water that is shed rejoins the pool
(mostly 8 mm drops). Mist appears only with both on, at 15 m/s: in the corrected model on the
GPU, 6 % of the spray is mist and d₃₂ = 0.15 mm.

Inconsistencies, in order of importance:

1. **Liquid–liquid impact energy is not taken from motion**, `SprayKernels.hpp` `surfaceForces`.
   Each step, E_b += η_c ½ m u² (u / 2r) dt, with u the fastest approach of any liquid neighbour
   within one spacing. This is a power estimate. It is tied neither to the kinetic energy the PBF
   collision actually removes nor to the impact's duration, so a persistent PBF approach (a
   compressed jet, the pump's insertions) feeds it every step. Measured: the PBF constraints,
   solids and XSPH change the liquid's kinetic energy by a *net* **+25 to +900 J** (fountains
   +25 … +209 J, jets into a pool +360 … +900 J): PBF injects energy. The particles that lose energy lose 1.9–2.2 kJ in total. The S2 input is 1.4–1.65×
   η_c times even that gross loss. It is the dominant source, about 90 % of all reservoir input.
   (The stretched jet's drop from 0.64 to 0.13 between dt = 1/240 and 1/480 has a different
   cause, PBF cohesion: see "Stretched jet" below.)
2. **K with the PBF particle's equivalent diameter**, `breakupTarget`. K = We·Oh^−0.4 ∝ U² d^1.2.
   With d = 62 mm (h = 0.1) the splash threshold K_crit = 657 is crossed at an approach of
   0.19 m/s, and with d = 0.25 m (h = 0.4) at 0.08 m/s, so PBF jitter alone triggers it. The
   target, d·(K_crit/K)^{1/1.2}, does not depend on d at all: it is the drop size that would just
   not splash at that speed. At impact speeds of 10 / 15 / 20 m/s it is 83 / 42 / 26 µm.
   Droplets below 57 µm have τ_p < `mist_time` = 10 ms and count as mist, so every liquid–liquid
   approach above ~13 m/s (the 15 m waterfall, the 17 m/s jets) makes mist directly. **This step
   bypasses the aerodynamic feedback entirely.** Mundo's correlation is for a real drop hitting a
   wall and gives secondary drops as a fraction of that drop. Here it is applied to bulk liquid,
   which has no such drop.
3. **Velocity reassignment creates kinetic energy**, `detachLiquid`. Shed water leaves with the
   local mean velocity and the parent keeps the momentum difference. That adds
   ½ μ |m(v_loc − v)/m_rest|² of relative kinetic energy (μ = m_shed m_rest/m), and nothing pays
   for it: +19 … +80 J in the fountains, comparable to all the surface energy created there
   (80–88 J). Whole detachments give the jump to the neighbours, which to first order dissipates
   −½m|Δv|²; that is the negative values in the pool runs.
4. Breakup rounds N up: `breakParcel` uses N = ⌈(d/d_target)³⌉ with N ≥ 2, so a drop 3 % above
   its stable size breaks into 2 drops of d/1.26. The surface is paid for, but the fragments are
   up to 26 % smaller than stable.
5. d_max splits create surface without charging it (by design, see [Spray and mist](../../USER_GUIDE.md#spray-and-mist-breakup-model)). That is 1.5–1.9 J per
   fountain run.
6. Drained water kept its reservoir and brought it back on respawn. **Fixed** in this iteration
   (zeroed and booked when drained).

Checked and consistent:

- Surface cost of breakup: w σ π d² (N^{1/3} − 1), which is w × 4πσR²(N^{1/3} − 1), paid from
  E_b. The spray's surface energy changes exactly by spent + uncharged − freed (0.15107 J vs
  0.15107 J).
- Child relative kinetic energy is paid in shedding and splitting.
- A numerical split halves E_b between the halves, with no duplication; a merge sums them.
- Coalescence books the absorbed share of E_b and the surface it frees.
- Deposits remove the parcel's E_b.
- Mass is conserved to 2e-7 in every run, CPU and GPU.

## 6. Dense parcels (investigated, not implemented)

Every droplet of a parcel sees the free air. The drag "optical depth" of a cloud of size h is
X = ¾ C_D α/(1 − α) h/d, with α the kernel volume fraction of all water at the parcel. In the
fountains and pool, 85–95 % of the spray mass has X > 1 and 42–64 % has X > 10 (h = 0.1). At
h = 0.05 it is 45–48 % and 24–31 %. All spray has mass loading ρ_wα/(ρ_a(1 − α)) > 1. In those
clouds the droplets drag their air along and shield each other. Per-droplet drag then
overestimates both deceleration and drag work by up to a factor (1 + X), and tends towards the
drag of a bluff body of size h.

A quasi-steady correction (relative velocity U/(1 + X)) was tried and rejected. It ignores the
cloud air's inertia: the droplets cannot accelerate air with 1000× their mass, but the formula
lets them. It also diverges as U → 0, where a 1 µg "cloud" kept 2.7 mm/s forever. Doing this
properly needs a per-parcel air velocity state (two-way coupling), which is a model of its own.
It does not explain the mist: the aerodynamic input is ~1 % of the reservoir input in liquid
scenes.

## 7. Feasible droplet sizes at our speeds (`sizes`)

| U (m/s) | d_stable | breakup time of a d_max drop | energy limit, η_a of ½U² | impact size, K = 657 | energy limit, η_c of ½U² |
|---|---|---|---|---|---|
| 5 | 28.8 mm | 234 ms | 3.5 mm | 264 µm | 691 µm |
| 10 | 7.2 mm | 117 ms | 0.86 mm | 83 µm | 173 µm |
| 15 | 3.2 mm | 78 ms | 0.38 mm | 42 µm | 77 µm |
| 20 | 1.8 mm | 59 ms | 0.22 mm | 26 µm | 43 µm |

Aerodynamic breakup at the speeds in our scenes (≤ 20 m/s) cannot go below ~1.8 mm: d_stable is
the binding limit, the energy limit is lower. Even after breakup the fragments are mm-sized and
decelerate within metres. Sub-100 µm droplets can only come from impacts (or film and bubble
bursting, not modelled). The impact size K_crit gives is smaller than η_c's energy limit at every
speed, so impact targets are always energy-limited in mass, not in size. The K target reaches
`min_diameter` (10 µm) only at impact speeds above ~35 m/s. In the fountains it was hit in 2 of
~850 breakups (one original run), where the impact speed is measured from a solid's push-out over
one step. It does not shape the distributions.

## Resolution and timestep

| run | spray mass fraction (original → corrected) |
|---|---|
| stretched 3 × 3 jet, dt = 1/240 → 1/480 | 0.64 → 0.13 (original), 0.60 → 0.11 (corrected); PBF cohesion, see "Stretched jet" |
| fountain 3 m/s, h = 0.1 → 0.05 | 0.33 → 0.015 (original), 0.35–0.37 → 0.02 (corrected) |
| fountain 6 m/s, h = 0.1 → 0.05 | 0.37–0.41 → 0.29 (original), 0.34–0.35 → 0.30 (corrected) |

Both follow the impact pathway (findings 1–2). Repeating the same fountain gives a spread of
about ±0.03 in the spray fraction (thread order).

## Impact corrections (implemented, second iteration)

Corrections 1–4 below are now in the code; 5 is not. Raw outputs: `impact_corrected_cpu.md`,
`impact_corrected_gpu.md`.

- **Input from lost kinetic energy.** `FluidKernels::updateVelocity` stores, for each active
  liquid particle, the kinetic energy the PBF step removed:
  max(0, −½m(|v_new|² − |v_pred|²) − ½m|g dt|²). The last term is the step's own gravity
  artifact. S2 (`SprayKernels::surfaceForces`) adds η_c times this value, in place of the
  approach-speed estimate.
- **No K for bulk liquid.** S3 (`detachLiquid`) sizes shed water by the aerodynamic target
  only. K = We·Oh^-0.4 still sets the splash size of parcels that hit liquid or solids.
- **Detachment kinetic energy paid.** When water is shed, the parent and child split their
  relative velocity so momentum is conserved. That relative kinetic energy is charged to the
  reservoir; if the reservoir cannot pay, the shed mass is scaled down.
- **Real fragment count.** N = (d/d_target)³ without rounding up. Splits of less than 3% are
  skipped.

| run | spray fraction: original | drag fixed | impact fixed (CPU / GPU) | d32 now | mist (< 50 µm) now |
|---|---|---|---|---|---|
| fountain 3 m/s, h = 0.1 | 0.33 | 0.35–0.37 | 0.08 / 0.03 | 1.5–2.8 mm | 0 |
| fountain 6 m/s, h = 0.1 | 0.37–0.41 | 0.34–0.35 | 0.33–0.36 / 0.46 | 2.6–3.7 mm | 0 |
| fountain 3 m/s, h = 0.05 | 0.015 | 0.02 | 1e-4 / 2e-4 | 1.6–3.4 mm | 0 |
| fountain 6 m/s, h = 0.05 | 0.29 | 0.30 | 0.27 / 0.21 | 3.8–3.9 mm | 0 |
| stretched jet, dt = 1/240 | 0.64 | 0.60 | 0.99 / 1.0 | 4.8–5.1 mm | 0 |
| stretched jet, dt = 1/480 | 0.13 | 0.11 | 0.37 / 0.39 | 5.1–5.3 mm | 0 |
| jet into pool 15 m/s, all on | – | – | 0.035 / 0.013 | 0.36–0.73 mm | 0 |

What changed:

- **Mist is gone.** With the impact target removed, no case produces droplets below 50 µm. The
  smallest drops are 74–130 µm in the fountains and ~107 µm in the 15 m/s jet. The 15 m/s jet
  puts most of its spray mass at 200 µm–1 mm. The size now follows the energy available
  instead of a K_crit independent of parcel size.
- **Impact pathway works again.** Fountain 6 m/s, 3 s:
  - liquid–liquid input: 134 J → 67 J;
  - velocity reassignment: +19 … +80 J created → −100 … −137 J dissipated;
  - child kinetic energy paid from the reservoir: 22 J.
- **Spray needs η_c.** With η_c = 0 there is no spray at all (the `cause` experiment). With
  impact targets switched off, spray drops below 0.6% at 6 m/s.
- **Ledger.** The reservoir closes to ~1e-9 of the input in every run. Mass drifts by less
  than 1e-7.

Still open:

- **Timestep dependence of the stretched jet.** Not a spray-model effect; see "Stretched jet"
  below.
- **Dense 4 mm parcel at dt = 1/120.** It does not fragment past 7 mm d32 at 1 s and keeps
  7.9 m/s. Every other dt gives ~1.0 mm and ~1.4 m/s. A single coarse step lets the first
  split happen before coalescence. Dilute parcels show no such effect.
- **CPU and GPU differ by up to ~2× in the low-spray cases** (3 m/s fountain, 15 m/s jet).
  These runs are dominated by a few events and depend on thread order. The 6 m/s cases agree
  within the repeat spread.

## Stretched jet: the timestep dependence comes from PBF cohesion

The 3 × 3 jet (`fft_spray_study jet`) gives a spray fraction of 1.0 / 0.39 / 0.11 at dt = 1/240,
1/480 and 1/960. The earlier guess (drag input of bulk liquid with the particle diameter) was
wrong: the jet's aerodynamic input is only 0.2–0.7 J, while its liquid impact input is 27–51 J.
The reservoir never limits the shedding: shed drops are ~5 mm and cost 0.09 J/kg of surface,
and 14–18 J stays unspent. What differs is how long the liquid passes S3's "thin" gate
(ρ < 0.5 ρ₀, or exposed area > 0.5 πd²). Measured with breakup switched off (same jet, the gate
evaluated but nothing shed):

| dt | liquid time in the gate (kg·s, of 4.46) | mean exposed area / πd² | mean ρ/ρ₀ |
|---|---|---|---|
| 1/240 | 3.27 (by exposure) | 0.49 | 0.98 |
| 1/480 | 0.32 (by exposure) | 0.42 | 0.89 |
| 1/960 | 0.10 (by low density) | 0.25 | 0.71 |

Before any spray model acts, the plain PBF liquid behaves differently:
- At 1/240 it pulls the column into beads at full density, which are highly exposed.
- At 1/960 it lets the column stretch out dilute.

Switching things off one at a time:
- No change: air drag off, CSF surface tension off, XSPH scaled with dt, 8 or 16 PBF
  iterations at 1/240.
- What decides it: the PBF cohesion, the pull of the density constraint on thin water
  (FluidSolver::Tuning, [Sticky water and cohesion](../../USER_GUIDE.md#sticky-water-and-cohesion)). It is scaled by (dt / (1/240))³, so it is 1,
  1/8 and 1/64 at the three timesteps.
  - Exponent 2 instead of 3 only moves the jump: 0.99 / 0.96 / 0.
  - Cohesion 0 lets the column expand like a gas: mean ρ/ρ₀ 0.35 → 0.26. Spray 0.05 / 0.11 / 0.34.

The 3 × 3 column, with one particle around the axis, is below what PBF resolves. Its fate is
decided by that numerical pull. Wider columns, same ramp:

| column | spray fraction CPU (dt = 1/240, 1/480, 1/960) | GPU |
|---|---|---|
| 3 × 3 | 1.0, 0.39, 0.11 | 0.97, 0.39, 0.13 |
| 5 × 5 | 0.065, 0, 0.038 | 0.063, 0, 0.051 |
| 7 × 7 | 0.022, 0, 0.025 | 0.022, 0, 0.024 |

Resolved columns shed a few percent with no trend in dt. That shows reduced timestep
sensitivity, **not** numerical convergence: there are only three timesteps and one resolution
(h = 0.1 m), 1/480 sheds nothing while its neighbours shed a few percent, and 1/960 is outside
the range the cohesion scaling was tested for. Convergence would need a refinement study in both
dt and h with a fixed physical jet. The detail:
- At 1/240 the ends of the column shed.
- At 1/960 low-density water sheds; 960 steps/s is outside the 240–600 range the cohesion
  scaling was tested for, where it "lets the water expand".
- At 1/480 nothing sheds.

CPU and GPU agree. Raw outputs: `jet_cpu.md` and `jet_gpu.md`.

No spray-model change follows from this. The spray model converts what the liquid presents,
and its energy accounting is the same at every dt. Until the PBF side changes, judge stretched
sheets and jets only where they are at least ~5 particles across.

Future work (not implemented; both change the whole fluid solver and need their own
validation: settling pool, density error, buoyancy, the fountain and the deformable coupling):

1. **Unilateral density constraint with physically consistent surface tension.** Clamp
   C = ρ/ρ₀ − 1 to C ≥ 0, so PBF only resists compression and the numerical pull on thin water
   disappears, together with its dt³ scaling. Cohesion then has to come from a real surface
   force, e.g. Akinci et al. 2013 (pairwise cohesion plus a curvature term, momentum-conserving
   by construction, with adhesion to solids), calibrated so a still pool keeps ρ₀ at the surface.
   The CSF force here would have to be replaced or bounded first (see "Surface tension on sparse
   liquid"): it is not reliable where the particles are sparse.
2. **XPBD-style compliant density and cohesion constraints** (Macklin et al. 2016). A compliance
   α̃ = α/dt² on the density constraint, and a separate compliance on its tensile side, makes
   the stiffness a material property instead of a function of dt and the iteration count. That
   would replace the hand-tuned (dt/dt_ref)³ cohesion factor with a principled dt dependence.
   It needs the Lagrange multipliers kept across iterations, a calibration of α, and a check that
   the GPU Jacobi iterations still converge.

## Spray rejoining on the ground: bouncing particles (fixed)

In the fountain, single water particles appeared outside the basin, about 5 cm "drops" where
a spray dot had been. They then jumped up and down. Tracking them every step showed every
launch at the same +5.02 m/s, whatever the impact speed.

**Cause.** A parcel is kept out of the solids only by its droplet radius (≤ 4 mm), so it rests
a few millimetres above the ground. When it rejoins as liquid (`takeDeposits`, a calm film on a
solid with half a liquid mass), it becomes a particle whose contact radius is half a spacing
(2.5 cm at h = 0.1), about 2 cm inside the ground. In the next step the contact projection moves
it out, and `updateVelocity` turns that move into v = Δz/dt = 0.021 × 240 = 5.02 m/s (1.3 m high).
It lands as a lone exposed particle, sheds back into spray, lands and rejoins again. The split
of a heavy liquid particle (two halves ± a quarter spacing along the normal) did the same to its
lower half on the ground (4.4 m/s).

**Fix** (`SprayKernels::placeLiquid`). Liquid created in S7 is moved out of the solids (ground,
terrain, basin boxes) by its own contact radius at the moment it is created. S7 runs after
`commit`, so x is the next step's start position. x and p move together and v is unchanged, so
nothing is turned into a velocity and the reservoir gets no impact energy (`applyCorrection`
finds nothing to push). The lift changes only the potential energy, m g Δz ≈ 0.014 J per
particle, which is not booked; the launch it replaces gave ½ m (5 m/s)² ≈ 0.9 J. Rigid and
deformable bodies are not included: a parcel resting on a body that rejoins keeps the old
behaviour.

**Tests.** `test_spray` check 13 (CPU and GPU):
- A parcel of half a liquid mass rejoins on the bare ground: fastest rise 0.000 m/s, at its
  contact height 0.025 m. Without the fix: 5.5 m/s, 1.57 m high.
- A lone particle on the ground takes deposits until it splits: fastest rise 0.19 m/s, which is
  PBF pushing the two halves to rest spacing. Without the fix: 4.35 m/s.

Fountain census, 3 s outside the basin rim after 2 s:

| | upward reversals of liquid (at the ground) | fastest | spray → liquid | liquid → spray |
|---|---|---|---|---|
| before, CPU (two runs) | 44 (33 at the ground) in the first | 5.0–5.5 m/s | 50–190 | 23–71 |
| fixed, CPU | 0 | – | 95 | 22 |
| fixed, GPU | 0 | – | 34 | 6 |

Parcels still rejoin outside the basin and lie there as single particles: that is water that
splashed out. It no longer bounces.

## Surface tension on sparse liquid (investigated, not changed)

The debug output of the fountain also showed lone particles getting **sideways kicks of
2–2.6 m/s** in one step from the CSF surface tension (S2: F = −σ κ A n, κ = 2 curl/spread over
the surface neighbours). `fft_spray_study tension` (raw: `tension_cpu.md`, `tension_gpu.md`) runs
each case with σ = 0.072 and with σ ≈ 0, in vacuum, without gravity and breakup. The difference
is the tension's own effect.

**Curvature is unreliable where particles are sparse.** With one surface neighbour at distance
r, the estimate reduces to κ ≈ (n_j − n_i)·(x_j − x_i)/r², about 4/r for opposite normals. It is
unbounded as two particles overlap. A pair (true 2/R = 51 m⁻¹ for its volume) gets:

| separation / spacing | 0.0005 | 0.002 | 0.01 | 0.05 | 0.1 | 0.25 | 0.5 | 1.0 | 1.5 |
|---|---|---|---|---|---|---|---|---|---|
| κ_eff (1/m) | 1.8e5 | 4.3e4 | 1.9e5 | 1.9e3 | 840 | 351 | 1.7e3 | 1.7e3 | 19 |
| kick (m/s) | 1.56 | 0.45 | 1.64 | 0.021 | 0.009 | 0.003 | 0.018 | 0.015 | 0.0002 |

So the kicks of 1.5–2.6 m/s come from near-coincident particles: up to 3,800 × the real
curvature. Even at normal spacing it is 7–37 × too large, but the kick is then ~0.02 m/s. CPU and
GPU agree. Near the ground S1 dropped the upward part of the colour gradient (since fixed, "Surface
normals near solids"), so a pair on the floor had horizontal normals: the kicks acted along the
ground, which made particles skate.

The **normals** of a lone particle or a pair are the axis between the particles, not a surface
normal. A single isolated particle has no gradient and gets no force (correct, but also no
cohesion).

**Net momentum: none measurable.** The two kicks of a pair are equal and opposite (net / sum =
0 at every separation, also on the ground). In resolved blobs (93–125 particles: ball, cube,
2.5:1 ellipsoid) the net tension impulse is 0.6–3 × 10⁻⁴ of the sum of the per-particle
impulses. The centre of mass drifts by 2–7 mm/s, about the same as with σ ≈ 0 (2–4 mm/s,
PBF alone). CSF is not pairwise antisymmetric in general (different A or κ on the two
sides), but the measured imbalance is small.

**Energy: injected for sparse particles, not for resolved blobs.**
- A near-coincident pair kicked apart at 1.6 m/s gains ½ · 2 · 0.07 kg · (1.6 m/s)² ≈ 0.18 J.
  Its surface energy is σ A ≈ 2.6 × 10⁻⁴ J, so that is about 700 × what it could release: the
  kick creates energy.
- In resolved blobs E = KE + σA only decays after settling (0.10–0.28 J at 0.5 s down to
  0.02–0.08 J at 2.5 s). Short rises of up to 0.03 J are exchanges between KE and the area
  estimate, with no sustained growth.

**Corrections considered** ((a) is now implemented, next section):
- (a) Bound κ by what the particles resolve, e.g. |κ| ≤ 2/r_particle, or require a minimum
  number of surface neighbours before CSF acts.
- (b) Replace CSF on sparse liquid by a pairwise cohesion force (momentum-conserving and
  bounded, Akinci et al. 2013; see "Future work" above).
- (c) Limit the tension's work per step to the surface energy the particle can release.

(a) is the smallest change. (b) fits the unilateral-constraint route for PBF.

## Curvature bound |κ| ≤ C_κ / h (implemented)

`fft_spray_study curvature` (raw: `curvature_cpu.md`, `curvature_gpu.md`). The tension is now read
directly: `FluidSolver::tensionAccelerations()` gives a = −σκA n/m per particle, applied in the
next step as v += a dt. So κ = |a| m/(σA), the kick is |a| dt, the net force is |Σ m a| / Σ m|a|,
and the work of the kicks is W = Σ ½m(|v + a dt|² − |v|²). The earlier `tension` experiment
compared two runs (σ and σ ≈ 0); on the GPU that difference also contains PBF noise.

**Convention.** S2 computes κ = div n_out with n_out = −∇c/|∇c|, normalised so that a sphere
gives +2/R: the sum of the two principal curvatures, positive for convex liquid. F = −σκA n_out
points inwards on a drop. The bound acts on |κ|, so concave parts (κ < 0) are bounded the same
way.

**C_κ from the finest liquid the discretisation carries.** PBF holds liquid in units of one
particle of volume s³ (s = h/2). The smallest closed body of liquid is one such particle. As a
sphere it has R₁ = (3/(4π))^(1/3) s = 0.620 s = 0.310 h, so 2/R₁ = 6.45/h. A larger curvature
describes a feature smaller than one particle, which the particles cannot carry. Other measures
give the range:
- a sphere the kernel resolves (radius h): 2/h, so C_κ = 2;
- a thread one particle thick (cross-section s², R = 0.564 s): 1/R = 3.5/h;
- one particle as a sphere: 6.45/h;
- the sphere of the contact radius s/2: 8/h, an upper limit.

C_κ = 6.45 (64.5 1/m at h = 0.1, 129 at h = 0.05) is the upper end of the physical range. It
removes only estimates that no particle configuration can stand for, so it adds no
resolution-dependent damping to shapes the liquid does resolve. `Spray::curvatureBound`, scene
key `curvature_bound`; ≤ 0 switches it off.

**Implementation.** One line in S2: κ is clamped before F = −σκA n is formed. The force is not
clamped. A pair keeps equal |κ| and opposite normals, so its forces stay equal and opposite.

**Sparse clusters** (GPU; maxima over sides of 0.0005–1 spacing, 0.25 s in vacuum). The CPU
cross-check (pairs and triangles at h = 0.1, dt = 1/240) gives the same numbers. Without → with
the bound:

| cluster | h | dt | max κ (1/m) | max kick (m/s) | W / (σA) |
|---|---|---|---|---|---|
| pair | 0.1 | 1/240 | 4.2e5 → 64.5 | 4.8 → 7.3e-4 | 5100 → 0.03 |
| pair | 0.1 | 1/960 | 234 → 64.5 | 4.6e-4 → 1.3e-4 | 0.37 → 0.27 |
| pair | 0.05 | 1/240 | 468 → 129 | 7.3e-3 → 2.0e-3 | 1.3 → 0.28 |
| pair | 0.05 | 1/960 | 231 → 129 | 5.6e-4 → 3.1e-4 | 0.31 → 0.23 |
| triangle | 0.1 | 1/240 | 2530 → 64.5 | 0.048 → 1.2e-3 | 23 → 1.6 |
| triangle | 0.1 | 1/960 | 152 → 64.5 | 4.5e-4 → 1.9e-4 | 0.27 → 0.23 |
| triangle | 0.05 | 1/240 | 838 → 129 | 0.028 → 4.3e-3 | 9.0 → 0.99 |
| triangle | 0.05 | 1/960 | 174 → 129 | 6.2e-4 → 4.6e-4 | 0.19 → 0.17 |
| tetrahedron | 0.1 | 1/240 | 354 → 64.5 | 8.0e-3 → 1.5e-3 | 0.92 → 0.45 |
| tetrahedron | 0.1 | 1/960 | 122 → 64.5 | 4.5e-4 → 2.4e-4 | 0.19 → 0.17 |
| tetrahedron | 0.05 | 1/240 | 506 → 129 | 0.021 → 5.5e-3 | 4.0 → 1.3 |
| tetrahedron | 0.05 | 1/960 | 154 → 129 | 7.1e-4 → 5.9e-4 | 0.10 → 0.10 |

- Without the bound, the estimate depends mainly on how close PBF leaves two particles after a
  step: 4 × 10⁵ 1/m at dt = 1/240 and 234 1/m at 1/960 for the same pair. With the bound, the
  worst case is C_κ/h at every dt, and the kick is at most σ (C_κ/h) A dt/m.
- The remaining work is at most 1.6 × the cluster's surface energy over 0.25 s (triangle,
  h = 0.1, dt = 1/240). That is 2.6 mJ, with kicks ≤ 1.2 mm/s. CSF with a bounded κ is still not
  exactly energy consistent on a three-particle cluster: the tension pulls in, PBF pushes out.
  Option (c) would close this; it is far below anything visible.
- Pairs on the ground give the same numbers as in the air: their axis is horizontal, so the
  ground's former correction of the normal (dropping its upward part, next section) changed
  nothing. These cluster runs were made before the ground counted as liquid in ∇c.

**Momentum.** Pairs have net 0 with and without the bound. In the air, triangles and tetrahedra
have net ≤ 1e-7 with the bound and 4e-3–2e-2 without: the unbounded estimate was the more
asymmetric. A tetrahedron on the ground had net 0.27–0.33 with or without the bound. That came
from the normals near solids, not from the curvature (next section, now fixed).

**Resolved blobs, σ = 0.072** (0.5 s, dt = 1/240; CPU and GPU agree):

| blob | h | at the bound in step 1 (C_κ = 2 / 4 / 6.45) | κ in step 1 (1/m) | max κ, none → 6.45 | W (J), none → 6.45 |
|---|---|---|---|---|---|
| ball R = 0.15 m | 0.1 | 72/92, 0, 0 | 33.6 | 52.9 → 52.9 | 0.0087 → 0.0087 |
| ball R = 0.15 m | 0.05 | 230/894, 0, 0 | 56.4 | 86 → 86 | 0.0058 → 0.0058 |
| cube 0.2 m | 0.1 | 100/124, 8, 0 | 45.3 | 53.8 → 53.8 | 0.0138 → 0.0138 |
| cube 0.2 m | 0.05 | 348/728, 8, 0 | 106 | 106 → 106 | 0.0105 → 0.0105 |
| ellipsoid 0.5 × 0.2 × 0.2 m | 0.1 | 46/78, 2, 0 | 41.4 | 102 → 64.5 | 0.0098 → 0.0092 |
| ellipsoid 0.5 × 0.2 × 0.2 m | 0.05 | 228/652, 0, 0 | 68.7 | 115 → 115 | 0.0073 → 0.0073 |

- With C_κ = 6.45 no surface particle starts at the bound, at either resolution. Ball, cube and
  the fine ellipsoid get exactly the tension they have without it (step-1 κ, kicks, net, W and
  σ ΔA identical). Only the coarse ellipsoid reaches 102 1/m while it deforms, and is clipped to
  64.5 (W −6%).
- C_κ = 2 clips 25–80% of the surface particles, and C_κ = 4 clips cube edges and corners. Both
  would suppress resolved tension.
- **The estimator is biased high on resolved surfaces.** The ball should give 2/R = 13.3 1/m, but
  the estimate is 34 (h = 0.1) and 56–86 (h = 0.05): 2.5–6 × too high, and higher at the finer
  resolution (the particle lattice's roughness). This is why C_κ cannot be lower without cutting
  into resolved tension. It is also an argument for (b) in the long run.

**Capillary relaxation with σ × 100** (7.2 N/m, ellipsoid 2.5:1; axis ratio after 1.5 s; GPU, the
CPU runs only h = 0.1, dt = 1/240):

| h | dt | σ ≈ 0 | no bound | C_κ = 6.45 |
|---|---|---|---|---|
| 0.1 | 1/960 | 1.92 | 1.79 | 1.79 (identical) |
| 0.05 | 1/240 | 1.53 | 1.12 | 1.12 (identical) |
| 0.05 | 1/960 | 2.36 | 2.01 | 2.21 |
| 0.1 | 1/240 | 4.21 (CPU 2.93) | 0.96 (CPU 0.71) | 4.30 (CPU 2.40) |

- In two of four cases the bound changes nothing. At h = 0.05, dt = 1/960 it removes about 60%
  of the relaxation the tension drives.
- At h = 0.1, dt = 1/240 even σ ≈ 0 stretches the coarse ellipsoid (79 particles) to 4.2. The
  unbounded run "relaxes" only through curvatures far above anything the shape resolves. That
  case cannot be interpreted.
- At 100 × σ, the high bias of the estimator on deforming tips reaches the bound; at the physical
  σ it does not (table above).

**Scenes** (4 s; reservoir inputs from the ledger; kicks = liquid particles changing velocity by
> 1 m/s beyond gravity in one step, from 1 s on). Without → with the bound:

| run | splash input (J) | surface spent (J) | solid impact input (J) | liquid impact input (J) | spray mass fraction | max liquid speed (m/s) |
|---|---|---|---|---|---|---|
| fountain, GPU | 23.6 → 15.4 | 31.7 → 22.2 | 11.7 → 10.0 | 354 → 350 | 0.0074 → 0.018 | 12.6 → 14.3 |
| fountain, CPU | 26.3 → 14.7 | 36.3 → 21.0 | 15.2 → 8.8 | 374 → 353 | 0.029 → 0.0055 | 27.2 → 13.3 |
| waterfall, GPU | 2.08 → 1.95 | 3.13 → 2.92 | 0.84 → 0.99 | 1279 → 1277 | 0.0049 → 0.0035 | 9.5 → 10.5 |
| waterfall, CPU | 2.37 → 2.73 | 3.43 → 4.11 | 0.92 → 1.67 | 1280 → 1285 | 0.0053 → 0.0057 | 11.5 → 10.0 |

- In the fountain, the splash input and the surface energy spent fall by about a third (36–44%
  and 30–42%) on both devices. The liquid impact input changes by only 1–6%.
- The spray mass fraction moves in opposite directions on CPU and GPU, so a single run does not
  settle it. The reservoir inputs are the robust measure.
- The CPU fountain without the bound had a liquid particle at 27 m/s (nozzle: 4 m/s).
- The waterfall shows no consistent change: −6% splash input on the GPU, +15% on the CPU. That
  is within the run-to-run scatter. Its liquid stays resolved, so the bound rarely acts there.
- The "kicks > 1 m/s" count (4.1–4.7 × 10³ /s in the fountain, 9.7 × 10³ /s in the waterfall) is
  dominated by PBF impacts and hardly changes: the tension kicks were few, but each injected
  energy.
- Stretched jet (3 × 3 and 5 × 5, dt = 1/240 and 1/960): the reservoir inputs agree within a few
  percent, and the 3 × 3 jet's spray (≈ 1 at 1/240, 0.1–0.13 at 1/960) is the same with and without
  the bound. Its timestep dependence is PBF cohesion, as found above; the bound does not remove it.
  On the GPU the 3 × 3 jet at 1/960 loses its 15 kicks/s.

## Surface normals near solids (implemented)

**Before.** S1 dropped the part of ∇c that points away from the ground (within h of `groundZ`)
and from the terrain, because there are no particles below them. Basin boxes and bodies were
already sampled with wall particles that count as liquid in ∇c. Without them, near the ground:
- a film one particle thick had no exposed area at all: its in-plane ∇c cancels, and the
  ground's part was missing;
- every normal in the bottom band (z < h) was horizontal, including the side of a resting
  cap, whose free surface there is tilted;
- a tetrahedron on the ground got a net tension force of 0.27–0.33 of Σ m|a| (along the
  normal of the ground; its three bottom particles had horizontal normals, the top one a full
  one).

**Change** (`halfSpaceColour`, S1). The ground and the terrain now count as liquid in ∇c, the
way the wall particles make the basin boxes look. Each one is a solid half-space with c = 1
below its plane; for the terrain that is the plane of the triangle under the particle. It
enters in the continuum limit of a wall-particle sum:

∫_solid ∇W dV = −n_solid ∫_plane W dA,  ∫_plane W dA = 30/h⁶ (h a⁴/4 − a⁵/5),  a = h − |d|

(divergence theorem, spiky kernel, d = distance to the plane). This is 1.5/h at d = 0 and
0.95/h at the resting height d = h/4. `areaScale` is calibrated on a flat lattice surface, and
the half-space gives a film's top exactly that area: 1.00 s² per particle on the ground, on
flat terrain and on a 20° slope (check 15).

**What it touches.** Only S1's ∇c, i.e. the normal n and the exposed area A. These feed the
CSF force, the drag of exposed liquid and the detachment trigger. Mass, density, the PBF
pressure, collisions, friction and the reservoir inputs never see the half-spaces. Liquid
resting on a solid has A = 0 in its bottom layer (check 15): the solid surface is not counted
as an interface.

**Implicit wetting assumption.** Counting the solid as liquid in ∇c, here as for the wall
particles, means:
- The liquid–solid interface carries no area and no tension. The dry solid surface carries none
  either (it has no particles).
- At the contact line the estimator sees the free surface continue along the solid. A particle
  at the edge of a resting layer has liquid on one side above it and solid all around below, so
  its normal tilts from the horizontal (before) towards the solid's normal. For CSF that is a
  contact line on the wetting side: there is no contact angle and no contact-line (Young) force.
  Real water on rock or soil wets partially; the model has no contact angle to calibrate.
- A sparse cluster on a solid is a small bump on a "liquid" surface. Its normals point away from
  the solid and its curvature is positive, so its tension presses it against the solid, which
  takes the force (the Laplace pressure on the wetted area). This is the net normal force in the
  table below; the net force along the solid stays zero.

**Validation** (`fft_spray_study ground-normals`; raw outputs `ground_normals_before_gpu.md`,
`ground_normals_after_gpu.md`, CPU cross-check `ground_normals_*_cpu.md`). Stationary liquid on
the ground, on flat terrain and on a 20° terrain slope: 1 s with gravity and spray on, σ = 0.072
(the cube also 7.2), h = 0.1 / 0.05, dt = 1/240 / 1/960. Every run is made twice, with the
tension force and without it (C_κ = 10⁻⁹: κ ≈ 0, with σ unchanged for the breakup criteria).
The difference between the two isolates what the tension does. Flat terrain gives exactly the
ground's numbers (the same half-space through the terrain's code path).

Resolved liquid (cap R = 0.15 m, a slab three layers thick, a cube of 0.2 m; 16 runs per
surface), before → after on the GPU:

| quantity | ground | 20° slope |
|---|---|---|
| net tension along the solid, Σ m a_t / Σ m \|a\| (median) | 0.022 → 0.016, lower in 14 of 16 | 0.035 → 0.018, lower in 15 of 16 |
| net tension normal to the solid | 0.41–0.56 → 0.27–0.56 | 0.42–0.57 → 0.24–0.56 |
| centre of mass moved in 1 s (gravity; σ = 0.072) | 6–84 mm (settling), −6 % … +12 % | 0.12–0.56 m (sliding), −10 % … +15 % |
| drift: moved with − without tension | 1–22 mm → 1–24 mm | 7–84 mm → 2–95 mm |
| largest \|v − v_com\| in the last 0.5 s, with / without tension | 0.38–1.38 / 0.38–1.24 → 0.39–1.17 / 0.40–1.00 m/s | 0.56–2.23 / 0.63–2.10 → 0.51–2.24 / 0.72–1.92 m/s |
| reservoir input (impacts + aero) | −3 % … +2 % | −5 % … +10 % |
| spray formed | 0 → 0 | 0 → 0 |

- The net force along the solid roughly halves; the force normal to it (pressing the liquid on
  the solid, see above) also falls.
- Gravity's motion is intact. The changes in the slide down the slope (≤ 15 %) are no larger
  than the tension's own effect in either version (drift, up to 95 mm of 0.5 m).
- The spurious velocities are PBF noise at these resolutions: they are as large without the
  tension force as with it, before and after.
- The fragmentation reservoir's input changes only within the scatter of single runs (−5 … +10 %,
  in both directions), and no spray forms.
- Legitimate surface tension is intact. The cube at σ × 100 relaxes with tension work of the
  same size before and after. On the ground: 2.64 → 2.73, 0.47 → 0.42, 4.63 → 5.50 and
  0.72 → 0.67 J. On the slope: 3.28 → 3.22, 0.37 → 0.48, 4.66 → 6.51 and 0.66 → 0.53 J.

Sparse clusters (one particle, a pair, a triangle and a tetrahedron, side one spacing):
- A single particle on a solid now exposes its top face (A = s²; before 0). It gets no tension
  force: with no neighbours, κ = 0.
- The net force along the solid stays at the rounding level, ≤ 1e-3 (the 20° slope) and ≤ 4e-7
  (flat).
- The net force normal to the solid goes from 0 (pair, triangle) and 0.25–0.27 (tetrahedron) to
  0.31–0.90: the tension now presses the clusters against the solid. The tension's work stays
  ≤ 7e-4 J, and the reservoir input changes by 0–2 %.
- Where PBF itself launches the cluster, the outcome is chaotic. At h = 0.1, dt = 1/240 (and for
  the pair at h = 0.05, dt = 1/240), the PBF step throws pairs and tetrahedra at 2–5 m/s in the
  first step. That happens with and without tension, before and after the change (3.0–3.3 m/s
  before with tension off). What follows depends on whether the thrown liquid has exposed area,
  which it now has:
  - tetrahedron on the ground: spray 0 → 0.24, reservoir input 0.34 → 0.70 J;
  - tetrahedron on the slope: 0 → 0.22, 3.74 → 0.52 J;
  - pair on the ground: 1.45 → 0.76 J.

  At dt = 1/960, or at h = 0.05 for the triangle and tetrahedron, nothing is launched and the
  runs agree.

**Scene** (the terrain): `scenes/four_rivers_spray_coarse.json` (h = 0.4 m, 2.0 M particles,
8 s, GPU), before → after:
- spray mass from 1 s on (mean): 79.6 → 78.3 t (−2 %);
- spray mass at 8 s: 102.8 → 99.5 t (−3 %);
- parcels: 114 k → 113 k;
- mist: 5.5 → 3.4 kg.

The rivers run over the terrain as resolved layers, so the change is small, and it adds no
fragmentation. The fine variant (h = 0.3 m) was run and rendered only after the change.

The curvature bound was not changed for any of this (C_κ = 6.45 throughout).

## Mist rendering: cloud-like spray at impacts (rendering only)

Question: are the white, cloud-like puffs where the four rivers' lake jets land caused by the
volume reconstruction? Measured on frame 240 of `four_rivers_spray_fine.json` (h = 0.3 m,
175 k parcels, 97.7 t of spray; read from water.bin and the cached grids with Blender's Python).
Nothing in the solver was changed: masses, fragmentation, drag and the energy accounting are
as they were.

**The reconstruction is correct.** `blender_spray.py` puts every drop that is not drawn as a
sphere into σ_ext = Q Σ w πd²/4 / V (Q = 2), splats it trilinearly and blurs it with three box
filters (a Gaussian of sd spread/2, here 0.15 m). The written grid's integral equals the
parcels' cross-section exactly (6.776e4 m², ratio 1.0000), and σ is proportional to the drops'
cross-section per volume, σ = 1.5 Q ρ_s / (ρ_w d) for a local spray mass concentration ρ_s.
One inconsistency of the optical model: Q = 2 includes the diffraction peak, which for
millimetre drops leaves within ~0.01° and is not visible as scattering, but the material
scatters with anisotropy 0.5. The delta-Eddington scaling of water drops (g ≈ 0.87) gives
σ' ≈ 0.24 σ at g' ≈ 0.47. So of the default `density_scale` 0.02, a factor ≈ 0.24 is this
physics and ≈ 0.08 is artistic. Left as it is (the defaults' look is unchanged); recorded here.

**Where the extinction comes from:**

| | share of the volume's cross-section |
|---|---|
| drops ≥ 2 mm (153 k parcels, 94.5 t; only 32 drops per parcel are drawn as spheres, the other 10³–10⁵ go into the volume) | 0.58 |
| drops 1–2 mm / 0.5–1 mm / 200–500 µm / 50–200 µm / < 50 µm | 0.03 / 0.06 / 0.11 / 0.19 / 0.03 |
| parcels in the air (no liquid within one spacing) | 0.49 |
| parcels at the liquid surface (liquid in up to half of the 27 cells of one spacing around them) | 0.45 |
| parcels inside the bulk liquid | 0.07 |
| voxels inside the bulk (liquid in more than half of those cells) | 0.05 |

- The jets are dense spray: at the parcels the grid's σ is 67 1/m (median; 166 at 90 %), a
  local concentration of ~100 kg/m³ of 2–5 mm drops. Physically such a column is optically
  thick, white water. Even at 0.02 × the physical extinction, the column optical depth seen
  from above exceeds 3 over 374 m² and lies between 1 and 3 over another 88 m². Only ~200 m²
  is translucent haze (0.01 < τ < 1).
- One parcel on its own has a column optical depth of 0.64 (median; 6.2 at 90 %) through its
  centre, 0.013 / 0.12 at 0.02. 24 k of 175 k parcels would be visible alone (τ > 0.1).
- So the cloud is mostly not a reconstruction error and not dilute haze. It is the spray's
  quantity, drawn as a scattering medium. The volume representation and its Gaussian blur
  (sd = one spacing) give it the soft cotton-wool look; real millimetre drops at that
  concentration look grainy and glittering.

**Rendering-only factors** (`blender_spray.Spray`, off there by default; on by default in
`blender_import.py`: `--no-mist-mask`, `--mist-reference RHO` (default 10, 0: off),
`--mist-spread S`). Both factors are smooth functions
of blurred fields of moving particles, so there are no thresholds to pop:
- Masking: σ × (1 − c_l), clipped to [0, 1], where c_l is the liquid volume fraction (rest
  volume s³ per liquid particle, blurred over half a spacing). It removes the mist inside the
  water and halves it at the surface: −11.7 % of the cross-section.
- Concentration: σ × ρ_s / (ρ_s + ρ*), where ρ_s is the drops' mass per volume (the same splat
  and blur). The physical σ ∝ cross-section per volume is kept where ρ_s ≫ ρ*; dilute mist
  fades as ρ_s².

| grid (frame 240) | cross-section kept | area with τ above / 0.01–1 / 1–3 / > 3 (m²) |
|---|---|---|
| as before | 1 | 70 / 205 / 88 / 374 |
| mask | 0.883 | 74 / 213 / 93 / 355 |
| ρ* = 1 kg/m³ | 0.962 | — |
| ρ* = 3, mask | 0.813 | 83 / 180 / 79 / 333 |
| ρ* = 10, mask | 0.728 | 92 / 181 / 72 / 313 |

(The first area column is τ < 0.01.)
- Renders (jets close-up and overview, frame 240): the mask makes the feet of the jets
  clearer. ρ* = 10 kg/m³ trims the soft halo, so the jets' arms and the drawn drops read
  better; the dense core stays white, as it should. ρ* = 1–3 barely changes the image.
- Spreading: half the spread (`--mist-spread 1`, sd = half a spacing; the integral is
  unchanged) does the most against the cloud look: the plume becomes grainy white water.
  It is not checked over time; a narrower blur shows the individual parcels more, which may
  flicker (it cannot pop: there are no thresholds).

The showcase renders (`blender_import.py`) use the mask and ρ* = 10 kg/m³ by default;
`--mist-spread 1` is recommended for close views. Renders before this change had neither.

## Proposed corrections (status)

1. Implemented. Feed the liquid's reservoir from η_c of the kinetic energy each particle actually loses in
   the PBF step: the positive part of ½m(|v_pred|² − |v_new|²), already measured by the ledger.
   This replaces the approach-speed power estimate.
2. Implemented (aerodynamic target for bulk liquid). Do not use K with the PBF equivalent diameter for liquid–liquid approach. Size bulk shedding
   from a resolved length (d_stable, or the local sheet/ligament thickness), and keep K for
   parcels hitting surfaces, which are real drops.
3. Implemented (shed relative KE paid, mass scaled). Pay the velocity-reassignment energy from the reservoir, or limit the reassignment to what the
   reservoir can pay.
4. Implemented (no ceil, splits under 3% skipped). Let N in `breakParcel` be the real (d/d_target)³ (w is a mean anyway), or cap the fragments at
   the stable size.
5. Not done. Two-way air coupling for dense parcels (finding 6).
6. Withdrawn: a resolved length for the aerodynamic input of bulk liquid. The stretched jet's timestep
   dependence comes from PBF cohesion, not from the drag ("Stretched jet").
