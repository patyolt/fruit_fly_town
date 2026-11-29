# Friction ramp: simulation vs analytic

Simulated with `build/dev/fft_sim scenes/friction_ramp.json rigid` (run `runs/2026-11-29_00-17-41_2`), timestep 0.004167 s, 10 solver iterations; distance travelled along the slope (ground: along x) after 1.500 s.

| body | analytic (m) | simulated (m) | difference (m) | relative |
|---|---|---|---|---|
| holds | +0.0000 | +0.0000 | +0.0000 | +0.00 % |
| breaks | +2.1349 | +2.1326 | -0.0022 | -0.11 % |
| keeps-sliding | +1.9951 | +1.9965 | +0.0014 | +0.07 % |
| climbs | -0.1794 | -0.1763 | +0.0031 | -1.73 % |
| ground-slider | +1.3242 | +1.3180 | -0.0062 | -0.47 % |
| roller | +0.7136 | +0.7115 | -0.0021 | -0.29 % |

Expected discretisation error of symplectic Euler (the velocity is updated before the position):
about -v0 dt / 2 for a brick that slides to a stop and +a T dt / 2 for an accelerating one (dt = 1/240 s).

