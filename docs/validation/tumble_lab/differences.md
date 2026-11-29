# Tumble lab: simulation vs analytic

Simulated with `build/dev/fft_sim scenes/tumble_lab.json rigid` (run `runs/2026-11-29_03-54-36_3`), timestep 0.004167 s, 12 s, one frame per step.

## Body-frame angular momentum M(t) = R(t)^T L

Largest |M_simulated - M_exact| / |L| over the run. M is computed from the simulated orientation, so this
measures the orientation error that matters for the rotation. Last column: the same for the old solver
(angular velocity kept constant in flight), computed in closed form.

| plank | simulated | old solver (constant w) |
|---|---|---|
| long-axis | 4.1e-05 % | 39.0 % |
| middle-axis | 4.4e-02 % | 199.9 % |
| short-axis | 3.6e-03 % | 11.0 % |
| tumbling | 3.2e-02 % | 99.2 % |

## Middle-axis plank: flip times (M2 changes sign)

| flip | exact t (s) | simulated t (s) | difference (ms) |
|---|---|---|---|
| 1 | 1.2759 | 1.2759 | +0.013 |
| 2 | 3.8277 | 3.8277 | +0.040 |
| 3 | 6.3794 | 6.3795 | +0.067 |
| 4 | 8.9312 | 8.9313 | +0.094 |
| 5 | 11.4830 | 11.4831 | +0.121 |

The old solver never flips (constant angular velocity). L and E are kept to round-off by the integrator (tests/test_rigid.cpp, test 9).

