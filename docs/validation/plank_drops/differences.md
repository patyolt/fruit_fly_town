# Plank drops: simulation vs analytic

Simulated with `build/dev/fft_sim scenes/plank_drops.json rigid` (run `runs/2026-11-29_03-54-36`), timestep 0.004167 s, 10 solver iterations, one frame per step.
After every impact the simulated velocity state (vx, vz, w) is measured in the middle of the following flight
(central differences of the frames, exact in free flight). The simulated flight is traced back to the moment its
corner left the ground (the simulation's own impact time), which gives the rebound velocity right after the
impact. Error = |(dvx, dvz, dw L/2)| / |(vx, vz, w L/2)|: the relative error of the rebound velocity of the
plank's ends. The difference in impact time is reported separately.

Not compared: impacts where a second corner reaches the ground within 2 steps (a near-flat landing: the
simulation resolves both corners as one simultaneous impact, the analytic sequence one after the other; both
are valid models of a nearly simultaneous double impact but give different rebounds) and every later impact
of that plank: 135 impacts at dt = 1/240, 27 at dt = 1/960.

## Statistics by impact number

| impact | compared (1/240) | median | mean | max | median \|dt hit\| | compared (1/960) | median | mean | max | median \|dt hit\| |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 15 | 1.72 % | 2.26 % | 7.51 % | 3.0 ms | 24 | 0.39 % | 0.52 % | 2.29 % | 1.4 ms |
| 2 | 11 | 2.28 % | 5.63 % | 28.73 % | 4.3 ms | 20 | 0.65 % | 1.00 % | 4.14 % | 0.9 ms |
| 3 | 9 | 3.33 % | 34.87 % | 159.35 % | 7.0 ms | 17 | 1.58 % | 3.94 % | 28.46 % | 1.8 ms |
| 4 | 6 | 6.57 % | 7.21 % | 18.47 % | 9.3 ms | 12 | 1.51 % | 3.64 % | 12.27 % | 3.1 ms |
| 5 | 3 | 3.00 % | 12.08 % | 31.37 % | 7.0 ms | 9 | 4.44 % | 6.63 % | 16.09 % | 3.4 ms |
| 6 | 3 | 7.50 % | 8.37 % | 15.61 % | 12.8 ms | 6 | 1.72 % | 2.83 % | 10.50 % | 2.5 ms |
| 7 | 2 | 3.79 % | 2.84 % | 3.79 % | 10.3 ms | 6 | 6.58 % | 10.46 % | 40.86 % | 3.8 ms |
| 8 | 1 | 6.21 % | 6.21 % | 6.21 % | 10.0 ms | 5 | 19.86 % | 43.05 % | 138.97 % | 3.7 ms |
| 9 | 0 | – | – | – | – | 2 | 34.71 % | 18.14 % | 34.71 % | 21.9 ms |
| 10 | 0 | – | – | – | – | 4 | 6.01 % | 5.71 % | 11.93 % | 3.9 ms |
| 11 | 0 | – | – | – | – | 1 | 59.80 % | 59.80 % | 59.80 % | 3.4 ms |
| 12 | 0 | – | – | – | – | 1 | 20.49 % | 20.49 % | 20.49 % | 3.9 ms |
| 13 | 0 | – | – | – | – | 1 | 1.39 % | 1.39 % | 1.39 % | 4.1 ms |
| 14 | 0 | – | – | – | – | 0 | – | – | – | – |
| 15 | 0 | – | – | – | – | 0 | – | – | – | – |
| 16 | 0 | – | – | – | – | 1 | 10.62 % | 10.62 % | 10.62 % | 5.2 ms |

## Chosen planks

| plank | impact | regime | t (s) | analytic (vx, vz, w) | simulated (vx, vz, w) | error | error at dt/4 |
|---|---|---|---|---|---|---|---|
| flat-drop | 1 | sticks | 0.452 | (+0.0000, +2.2147, +0.0000) | (-0.0000, +2.2189, +0.0000) | 0.19 % | 0.09 % |
| flat-drop | 2 | sticks | 0.903 | (+0.0000, +1.1074, +0.0000) | (-0.0000, +1.1099, +0.0000) | 0.23 % | 0.24 % |
| flat-drop | 3 | sticks | 1.129 | (+0.0000, +0.5537, +0.0000) | (-0.0000, +0.5494, +0.0000) | 0.78 % | 0.64 % |
| flat-drop | 4 | sticks | 1.242 | (+0.0000, +0.2768, +0.0000) | (-0.0000, +0.2586, +0.0000) | 6.57 % | 1.14 % |
| edge-drop-30 | 1 | sticks | 0.452 | (-2.4283, -0.8347, -7.7101) | (-2.4349, -0.8390, -7.7317) | 0.29 % | 0.05 % |
| edge-drop-30 | 2 | slides | 0.549 | (-1.1081, +0.8479, +3.9582) | (-1.0842, +0.8447, +3.9213) | 1.25 % | 0.14 % |
| edge-drop-30 | 3 | slides | 0.680 | (-0.6908, +0.4013, -1.5759) | (-0.6641, +0.3422, -1.6506) | 6.67 % | 0.34 % |
| edge-drop-30 | 6 | sticks | 0.914 | (+0.0048, +0.4643, +0.0568) | (+0.0125, +0.4071, +0.1448) | 15.61 % | 1.72 % |
| spinning-toss | 1 | sticks | 0.498 | (-0.5098, +1.5343, -1.5407) | (-0.5531, +1.5121, -1.6881) | 4.42 % | 0.63 % |
| spinning-toss | 4 | sticks | 0.955 | (-0.0790, +0.5000, -1.3495) | (-0.0591, +0.5798, -1.0768) | 18.47 % | 3.53 % |
| sticking-corner | 1 | sticks | 0.350 | (-1.1942, -0.4755, -6.0749) | (-1.2100, -0.5312, -6.1573) | 2.82 % | 0.94 % |
| sticking-corner | 2 | sticks | 0.425 | (+0.2426, +0.3630, +1.8306) | (+0.2398, +0.3262, +1.7816) | 5.67 % | 1.01 % |
| sticking-corner | 3 | sticks | 0.524 | (-0.1683, -0.0661, -1.3948) | (-0.1654, -0.1128, -1.3837) | 10.29 % | 5.12 % |

## Random planks (first three impacts)

| plank | impact | regime | error | error at dt/4 |
|---|---|---|---|---|
| random-00 | 1 | sticks | 1.72 % | 0.27 % |
| random-00 | 2 | slides | 2.23 % | 0.34 % |
| random-00 | 3 | slides | 2.59 % | 0.22 % |
| random-03 | 1 | slides | 2.92 % | 0.14 % |
| random-03 | 2 | sticks | 12.28 % | 0.78 % |
| random-03 | 3 | slides | 127.89 % | 3.95 % |
| random-05 | 1 | sticks | 0.90 % | 0.74 % |
| random-06 | 1 | sticks | 2.48 % | 0.99 % |
| random-06 | 2 | sticks | 3.40 % | 0.83 % |
| random-07 | 1 | sticks | 0.74 % | 0.18 % |
| random-07 | 2 | slides | 3.84 % | 0.59 % |
| random-08 | 1 | sticks | 0.72 % | 0.24 % |
| random-08 | 2 | slides | 28.73 % | 0.49 % |
| random-08 | 3 | slides | 159.35 % | 2.19 % |
| random-11 | 1 | slides | 4.02 % | 0.82 % |
| random-12 | 1 | slides | 2.82 % | 0.82 % |
| random-13 | 1 | slides | 7.51 % | 2.29 % |
| random-15 | 2 | sticks | 2.28 % | 0.51 % |
| random-15 | 3 | sticks | 3.33 % | 1.05 % |
| random-18 | 1 | sticks | 1.29 % | 0.33 % |
| random-18 | 2 | slides | 1.70 % | 0.20 % |
| random-18 | 3 | sticks | 1.53 % | 0.23 % |
| random-19 | 1 | sticks | 1.08 % | 0.17 % |
| random-19 | 2 | slides | 0.37 % | 0.17 % |
| random-19 | 3 | sticks | 1.38 % | 0.14 % |

## The flat drop until rest (e = 0.5, from 1 m)

Analytic: every impact keeps the plank level, the rebound speed is e times the impact speed, so the k-th
apex is e^(2k) h and the bounces stop when the impact speed falls below 1 cm/s.

| bounce | analytic impact time (s) | simulated (lowest frame) | analytic apex (m) | simulated apex (m) | at dt/4 |
|---|---|---|---|---|---|
| 1 | 0.4515 | 0.4500 | 0.25000 | 0.25093 | 0.25044 |
| 2 | 0.9030 | 0.9042 | 0.06250 | 0.06277 | 0.06280 |
| 3 | 1.1288 | 1.1333 | 0.01562 | 0.01538 | 0.01543 |
| 4 | 1.2417 | 1.2500 | 0.00391 | 0.00340 | 0.00381 |
| 5 | 1.2981 | 1.3083 | 0.00098 | 0.00071 | 0.00082 |
| 6 | 1.3264 | 1.3375 | 0.00024 | 0.00010 | 0.00017 |
| 7 | 1.3405 | 1.3542 | 0.00006 | – | – |
| 8 | 1.3475 | – | 0.00002 | – | – |
| 9 | 1.3510 | – | 0.00000 | – | – |

Analytic: 9 bounces, at rest from t = 1.3528 s. Simulated: 6 rebounds above 0.1 mm (6 at dt/4).

## Where the differences come from

- Contacts are found at the start of a step, after a corner has already crossed the ground: the impulse acts up
  to one step late, at a slightly different tilt (by w dt) and lever arm, so each impact is computed for a
  slightly different configuration. This is a first-order (O(dt)) error: it shrinks roughly 3-7x at dt/4.
- Impact times drift: each simulated impact is detected up to one step late, and later impacts inherit the
  shifts (see the |dt hit| columns). The rebound velocities themselves stay much closer (the flat drop's apex
  heights agree to a few tenths of a millimetre), so the timing is reported apart from the velocity error.
- The contact lasts a few steps (until the overlap is pushed out) while gravity and the rotation keep acting;
  the analytic impact is instantaneous. This leaves 1-3 % on some first impacts even at dt/4.
- Later impacts inherit the earlier timing and tilt errors, and a small difference decides which corner
  hits next, so errors grow with the impact number (the motion is sensitive like a bouncing die).
- Bounces whose flight is shorter than a few steps cannot be resolved (the last bounces of the flat drop: a
  rebound of 2 cm/s flies 4 ms, one step).
- The two corners of an edge are solved one after the other; 10 iterations leave a residual of ~1e-7.

How these errors can be reduced (smaller timestep, solver settings, speculative contacts) and what was tried:
docs/RIGID_BODY.md, section 7.6.

