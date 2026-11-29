# Plank drops: simulation vs analytic

Simulated with `build/dev/fft_sim scenes/plank_drops.json rigid` (run `runs/2026-11-29_00-17-41_3`), timestep 0.004167 s, 10 solver iterations, one frame per step.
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
| 1 | 15 | 2.76 % | 2.50 % | 7.69 % | 3.0 ms | 24 | 0.59 % | 0.78 % | 2.66 % | 1.4 ms |
| 2 | 10 | 3.06 % | 4.56 % | 12.43 % | 5.5 ms | 16 | 1.04 % | 8.11 % | 70.03 % | 1.7 ms |
| 3 | 7 | 3.65 % | 16.29 % | 92.53 % | 7.0 ms | 10 | 2.35 % | 223.33 % | 2131.65 % | 2.5 ms |
| 4 | 7 | 13.97 % | 37.38 % | 95.83 % | 6.8 ms | 7 | 7.03 % | 26.67 % | 108.31 % | 2.8 ms |
| 5 | 2 | 19.61 % | 11.24 % | 19.61 % | 13.5 ms | 2 | 6.78 % | 5.55 % | 6.78 % | 4.4 ms |
| 6 | 3 | 15.40 % | 18.93 % | 39.60 % | 13.4 ms | 1 | 57.17 % | 57.17 % | 57.17 % | 12.9 ms |
| 7 | 1 | 2.95 % | 2.95 % | 2.95 % | 9.6 ms | 1 | 93.60 % | 93.60 % | 93.60 % | 40.0 ms |
| 8 | 0 | – | – | – | – | 1 | 81.65 % | 81.65 % | 81.65 % | 11.5 ms |
| 9 | 0 | – | – | – | – | 0 | – | – | – | – |
| 10 | 0 | – | – | – | – | 2 | 103.60 % | 76.64 % | 103.60 % | 57.9 ms |
| 11 | 0 | – | – | – | – | 0 | – | – | – | – |
| 12 | 0 | – | – | – | – | 0 | – | – | – | – |
| 13 | 0 | – | – | – | – | 2 | 122.61 % | 81.52 % | 122.61 % | 23.0 ms |

## Chosen planks

| plank | impact | regime | t (s) | analytic (vx, vz, w) | simulated (vx, vz, w) | error | error at dt/4 |
|---|---|---|---|---|---|---|---|
| flat-drop | 1 | sticks | 0.452 | (+0.0000, +2.2147, +0.0000) | (-0.0000, +2.2189, +0.0000) | 0.19 % | 0.09 % |
| flat-drop | 2 | sticks | 0.903 | (+0.0000, +1.1074, +0.0000) | (-0.0000, +1.1099, +0.0000) | 0.23 % | 0.24 % |
| flat-drop | 3 | sticks | 1.129 | (+0.0000, +0.5537, +0.0000) | (-0.0000, +0.5494, +0.0000) | 0.78 % | 0.64 % |
| flat-drop | 4 | sticks | 1.242 | (+0.0000, +0.2768, +0.0000) | (-0.0000, +0.2586, +0.0000) | 6.57 % | 1.14 % |
| edge-drop-30 | 1 | sticks | 0.452 | (-2.4283, -0.8347, -7.7101) | (-2.4372, -0.8374, -7.7310) | 0.30 % | 0.09 % |
| edge-drop-30 | 2 | slides | 0.549 | (-1.1081, +0.8479, +3.9582) | (-1.0878, +0.8456, +3.9183) | 1.18 % | 0.16 % |
| edge-drop-30 | 3 | slides | 0.680 | (-0.6908, +0.4013, -1.5759) | (-0.6681, +0.3447, -1.6493) | 6.34 % | 2.23 % |
| edge-drop-30 | 6 | sticks | 0.914 | (+0.0048, +0.4643, +0.0568) | (+0.0131, +0.4085, +0.1452) | 15.40 % | – |
| spinning-toss | 1 | sticks | 0.498 | (-0.5098, +1.5343, -1.5407) | (-0.5573, +1.5164, -1.6941) | 4.60 % | 0.28 % |
| spinning-toss | 4 | sticks | 0.955 | (-0.0790, +0.5000, -1.3495) | (-0.0839, +0.6225, -0.0845) | 70.36 % | 108.31 % |
| sticking-corner | 1 | sticks | 0.350 | (-1.1942, -0.4755, -6.0749) | (-1.2135, -0.5289, -6.1535) | 2.76 % | 0.88 % |
| sticking-corner | 2 | sticks | 0.425 | (+0.2426, +0.3630, +1.8306) | (+0.2420, +0.3307, +1.7713) | 5.26 % | 1.04 % |
| sticking-corner | 3 | sticks | 0.524 | (-0.1683, -0.0661, -1.3948) | (-0.1657, -0.0965, -1.3748) | 6.81 % | 2.35 % |

## Random planks (first three impacts)

| plank | impact | regime | error | error at dt/4 |
|---|---|---|---|---|
| random-00 | 1 | sticks | 1.71 % | 0.27 % |
| random-00 | 2 | slides | 2.25 % | 0.35 % |
| random-00 | 3 | slides | 2.58 % | 0.20 % |
| random-03 | 1 | slides | 2.92 % | 0.13 % |
| random-03 | 2 | sticks | 12.43 % | 0.91 % |
| random-03 | 3 | slides | 92.53 % | 73.42 % |
| random-05 | 1 | sticks | 0.92 % | 0.74 % |
| random-06 | 1 | sticks | 3.56 % | 0.80 % |
| random-06 | 2 | sticks | 8.60 % | – |
| random-07 | 1 | sticks | 0.73 % | 0.17 % |
| random-07 | 2 | slides | 3.06 % | 0.48 % |
| random-08 | 1 | sticks | 0.89 % | 0.42 % |
| random-11 | 1 | slides | 4.02 % | 0.82 % |
| random-12 | 1 | slides | 2.78 % | 0.79 % |
| random-13 | 1 | slides | 7.69 % | 2.53 % |
| random-15 | 2 | sticks | 2.54 % | 0.27 % |
| random-15 | 3 | sticks | 3.65 % | 0.63 % |
| random-18 | 1 | sticks | 3.31 % | 2.66 % |
| random-18 | 2 | slides | 9.91 % | – |
| random-19 | 1 | sticks | 1.11 % | 0.21 % |
| random-19 | 2 | slides | 0.14 % | 0.16 % |
| random-19 | 3 | sticks | 1.32 % | 0.11 % |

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

