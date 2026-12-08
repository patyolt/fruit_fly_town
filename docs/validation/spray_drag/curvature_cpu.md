# Spray study (CPU): curvature bound

CPU cross-check of the GPU sweep (curvature_gpu.md). The CPU runs were stopped early to free the
machine for the tests, so the cluster table covers pairs and triangles at h = 0.1, dt = 1/240 and the
capillary table only its first rows; they match the GPU wherever both ran.

## Curvature bound |kappa| <= C_kappa / h

### Sparse clusters (0.25 s; maxima over sides 0.0005-1 spacing)

W = work of the tension kicks over the run, against the surface energy sigma A the cluster has in step 1;
net = |sum m a| / sum m |a| (largest of any step).

| cluster | where | h | dt | C_kappa | C_kappa / h (1/m) | max kappa (1/m) | max kick (m/s) | max W (J) | max W / (sigma A) | max net |
|---|---|---|---|---|---|---|---|---|---|---|
| pair | air | 0.10 | 1/240 | none | 0 | 4.21e+05 | 4.78 | 3.47 | 5.15e+03 | 0 |
| pair | air | 0.10 | 1/240 | 2 | 20 | 20 | 0.000227 | 8.44e-06 | 0.0138 | 0 |
| pair | air | 0.10 | 1/240 | 4 | 40 | 40 | 0.000454 | 4.11e-06 | 0.0061 | 0 |
| pair | air | 0.10 | 1/240 | 6.45 | 64.5 | 64.5 | 0.000732 | 6.6e-06 | 0.0098 | 0 |
| pair | ground | 0.10 | 1/240 | none | 0 | 4.21e+05 | 4.78 | 3.47 | 5.15e+03 | 0 |
| pair | ground | 0.10 | 1/240 | 2 | 20 | 20 | 0.000227 | 8.44e-06 | 0.0138 | 0 |
| pair | ground | 0.10 | 1/240 | 4 | 40 | 40 | 0.000454 | 4.11e-06 | 0.0061 | 0 |
| pair | ground | 0.10 | 1/240 | 6.45 | 64.5 | 64.5 | 0.000732 | 6.6e-06 | 0.0098 | 0 |
| triangle | air | 0.10 | 1/240 | none | 0 | 2.53e+03 | 0.0484 | 0.037 | 23.1 | 5.9e-07 |
| triangle | air | 0.10 | 1/240 | 2 | 20 | 20 | 0.000382 | 0.000793 | 0.496 | 7.3e-08 |
| triangle | air | 0.10 | 1/240 | 4 | 40 | 40 | 0.000764 | 0.00159 | 0.994 | 7.4e-08 |
| triangle | air | 0.10 | 1/240 | 6.45 | 64.5 | 64.5 | 0.00123 | 0.00257 | 1.61 | 1e-07 |
| triangle | ground | 0.10 | 1/240 | none | 0 | 2.53e+03 | 0.0484 | 0.037 | 23.1 | 5.9e-07 |
| triangle | ground | 0.10 | 1/240 | 2 | 20 | 20 | 0.000382 | 0.000793 | 0.496 | 7.3e-08 |
| triangle | ground | 0.10 | 1/240 | 4 | 40 | 40 | 0.000764 | 0.00159 | 0.994 | 7.4e-08 |

## Curvature bound |kappa| <= C_kappa / h

### Resolved blobs (sigma = 0.072, 0.5 s, dt = 1/240)

at bound: surface particles with kappa >= 0.99 C_kappa / h in step 1 / all surface particles; kappa 1st: largest in step 1;
W = work of the tension kicks; sigma (A1 - A) = surface energy released (A1 after step 1).

| blob | h | particles | C_kappa | at bound | kappa 1st (1/m) | max kappa (1/m) | max kick (m/s) | max net | W (J) | sigma (A1 - A) (J) |
|---|---|---|---|---|---|---|---|---|---|---|
| ball R = 0.15 m | 0.10 | 93 | none | 0 / 92 | 33.6 | 52.9 | 0.000824 | 0.021 | 0.00874 | -0.00249 |
| ball R = 0.15 m | 0.10 | 93 | 2 | 72 / 92 | 20 | 20 | 0.000312 | 0.0084 | 0.00598 | 0.000635 |
| ball R = 0.15 m | 0.10 | 93 | 4 | 0 / 92 | 33.6 | 40 | 0.000624 | 0.021 | 0.00867 | -0.00257 |
| ball R = 0.15 m | 0.10 | 93 | 6.45 | 0 / 92 | 33.6 | 52.9 | 0.000824 | 0.021 | 0.00874 | -0.00249 |
| ball R = 0.15 m | 0.05 | 895 | none | 0 / 894 | 56.4 | 86 | 0.00248 | 0.0031 | 0.0058 | -0.00214 |
| ball R = 0.15 m | 0.05 | 895 | 2 | 230 / 894 | 40 | 40 | 0.00116 | 0.0039 | 0.00531 | -0.00145 |
| ball R = 0.15 m | 0.05 | 895 | 4 | 0 / 894 | 56.4 | 80 | 0.00231 | 0.004 | 0.00581 | -0.00178 |
| ball R = 0.15 m | 0.05 | 895 | 6.45 | 0 / 894 | 56.4 | 86 | 0.00248 | 0.0031 | 0.0058 | -0.00214 |
| cube 0.2 m | 0.10 | 125 | none | 0 / 124 | 45.3 | 53.8 | 0.000865 | 0.011 | 0.0138 | 0.0031 |
| cube 0.2 m | 0.10 | 125 | 2 | 100 / 124 | 20 | 20 | 0.000322 | 0.01 | 0.00818 | 0.00344 |
| cube 0.2 m | 0.10 | 125 | 4 | 8 / 124 | 40 | 40 | 0.000643 | 0.017 | 0.0134 | 0.0033 |
| cube 0.2 m | 0.10 | 125 | 6.45 | 0 / 124 | 45.3 | 53.8 | 0.000865 | 0.011 | 0.0138 | 0.0031 |
| cube 0.2 m | 0.05 | 729 | none | 0 / 728 | 106 | 106 | 0.00281 | 0.005 | 0.0106 | 0.0079 |
| cube 0.2 m | 0.05 | 729 | 2 | 348 / 728 | 40 | 40 | 0.00117 | 0.0035 | 0.00684 | 0.00752 |
| cube 0.2 m | 0.05 | 729 | 4 | 8 / 728 | 80 | 80 | 0.00236 | 0.0052 | 0.0103 | 0.00862 |
| cube 0.2 m | 0.05 | 729 | 6.45 | 0 / 728 | 106 | 106 | 0.00281 | 0.005 | 0.0106 | 0.0079 |
| ellipsoid 0.5 x 0.2 x 0.2 m | 0.10 | 79 | none | 0 / 78 | 41.4 | 102 | 0.00212 | 0.022 | 0.00831 | -0.0129 |
| ellipsoid 0.5 x 0.2 x 0.2 m | 0.10 | 79 | 2 | 46 / 78 | 20 | 20 | 0.000417 | 0.003 | 0.00525 | -0.0133 |
| ellipsoid 0.5 x 0.2 x 0.2 m | 0.10 | 79 | 4 | 2 / 78 | 40 | 40 | 0.000834 | 0.0093 | 0.007 | -0.013 |
| ellipsoid 0.5 x 0.2 x 0.2 m | 0.10 | 79 | 6.45 | 0 / 78 | 41.4 | 64.5 | 0.00135 | 0.023 | 0.00793 | -0.013 |
| ellipsoid 0.5 x 0.2 x 0.2 m | 0.05 | 669 | none | 0 / 652 | 68.7 | 115 | 0.00362 | 0.017 | 0.00725 | -0.00117 |
| ellipsoid 0.5 x 0.2 x 0.2 m | 0.05 | 669 | 2 | 228 / 652 | 40 | 40 | 0.00128 | 0.0089 | 0.00591 | -0.00153 |
| ellipsoid 0.5 x 0.2 x 0.2 m | 0.05 | 669 | 4 | 0 / 652 | 68.7 | 80 | 0.00253 | 0.0073 | 0.00729 | -0.00109 |
| ellipsoid 0.5 x 0.2 x 0.2 m | 0.05 | 669 | 6.45 | 0 / 652 | 68.7 | 115 | 0.00362 | 0.017 | 0.00725 | -0.00117 |

### Capillary relaxation of the ellipsoid 0.5 x 0.2 x 0.2 m, sigma = 7.2 N/m (x 100)

Axis ratio sqrt(<x^2> / <y^2>) (2.5 at the start, 1 for a ball); sigma ~ 0 gives the PBF-only reference.

| h | dt | C_kappa | 0.25 s | 0.5 s | 1 s | 1.5 s |
|---|---|---|---|---|---|---|
| 0.10 | 1/240 | sigma ~ 0 | 2.156 | 2.336 | 2.625 | 2.927 |
| 0.10 | 1/240 | none | 1.506 | 1.316 | 0.786 | 0.714 |
| 0.10 | 1/240 | 2 | 1.847 | 2.643 | 2.794 | 2.858 |
| 0.10 | 1/240 | 4 | 1.867 | 2.924 | 3.435 | 3.991 |
| 0.10 | 1/240 | 6.45 | 1.661 | 1.953 | 2.531 | 2.395 |
| 0.10 | 1/960 | sigma ~ 0 | 2.330 | 2.026 | 2.039 | 1.920 |
| 0.10 | 1/960 | none | 2.474 | 2.175 | 1.926 | 1.925 |

## Curvature bound |kappa| <= C_kappa / h

### Scenes and the stretched jet, without and with the bound

| run | C_kappa | spray mass fraction | droplets | liquid impact input (J) | solid impact input (J) | aero input (J) | splash input (J) | surface spent (J) | kicks > 1 m/s per s | max liquid speed (m/s) |
|---|---|---|---|---|---|---|---|---|---|---|
| CPU fountain_spray.json, 4 s (kicks from 1 s) | none | 0.0285 | 1.83e+08 | 373.8 | 15.24 | 0.09874 | 26.33 | 36.3 | 4.71e+03 | 27.2 |
| CPU fountain_spray.json, 4 s (kicks from 1 s) | 6.45 | 0.00549 | 3.05e+06 | 352.8 | 8.839 | 0.07065 | 14.73 | 21.03 | 4.39e+03 | 13.3 |
| CPU waterfall_spray.json, 4 s (kicks from 1 s) | none | 0.00528 | 1.49e+06 | 1280 | 0.92 | 0.4267 | 2.373 | 3.427 | 9.68e+03 | 11.5 |
| CPU waterfall_spray.json, 4 s (kicks from 1 s) | 6.45 | 0.0057 | 8.34e+06 | 1285 | 1.669 | 0.4257 | 2.726 | 4.11 | 9.97e+03 | 10 |
| 3x3 jet h=0.1 dt=1/240, 0.2 s | none | 1 | 4.67e+06 | 25.85 | 1.331 | 0.2377 | 0.8554 | 2.838 | 3.35e+03 | 18.2 |
| 3x3 jet h=0.1 dt=1/240, 0.2 s | 6.45 | 0.982 | 2.88e+07 | 27.64 | 1.175 | 0.234 | 1.11 | 3 | 3.32e+03 | 18.5 |
| 3x3 jet h=0.1 dt=1/960, 0.2 s | none | 0.105 | 3.02e+04 | 36.67 | 0 | 0.4315 | 0.008306 | 0.305 | 0 | 15.9 |
| 3x3 jet h=0.1 dt=1/960, 0.2 s | 6.45 | 0.106 | 3.44e+04 | 36.89 | 0 | 0.4312 | 0.01169 | 0.3083 | 0 | 15.9 |
| 5x5 jet h=0.1 dt=1/240, 0.2 s | none | 0.0647 | 7.33e+04 | 84.82 | 0 | 1.524 | 0 | 0.3469 | 3.26e+03 | 16.9 |
| 5x5 jet h=0.1 dt=1/240, 0.2 s | 6.45 | 0.0647 | 7.33e+04 | 84.82 | 0 | 1.524 | 0 | 0.3469 | 3.26e+03 | 16.9 |
| 5x5 jet h=0.1 dt=1/960, 0.2 s | none | 0.037 | 7.64e+04 | 99.29 | 0.0003561 | 1.094 | 0.03219 | 0.3106 | 20 | 15.6 |
| 5x5 jet h=0.1 dt=1/960, 0.2 s | 6.45 | 0.0347 | 7.28e+04 | 98.88 | 0.0001787 | 1.094 | 0.03051 | 0.2981 | 20 | 15.6 |
