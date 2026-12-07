# Spray study (CPU)

## Surface tension on sparse and resolved liquid (vacuum, no gravity)

First kick of a pair (applied in step 2), h = 0.1 (spacing 0.05 m):

| pair | separation / spacing | kick dv (m/s) | kappa_eff (1/m) | 2/R of the pair's sphere | A / (pi d^2) | net / sum |
|---|---|---|---|---|---|---|
| in the air | 0.0005 | 1.56 | 1.83e+05 | 51.3 | 0.29 | 0.00 |
| in the air | 0.002 | 0.45 | 4.27e+04 | 51.3 | 0.36 | 0.00 |
| in the air | 0.01 | 1.64 | 1.94e+05 | 51.3 | 0.29 | 0.00 |
| in the air | 0.05 | 0.0209 | 1.9e+03 | 51.3 | 0.38 | 0.00 |
| in the air | 0.1 | 0.00866 | 840 | 51.3 | 0.35 | 0.00 |
| in the air | 0.25 | 0.00298 | 351 | 51.3 | 0.29 | 0.00 |
| in the air | 0.5 | 0.018 | 1.69e+03 | 51.3 | 0.36 | 0.00 |
| in the air | 1 | 0.0151 | 1.69e+03 | 51.3 | 0.31 | 0.00 |
| in the air | 1.5 | 0.000198 | 19.1 | 51.3 | 0.36 | 0.00 |
| on the ground | 0.0005 | 1.56 | 1.83e+05 | 51.3 | 0.29 | 0.00 |
| on the ground | 0.002 | 0.45 | 4.27e+04 | 51.3 | 0.36 | 0.00 |
| on the ground | 0.01 | 1.64 | 1.94e+05 | 51.3 | 0.29 | 0.00 |
| on the ground | 0.05 | 0.0209 | 1.9e+03 | 51.3 | 0.38 | 0.00 |
| on the ground | 0.1 | 0.00866 | 840 | 51.3 | 0.35 | 0.00 |
| on the ground | 0.25 | 0.00298 | 351 | 51.3 | 0.29 | 0.00 |
| on the ground | 0.5 | 0.018 | 1.69e+03 | 51.3 | 0.36 | 0.00 |
| on the ground | 1 | 0.0151 | 1.69e+03 | 51.3 | 0.31 | 0.00 |
| on the ground | 1.5 | 0.000198 | 19.1 | 51.3 | 0.36 | 0.00 |

Resolved blobs, 0.5 s (net momentum and kinetic energy that sigma adds; sigma dA released):

| blob | particles | net / sum of tension impulses | KE(sigma) - KE(0) (J) | sigma (A0 - A) (J) | max kick (m/s) |
|---|---|---|---|---|---|
| ball R = 0.15 m | 93 | 0.000144 | -0.0308 | -0.00249 | 0.186 |
| cube 0.2 m | 125 | 0.000334 | -0.0295 | 0.0031 | 0.322 |
| ellipsoid 0.5 x 0.2 x 0.2 m | 79 | 8.55e-05 | -0.000871 | -0.0129 | 0.485 |

Same blobs, 2.5 s: E = KE + sigma A (J) at 0.5 s (settled), its maximum after that and at the end;
largest centre-of-mass speed |P| / M (m/s) with sigma and with sigma ~ 0 (PBF alone):

| blob | E at 0.5 s | E max after | E end | KE end | max |P|/M, sigma | max |P|/M, sigma ~ 0 |
|---|---|---|---|---|---|---|
| ball R = 0.15 m | 0.193 | 0.193 | 0.026 | 0.000347 | 0.00179 | 0.00359 |
| cube 0.2 m | 0.2759 | 0.2986 | 0.02996 | 0.00101 | 0.00409 | 0.00389 |
| ellipsoid 0.5 x 0.2 x 0.2 m | 0.159 | 0.1612 | 0.06785 | 0.0343 | 0.00419 | 0.00356 |
