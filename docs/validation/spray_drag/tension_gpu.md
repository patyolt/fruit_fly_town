# Spray study (GPU)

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
| in the air | 1.5 | 0.000201 | 19.4 | 51.3 | 0.36 | 0.00 |
| on the ground | 0.0005 | 1.56 | 1.83e+05 | 51.3 | 0.29 | 0.00 |
| on the ground | 0.002 | 0.45 | 4.27e+04 | 51.3 | 0.36 | 0.00 |
| on the ground | 0.01 | 1.64 | 1.94e+05 | 51.3 | 0.29 | 0.00 |
| on the ground | 0.05 | 0.0209 | 1.9e+03 | 51.3 | 0.38 | 0.00 |
| on the ground | 0.1 | 0.00866 | 840 | 51.3 | 0.35 | 0.00 |
| on the ground | 0.25 | 0.00298 | 351 | 51.3 | 0.29 | 0.00 |
| on the ground | 0.5 | 0.018 | 1.69e+03 | 51.3 | 0.36 | 0.00 |
| on the ground | 1 | 0.0151 | 1.69e+03 | 51.3 | 0.31 | 0.00 |
| on the ground | 1.5 | 0.000201 | 19.4 | 51.3 | 0.36 | 0.00 |

Resolved blobs, 0.5 s (net momentum and kinetic energy that sigma adds; sigma dA released):

| blob | particles | net / sum of tension impulses | KE(sigma) - KE(0) (J) | sigma (A0 - A) (J) | max kick (m/s) |
|---|---|---|---|---|---|
| ball R = 0.15 m | 93 | 7.43e-05 | -0.00693 | 0.000102 | 0.352 |
| cube 0.2 m | 125 | 0.000192 | -0.0135 | 0.003 | 0.183 |
| ellipsoid 0.5 x 0.2 x 0.2 m | 79 | 5.7e-05 | 0.0781 | -0.013 | 0.778 |

Same blobs, 2.5 s: E = KE + sigma A (J) at 0.5 s (settled), its maximum after that and at the end;
largest centre-of-mass speed |P| / M (m/s) with sigma and with sigma ~ 0 (PBF alone):

| blob | E at 0.5 s | E max after | E end | KE end | max |P|/M, sigma | max |P|/M, sigma ~ 0 |
|---|---|---|---|---|---|---|
| ball R = 0.15 m | 0.1007 | 0.1331 | 0.02323 | 0.00044 | 0.00639 | 0.0018 |
| cube 0.2 m | 0.2696 | 0.2696 | 0.03211 | 0.00285 | 0.00667 | 0.00304 |
| ellipsoid 0.5 x 0.2 x 0.2 m | 0.2521 | 0.2521 | 0.08043 | 0.047 | 0.00297 | 0.00264 |
