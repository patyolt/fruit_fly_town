# Spray study (CPU)

## Droplet size scales vs relative / impact speed

| U m/s | d_stable (We_c=12) | t_b of d_max drop (PE, T=5) | d_energy, eta_a of 1/2 U^2 | d_splash (K=657) | d_energy, eta_c of 1/2 U^2 | tau_p(d_splash) | stop dist. d_splash | tau_p(20um) | stop dist. 20um |
|---|---|---|---|---|---|---|---|---|---|
| 2 | 180 mm | 585 ms | 21.6 mm | 1.21e+03 um | 4.32e+03 um | 4.55e+03 ms | 2.37 m | 1.23 ms | 0.00211 m |
| 5 | 28.8 mm | 234 ms | 3.46 mm | 264 um | 691 um | 215 ms | 0.411 m | 1.23 ms | 0.00471 m |
| 10 | 7.2 mm | 117 ms | 0.864 mm | 83.1 um | 173 um | 21.3 ms | 0.0965 m | 1.23 ms | 0.0083 m |
| 15 | 3.2 mm | 77.9 ms | 0.384 mm | 42.3 um | 76.8 um | 5.51 ms | 0.041 m | 1.23 ms | 0.0113 m |
| 20 | 1.8 mm | 58.5 ms | 0.216 mm | 26.2 um | 43.2 um | 2.11 ms | 0.0222 m | 1.23 ms | 0.014 m |
| 30 | 0.8 mm | 39 ms | 0.096 mm | 13.3 um | 19.2 um | 0.547 ms | 0.00932 m | 1.23 ms | 0.0187 m |

## Velocity decay (no gravity, breakup off, dt = 1/240 s)

| d | U0 | Re0 | C (a = C/r U^2) | k0 dt | t | U sim | U ref | rel. err | x sim | x ref |
|---|---|---|---|---|---|---|---|---|---|---|
| 10 um | 1 | 0.667 | 0.018 | 15 | 0.05 | 0 | 3.7698e-71 | -3.8e-59 | 1.234e-09 | 0.0002894 |
| 10 um | 1 | 0.667 | 0.018 | 15 | 0.25 | 0 | 2.8656e-322 | -2.9e-310 | 1.234e-09 | 0.0002894 |
| 10 um | 1 | 0.667 | 0.018 | 15 | 1.00 | 0 | 2.8656e-322 | -2.9e-310 | 1.234e-09 | 0.0002894 |
| 10 um | 10 | 6.67 | 0.00251 | 21 | 0.05 | 0 | 2.3246e-70 | -2.3e-58 | 3.305e-11 | 0.002355 |
| 10 um | 10 | 6.67 | 0.00251 | 21 | 0.25 | 0 | 2.8656e-322 | -2.9e-310 | 3.305e-11 | 0.002355 |
| 10 um | 10 | 6.67 | 0.00251 | 21 | 1.00 | 0 | 2.8656e-322 | -2.9e-310 | 3.305e-11 | 0.002355 |
| 10 um | 30 | 20 | 0.00117 | 29.4 | 0.05 | 0 | 4.2689e-70 | -4.3e-58 | 2.224e-14 | 0.005668 |
| 10 um | 30 | 20 | 0.00117 | 29.4 | 0.25 | 0 | 2.8656e-322 | -2.9e-310 | 2.224e-14 | 0.005668 |
| 10 um | 30 | 20 | 0.00117 | 29.4 | 1.00 | 0 | 2.8656e-322 | -2.9e-310 | 2.224e-14 | 0.005668 |
| 50 um | 1 | 3.33 | 0.00435 | 0.725 | 0.05 | 0.00092022 | 0.0010028 | -8.2e-02 | 0.004369 | 0.006442 |
| 50 um | 1 | 3.33 | 0.00435 | 0.725 | 0.25 | 1.1176e-07 | 5.5262e-15 | 1.1e+05 | 0.004375 | 0.00645 |
| 50 um | 1 | 3.33 | 0.00435 | 0.725 | 1.00 | 1.1176e-07 | 3.3807e-57 | 1.1e+05 | 0.004375 | 0.00645 |
| 50 um | 10 | 33.3 | 0.000865 | 1.44 | 0.05 | 0.0026992 | 0.0037148 | -2.7e-01 | 0.01829 | 0.04107 |
| 50 um | 10 | 33.3 | 0.000865 | 1.44 | 0.25 | 4.4703e-07 | 2.0342e-14 | 4.5e+05 | 0.0183 | 0.04109 |
| 50 um | 10 | 33.3 | 0.000865 | 1.44 | 1.00 | 4.4703e-07 | 1.2444e-56 | 4.5e+05 | 0.0183 | 0.04109 |
| 50 um | 30 | 100 | 0.000491 | 2.46 | 0.05 | 0.0028208 | 0.0051407 | -4.5e-01 | 0.01964 | 0.08418 |
| 50 um | 30 | 100 | 0.000491 | 2.46 | 0.25 | 4.4703e-07 | 2.8076e-14 | 4.5e+05 | 0.01966 | 0.08422 |
| 50 um | 30 | 100 | 0.000491 | 2.46 | 1.00 | 4.4703e-07 | 1.7175e-56 | 4.5e+05 | 0.01966 | 0.08422 |
| 200 um | 1 | 13.3 | 0.00153 | 0.0638 | 0.05 | 0.49918 | 0.50178 | -5.2e-03 | 0.0346 | 0.03572 |
| 200 um | 1 | 13.3 | 0.00153 | 0.0638 | 0.25 | 0.062072 | 0.062687 | -9.8e-03 | 0.07345 | 0.07578 |
| 200 um | 1 | 13.3 | 0.00153 | 0.0638 | 1.00 | 0.00011981 | 0.00012057 | -6.4e-03 | 0.08042 | 0.08295 |
| 200 um | 10 | 133 | 0.000431 | 0.18 | 0.05 | 2.27 | 2.3454 | -3.2e-02 | 0.222 | 0.2423 |
| 200 um | 10 | 133 | 0.000431 | 0.18 | 0.25 | 0.15579 | 0.16073 | -3.1e-02 | 0.3528 | 0.3821 |
| 200 um | 10 | 133 | 0.000431 | 0.18 | 1.00 | 0.0002718 | 0.00026732 | 1.7e-02 | 0.3693 | 0.3994 |
| 200 um | 30 | 400 | 0.000275 | 0.344 | 0.05 | 3.3927 | 3.6244 | -6.4e-02 | 0.4344 | 0.5106 |
| 200 um | 30 | 400 | 0.000275 | 0.344 | 0.25 | 0.18625 | 0.19512 | -4.5e-02 | 0.6084 | 0.7021 |
| 200 um | 30 | 400 | 0.000275 | 0.344 | 1.00 | 0.00030041 | 0.00031154 | -3.6e-02 | 0.6277 | 0.7227 |
| 1000 um | 1 | 66.7 | 0.000597 | 0.00498 | 0.05 | 0.94279 | 0.94286 | -7.1e-05 | 0.04843 | 0.04855 |
| 1000 um | 1 | 66.7 | 0.000597 | 0.00498 | 0.25 | 0.75663 | 0.75685 | -3.0e-04 | 0.217 | 0.2175 |
| 1000 um | 1 | 66.7 | 0.000597 | 0.00498 | 1.00 | 0.38694 | 0.38723 | -7.5e-04 | 0.6229 | 0.6245 |
| 1000 um | 10 | 667 | 0.000228 | 0.019 | 0.05 | 8.0741 | 8.0833 | -1.1e-03 | 0.4451 | 0.4493 |
| 1000 um | 10 | 667 | 0.000228 | 0.019 | 0.25 | 4.221 | 4.2337 | -3.0e-03 | 1.6 | 1.614 |
| 1000 um | 10 | 667 | 0.000228 | 0.019 | 1.00 | 1.1139 | 1.1175 | -3.3e-03 | 3.204 | 3.231 |
| 1000 um | 30 | 2e+03 | 0.000198 | 0.0495 | 0.05 | 18.681 | 18.821 | -7.4e-03 | 1.149 | 1.177 |
| 1000 um | 30 | 2e+03 | 0.000198 | 0.0495 | 0.25 | 6.9454 | 7.0086 | -9.0e-03 | 3.367 | 3.439 |
| 1000 um | 30 | 2e+03 | 0.000198 | 0.0495 | 1.00 | 1.3795 | 1.3884 | -6.4e-03 | 5.634 | 5.736 |
| 4000 um | 1 | 267 | 0.000322 | 0.000672 | 0.05 | 0.99199 | 0.99199 | -1.2e-06 | 0.04978 | 0.0498 |
| 4000 um | 1 | 267 | 0.000322 | 0.000672 | 0.25 | 0.96095 | 0.96095 | -5.6e-06 | 0.245 | 0.2451 |
| 4000 um | 1 | 267 | 0.000322 | 0.000672 | 1.00 | 0.85731 | 0.85734 | -3.7e-05 | 0.9254 | 0.9257 |
| 4000 um | 10 | 2.67e+03 | 0.000198 | 0.00413 | 0.05 | 9.5274 | 9.5283 | -9.4e-05 | 0.487 | 0.488 |
| 4000 um | 10 | 2.67e+03 | 0.000198 | 0.00413 | 0.25 | 8.0132 | 8.016 | -3.6e-04 | 2.229 | 2.234 |
| 4000 um | 10 | 2.67e+03 | 0.000198 | 0.00413 | 1.00 | 5.0218 | 5.0251 | -6.7e-04 | 6.937 | 6.951 |
| 4000 um | 30 | 8e+03 | 0.000198 | 0.0124 | 0.05 | 26.101 | 26.121 | -7.5e-04 | 1.39 | 1.399 |
| 4000 um | 30 | 8e+03 | 0.000198 | 0.0124 | 0.25 | 17.183 | 17.217 | -2.0e-03 | 5.576 | 5.609 |
| 4000 um | 30 | 8e+03 | 0.000198 | 0.0124 | 1.00 | 7.5403 | 7.5567 | -2.2e-03 | 13.86 | 13.93 |

Newton check (4 mm, 30 m/s, C_D = 0.44 while Re > 1000): U0/(1+a U0 T) = 17.2166, quadrature 17.2166 m/s

## Terminal velocity (gravity, breakup on, 5 s)

| d | sim | Schiller-Naumann | Gunn-Kinzer | We at v_t |
|---|---|---|---|---|
| 0.1 mm | 0.234 | 0.249 | 0.27 | 0.00 |
| 0.5 mm | 1.912 | 2.034 | 2.06 | 0.03 |
| 1.0 mm | 3.655 | 3.873 | 4.03 | 0.25 |
| 2.0 mm | 6.570 | 6.956 | 6.49 | 1.61 |
| 3.0 mm | 8.225 | 8.616 | 8.06 | 3.71 |
| 5.0 mm | 10.613 | 11.123 | 9.09 | 10.31 |

## Vacuum (4 mm, 30 m/s, 1 s): d32 4 mm, parcels 1, speed 30.0000 m/s, drag work 0 J, aero input 0 J, breakups 0

## Aerodynamic breakup in isolation (no gravity, still air, dt = 1/240 s, 1 s)

d_stable(U) = We_c sigma / (rho_a U^2); Pilch-Erdman t_b = 5 d sqrt(rho_w/rho_a) / U.

| parcel | d0 | U0 | We0 | d_st(U0) | t_b | d32 @10ms | @50ms | @200ms | @1s | U @1s | d_st(U@1s) | droplets 0 -> 1s | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | drag work / KE0 | aero input / KE0 | surface spent / KE0 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| dilute 0.1 g | 2 mm | 10 | 3 | 7.20 mm | 28.87 ms | 2 mm | 2 mm | 2 mm | 2 mm | 3.02 | 78.80 mm | 23.9 -> 23.9 | 2e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.909 | 9.09e-03 | 0.00e+00 |
| dilute 0.1 g | 2 mm | 20 | 13 | 1.80 mm | 14.43 ms | 1.59 mm | 1.59 mm | 1.59 mm | 1.59 mm | 2.81 | 91.13 mm | 23.9 -> 47.7 | 1.59e+03 um | 1 | 0/0/0/0/0/0/0/100/0/0 | 0.980 | 9.80e-03 | 2.81e-04 |
| dilute 0.1 g | 2 mm | 30 | 30 | 0.80 mm | 9.62 ms | 0.808 mm | 0.808 mm | 0.808 mm | 0.808 mm | 0.89 | 912.01 mm | 23.9 -> 362 | 808 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 0.999 | 9.99e-03 | 7.08e-04 |
| dilute 0.1 g | 2 mm | 50 | 83 | 0.29 mm | 5.77 ms | 0.397 mm | 0.397 mm | 0.397 mm | 0.397 mm | 0.10 | 65377.94 mm | 23.9 -> 3.06e+03 | 397 um | 1 | 0/0/0/0/0/100/0/0/0/0 | 1.000 | 1.00e-02 | 6.98e-04 |
| dilute 0.1 g | 4 mm | 10 | 7 | 7.20 mm | 57.74 ms | 4 mm | 4 mm | 4 mm | 4 mm | 5.02 | 28.55 mm | 2.98 -> 2.98 | 4e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.748 | 7.48e-03 | 0.00e+00 |
| dilute 0.1 g | 4 mm | 20 | 27 | 1.80 mm | 28.87 ms | 1.92 mm | 1.92 mm | 1.92 mm | 1.92 mm | 3.61 | 55.17 mm | 2.98 -> 27.1 | 1.92e+03 um | 1 | 0/0/0/0/0/0/0/100/0/0 | 0.967 | 9.67e-03 | 5.87e-04 |
| dilute 0.1 g | 4 mm | 30 | 60 | 0.80 mm | 19.25 ms | 0.832 mm | 0.832 mm | 0.832 mm | 0.832 mm | 0.95 | 793.23 mm | 2.98 -> 332 | 832 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 0.999 | 9.99e-03 | 9.14e-04 |
| dilute 0.1 g | 4 mm | 50 | 167 | 0.29 mm | 11.55 ms | 0.5 mm | 0.5 mm | 0.5 mm | 0.5 mm | 0.26 | 11064.96 mm | 2.98 -> 1.53e+03 | 500 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 1.000 | 1.00e-02 | 6.05e-04 |
| dilute 0.1 g | 8 mm | 10 | 13 | 7.20 mm | 115.47 ms | 8 mm | 6.35 mm | 6.35 mm | 6.35 mm | 6.17 | 18.88 mm | 0.373 -> 0.746 | 6.35e+03 um | 1 | 0/0/0/0/0/0/0/0/0/100 | 0.619 | 6.19e-03 | 2.81e-04 |
| dilute 0.1 g | 8 mm | 20 | 53 | 1.80 mm | 57.74 ms | 3.75 mm | 1.84 mm | 1.84 mm | 1.84 mm | 3.46 | 60.20 mm | 0.373 -> 30.9 | 1.84e+03 um | 1 | 0/0/0/0/0/0/0/100/0/0 | 0.970 | 9.70e-03 | 9.07e-04 |
| dilute 0.1 g | 8 mm | 30 | 120 | 0.80 mm | 38.49 ms | 1.08 mm | 0.854 mm | 0.854 mm | 0.854 mm | 1.01 | 700.49 mm | 0.373 -> 307 | 854 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 0.999 | 9.99e-03 | 1.00e-03 |
| dilute 0.1 g | 8 mm | 50 | 333 | 0.29 mm | 23.09 ms | 1 mm | 0.5 mm | 0.5 mm | 0.5 mm | 0.26 | 10893.24 mm | 0.373 -> 1.53e+03 | 500 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 1.000 | 1.00e-02 | 6.48e-04 |
| dense 0.5 kg | 2 mm | 10 | 3 | 7.20 mm | 28.87 ms | 2 mm | 2 mm | 2 mm | 2 mm | 3.02 | 78.80 mm | 1.19e+05 -> 1.19e+05 | 2e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.909 | 9.09e-03 | 0.00e+00 |
| dense 0.5 kg | 2 mm | 20 | 13 | 1.80 mm | 14.43 ms | 1.59 mm | 1.59 mm | 1.59 mm | 1.59 mm | 2.81 | 91.13 mm | 1.19e+05 -> 2.39e+05 | 1.59e+03 um | 2 | 0/0/0/0/0/0/0/100/0/0 | 0.980 | 9.80e-03 | 2.81e-04 |
| dense 0.5 kg | 2 mm | 30 | 30 | 0.80 mm | 9.62 ms | 0.808 mm | 0.808 mm | 0.808 mm | 0.808 mm | 0.89 | 912.01 mm | 1.19e+05 -> 1.81e+06 | 808 um | 4 | 0/0/0/0/0/0/100/0/0/0 | 0.999 | 9.99e-03 | 7.08e-04 |
| dense 0.5 kg | 2 mm | 50 | 83 | 0.29 mm | 5.77 ms | 0.4 mm | 0.7 mm | 0.7 mm | 0.7 mm | 0.74 | 1300.40 mm | 1.19e+05 -> 3.82e+06 | 347 um | 3 | 0/0/0/0/0/8/92/0/0/0 | 0.998 | 9.98e-03 | 7.30e-04 |
| dense 0.5 kg | 4 mm | 10 | 7 | 7.20 mm | 57.74 ms | 4 mm | 4 mm | 4 mm | 4 mm | 5.02 | 28.55 mm | 1.49e+04 -> 1.49e+04 | 4e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.748 | 7.48e-03 | 0.00e+00 |
| dense 0.5 kg | 4 mm | 20 | 27 | 1.80 mm | 28.87 ms | 1.92 mm | 1.92 mm | 1.92 mm | 1.92 mm | 3.61 | 55.17 mm | 1.49e+04 -> 1.35e+05 | 1.92e+03 um | 8 | 0/0/0/0/0/0/0/100/0/0 | 0.967 | 9.67e-03 | 5.87e-04 |
| dense 0.5 kg | 4 mm | 30 | 60 | 0.80 mm | 19.25 ms | 0.832 mm | 0.832 mm | 0.832 mm | 0.832 mm | 0.95 | 793.23 mm | 1.49e+04 -> 1.66e+06 | 832 um | 8 | 0/0/0/0/0/0/100/0/0/0 | 0.999 | 9.99e-03 | 9.14e-04 |
| dense 0.5 kg | 4 mm | 50 | 167 | 0.29 mm | 11.55 ms | 0.378 mm | 0.592 mm | 0.674 mm | 0.832 mm | 1.38 | 377.96 mm | 1.49e+04 -> 5.25e+06 | 315 um | 7 | 0/0/0/0/0/16/0/84/0/0 | 0.998 | 9.98e-03 | 8.28e-04 |
| dense 0.5 kg | 8 mm | 10 | 13 | 7.20 mm | 115.47 ms | 8 mm | 6.35 mm | 6.35 mm | 6.35 mm | 6.17 | 18.88 mm | 1.87e+03 -> 3.73e+03 | 6.35e+03 um | 2 | 0/0/0/0/0/0/0/0/0/100 | 0.619 | 6.19e-03 | 2.81e-04 |
| dense 0.5 kg | 8 mm | 20 | 53 | 1.80 mm | 57.74 ms | 3.75 mm | 1.84 mm | 1.84 mm | 1.84 mm | 3.46 | 60.20 mm | 1.87e+03 -> 1.54e+05 | 1.84e+03 um | 7 | 0/0/0/0/0/0/0/100/0/0 | 0.970 | 9.70e-03 | 9.07e-04 |
| dense 0.5 kg | 8 mm | 30 | 120 | 0.80 mm | 38.49 ms | 1.08 mm | 0.854 mm | 0.854 mm | 0.854 mm | 1.01 | 700.49 mm | 1.87e+03 -> 1.53e+06 | 854 um | 6 | 0/0/0/0/0/0/100/0/0/0 | 0.999 | 9.99e-03 | 1.00e-03 |
| dense 0.5 kg | 8 mm | 50 | 333 | 0.29 mm | 23.09 ms | 0.46 mm | 0.557 mm | 1.06 mm | 2.88 mm | 3.47 | 59.69 mm | 1.87e+03 -> 4.77e+05 | 315 um | 5 | 0/0/0/0/0/1/6/0/68/26 | 0.993 | 9.93e-03 | 8.78e-04 |

Energy ledger, 4 mm at 30 m/s (J unless noted)

| quantity | dilute 4mm 30m/s | dense 4mm 30m/s |
|---|---|---|
| drag work | 0.04495 | 224.8 |
| aero input (eta_a) | 0.0004495 | 2.248 |
| liquid impact input | 0 | 0 |
| solid impact input | 0 | 0 |
| splash input | 0 | 0 |
| relaxed | 0.0004081 | 2.041 |
| surface spent | 4.113e-05 | 0.2057 |
| child kinetic spent | 0 | 0 |
| reservoir removed | 0 | 0 |
| surface uncharged (d_max) | 0 | 0 |
| surface freed | 0 | 0 |
| velocity reassignment KE | 0 | 0 |
| shed mass, air target (kg) | 0 | 0 |
| shed mass, impact target (kg) | 0 | 0 |
| whole detachments (kg) | 0 | 0 |
| parcel breakups by air (count) | 3 | 7 |
| parcel breakups by impact (count) | 0 | 0 |
| breakups at min_diameter (count) | 0 | 0 |
| liquid KE change by PBF/solids/XSPH | 0 | 0 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 0 | 0 |
| reservoir now | 2.83e-07 | 0.001415 |
| closure residual (rel. to inputs) | -9.8e-08 | 2.4e-08 |
dilute 4mm 30m/s: mass 9.99999975e-05 kg (start 0.0001), momentum change -0.00290473 N s, booked drag impulse -0.00290473 N s, residual 1.6e-06
   surface energy 5.1932e-05 J (start 1.08e-05): change 4.1132e-05 vs spent 4.1132e-05 + uncharged 0 - freed 0 = 4.1132e-05
dense 4mm 30m/s: mass 0.5 kg (start 0.5), momentum change -14.5236 N s, booked drag impulse -14.5237 N s, residual 1.6e-06
   surface energy 0.25966 J (start 0.054): change 0.20566 vs spent 0.20566 + uncharged 0 - freed 0 = 0.20566

## Timestep sensitivity (4 mm, 30 m/s, 1 s)

| parcel | dt | d32 @10ms | @50ms | @200ms | @1s | U @1s | droplets @1s | aero input / KE0 |
|---|---|---|---|---|---|---|---|---|
| dilute | 1/120 | 1 mm | 1 mm | 1 mm | 1 mm | 1.39 | 191 | 9.98e-03 |
| dilute | 1/240 | 0.832 mm | 0.832 mm | 0.832 mm | 0.832 mm | 0.95 | 331.8 | 9.99e-03 |
| dilute | 1/480 | 0.839 mm | 0.839 mm | 0.839 mm | 0.839 mm | 0.97 | 323.1 | 9.99e-03 |
| dilute | 1/960 | 0.837 mm | 0.837 mm | 0.837 mm | 0.837 mm | 0.97 | 325.8 | 9.99e-03 |
| dense | 1/120 | 0.939 mm | 1.59 mm | 1.59 mm | 1.59 mm | 2.98 | 2.387e+05 | 9.90e-03 |
| dense | 1/240 | 0.832 mm | 0.832 mm | 0.832 mm | 0.832 mm | 0.95 | 1.659e+06 | 9.99e-03 |
| dense | 1/480 | 0.839 mm | 0.839 mm | 0.839 mm | 0.839 mm | 0.97 | 1.616e+06 | 9.99e-03 |
| dense | 1/960 | 0.837 mm | 0.837 mm | 0.837 mm | 0.837 mm | 0.97 | 1.629e+06 | 9.99e-03 |

## Dense parcel vs dilute parcels (1 mm droplets, 10 m/s, breakup off, 0.2 s)

| layout | alpha_w (kernel) | mass loading rho_w alpha / rho_a | U @0.2s | U single droplet ref | drag work / KE0 |
|---|---|---|---|---|---|
| one parcel 1e-05 kg | 1.57e-05 | 0.0131 | 4.8525 | 4.8658 | 0.7645 |
| one parcel 1e-03 kg | 0.00157 | 1.31 | 4.8525 | 4.8658 | 0.7645 |
| one parcel 5e-02 kg | 0.0783 | 65.3 | 4.8525 | 4.8658 | 0.7645 |
| one parcel 5e-01 kg | 0.783 | 653 | 4.8525 | 4.8658 | 0.7645 |

## Stretched jet in still air (8-16 m/s, no gravity, 0.2 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 3x3 jet h=0.1 dt=1/240 | 22.28 | 0.642 | 0 | 1.62e+07 | 2.54 mm | 215 um | 1113 | 0/0/0/0/0/2/6/9/56/28 | 5.923 | 9.117 | 7.52 | 273 | -1.0e-08 | -1.4e-09 |
| 3x3 jet h=0.1 dt=1/480 | 22.28 | 0.135 | 0 | 5.95e+04 | 5.18 mm | 3.12e+03 um | 80 | 0/0/0/0/0/0/0/0/46/54 | 2.959 | 0.08463 | 0 | 2 | -2.5e-10 | 2.2e-08 |

## Jet into a pool (5 m/s down, 1 s, h = 0.1)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU, 5 m/s jet | 58.18 | 0.000654 | 0 | 7.38e+05 | 0.464 mm | 254 um | 2 | 0/0/0/0/0/100/0/0/0/0 | 0.3921 | 7.437 | 3.888 | 57 | -1.0e-09 | 8.5e-09 |
| CPU, 10 m/s jet | 58.18 | 0.232 | 0.00329 | 4.93e+09 | 1.61 mm | 22 um | 309 | 0/0/0/0/1/3/4/14/28/49 | 2.321 | 46.91 | 42.15 | 1983 | -3.5e-08 | -3.2e-08 |

Energy ledger, jet into a pool at 10 m/s (J unless noted)

| quantity | CPU, 10 m/s jet |
|---|---|
| drag work | 567 |
| aero input (eta_a) | 5.67 |
| liquid impact input | 177 |
| solid impact input | 68.88 |
| splash input | 8.821 |
| relaxed | 180.6 |
| surface spent | 44.35 |
| child kinetic spent | 4.127 |
| reservoir removed | 29.42 |
| surface uncharged (d_max) | 1.9 |
| surface freed | 7.343 |
| velocity reassignment KE | -152.5 |
| shed mass, air target (kg) | 2.321 |
| shed mass, impact target (kg) | 46.91 |
| whole detachments (kg) | 42.15 |
| parcel breakups by air (count) | 22 |
| parcel breakups by impact (count) | 1961 |
| breakups at min_diameter (count) | 0 |
| liquid KE change by PBF/solids/XSPH | 901.6 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 2151 |
| reservoir now | 1.819 |
| closure residual (rel. to inputs) | -3.2e-08 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| CPU, 10 m/s jet | 0.105 / 0.319 / 0.812 | 1.32 / 7.59 / 7.91e+05 | 1.00 | 0.93 | 0.42 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

## Closed fountain (3 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU h=0.10 3 m/s | 36.82 | 0.336 | 0 | 1.97e+08 | 1.48 mm | 91.3 um | 611 | 0/0/0/1/0/3/12/33/27/24 | 1.697 | 80.79 | 42.74 | 496 | -1.9e-07 | 3.6e-09 |
| CPU h=0.10 6 m/s | 36.53 | 0.373 | 0 | 3.29e+08 | 1.08 mm | 95.2 um | 875 | 0/0/0/0/1/8/19/23/29/19 | 4.883 | 51.92 | 34.18 | 694 | -4.7e-08 | -1.7e-09 |

Energy ledger, closed fountain h = 0.1, 6 m/s, 3 s (J unless noted)

| quantity | CPU h=0.10 6 m/s |
|---|---|
| drag work | 400.7 |
| aero input (eta_a) | 4.008 |
| liquid impact input | 133.6 |
| solid impact input | 7.171 |
| splash input | 7.523 |
| relaxed | 41.38 |
| surface spent | 83.53 |
| child kinetic spent | 4.974 |
| reservoir removed | 21.66 |
| surface uncharged (d_max) | 1.548 |
| surface freed | 57.3 |
| velocity reassignment KE | 76.36 |
| shed mass, air target (kg) | 4.883 |
| shed mass, impact target (kg) | 51.92 |
| whole detachments (kg) | 34.18 |
| parcel breakups by air (count) | 16 |
| parcel breakups by impact (count) | 678 |
| breakups at min_diameter (count) | 0 |
| liquid KE change by PBF/solids/XSPH | 27.56 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 1956 |
| reservoir now | 0.7514 |
| closure residual (rel. to inputs) | -1.7e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| CPU h=0.10 6 m/s | 0.0347 / 0.188 / 0.53 | 0.703 / 12.5 / 7.03e+04 | 1.00 | 0.85 | 0.54 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

## Closed fountain (3 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU h=0.10 3 m/s | 36.77 | 0.332 | 0 | 5.2e+08 | 0.914 mm | 60.2 um | 617 | 0/0/0/1/3/10/14/24/30/18 | 1.313 | 83.62 | 41.97 | 486 | -1.3e-07 | -9.3e-10 |
| CPU h=0.10 6 m/s | 37.14 | 0.407 | 7.74e-05 | 8.15e+08 | 1.05 mm | 40.4 um | 754 | 0/0/0/1/2/6/13/27/24/26 | 4.502 | 52.1 | 39.1 | 849 | -4.2e-08 | -3.0e-09 |

Energy ledger, closed fountain h = 0.1, 6 m/s, 3 s (J unless noted)

| quantity | CPU h=0.10 6 m/s |
|---|---|
| drag work | 543.1 |
| aero input (eta_a) | 5.432 |
| liquid impact input | 148.5 |
| solid impact input | 11.56 |
| splash input | 6.806 |
| relaxed | 49.35 |
| surface spent | 87.65 |
| child kinetic spent | 4.946 |
| reservoir removed | 28.38 |
| surface uncharged (d_max) | 1.766 |
| surface freed | 60.08 |
| velocity reassignment KE | 45.63 |
| shed mass, air target (kg) | 4.502 |
| shed mass, impact target (kg) | 52.1 |
| whole detachments (kg) | 39.1 |
| parcel breakups by air (count) | 49 |
| parcel breakups by impact (count) | 800 |
| breakups at min_diameter (count) | 2 |
| liquid KE change by PBF/solids/XSPH | 209.3 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 1868 |
| reservoir now | 1.999 |
| closure residual (rel. to inputs) | -3.0e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| CPU h=0.10 6 m/s | 0.0365 / 0.224 / 0.615 | 0.748 / 20.2 / 6.59e+04 | 1.00 | 0.85 | 0.56 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU h=0.05 3 m/s | 21.55 | 0.0146 | 0 | 1.15e+06 | 1.67 mm | 245 um | 85 | 0/0/0/0/0/4/14/19/42/20 | 0.009627 | 5.708 | 3.089 | 394 | -6.2e-08 | -4.0e-09 |
| CPU h=0.05 6 m/s | 36.61 | 0.287 | 0.00162 | 7.61e+08 | 1.42 mm | 42.3 um | 2550 | 0/0/0/1/2/4/7/15/26/46 | 5.064 | 22.74 | 45.45 | 4603 | -1.9e-07 | -3.6e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| CPU h=0.05 6 m/s | 0.0365 / 0.116 / 0.291 | 0.235 / 0.891 / 4.42e+04 | 1.00 | 0.48 | 0.31 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
