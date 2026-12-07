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
| 10 um | 1 | 0.667 | 0.018 | 15 | 0.05 | 0 | 3.7698e-71 | -3.8e-59 | 0.0002932 | 0.0002894 |
| 10 um | 1 | 0.667 | 0.018 | 15 | 0.25 | 0 | 2.8656e-322 | -2.9e-310 | 0.0002932 | 0.0002894 |
| 10 um | 1 | 0.667 | 0.018 | 15 | 1.00 | 0 | 2.8656e-322 | -2.9e-310 | 0.0002932 | 0.0002894 |
| 10 um | 10 | 6.67 | 0.00251 | 21 | 0.05 | 0 | 2.3246e-70 | -2.3e-58 | 0.002373 | 0.002355 |
| 10 um | 10 | 6.67 | 0.00251 | 21 | 0.25 | 0 | 2.8656e-322 | -2.9e-310 | 0.002373 | 0.002355 |
| 10 um | 10 | 6.67 | 0.00251 | 21 | 1.00 | 0 | 2.8656e-322 | -2.9e-310 | 0.002373 | 0.002355 |
| 10 um | 30 | 20 | 0.00117 | 29.4 | 0.05 | 0 | 4.2689e-70 | -4.3e-58 | 0.0057 | 0.005668 |
| 10 um | 30 | 20 | 0.00117 | 29.4 | 0.25 | 0 | 2.8656e-322 | -2.9e-310 | 0.0057 | 0.005668 |
| 10 um | 30 | 20 | 0.00117 | 29.4 | 1.00 | 0 | 2.8656e-322 | -2.9e-310 | 0.0057 | 0.005668 |
| 50 um | 1 | 3.33 | 0.00435 | 0.725 | 0.05 | 0.0010031 | 0.0010028 | 2.5e-04 | 0.00647 | 0.006442 |
| 50 um | 1 | 3.33 | 0.00435 | 0.725 | 0.25 | 5.5275e-15 | 5.5262e-15 | 1.3e-06 | 0.006478 | 0.00645 |
| 50 um | 1 | 3.33 | 0.00435 | 0.725 | 1.00 | 1.4013e-45 | 3.3807e-57 | 1.4e-33 | 0.006478 | 0.00645 |
| 50 um | 10 | 33.3 | 0.000865 | 1.44 | 0.05 | 0.0037234 | 0.0037148 | 2.3e-03 | 0.04127 | 0.04107 |
| 50 um | 10 | 33.3 | 0.000865 | 1.44 | 0.25 | 2.0388e-14 | 2.0342e-14 | 4.6e-05 | 0.0413 | 0.04109 |
| 50 um | 10 | 33.3 | 0.000865 | 1.44 | 1.00 | 1.4013e-45 | 1.2444e-56 | 1.4e-33 | 0.0413 | 0.04109 |
| 50 um | 30 | 100 | 0.000491 | 2.46 | 0.05 | 0.0051536 | 0.0051407 | 2.5e-03 | 0.08459 | 0.08418 |
| 50 um | 30 | 100 | 0.000491 | 2.46 | 0.25 | 2.8145e-14 | 2.8076e-14 | 6.9e-05 | 0.08463 | 0.08422 |
| 50 um | 30 | 100 | 0.000491 | 2.46 | 1.00 | 1.4013e-45 | 1.7175e-56 | 1.4e-33 | 0.08463 | 0.08422 |
| 200 um | 1 | 13.3 | 0.00153 | 0.0638 | 0.05 | 0.50179 | 0.50178 | 2.1e-05 | 0.03573 | 0.03572 |
| 200 um | 1 | 13.3 | 0.00153 | 0.0638 | 0.25 | 0.062688 | 0.062687 | 2.3e-05 | 0.07579 | 0.07578 |
| 200 um | 1 | 13.3 | 0.00153 | 0.0638 | 1.00 | 0.00012058 | 0.00012057 | 1.8e-05 | 0.08296 | 0.08295 |
| 200 um | 10 | 133 | 0.000431 | 0.18 | 0.05 | 2.3468 | 2.3454 | 6.0e-04 | 0.2426 | 0.2423 |
| 200 um | 10 | 133 | 0.000431 | 0.18 | 0.25 | 0.16078 | 0.16073 | 3.7e-04 | 0.3825 | 0.3821 |
| 200 um | 10 | 133 | 0.000431 | 0.18 | 1.00 | 0.00026739 | 0.00026732 | 2.9e-04 | 0.3998 | 0.3994 |
| 200 um | 30 | 400 | 0.000275 | 0.344 | 0.05 | 3.6308 | 3.6244 | 1.8e-03 | 0.5122 | 0.5106 |
| 200 um | 30 | 400 | 0.000275 | 0.344 | 0.25 | 0.19528 | 0.19512 | 8.5e-04 | 0.7039 | 0.7021 |
| 200 um | 30 | 400 | 0.000275 | 0.344 | 1.00 | 0.00031174 | 0.00031154 | 6.6e-04 | 0.7246 | 0.7227 |
| 1000 um | 1 | 66.7 | 0.000597 | 0.00498 | 0.05 | 0.94286 | 0.94286 | -8.5e-09 | 0.04855 | 0.04855 |
| 1000 um | 1 | 66.7 | 0.000597 | 0.00498 | 0.25 | 0.75685 | 0.75685 | 4.8e-07 | 0.2175 | 0.2175 |
| 1000 um | 1 | 66.7 | 0.000597 | 0.00498 | 1.00 | 0.38723 | 0.38723 | 3.6e-07 | 0.6245 | 0.6245 |
| 1000 um | 10 | 667 | 0.000228 | 0.019 | 0.05 | 8.0833 | 8.0833 | 3.7e-06 | 0.4493 | 0.4493 |
| 1000 um | 10 | 667 | 0.000228 | 0.019 | 0.25 | 4.2337 | 4.2337 | 7.8e-06 | 1.615 | 1.614 |
| 1000 um | 10 | 667 | 0.000228 | 0.019 | 1.00 | 1.1175 | 1.1175 | 6.2e-06 | 3.231 | 3.231 |
| 1000 um | 30 | 2e+03 | 0.000198 | 0.0495 | 0.05 | 18.822 | 18.821 | 9.8e-05 | 1.178 | 1.177 |
| 1000 um | 30 | 2e+03 | 0.000198 | 0.0495 | 0.25 | 7.0092 | 7.0086 | 9.7e-05 | 3.44 | 3.439 |
| 1000 um | 30 | 2e+03 | 0.000198 | 0.0495 | 1.00 | 1.3885 | 1.3884 | 4.2e-05 | 5.737 | 5.736 |
| 4000 um | 1 | 267 | 0.000322 | 0.000672 | 0.05 | 0.99199 | 0.99199 | -1.5e-06 | 0.0498 | 0.0498 |
| 4000 um | 1 | 267 | 0.000322 | 0.000672 | 0.25 | 0.96095 | 0.96095 | -7.6e-06 | 0.2451 | 0.2451 |
| 4000 um | 1 | 267 | 0.000322 | 0.000672 | 1.00 | 0.85731 | 0.85734 | -2.8e-05 | 0.9257 | 0.9257 |
| 4000 um | 10 | 2.67e+03 | 0.000198 | 0.00413 | 0.05 | 9.5283 | 9.5283 | 1.2e-07 | 0.488 | 0.488 |
| 4000 um | 10 | 2.67e+03 | 0.000198 | 0.00413 | 0.25 | 8.016 | 8.016 | 5.0e-07 | 2.234 | 2.234 |
| 4000 um | 10 | 2.67e+03 | 0.000198 | 0.00413 | 1.00 | 5.0251 | 5.0251 | 5.4e-07 | 6.951 | 6.951 |
| 4000 um | 30 | 8e+03 | 0.000198 | 0.0124 | 0.05 | 26.121 | 26.121 | 2.9e-06 | 1.399 | 1.399 |
| 4000 um | 30 | 8e+03 | 0.000198 | 0.0124 | 0.25 | 17.217 | 17.217 | 6.5e-06 | 5.609 | 5.609 |
| 4000 um | 30 | 8e+03 | 0.000198 | 0.0124 | 1.00 | 7.5567 | 7.5567 | 4.5e-06 | 13.93 | 13.93 |

Newton check (4 mm, 30 m/s, C_D = 0.44 while Re > 1000): U0/(1+a U0 T) = 17.2166, quadrature 17.2166 m/s

## Terminal velocity (gravity, breakup on, 5 s)

| d | sim | Schiller-Naumann | Gunn-Kinzer | We at v_t |
|---|---|---|---|---|
| 0.1 mm | 0.249 | 0.249 | 0.27 | 0.00 |
| 0.5 mm | 2.034 | 2.034 | 2.06 | 0.03 |
| 1.0 mm | 3.873 | 3.873 | 4.03 | 0.25 |
| 2.0 mm | 6.955 | 6.956 | 6.49 | 1.61 |
| 3.0 mm | 8.615 | 8.616 | 8.06 | 3.71 |
| 5.0 mm | 11.119 | 11.123 | 9.09 | 10.31 |

## Vacuum (4 mm, 30 m/s, 1 s): d32 4 mm, parcels 1, speed 30.0000 m/s, drag work 0 J, aero input 0 J, breakups 0

## Aerodynamic breakup in isolation (no gravity, still air, dt = 1/240 s, 1 s)

d_stable(U) = We_c sigma / (rho_a U^2); Pilch-Erdman t_b = 5 d sqrt(rho_w/rho_a) / U.

| parcel | d0 | U0 | We0 | d_st(U0) | t_b | d32 @10ms | @50ms | @200ms | @1s | U @1s | d_st(U@1s) | droplets 0 -> 1s | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | drag work / KE0 | aero input / KE0 | surface spent / KE0 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| dilute 0.1 g | 2 mm | 10 | 3 | 7.20 mm | 28.87 ms | 2 mm | 2 mm | 2 mm | 2 mm | 3.03 | 78.56 mm | 23.9 -> 23.9 | 2e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.908 | 0.00e+00 | 0.00e+00 |
| dilute 0.1 g | 2 mm | 20 | 13 | 1.80 mm | 14.43 ms | 2 mm | 2 mm | 2 mm | 2 mm | 3.79 | 50.11 mm | 23.9 -> 23.9 | 2e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.964 | 6.77e-05 | 0.00e+00 |
| dilute 0.1 g | 2 mm | 30 | 30 | 0.80 mm | 9.62 ms | 0.982 mm | 0.982 mm | 0.982 mm | 0.982 mm | 1.35 | 397.18 mm | 23.9 -> 202 | 982 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 0.998 | 5.80e-04 | 4.97e-04 |
| dilute 0.1 g | 2 mm | 50 | 83 | 0.29 mm | 5.77 ms | 0.397 mm | 0.397 mm | 0.397 mm | 0.397 mm | 0.11 | 63189.46 mm | 23.9 -> 3.06e+03 | 397 um | 1 | 0/0/0/0/0/100/0/0/0/0 | 1.000 | 2.08e-03 | 6.98e-04 |
| dilute 0.1 g | 4 mm | 10 | 7 | 7.20 mm | 57.74 ms | 4 mm | 4 mm | 4 mm | 4 mm | 5.03 | 28.51 mm | 2.98 -> 2.98 | 4e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.747 | 0.00e+00 | 0.00e+00 |
| dilute 0.1 g | 4 mm | 20 | 27 | 1.80 mm | 28.87 ms | 3.06 mm | 2.37 mm | 2.37 mm | 2.37 mm | 4.56 | 34.59 mm | 2.98 -> 14.3 | 2.37e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.948 | 5.49e-04 | 3.70e-04 |
| dilute 0.1 g | 4 mm | 30 | 60 | 0.80 mm | 19.25 ms | 1.06 mm | 1.06 mm | 1.06 mm | 1.06 mm | 1.57 | 292.81 mm | 2.98 -> 160 | 1.06e+03 um | 1 | 0/0/0/0/0/0/0/100/0/0 | 0.997 | 8.30e-04 | 6.65e-04 |
| dilute 0.1 g | 4 mm | 50 | 167 | 0.29 mm | 11.55 ms | 0.5 mm | 0.397 mm | 0.397 mm | 0.397 mm | 0.11 | 61929.03 mm | 2.98 -> 3.06e+03 | 397 um | 1 | 0/0/0/0/0/100/0/0/0/0 | 1.000 | 2.27e-03 | 7.84e-04 |
| dilute 0.1 g | 8 mm | 10 | 13 | 7.20 mm | 115.47 ms | 8 mm | 8 mm | 8 mm | 8 mm | 6.69 | 16.09 mm | 0.373 -> 0.373 | 8e+03 um | 1 | 0/0/0/0/0/0/0/0/0/100 | 0.553 | 5.37e-05 | 0.00e+00 |
| dilute 0.1 g | 8 mm | 20 | 53 | 1.80 mm | 57.74 ms | 5.56 mm | 2.49 mm | 2.49 mm | 2.49 mm | 4.80 | 31.19 mm | 0.373 -> 12.4 | 2.49e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.942 | 8.01e-04 | 5.98e-04 |
| dilute 0.1 g | 8 mm | 30 | 120 | 0.80 mm | 38.49 ms | 1.5 mm | 1.11 mm | 1.11 mm | 1.11 mm | 1.70 | 248.43 mm | 0.373 -> 141 | 1.11e+03 um | 1 | 0/0/0/0/0/0/0/100/0/0 | 0.997 | 9.70e-04 | 7.48e-04 |
| dilute 0.1 g | 8 mm | 50 | 333 | 0.29 mm | 23.09 ms | 1 mm | 0.5 mm | 0.5 mm | 0.5 mm | 0.26 | 10604.67 mm | 0.373 -> 1.53e+03 | 500 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 1.000 | 2.36e-03 | 6.48e-04 |
| dense 0.5 kg | 2 mm | 10 | 3 | 7.20 mm | 28.87 ms | 2 mm | 2 mm | 2 mm | 2 mm | 3.03 | 78.56 mm | 1.19e+05 -> 1.19e+05 | 2e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.908 | 0.00e+00 | 0.00e+00 |
| dense 0.5 kg | 2 mm | 20 | 13 | 1.80 mm | 14.43 ms | 2 mm | 2 mm | 2 mm | 2 mm | 3.79 | 50.11 mm | 1.19e+05 -> 1.19e+05 | 2e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.964 | 6.77e-05 | 0.00e+00 |
| dense 0.5 kg | 2 mm | 30 | 30 | 0.80 mm | 9.62 ms | 0.982 mm | 0.982 mm | 0.982 mm | 0.982 mm | 1.35 | 397.18 mm | 1.19e+05 -> 1.01e+06 | 982 um | 4 | 0/0/0/0/0/0/100/0/0/0 | 0.998 | 5.80e-04 | 4.97e-04 |
| dense 0.5 kg | 2 mm | 50 | 83 | 0.29 mm | 5.77 ms | 0.386 mm | 0.568 mm | 0.568 mm | 0.568 mm | 0.54 | 2510.01 mm | 1.19e+05 -> 7.64e+06 | 347 um | 4 | 0/0/0/0/0/25/75/0/0/0 | 0.999 | 1.82e-03 | 7.61e-04 |
| dense 0.5 kg | 4 mm | 10 | 7 | 7.20 mm | 57.74 ms | 4 mm | 4 mm | 4 mm | 4 mm | 5.03 | 28.51 mm | 1.49e+04 -> 1.49e+04 | 4e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.747 | 0.00e+00 | 0.00e+00 |
| dense 0.5 kg | 4 mm | 20 | 27 | 1.80 mm | 28.87 ms | 3.06 mm | 2.37 mm | 2.37 mm | 2.37 mm | 4.56 | 34.59 mm | 1.49e+04 -> 7.15e+04 | 2.37e+03 um | 4 | 0/0/0/0/0/0/0/0/100/0 | 0.948 | 5.49e-04 | 3.70e-04 |
| dense 0.5 kg | 4 mm | 30 | 60 | 0.80 mm | 19.25 ms | 1.06 mm | 1.06 mm | 1.06 mm | 1.06 mm | 1.57 | 292.81 mm | 1.49e+04 -> 8e+05 | 1.06e+03 um | 8 | 0/0/0/0/0/0/0/100/0/0 | 0.997 | 8.30e-04 | 6.65e-04 |
| dense 0.5 kg | 4 mm | 50 | 167 | 0.29 mm | 11.55 ms | 0.4 mm | 0.606 mm | 1.14 mm | 1.14 mm | 1.80 | 223.41 mm | 1.49e+04 -> 1.27e+06 | 350 um | 6 | 0/0/0/0/0/4/0/96/0/0 | 0.997 | 1.76e-03 | 8.50e-04 |
| dense 0.5 kg | 8 mm | 10 | 13 | 7.20 mm | 115.47 ms | 8 mm | 8 mm | 8 mm | 8 mm | 6.69 | 16.09 mm | 1.87e+03 -> 1.87e+03 | 8e+03 um | 1 | 0/0/0/0/0/0/0/0/0/100 | 0.553 | 5.37e-05 | 0.00e+00 |
| dense 0.5 kg | 8 mm | 20 | 53 | 1.80 mm | 57.74 ms | 5.56 mm | 2.49 mm | 2.49 mm | 2.49 mm | 4.80 | 31.19 mm | 1.87e+03 -> 6.2e+04 | 2.49e+03 um | 8 | 0/0/0/0/0/0/0/0/100/0 | 0.942 | 8.01e-04 | 5.98e-04 |
| dense 0.5 kg | 8 mm | 30 | 120 | 0.80 mm | 38.49 ms | 1.5 mm | 1.11 mm | 1.11 mm | 1.11 mm | 1.70 | 248.43 mm | 1.87e+03 -> 7.06e+05 | 1.11e+03 um | 6 | 0/0/0/0/0/0/0/100/0/0 | 0.997 | 9.70e-04 | 7.48e-04 |
| dense 0.5 kg | 8 mm | 50 | 333 | 0.29 mm | 23.09 ms | 0.462 mm | 0.617 mm | 1.33 mm | 2.34 mm | 3.68 | 53.30 mm | 1.87e+03 -> 3.61e+05 | 782 um | 8 | 0/0/0/0/0/0/20/0/54/25 | 0.992 | 1.76e-03 | 8.92e-04 |

Energy ledger, 4 mm at 30 m/s (J unless noted)

| quantity | dilute 4mm 30m/s | dense 4mm 30m/s |
|---|---|---|
| drag work | 0.04488 | 224.4 |
| aero input (eta_a) | 3.737e-05 | 0.1868 |
| liquid impact input | 0 | 0 |
| solid impact input | 0 | 0 |
| splash input | 0 | 0 |
| relaxed | 7.444e-06 | 0.03722 |
| surface spent | 2.992e-05 | 0.1496 |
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
| reservoir now | 3.212e-10 | 1.606e-06 |
| closure residual (rel. to inputs) | 6.1e-09 | 5.0e-09 |
dilute 4mm 30m/s: mass 9.99999975e-05 kg (start 0.0001), momentum change -0.00284319 N s, booked drag impulse -0.00284319 N s, residual 2.7e-08
   surface energy 4.0724e-05 J (start 1.08e-05): change 2.9924e-05 vs spent 2.9924e-05 + uncharged 0 - freed 0 = 2.9924e-05
dense 4mm 30m/s: mass 0.5 kg (start 0.5), momentum change -14.2159 N s, booked drag impulse -14.2159 N s, residual 0.0e+00
   surface energy 0.20362 J (start 0.054): change 0.14962 vs spent 0.14962 + uncharged 0 - freed 0 = 0.14962

## Timestep sensitivity (4 mm, 30 m/s, 1 s)

| parcel | dt | d32 @10ms | @50ms | @200ms | @1s | U @1s | droplets @1s | aero input / KE0 |
|---|---|---|---|---|---|---|---|---|
| dilute | 1/120 | 1 mm | 1 mm | 1 mm | 1 mm | 1.41 | 191 | 9.86e-04 |
| dilute | 1/240 | 1.06 mm | 1.06 mm | 1.06 mm | 1.06 mm | 1.57 | 160 | 8.30e-04 |
| dilute | 1/480 | 1.15 mm | 0.914 mm | 0.914 mm | 0.914 mm | 1.17 | 249.7 | 8.40e-04 |
| dilute | 1/960 | 1.24 mm | 0.979 mm | 0.979 mm | 0.979 mm | 1.34 | 203.4 | 7.59e-04 |
| dense | 1/120 | 1 mm | 1 mm | 1 mm | 1 mm | 1.41 | 9.549e+05 | 9.86e-04 |
| dense | 1/240 | 1.06 mm | 1.06 mm | 1.06 mm | 1.06 mm | 1.57 | 8e+05 | 8.30e-04 |
| dense | 1/480 | 1.15 mm | 0.914 mm | 0.914 mm | 0.914 mm | 1.17 | 1.249e+06 | 8.40e-04 |
| dense | 1/960 | 1.24 mm | 0.979 mm | 0.979 mm | 0.979 mm | 1.34 | 1.017e+06 | 7.59e-04 |

## Dense parcel vs dilute parcels (1 mm droplets, 10 m/s, breakup off, 0.2 s)

| layout | alpha_w (kernel) | mass loading rho_w alpha / rho_a | U @0.2s | U single droplet ref | drag work / KE0 |
|---|---|---|---|---|---|
| one parcel 1e-05 kg | 1.57e-05 | 0.0131 | 4.8659 | 4.8658 | 0.7632 |
| one parcel 1e-03 kg | 0.00157 | 1.31 | 4.8659 | 4.8658 | 0.7632 |
| one parcel 5e-02 kg | 0.0783 | 65.3 | 4.8659 | 4.8658 | 0.7632 |
| one parcel 5e-01 kg | 0.783 | 653 | 4.8659 | 4.8658 | 0.7632 |

## Stretched jet in still air (8-16 m/s, no gravity, 0.2 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 3x3 jet h=0.1 dt=1/240 | 22.28 | 0.596 | 0 | 1.23e+07 | 2.7 mm | 231 um | 1025 | 0/0/0/0/0/1/6/7/54/31 | 5.149 | 8.903 | 7.031 | 192 | -2.3e-09 | 4.6e-09 |
| 3x3 jet h=0.1 dt=1/480 | 22.28 | 0.113 | 0 | 4.53e+04 | 5.36 mm | 3.12e+03 um | 67 | 0/0/0/0/0/0/0/0/42/58 | 2.395 | 0.1431 | 0 | 0 | 0.0e+00 | -2.0e-08 |

## Jet into a pool (5 m/s down, 1 s, h = 0.1)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU, 5 m/s jet | 58.18 | 0.00114 | 0 | 5.13e+06 | 0.751 mm | 116 um | 4 | 0/0/0/0/6/0/29/65/0/0 | 0.3749 | 7.016 | 3.962 | 45 | -5.9e-09 | -1.4e-09 |
| CPU, 10 m/s jet | 58.18 | 0.0248 | 0 | 4.87e+07 | 0.614 mm | 170 um | 36 | 0/0/0/0/5/32/13/22/29/0 | 0.9261 | 25.18 | 23.96 | 1651 | -6.9e-09 | -7.6e-11 |

Energy ledger, jet into a pool at 10 m/s (J unless noted)

| quantity | CPU, 10 m/s jet |
|---|---|
| drag work | 423 |
| aero input (eta_a) | 0.06712 |
| liquid impact input | 95.36 |
| solid impact input | 65.68 |
| splash input | 8.868 |
| relaxed | 113.2 |
| surface spent | 29.44 |
| child kinetic spent | 4.822 |
| reservoir removed | 20.42 |
| surface uncharged (d_max) | 1.074 |
| surface freed | 1.581 |
| velocity reassignment KE | -100.7 |
| shed mass, air target (kg) | 0.9261 |
| shed mass, impact target (kg) | 25.18 |
| whole detachments (kg) | 23.96 |
| parcel breakups by air (count) | 29 |
| parcel breakups by impact (count) | 1622 |
| breakups at min_diameter (count) | 0 |
| liquid KE change by PBF/solids/XSPH | 162.3 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 1248 |
| reservoir now | 2.099 |
| closure residual (rel. to inputs) | -7.6e-11 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| CPU, 10 m/s jet | 0.0699 / 0.9 / 0.9 | 11.9 / 1.23e+04 / 1.17e+05 | 1.00 | 0.95 | 0.92 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

## Closed fountain (3 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU h=0.10 3 m/s | 36.37 | 0.369 | 0 | 2.06e+08 | 1.57 mm | 90.8 um | 495 | 0/0/0/0/0/3/16/17/30/33 | 1.938 | 87.69 | 46.66 | 481 | -2.0e-07 | -2.0e-09 |
| CPU h=0.10 6 m/s | 36.36 | 0.348 | 0.00254 | 1.54e+09 | 0.889 mm | 51.9 um | 632 | 0/0/0/2/4/5/13/25/28/25 | 4.235 | 46.58 | 43.76 | 763 | -5.5e-08 | -1.3e-09 |

Energy ledger, closed fountain h = 0.1, 6 m/s, 3 s (J unless noted)

| quantity | CPU h=0.10 6 m/s |
|---|---|
| drag work | 327.4 |
| aero input (eta_a) | 0.09809 |
| liquid impact input | 122.2 |
| solid impact input | 11.06 |
| splash input | 6.94 |
| relaxed | 38.79 |
| surface spent | 72.42 |
| child kinetic spent | 5.461 |
| reservoir removed | 22.87 |
| surface uncharged (d_max) | 1.97 |
| surface freed | 48.29 |
| velocity reassignment KE | 80.17 |
| shed mass, air target (kg) | 4.235 |
| shed mass, impact target (kg) | 46.58 |
| whole detachments (kg) | 43.76 |
| parcel breakups by air (count) | 11 |
| parcel breakups by impact (count) | 752 |
| breakups at min_diameter (count) | 0 |
| liquid KE change by PBF/solids/XSPH | 24.84 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 1809 |
| reservoir now | 0.7449 |
| closure residual (rel. to inputs) | -1.3e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| CPU h=0.10 6 m/s | 0.0358 / 0.157 / 0.523 | 0.737 / 10 / 240 | 1.00 | 0.84 | 0.50 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

## Closed fountain (3 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU h=0.10 3 m/s | 36.45 | 0.349 | 0.006 | 9.9e+08 | 1.24 mm | 56.5 um | 676 | 0/0/0/1/1/2/15/28/33/20 | 1.748 | 84.16 | 43.69 | 425 | -1.7e-07 | 2.3e-09 |
| CPU h=0.10 6 m/s | 36.13 | 0.342 | 2.26e-05 | 1.06e+09 | 0.876 mm | 56.5 um | 675 | 0/0/0/1/2/13/14/18/31/21 | 3.855 | 52.02 | 43.58 | 960 | -9.8e-08 | -4.1e-09 |

Energy ledger, closed fountain h = 0.1, 6 m/s, 3 s (J unless noted)

| quantity | CPU h=0.10 6 m/s |
|---|---|
| drag work | 344.7 |
| aero input (eta_a) | 0.05731 |
| liquid impact input | 140.9 |
| solid impact input | 11.73 |
| splash input | 7.266 |
| relaxed | 48.48 |
| surface spent | 82.49 |
| child kinetic spent | 6.235 |
| reservoir removed | 21.12 |
| surface uncharged (d_max) | 1.963 |
| surface freed | 52.31 |
| velocity reassignment KE | 52.89 |
| shed mass, air target (kg) | 3.855 |
| shed mass, impact target (kg) | 52.02 |
| whole detachments (kg) | 43.58 |
| parcel breakups by air (count) | 6 |
| parcel breakups by impact (count) | 954 |
| breakups at min_diameter (count) | 0 |
| liquid KE change by PBF/solids/XSPH | 143.9 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 1876 |
| reservoir now | 1.635 |
| closure residual (rel. to inputs) | -4.1e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| CPU h=0.10 6 m/s | 0.035 / 0.147 / 0.573 | 0.681 / 12.9 / 561 | 1.00 | 0.80 | 0.51 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU h=0.05 3 m/s | 22.43 | 0.0218 | 0 | 4.06e+06 | 1.86 mm | 187 um | 120 | 0/0/0/0/3/3/8/9/38/40 | 0.0004362 | 6.305 | 2.424 | 472 | -5.4e-08 | 8.2e-10 |
| CPU h=0.05 6 m/s | 36.95 | 0.304 | 0.000947 | 4.41e+09 | 1.5 mm | 16.2 um | 2550 | 0/0/0/1/2/3/7/13/24/50 | 4.865 | 23.52 | 38.94 | 3952 | -2.1e-07 | -2.4e-11 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| CPU h=0.05 6 m/s | 0.0378 / 0.121 / 0.304 | 0.224 / 0.775 / 46.4 | 1.00 | 0.43 | 0.22 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

## Cause: jet into a pool with pathways switched off (1 s, h = 0.1)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU 6 m/s, all on | 58.18 | 0.000938 | 0 | 1.25e+06 | 0.441 mm | 425 um | 3 | 0/0/0/0/0/90/10/0/0/0 | 0.9794 | 9.331 | 5.894 | 84 | -4.7e-09 | 1.7e-09 |
| CPU 6 m/s, eta_c = 0 | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 0.01735 | 0.0127 | 0 | 0 | -2.4e-11 | 4.8e-09 |
| CPU 6 m/s, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 13.22 | 0 | 7.093 | 0 | -2.6e-09 | -7.8e-09 |
| CPU 6 m/s, eta_c = 0, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 0.04378 | 0 | 0 | 0 | -3.4e-10 | 9.7e-10 |
| CPU 15 m/s, all on | 58.18 | 0.0253 | 0 | 5.31e+07 | 0.566 mm | 196 um | 21 | 0/0/0/0/0/47/9/1/8/35 | 10.98 | 26.38 | 26.32 | 939 | -1.2e-08 | -1.7e-09 |
| CPU 15 m/s, eta_c = 0 | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 1.826 | 0.09646 | 0 | 0 | -5.8e-09 | 5.2e-09 |
| CPU 15 m/s, no impact targets | 58.18 | 0.00368 | 0 | 761 | 8.13 mm | 8.13e+03 um | 4 | 0/0/0/0/0/0/0/0/0/100 | 31.39 | 0 | 18.99 | 74 | -8.0e-11 | -4.5e-09 |
| CPU 15 m/s, eta_c = 0, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 2.146 | 0 | 0 | 0 | -5.1e-09 | 1.9e-09 |
