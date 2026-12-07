# Spray study (GPU)

## Aerodynamic breakup in isolation (no gravity, still air, dt = 1/240 s, 1 s)

d_stable(U) = We_c sigma / (rho_a U^2); Pilch-Erdman t_b = 5 d sqrt(rho_w/rho_a) / U.

| parcel | d0 | U0 | We0 | d_st(U0) | t_b | d32 @10ms | @50ms | @200ms | @1s | U @1s | d_st(U@1s) | droplets 0 -> 1s | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | drag work / KE0 | aero input / KE0 | surface spent / KE0 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| dilute 0.1 g | 2 mm | 10 | 3 | 7.20 mm | 28.87 ms | 2 mm | 2 mm | 2 mm | 2 mm | 3.03 | 78.56 mm | 23.9 -> 23.9 | 2e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.908 | 0.00e+00 | 0.00e+00 |
| dilute 0.1 g | 2 mm | 20 | 13 | 1.80 mm | 14.43 ms | 2 mm | 2 mm | 2 mm | 2 mm | 3.79 | 50.11 mm | 23.9 -> 23.9 | 2e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.964 | 6.77e-05 | 0.00e+00 |
| dilute 0.1 g | 2 mm | 30 | 30 | 0.80 mm | 9.62 ms | 0.982 mm | 0.982 mm | 0.982 mm | 0.982 mm | 1.35 | 397.18 mm | 23.9 -> 202 | 982 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 0.998 | 5.80e-04 | 4.97e-04 |
| dilute 0.1 g | 2 mm | 50 | 83 | 0.29 mm | 5.77 ms | 0.397 mm | 0.397 mm | 0.397 mm | 0.397 mm | 0.11 | 63189.42 mm | 23.9 -> 3.06e+03 | 397 um | 1 | 0/0/0/0/0/100/0/0/0/0 | 1.000 | 2.08e-03 | 6.98e-04 |
| dilute 0.1 g | 4 mm | 10 | 7 | 7.20 mm | 57.74 ms | 4 mm | 4 mm | 4 mm | 4 mm | 5.03 | 28.51 mm | 2.98 -> 2.98 | 4e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.747 | 0.00e+00 | 0.00e+00 |
| dilute 0.1 g | 4 mm | 20 | 27 | 1.80 mm | 28.87 ms | 3.06 mm | 2.37 mm | 2.37 mm | 2.37 mm | 4.56 | 34.59 mm | 2.98 -> 14.3 | 2.37e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.948 | 5.49e-04 | 3.70e-04 |
| dilute 0.1 g | 4 mm | 30 | 60 | 0.80 mm | 19.25 ms | 1.06 mm | 1.06 mm | 1.06 mm | 1.06 mm | 1.57 | 292.81 mm | 2.98 -> 160 | 1.06e+03 um | 1 | 0/0/0/0/0/0/0/100/0/0 | 0.997 | 8.30e-04 | 6.65e-04 |
| dilute 0.1 g | 4 mm | 50 | 167 | 0.29 mm | 11.55 ms | 0.5 mm | 0.397 mm | 0.397 mm | 0.397 mm | 0.11 | 61928.99 mm | 2.98 -> 3.06e+03 | 397 um | 1 | 0/0/0/0/0/100/0/0/0/0 | 1.000 | 2.27e-03 | 7.84e-04 |
| dilute 0.1 g | 8 mm | 10 | 13 | 7.20 mm | 115.47 ms | 8 mm | 8 mm | 8 mm | 8 mm | 6.69 | 16.09 mm | 0.373 -> 0.373 | 8e+03 um | 1 | 0/0/0/0/0/0/0/0/0/100 | 0.553 | 5.37e-05 | 0.00e+00 |
| dilute 0.1 g | 8 mm | 20 | 53 | 1.80 mm | 57.74 ms | 5.56 mm | 2.49 mm | 2.49 mm | 2.49 mm | 4.80 | 31.19 mm | 0.373 -> 12.4 | 2.49e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.942 | 8.01e-04 | 5.98e-04 |
| dilute 0.1 g | 8 mm | 30 | 120 | 0.80 mm | 38.49 ms | 1.5 mm | 1.11 mm | 1.11 mm | 1.11 mm | 1.70 | 248.43 mm | 0.373 -> 141 | 1.11e+03 um | 1 | 0/0/0/0/0/0/0/100/0/0 | 0.997 | 9.70e-04 | 7.48e-04 |
| dilute 0.1 g | 8 mm | 50 | 333 | 0.29 mm | 23.09 ms | 1 mm | 0.5 mm | 0.5 mm | 0.5 mm | 0.26 | 10604.66 mm | 0.373 -> 1.53e+03 | 500 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 1.000 | 2.36e-03 | 6.48e-04 |
| dense 0.5 kg | 2 mm | 10 | 3 | 7.20 mm | 28.87 ms | 2 mm | 2 mm | 2 mm | 2 mm | 3.03 | 78.56 mm | 1.19e+05 -> 1.19e+05 | 2e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.908 | 0.00e+00 | 0.00e+00 |
| dense 0.5 kg | 2 mm | 20 | 13 | 1.80 mm | 14.43 ms | 2 mm | 2 mm | 2 mm | 2 mm | 3.79 | 50.11 mm | 1.19e+05 -> 1.19e+05 | 2e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.964 | 6.77e-05 | 0.00e+00 |
| dense 0.5 kg | 2 mm | 30 | 30 | 0.80 mm | 9.62 ms | 0.982 mm | 0.982 mm | 0.982 mm | 0.982 mm | 1.35 | 397.18 mm | 1.19e+05 -> 1.01e+06 | 982 um | 4 | 0/0/0/0/0/0/100/0/0/0 | 0.998 | 5.80e-04 | 4.97e-04 |
| dense 0.5 kg | 2 mm | 50 | 83 | 0.29 mm | 5.77 ms | 0.397 mm | 0.397 mm | 0.397 mm | 0.397 mm | 0.11 | 63189.42 mm | 1.19e+05 -> 1.53e+07 | 397 um | 8 | 0/0/0/0/0/100/0/0/0/0 | 1.000 | 2.08e-03 | 6.98e-04 |
| dense 0.5 kg | 4 mm | 10 | 7 | 7.20 mm | 57.74 ms | 4 mm | 4 mm | 4 mm | 4 mm | 5.03 | 28.51 mm | 1.49e+04 -> 1.49e+04 | 4e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.747 | 0.00e+00 | 0.00e+00 |
| dense 0.5 kg | 4 mm | 20 | 27 | 1.80 mm | 28.87 ms | 3.06 mm | 2.37 mm | 2.37 mm | 2.37 mm | 4.56 | 34.59 mm | 1.49e+04 -> 7.15e+04 | 2.37e+03 um | 4 | 0/0/0/0/0/0/0/0/100/0 | 0.948 | 5.49e-04 | 3.70e-04 |
| dense 0.5 kg | 4 mm | 30 | 60 | 0.80 mm | 19.25 ms | 1.06 mm | 1.06 mm | 1.06 mm | 1.06 mm | 1.57 | 292.81 mm | 1.49e+04 -> 8e+05 | 1.06e+03 um | 8 | 0/0/0/0/0/0/0/100/0/0 | 0.997 | 8.30e-04 | 6.65e-04 |
| dense 0.5 kg | 4 mm | 50 | 167 | 0.29 mm | 11.55 ms | 0.5 mm | 0.397 mm | 0.397 mm | 0.397 mm | 0.11 | 61928.99 mm | 1.49e+04 -> 1.53e+07 | 397 um | 7 | 0/0/0/0/0/100/0/0/0/0 | 1.000 | 2.27e-03 | 7.84e-04 |
| dense 0.5 kg | 8 mm | 10 | 13 | 7.20 mm | 115.47 ms | 8 mm | 8 mm | 8 mm | 8 mm | 6.69 | 16.09 mm | 1.87e+03 -> 1.87e+03 | 8e+03 um | 1 | 0/0/0/0/0/0/0/0/0/100 | 0.553 | 5.37e-05 | 0.00e+00 |
| dense 0.5 kg | 8 mm | 20 | 53 | 1.80 mm | 57.74 ms | 5.56 mm | 2.49 mm | 2.49 mm | 2.49 mm | 4.80 | 31.19 mm | 1.87e+03 -> 6.2e+04 | 2.49e+03 um | 7 | 0/0/0/0/0/0/0/0/100/0 | 0.942 | 8.01e-04 | 5.98e-04 |
| dense 0.5 kg | 8 mm | 30 | 120 | 0.80 mm | 38.49 ms | 1.5 mm | 1.11 mm | 1.11 mm | 1.11 mm | 1.70 | 248.43 mm | 1.87e+03 -> 7.06e+05 | 1.11e+03 um | 7 | 0/0/0/0/0/0/0/100/0/0 | 0.997 | 9.70e-04 | 7.48e-04 |
| dense 0.5 kg | 8 mm | 50 | 333 | 0.29 mm | 23.09 ms | 1 mm | 0.5 mm | 0.5 mm | 0.5 mm | 0.26 | 10604.66 mm | 1.87e+03 -> 7.64e+06 | 500 um | 7 | 0/0/0/0/0/0/100/0/0/0 | 1.000 | 2.36e-03 | 6.48e-04 |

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
| closure residual (rel. to inputs) | 1.5e-08 | 0.0e+00 |
dilute 4mm 30m/s: mass 9.99999975e-05 kg (start 0.0001), momentum change -0.00284319 N s, booked drag impulse -0.00284319 N s, residual 2.9e-08
   surface energy 4.0724e-05 J (start 1.08e-05): change 2.9924e-05 vs spent 2.9924e-05 + uncharged 0 - freed 0 = 2.9924e-05
dense 4mm 30m/s: mass 0.5 kg (start 0.5), momentum change -14.2159 N s, booked drag impulse -14.2159 N s, residual 0.0e+00
   surface energy 0.20362 J (start 0.054): change 0.14962 vs spent 0.14962 + uncharged 0 - freed 0 = 0.14962

## Stretched jet in still air (8-16 m/s, no gravity, 0.2 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 3x3 jet h=0.1 dt=1/240 | 22.28 | 0.574 | 0 | 2.26e+07 | 2.74 mm | 129 um | 946 | 0/0/0/0/0/1/5/8/56/31 | 5.037 | 9.06 | 6.442 | 124 | -1.6e-08 | 4.1e-09 |
| 3x3 jet h=0.1 dt=1/480 | 22.28 | 0.111 | 0 | 4.49e+04 | 5.35 mm | 3.12e+03 um | 66 | 0/0/0/0/0/0/0/0/43/57 | 2.347 | 0.1427 | 0 | 0 | 2.1e-10 | -2.8e-08 |

## Jet into a pool (5 m/s down, 1 s, h = 0.1)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| GPU, 5 m/s jet | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 0.6372 | 5.023 | 2.973 | 40 | -5.0e-09 | 3.5e-10 |
| GPU, 10 m/s jet | 58.18 | 0.0571 | 0 | 1.2e+08 | 0.931 mm | 129 um | 76 | 0/0/0/0/4/8/19/16/22/30 | 1.471 | 29.5 | 24.63 | 1764 | -1.9e-08 | 5.5e-09 |

Energy ledger, jet into a pool at 10 m/s (J unless noted)

| quantity | GPU, 10 m/s jet |
|---|---|
| drag work | 424.1 |
| aero input (eta_a) | 0.05377 |
| liquid impact input | 99.7 |
| solid impact input | 66.89 |
| splash input | 8.912 |
| relaxed | 109.9 |
| surface spent | 35.46 |
| child kinetic spent | 3.793 |
| reservoir removed | 19.95 |
| surface uncharged (d_max) | 1.104 |
| surface freed | 0.2464 |
| velocity reassignment KE | -62.73 |
| shed mass, air target (kg) | 1.471 |
| shed mass, impact target (kg) | 29.5 |
| whole detachments (kg) | 24.63 |
| parcel breakups by air (count) | 12 |
| parcel breakups by impact (count) | 1752 |
| breakups at min_diameter (count) | 0 |
| liquid KE change by PBF/solids/XSPH | 71.45 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 1689 |
| reservoir now | 6.422 |
| closure residual (rel. to inputs) | 5.5e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| GPU, 10 m/s jet | 0.222 / 0.595 / 0.9 | 2.93 / 86.7 / 2.86e+04 | 1.00 | 0.99 | 0.80 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

## Closed fountain (3 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| GPU h=0.10 3 m/s | 36.58 | 0.245 | 0 | 2.38e+08 | 1.35 mm | 101 um | 442 | 0/0/0/0/3/3/16/18/31/29 | 1.357 | 85.44 | 44.03 | 405 | -1.9e-07 | -2.4e-10 |
| GPU h=0.10 6 m/s | 37.14 | 0.345 | 0.0148 | 3.87e+09 | 0.796 mm | 38.1 um | 736 | 0/0/1/1/2/8/15/21/29/23 | 4.03 | 47.71 | 40.51 | 736 | -7.6e-08 | -1.6e-09 |

Energy ledger, closed fountain h = 0.1, 6 m/s, 3 s (J unless noted)

| quantity | GPU h=0.10 6 m/s |
|---|---|
| drag work | 395.3 |
| aero input (eta_a) | 0.1858 |
| liquid impact input | 136.9 |
| solid impact input | 11.53 |
| splash input | 6.21 |
| relaxed | 41.11 |
| surface spent | 81.17 |
| child kinetic spent | 6.806 |
| reservoir removed | 24.99 |
| surface uncharged (d_max) | 1.824 |
| surface freed | 51.36 |
| velocity reassignment KE | 76.82 |
| shed mass, air target (kg) | 4.03 |
| shed mass, impact target (kg) | 47.71 |
| whole detachments (kg) | 40.51 |
| parcel breakups by air (count) | 38 |
| parcel breakups by impact (count) | 698 |
| breakups at min_diameter (count) | 0 |
| liquid KE change by PBF/solids/XSPH | 62.2 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 1806 |
| reservoir now | 0.7523 |
| closure residual (rel. to inputs) | -1.6e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| GPU h=0.10 6 m/s | 0.0335 / 0.16 / 0.52 | 0.638 / 10.6 / 536 | 1.00 | 0.82 | 0.50 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| GPU h=0.05 3 m/s | 22.71 | 0.0278 | 0 | 1.07e+06 | 2.2 mm | 292 um | 135 | 0/0/0/0/0/3/6/18/32/41 | 0.0004362 | 6.192 | 2.97 | 414 | -6.4e-08 | 7.2e-10 |
| GPU h=0.05 6 m/s | 37.03 | 0.341 | 0.00227 | 7.26e+08 | 1.51 mm | 43.5 um | 3119 | 0/0/0/0/1/4/8/14/28/44 | 4.671 | 26.11 | 39.99 | 4849 | -2.2e-07 | -1.0e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| GPU h=0.05 6 m/s | 0.0368 / 0.115 / 0.324 | 0.227 / 0.892 / 58.8 | 1.00 | 0.48 | 0.24 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

## Cause: jet into a pool with pathways switched off (1 s, h = 0.1)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| GPU 6 m/s, all on | 58.18 | 0.00135 | 0 | 8.02e+05 | 1.13 mm | 144 um | 3 | 0/0/0/0/1/0/36/0/63/0 | 1.157 | 8.479 | 4.782 | 52 | -1.0e-08 | -4.6e-09 |
| GPU 6 m/s, eta_c = 0 | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 0.009975 | 0.01449 | 0 | 0 | -3.8e-10 | -6.1e-09 |
| GPU 6 m/s, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 18.05 | 0 | 12.98 | 3 | -1.2e-09 | 4.4e-09 |
| GPU 6 m/s, eta_c = 0, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 0.02947 | 0 | 0 | 0 | -2.6e-10 | 2.8e-09 |
| GPU 15 m/s, all on | 58.18 | 0.012 | 0.0618 | 1.42e+10 | 0.154 mm | 18 um | 9 | 0/6/0/0/0/89/0/4/1/0 | 10.51 | 22.16 | 22.23 | 608 | -2.2e-08 | 5.5e-09 |
| GPU 15 m/s, eta_c = 0 | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 1.84 | 0.1164 | 0 | 0 | -1.9e-09 | -8.7e-09 |
| GPU 15 m/s, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 31.12 | 0 | 18.6 | 49 | -5.1e-09 | 1.3e-08 |
| GPU 15 m/s, eta_c = 0, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 2.108 | 0 | 0 | 0 | -3.5e-09 | -6.2e-09 |
