# Spray study (GPU)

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
| dilute 0.1 g | 8 mm | 30 | 120 | 0.80 mm | 38.49 ms | 1.08 mm | 0.854 mm | 0.854 mm | 0.854 mm | 1.01 | 700.65 mm | 0.373 -> 307 | 854 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 0.999 | 9.99e-03 | 1.00e-03 |
| dilute 0.1 g | 8 mm | 50 | 333 | 0.29 mm | 23.09 ms | 1 mm | 0.5 mm | 0.5 mm | 0.5 mm | 0.26 | 10893.24 mm | 0.373 -> 1.53e+03 | 500 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 1.000 | 1.00e-02 | 6.48e-04 |
| dense 0.5 kg | 2 mm | 10 | 3 | 7.20 mm | 28.87 ms | 2 mm | 2 mm | 2 mm | 2 mm | 3.02 | 78.80 mm | 1.19e+05 -> 1.19e+05 | 2e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.909 | 9.09e-03 | 0.00e+00 |
| dense 0.5 kg | 2 mm | 20 | 13 | 1.80 mm | 14.43 ms | 1.59 mm | 1.59 mm | 1.59 mm | 1.59 mm | 2.81 | 91.13 mm | 1.19e+05 -> 2.39e+05 | 1.59e+03 um | 2 | 0/0/0/0/0/0/0/100/0/0 | 0.980 | 9.80e-03 | 2.81e-04 |
| dense 0.5 kg | 2 mm | 30 | 30 | 0.80 mm | 9.62 ms | 0.808 mm | 0.808 mm | 0.808 mm | 0.808 mm | 0.89 | 912.01 mm | 1.19e+05 -> 1.81e+06 | 808 um | 4 | 0/0/0/0/0/0/100/0/0/0 | 0.999 | 9.99e-03 | 7.08e-04 |
| dense 0.5 kg | 2 mm | 50 | 83 | 0.29 mm | 5.77 ms | 0.397 mm | 0.397 mm | 0.397 mm | 0.397 mm | 0.10 | 65377.94 mm | 1.19e+05 -> 1.53e+07 | 397 um | 8 | 0/0/0/0/0/100/0/0/0/0 | 1.000 | 1.00e-02 | 6.98e-04 |
| dense 0.5 kg | 4 mm | 10 | 7 | 7.20 mm | 57.74 ms | 4 mm | 4 mm | 4 mm | 4 mm | 5.02 | 28.55 mm | 1.49e+04 -> 1.49e+04 | 4e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.748 | 7.48e-03 | 0.00e+00 |
| dense 0.5 kg | 4 mm | 20 | 27 | 1.80 mm | 28.87 ms | 1.92 mm | 1.92 mm | 1.92 mm | 1.92 mm | 3.61 | 55.17 mm | 1.49e+04 -> 1.35e+05 | 1.92e+03 um | 8 | 0/0/0/0/0/0/0/100/0/0 | 0.967 | 9.67e-03 | 5.87e-04 |
| dense 0.5 kg | 4 mm | 30 | 60 | 0.80 mm | 19.25 ms | 0.832 mm | 0.832 mm | 0.832 mm | 0.832 mm | 0.95 | 793.23 mm | 1.49e+04 -> 1.66e+06 | 832 um | 8 | 0/0/0/0/0/0/100/0/0/0 | 0.999 | 9.99e-03 | 9.14e-04 |
| dense 0.5 kg | 4 mm | 50 | 167 | 0.29 mm | 11.55 ms | 0.5 mm | 0.5 mm | 0.5 mm | 0.5 mm | 0.26 | 11064.96 mm | 1.49e+04 -> 7.64e+06 | 500 um | 8 | 0/0/0/0/0/0/100/0/0/0 | 1.000 | 1.00e-02 | 6.05e-04 |
| dense 0.5 kg | 8 mm | 10 | 13 | 7.20 mm | 115.47 ms | 8 mm | 6.35 mm | 6.35 mm | 6.35 mm | 6.17 | 18.88 mm | 1.87e+03 -> 3.73e+03 | 6.35e+03 um | 2 | 0/0/0/0/0/0/0/0/0/100 | 0.619 | 6.19e-03 | 2.81e-04 |
| dense 0.5 kg | 8 mm | 20 | 53 | 1.80 mm | 57.74 ms | 3.75 mm | 1.84 mm | 1.84 mm | 1.84 mm | 3.46 | 60.20 mm | 1.87e+03 -> 1.54e+05 | 1.84e+03 um | 6 | 0/0/0/0/0/0/0/100/0/0 | 0.970 | 9.70e-03 | 9.07e-04 |
| dense 0.5 kg | 8 mm | 30 | 120 | 0.80 mm | 38.49 ms | 1.08 mm | 0.854 mm | 0.854 mm | 0.854 mm | 1.01 | 700.65 mm | 1.87e+03 -> 1.53e+06 | 854 um | 6 | 0/0/0/0/0/0/100/0/0/0 | 0.999 | 9.99e-03 | 1.00e-03 |
| dense 0.5 kg | 8 mm | 50 | 333 | 0.29 mm | 23.09 ms | 1 mm | 0.5 mm | 0.5 mm | 0.5 mm | 0.26 | 10893.24 mm | 1.87e+03 -> 7.64e+06 | 500 um | 6 | 0/0/0/0/0/0/100/0/0/0 | 1.000 | 1.00e-02 | 6.48e-04 |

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
| closure residual (rel. to inputs) | -5.9e-08 | -3.3e-08 |
dilute 4mm 30m/s: mass 9.99999975e-05 kg (start 0.0001), momentum change -0.00290473 N s, booked drag impulse -0.00290474 N s, residual 2.5e-06
   surface energy 5.1932e-05 J (start 1.08e-05): change 4.1132e-05 vs spent 4.1132e-05 + uncharged 0 - freed 0 = 4.1132e-05
dense 4mm 30m/s: mass 0.5 kg (start 0.5), momentum change -14.5236 N s, booked drag impulse -14.5237 N s, residual 2.5e-06
   surface energy 0.25966 J (start 0.054): change 0.20566 vs spent 0.20566 + uncharged 0 - freed 0 = 0.20566

## Stretched jet in still air (8-16 m/s, no gravity, 0.2 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 3x3 jet h=0.1 dt=1/240 | 22.28 | 0.649 | 0 | 1.35e+07 | 2.63 mm | 172 um | 1078 | 0/0/0/0/0/2/4/11/57/27 | 5.861 | 9.42 | 7.959 | 185 | -1.2e-08 | -2.0e-09 |
| 3x3 jet h=0.1 dt=1/480 | 22.28 | 0.123 | 0 | 5.46e+04 | 5.22 mm | 3.12e+03 um | 73 | 0/0/0/0/0/0/0/0/42/58 | 2.64 | 0.1384 | 0 | 2 | -8.4e-10 | -2.6e-09 |

## Jet into a pool (5 m/s down, 1 s, h = 0.1)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| GPU, 5 m/s jet | 58.18 | 0.00025 | 0 | 1.4e+05 | 0.72 mm | 346 um | 2 | 0/0/0/0/0/16/84/0/0/0 | 0.5009 | 5.566 | 3.085 | 27 | 1.4e-10 | 3.5e-09 |
| GPU, 10 m/s jet | 58.18 | 0.295 | 0 | 4.29e+08 | 1.1 mm | 86 um | 466 | 0/0/0/0/1/10/15/20/24/30 | 2.627 | 43.85 | 38.81 | 1823 | -2.4e-08 | -1.8e-08 |

Energy ledger, jet into a pool at 10 m/s (J unless noted)

| quantity | GPU, 10 m/s jet |
|---|---|
| drag work | 510 |
| aero input (eta_a) | 5.101 |
| liquid impact input | 116 |
| solid impact input | 65.04 |
| splash input | 7.906 |
| relaxed | 119.9 |
| surface spent | 41.8 |
| child kinetic spent | 4.042 |
| reservoir removed | 24.76 |
| surface uncharged (d_max) | 1.749 |
| surface freed | 1.39 |
| velocity reassignment KE | -83.63 |
| shed mass, air target (kg) | 2.627 |
| shed mass, impact target (kg) | 43.85 |
| whole detachments (kg) | 38.81 |
| parcel breakups by air (count) | 16 |
| parcel breakups by impact (count) | 1807 |
| breakups at min_diameter (count) | 0 |
| liquid KE change by PBF/solids/XSPH | 361.1 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 2034 |
| reservoir now | 3.572 |
| closure residual (rel. to inputs) | -1.8e-08 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| GPU, 10 m/s jet | 0.124 / 0.429 / 0.9 | 1.41 / 21.1 / 2.08e+07 | 1.00 | 0.95 | 0.61 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

## Closed fountain (3 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| GPU h=0.10 3 m/s | 37.14 | 0.349 | 0 | 3.73e+07 | 1.9 mm | 60.4 um | 533 | 0/0/0/0/0/2/9/24/35/29 | 1.801 | 83.11 | 44.94 | 561 | -1.6e-07 | -1.5e-09 |
| GPU h=0.10 6 m/s | 36.41 | 0.362 | 0.00808 | 3.85e+09 | 0.729 mm | 40.8 um | 570 | 0/0/1/2/2/8/21/17/33/16 | 4.332 | 51.78 | 36.81 | 901 | -9.4e-08 | -5.3e-09 |

Energy ledger, closed fountain h = 0.1, 6 m/s, 3 s (J unless noted)

| quantity | GPU h=0.10 6 m/s |
|---|---|
| drag work | 1242 |
| aero input (eta_a) | 12.42 |
| liquid impact input | 139.3 |
| solid impact input | 9.495 |
| splash input | 7.378 |
| relaxed | 51.57 |
| surface spent | 80.42 |
| child kinetic spent | 6.579 |
| reservoir removed | 28.33 |
| surface uncharged (d_max) | 1.662 |
| surface freed | 48.22 |
| velocity reassignment KE | 18.93 |
| shed mass, air target (kg) | 4.332 |
| shed mass, impact target (kg) | 51.78 |
| whole detachments (kg) | 36.81 |
| parcel breakups by air (count) | 40 |
| parcel breakups by impact (count) | 861 |
| breakups at min_diameter (count) | 2 |
| liquid KE change by PBF/solids/XSPH | 194.1 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 1863 |
| reservoir now | 1.706 |
| closure residual (rel. to inputs) | -5.3e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| GPU h=0.10 6 m/s | 0.0395 / 0.18 / 0.728 | 0.764 / 38.1 / 1.22e+05 | 1.00 | 0.86 | 0.64 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| GPU h=0.05 3 m/s | 26.22 | 0.0383 | 0 | 7.28e+06 | 2.02 mm | 164 um | 219 | 0/0/0/0/2/3/6/11/35/43 | 0.003466 | 9.243 | 4.839 | 621 | -9.2e-08 | -1.7e-09 |
| GPU h=0.05 6 m/s | 36.83 | 0.329 | 0.000878 | 1.02e+09 | 1.57 mm | 31.9 um | 2732 | 0/0/0/1/1/3/7/13/26/49 | 4.631 | 23.58 | 41.75 | 4992 | -1.9e-07 | -7.5e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| GPU h=0.05 6 m/s | 0.0372 / 0.123 / 0.311 | 0.237 / 0.832 / 4.39e+04 | 1.00 | 0.45 | 0.28 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
