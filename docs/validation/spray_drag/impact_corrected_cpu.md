# Spray study (CPU)

## Aerodynamic breakup in isolation (no gravity, still air, dt = 1/240 s, 1 s)

d_stable(U) = We_c sigma / (rho_a U^2); Pilch-Erdman t_b = 5 d sqrt(rho_w/rho_a) / U.

| parcel | d0 | U0 | We0 | d_st(U0) | t_b | d32 @10ms | @50ms | @200ms | @1s | U @1s | d_st(U@1s) | droplets 0 -> 1s | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | drag work / KE0 | aero input / KE0 | surface spent / KE0 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| dilute 0.1 g | 2 mm | 10 | 3 | 7.20 mm | 28.87 ms | 2 mm | 2 mm | 2 mm | 2 mm | 3.03 | 78.56 mm | 23.9 -> 23.9 | 2e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.908 | 0.00e+00 | 0.00e+00 |
| dilute 0.1 g | 2 mm | 20 | 13 | 1.80 mm | 14.43 ms | 1.92 mm | 1.92 mm | 1.92 mm | 1.92 mm | 3.62 | 54.97 mm | 23.9 -> 26.9 | 1.92e+03 um | 1 | 0/0/0/0/0/0/0/100/0/0 | 0.967 | 4.59e-05 | 4.35e-05 |
| dilute 0.1 g | 2 mm | 30 | 30 | 0.80 mm | 9.62 ms | 0.982 mm | 0.982 mm | 0.982 mm | 0.982 mm | 1.35 | 397.18 mm | 23.9 -> 202 | 982 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 0.998 | 5.80e-04 | 4.97e-04 |
| dilute 0.1 g | 2 mm | 50 | 83 | 0.29 mm | 5.77 ms | 0.478 mm | 0.478 mm | 0.478 mm | 0.478 mm | 0.22 | 14893.40 mm | 23.9 -> 1.75e+03 | 478 um | 1 | 0/0/0/0/0/100/0/0/0/0 | 1.000 | 2.08e-03 | 5.50e-04 |
| dilute 0.1 g | 4 mm | 10 | 7 | 7.20 mm | 57.74 ms | 4 mm | 4 mm | 4 mm | 4 mm | 5.03 | 28.51 mm | 2.98 -> 2.98 | 4e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.747 | 0.00e+00 | 0.00e+00 |
| dilute 0.1 g | 4 mm | 20 | 27 | 1.80 mm | 28.87 ms | 2.75 mm | 2.22 mm | 2.22 mm | 2.22 mm | 4.27 | 39.58 mm | 2.98 -> 17.5 | 2.22e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.955 | 4.58e-04 | 4.35e-04 |
| dilute 0.1 g | 4 mm | 30 | 60 | 0.80 mm | 19.25 ms | 1.06 mm | 0.996 mm | 0.996 mm | 0.996 mm | 1.39 | 371.68 mm | 2.98 -> 193 | 996 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 0.998 | 7.92e-04 | 7.24e-04 |
| dilute 0.1 g | 4 mm | 50 | 167 | 0.29 mm | 11.55 ms | 0.5 mm | 0.493 mm | 0.493 mm | 0.493 mm | 0.25 | 11798.92 mm | 2.98 -> 1.59e+03 | 493 um | 1 | 0/0/0/0/0/100/0/0/0/0 | 1.000 | 2.27e-03 | 6.14e-04 |
| dilute 0.1 g | 8 mm | 10 | 13 | 7.20 mm | 115.47 ms | 7.92 mm | 7.83 mm | 7.83 mm | 7.83 mm | 6.64 | 16.32 mm | 0.373 -> 0.398 | 7.83e+03 um | 1 | 0/0/0/0/0/0/0/0/0/100 | 0.559 | 3.94e-05 | 2.36e-05 |
| dilute 0.1 g | 8 mm | 20 | 53 | 1.80 mm | 57.74 ms | 4.55 mm | 2.31 mm | 2.31 mm | 2.31 mm | 4.48 | 35.89 mm | 0.373 -> 15.5 | 2.31e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.950 | 7.00e-04 | 6.66e-04 |
| dilute 0.1 g | 8 mm | 30 | 120 | 0.80 mm | 38.49 ms | 1.5 mm | 0.997 mm | 0.997 mm | 0.997 mm | 1.40 | 366.67 mm | 0.373 -> 193 | 997 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 0.998 | 8.96e-04 | 8.43e-04 |
| dilute 0.1 g | 8 mm | 50 | 333 | 0.29 mm | 23.09 ms | 1 mm | 0.5 mm | 0.5 mm | 0.5 mm | 0.26 | 10604.67 mm | 0.373 -> 1.53e+03 | 500 um | 1 | 0/0/0/0/0/0/100/0/0/0 | 1.000 | 2.36e-03 | 6.48e-04 |
| dense 0.5 kg | 2 mm | 10 | 3 | 7.20 mm | 28.87 ms | 2 mm | 2 mm | 2 mm | 2 mm | 3.03 | 78.56 mm | 1.19e+05 -> 1.19e+05 | 2e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.908 | 0.00e+00 | 0.00e+00 |
| dense 0.5 kg | 2 mm | 20 | 13 | 1.80 mm | 14.43 ms | 1.92 mm | 1.92 mm | 1.92 mm | 1.92 mm | 3.62 | 54.97 mm | 1.19e+05 -> 1.34e+05 | 1.92e+03 um | 4 | 0/0/0/0/0/0/0/100/0/0 | 0.967 | 4.59e-05 | 4.35e-05 |
| dense 0.5 kg | 2 mm | 30 | 30 | 0.80 mm | 9.62 ms | 0.982 mm | 0.982 mm | 0.982 mm | 0.982 mm | 1.35 | 397.18 mm | 1.19e+05 -> 1.01e+06 | 982 um | 4 | 0/0/0/0/0/0/100/0/0/0 | 0.998 | 5.80e-04 | 4.97e-04 |
| dense 0.5 kg | 2 mm | 50 | 83 | 0.29 mm | 5.77 ms | 0.427 mm | 0.621 mm | 0.621 mm | 0.621 mm | 0.76 | 1251.89 mm | 1.19e+05 -> 6.65e+06 | 364 um | 3 | 0/0/0/0/0/28/72/0/0/0 | 0.999 | 1.84e-03 | 6.64e-04 |
| dense 0.5 kg | 4 mm | 10 | 7 | 7.20 mm | 57.74 ms | 4 mm | 4 mm | 4 mm | 4 mm | 5.03 | 28.51 mm | 1.49e+04 -> 1.49e+04 | 4e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 0.747 | 0.00e+00 | 0.00e+00 |
| dense 0.5 kg | 4 mm | 20 | 27 | 1.80 mm | 28.87 ms | 2.75 mm | 2.22 mm | 2.22 mm | 2.22 mm | 4.27 | 39.58 mm | 1.49e+04 -> 8.77e+04 | 2.22e+03 um | 9 | 0/0/0/0/0/0/0/0/100/0 | 0.955 | 4.58e-04 | 4.35e-04 |
| dense 0.5 kg | 4 mm | 30 | 60 | 0.80 mm | 19.25 ms | 1.06 mm | 0.996 mm | 0.996 mm | 0.996 mm | 1.39 | 371.68 mm | 1.49e+04 -> 9.66e+05 | 996 um | 6 | 0/0/0/0/0/0/100/0/0/0 | 0.998 | 7.92e-04 | 7.24e-04 |
| dense 0.5 kg | 4 mm | 50 | 167 | 0.29 mm | 11.55 ms | 0.419 mm | 0.692 mm | 1.66 mm | 2.44 mm | 5.52 | 23.66 mm | 1.49e+04 -> 1.79e+06 | 350 um | 8 | 0/0/0/0/0/8/8/0/7/77 | 0.984 | 1.76e-03 | 7.72e-04 |
| dense 0.5 kg | 8 mm | 10 | 13 | 7.20 mm | 115.47 ms | 7.92 mm | 7.83 mm | 7.83 mm | 7.83 mm | 6.64 | 16.32 mm | 1.87e+03 -> 1.99e+03 | 7.83e+03 um | 4 | 0/0/0/0/0/0/0/0/0/100 | 0.559 | 3.94e-05 | 2.36e-05 |
| dense 0.5 kg | 8 mm | 20 | 53 | 1.80 mm | 57.74 ms | 4.55 mm | 2.31 mm | 2.31 mm | 2.31 mm | 4.48 | 35.89 mm | 1.87e+03 -> 7.77e+04 | 2.31e+03 um | 9 | 0/0/0/0/0/0/0/0/100/0 | 0.950 | 7.00e-04 | 6.66e-04 |
| dense 0.5 kg | 8 mm | 30 | 120 | 0.80 mm | 38.49 ms | 1.5 mm | 0.997 mm | 0.997 mm | 0.997 mm | 1.40 | 366.67 mm | 1.87e+03 -> 9.65e+05 | 997 um | 6 | 0/0/0/0/0/0/100/0/0/0 | 0.998 | 8.96e-04 | 8.43e-04 |
| dense 0.5 kg | 8 mm | 50 | 333 | 0.29 mm | 23.09 ms | 0.474 mm | 0.568 mm | 1.86 mm | 5.91 mm | 4.70 | 32.56 mm | 1.87e+03 -> 1.04e+04 | 1.33e+03 um | 9 | 0/0/0/0/0/0/0/1/13/86 | 0.990 | 1.76e-03 | 8.24e-04 |

Energy ledger, 4 mm at 30 m/s (J unless noted)

| quantity | dilute 4mm 30m/s | dense 4mm 30m/s |
|---|---|---|
| drag work | 0.0449 | 224.5 |
| aero input (eta_a) | 3.564e-05 | 0.1782 |
| liquid impact input | 0 | 0 |
| solid impact input | 0 | 0 |
| splash input | 0 | 0 |
| relaxed | 3.071e-06 | 0.01535 |
| surface spent | 3.257e-05 | 0.1628 |
| child kinetic spent | 0 | 0 |
| reservoir removed | 0 | 0 |
| surface uncharged (d_max) | 0 | 0 |
| surface freed | 0 | -1.49e-08 |
| velocity reassignment KE | 0 | 0 |
| shed mass, air target (kg) | 0 | 0 |
| shed mass, impact target (kg) | 0 | 0 |
| whole detachments (kg) | 0 | 0 |
| parcel breakups by air (count) | 4 | 15 |
| parcel breakups by impact (count) | 0 | 0 |
| breakups at min_diameter (count) | 0 | 0 |
| liquid KE change by PBF/solids/XSPH | 0 | 0 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 0 | 0 |
| reservoir now | 8.671e-11 | 4.247e-07 |
| closure residual (rel. to inputs) | 6.2e-10 | 6.0e-10 |
dilute 4mm 30m/s: mass 9.99999975e-05 kg (start 0.0001), momentum change -0.00286082 N s, booked drag impulse -0.00286082 N s, residual 2.5e-08
   surface energy 4.3366e-05 J (start 1.08e-05): change 3.2566e-05 vs spent 3.2566e-05 + uncharged 0 - freed 0 = 3.2566e-05
dense 4mm 30m/s: mass 0.5 kg (start 0.5), momentum change -14.3041 N s, booked drag impulse -14.3041 N s, residual 1.3e-08
   surface energy 0.21683 J (start 0.054): change 0.16283 vs spent 0.16283 + uncharged 0 - freed -1.4901e-08 = 0.16283

## Timestep sensitivity (4 mm, 30 m/s, 1 s)

| parcel | dt | d32 @10ms | @50ms | @200ms | @1s | U @1s | droplets @1s | aero input / KE0 |
|---|---|---|---|---|---|---|---|---|
| dilute | 1/120 | 1 mm | 1 mm | 1 mm | 1 mm | 1.41 | 191 | 9.86e-04 |
| dilute | 1/240 | 1.06 mm | 0.996 mm | 0.996 mm | 0.996 mm | 1.39 | 193.2 | 7.92e-04 |
| dilute | 1/480 | 1.16 mm | 1.02 mm | 1.02 mm | 1.02 mm | 1.44 | 181.9 | 7.33e-04 |
| dilute | 1/960 | 1.16 mm | 1.03 mm | 1.03 mm | 1.03 mm | 1.49 | 173.3 | 7.09e-04 |
| dense | 1/120 | 0.963 mm | 1.35 mm | 3.36 mm | 7.15 mm | 7.86 | 2685 | 1.02e-03 |
| dense | 1/240 | 1.06 mm | 0.996 mm | 0.996 mm | 0.996 mm | 1.39 | 9.66e+05 | 7.92e-04 |
| dense | 1/480 | 1.16 mm | 1.02 mm | 1.02 mm | 1.02 mm | 1.44 | 9.096e+05 | 7.33e-04 |
| dense | 1/960 | 1.16 mm | 1.03 mm | 1.03 mm | 1.03 mm | 1.49 | 8.666e+05 | 7.09e-04 |

## Stretched jet in still air (8-16 m/s, no gravity, 0.2 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 3x3 jet h=0.1 dt=1/240 | 22.28 | 0.992 | 0 | 2.16e+06 | 5.08 mm | 253 um | 1111 | 0/0/0/0/0/0/1/2/34/64 | 17.17 | 0 | 20.06 | 5597 | -1.6e-08 | -5.4e-09 |
| 3x3 jet h=0.1 dt=1/480 | 22.28 | 0.367 | 0 | 2e+05 | 5.31 mm | 955 um | 155 | 0/0/0/0/0/0/0/0/44/56 | 8.232 | 0 | 0.06189 | 44 | -3.3e-10 | 1.5e-08 |

## Jet into a pool (5 m/s down, 1 s, h = 0.1)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU, 5 m/s jet | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 5.308 | 0 | 1.978 | 67 | -2.2e-09 | -5.4e-09 |
| CPU, 10 m/s jet | 58.18 | 0.0322 | 0 | 2.67e+07 | 0.973 mm | 127 um | 34 | 0/0/0/0/0/29/11/1/11/48 | 25.79 | 0 | 30.64 | 2802 | -1.0e-08 | 5.5e-09 |

Energy ledger, jet into a pool at 10 m/s (J unless noted)

| quantity | CPU, 10 m/s jet |
|---|---|
| drag work | 5.527e+04 |
| aero input (eta_a) | 550.1 |
| liquid impact input | 124 |
| solid impact input | 54.96 |
| splash input | 22.81 |
| relaxed | 683 |
| surface spent | 21.73 |
| child kinetic spent | 24.25 |
| reservoir removed | 20.08 |
| surface uncharged (d_max) | 1.389 |
| surface freed | 0.4693 |
| velocity reassignment KE | -137 |
| shed mass, air target (kg) | 25.79 |
| shed mass, impact target (kg) | 0 |
| whole detachments (kg) | 30.64 |
| parcel breakups by air (count) | 543 |
| parcel breakups by impact (count) | 2259 |
| breakups at min_diameter (count) | 5 |
| liquid KE change by PBF/solids/XSPH | 325.6 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 2590 |
| reservoir now | 2.757 |
| closure residual (rel. to inputs) | 5.5e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| CPU, 10 m/s jet | 0.0993 / 0.554 / 0.9 | 0.565 / 6.29 / 6.69e+04 | 1.00 | 0.71 | 0.43 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

## Closed fountain (3 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU h=0.10 3 m/s | 37.14 | 0.082 | 0 | 5.92e+06 | 2.83 mm | 203 um | 93 | 0/0/0/0/0/3/4/9/16/68 | 24.13 | 0 | 18.55 | 189 | -3.2e-08 | -3.4e-09 |
| CPU h=0.10 6 m/s | 36.78 | 0.358 | 0 | 1.08e+08 | 2.61 mm | 113 um | 331 | 0/0/0/0/1/3/6/5/15/70 | 35.13 | 0 | 43.69 | 589 | -1.7e-08 | -8.5e-11 |

Energy ledger, closed fountain h = 0.1, 6 m/s, 3 s (J unless noted)

| quantity | CPU h=0.10 6 m/s |
|---|---|
| drag work | 102.4 |
| aero input (eta_a) | 0.02362 |
| liquid impact input | 67.03 |
| solid impact input | 8.025 |
| splash input | 6.434 |
| relaxed | 36.38 |
| surface spent | 9.01 |
| child kinetic spent | 22.61 |
| reservoir removed | 11.84 |
| surface uncharged (d_max) | 1.966 |
| surface freed | 1.395 |
| velocity reassignment KE | -124.8 |
| shed mass, air target (kg) | 35.13 |
| shed mass, impact target (kg) | 0 |
| whole detachments (kg) | 43.69 |
| parcel breakups by air (count) | 1 |
| parcel breakups by impact (count) | 588 |
| breakups at min_diameter (count) | 0 |
| liquid KE change by PBF/solids/XSPH | 235.2 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 1399 |
| reservoir now | 1.676 |
| closure residual (rel. to inputs) | -8.5e-11 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| CPU h=0.10 6 m/s | 0.0388 / 0.229 / 0.475 | 0.515 / 2.11 / 63.2 | 1.00 | 0.79 | 0.25 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

## Closed fountain (3 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU h=0.10 3 m/s | 37.14 | 0.082 | 0 | 5.92e+06 | 2.83 mm | 203 um | 93 | 0/0/0/0/0/3/4/9/16/68 | 24.13 | 0 | 18.55 | 189 | -3.2e-08 | -3.4e-09 |
| CPU h=0.10 6 m/s | 36.48 | 0.325 | 0 | 1.05e+08 | 2.74 mm | 113 um | 272 | 0/0/0/0/1/2/4/5/11/76 | 32.22 | 0 | 38.63 | 515 | -2.7e-08 | -4.6e-10 |

Energy ledger, closed fountain h = 0.1, 6 m/s, 3 s (J unless noted)

| quantity | CPU h=0.10 6 m/s |
|---|---|
| drag work | 90.5 |
| aero input (eta_a) | 0.02644 |
| liquid impact input | 67.39 |
| solid impact input | 7.081 |
| splash input | 4.855 |
| relaxed | 36.83 |
| surface spent | 7.342 |
| child kinetic spent | 21.64 |
| reservoir removed | 12.11 |
| surface uncharged (d_max) | 1.742 |
| surface freed | 0.7297 |
| velocity reassignment KE | -102.4 |
| shed mass, air target (kg) | 32.22 |
| shed mass, impact target (kg) | 0 |
| whole detachments (kg) | 38.63 |
| parcel breakups by air (count) | 18 |
| parcel breakups by impact (count) | 497 |
| breakups at min_diameter (count) | 0 |
| liquid KE change by PBF/solids/XSPH | 135.5 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 1403 |
| reservoir now | 1.436 |
| closure residual (rel. to inputs) | -4.6e-10 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| CPU h=0.10 6 m/s | 0.0409 / 0.22 / 0.9 | 0.478 / 3.46 / 54.5 | 1.00 | 0.75 | 0.33 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU h=0.05 3 m/s | 24.3 | 0.000107 | 0 | 1.86e+04 | 1.56 mm | 309 um | 2 | 0/0/0/0/0/11/0/0/89/0 | 0.06963 | 0 | 0.01547 | 6 | -1.1e-09 | -6.3e-09 |
| CPU h=0.05 6 m/s | 37.14 | 0.266 | 0 | 1.73e+07 | 3.84 mm | 127 um | 1824 | 0/0/0/0/0/1/3/4/12/79 | 19.53 | 0 | 17.1 | 2033 | -1.0e-07 | -5.4e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| CPU h=0.05 6 m/s | 0.0391 / 0.13 / 0.322 | 0.181 / 0.492 / 8.7 | 1.00 | 0.26 | 0.09 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

## Cause: jet into a pool with pathways switched off (1 s, h = 0.1)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU 6 m/s, all on | 58.18 | 0.00121 | 0 | 2.36e+05 | 0.831 mm | 771 um | 2 | 0/0/0/0/0/0/100/0/0/0 | 11.6 | 0 | 9.907 | 184 | -5.8e-09 | -1.2e-09 |
| CPU 6 m/s, eta_c = 0 | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 0.04377 | 0 | 0 | 0 | -9.0e-10 | -3.1e-09 |
| CPU 6 m/s, no impact targets | 58.18 | 0.000534 | 0 | 5.63e+03 | 8.04 mm | 127 um | 2 | 0/0/0/0/0/0/0/0/0/100 | 9.9 | 0 | 5.867 | 6 | 9.3e-10 | -1.0e-08 |
| CPU 6 m/s, eta_c = 0, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 0.04377 | 0 | 0 | 0 | -9.0e-10 | -3.1e-09 |
| CPU 15 m/s, all on | 58.18 | 0.035 | 0 | 2.61e+08 | 0.364 mm | 107 um | 24 | 0/0/0/0/8/46/31/7/9/0 | 26.32 | 0 | 18.26 | 3322 | -1.2e-08 | 2.0e-09 |
| CPU 15 m/s, eta_c = 0 | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 2.271 | 0 | 0 | 60 | -7.0e-10 | 3.5e-09 |
| CPU 15 m/s, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 26.88 | 0 | 17.33 | 760 | 8.5e-10 | -7.0e-09 |
| CPU 15 m/s, eta_c = 0, no impact targets | 58.18 | 0.000425 | 0 | 1.19e+03 | 3.41 mm | 3.41e+03 um | 1 | 0/0/0/0/0/0/0/0/100/0 | 2.25 | 0 | 0 | 31 | 1.3e-09 | 4.0e-09 |
