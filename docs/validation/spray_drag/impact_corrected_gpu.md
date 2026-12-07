# Spray study (GPU)

## Stretched jet in still air (8-16 m/s, no gravity, 0.2 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 3x3 jet h=0.1 dt=1/240 | 22.28 | 1 | 0 | 1.53e+07 | 4.8 mm | 130 um | 1282 | 0/0/0/0/0/0/0/1/37/61 | 18.17 | 0 | 15.78 | 5741 | 1.8e-09 | -5.0e-10 |
| 3x3 jet h=0.1 dt=1/480 | 22.28 | 0.39 | 0 | 2.27e+05 | 5.11 mm | 958 um | 161 | 0/0/0/0/0/0/0/0/48/52 | 8.727 | 0 | 0.06189 | 38 | 2.3e-09 | -9.0e-09 |

## Jet into a pool (5 m/s down, 1 s, h = 0.1)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| GPU, 5 m/s jet | 58.18 | 0.00499 | 0 | 7.46e+05 | 2.24 mm | 443 um | 7 | 0/0/0/0/0/12/5/0/16/67 | 7.416 | 0 | 3.029 | 91 | -3.0e-09 | -3.9e-09 |
| GPU, 10 m/s jet | 58.18 | 0.0432 | 0 | 2.98e+08 | 0.655 mm | 104 um | 60 | 0/0/0/0/9/10/14/24/4/39 | 25.68 | 0 | 31.77 | 2277 | -1.3e-08 | 1.5e-08 |

Energy ledger, jet into a pool at 10 m/s (J unless noted)

| quantity | GPU, 10 m/s jet |
|---|---|
| drag work | 5282 |
| aero input (eta_a) | 50.93 |
| liquid impact input | 132.7 |
| solid impact input | 55.68 |
| splash input | 16.42 |
| relaxed | 188.4 |
| surface spent | 18.44 |
| child kinetic spent | 27.95 |
| reservoir removed | 16.32 |
| surface uncharged (d_max) | 1.439 |
| surface freed | -4.952 |
| velocity reassignment KE | -130.6 |
| shed mass, air target (kg) | 25.68 |
| shed mass, impact target (kg) | 0 |
| whole detachments (kg) | 31.77 |
| parcel breakups by air (count) | 485 |
| parcel breakups by impact (count) | 1792 |
| breakups at min_diameter (count) | 24 |
| liquid KE change by PBF/solids/XSPH | 316.4 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 2765 |
| reservoir now | 4.597 |
| closure residual (rel. to inputs) | 1.5e-08 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| GPU, 10 m/s jet | 0.0939 / 0.348 / 0.9 | 0.51 / 185 / 1.15e+05 | 1.00 | 0.78 | 0.56 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

## Closed fountain (3 s)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| GPU h=0.10 3 m/s | 36.67 | 0.0323 | 0 | 1.91e+07 | 1.47 mm | 156 um | 52 | 0/0/0/0/4/0/10/27/20/39 | 13.64 | 0 | 11.81 | 127 | -1.6e-08 | -4.1e-09 |
| GPU h=0.10 6 m/s | 36.42 | 0.457 | 0 | 7.08e+07 | 3.7 mm | 74.2 um | 377 | 0/0/0/0/0/1/4/4/13/79 | 38.84 | 0 | 47.91 | 758 | -1.3e-08 | -2.4e-09 |

Energy ledger, closed fountain h = 0.1, 6 m/s, 3 s (J unless noted)

| quantity | GPU h=0.10 6 m/s |
|---|---|
| drag work | 98.97 |
| aero input (eta_a) | 0.02674 |
| liquid impact input | 73.64 |
| solid impact input | 8.261 |
| splash input | 5.3 |
| relaxed | 38.07 |
| surface spent | 8.502 |
| child kinetic spent | 24.83 |
| reservoir removed | 14.58 |
| surface uncharged (d_max) | 2.159 |
| surface freed | 1.752 |
| velocity reassignment KE | -118.2 |
| shed mass, air target (kg) | 38.84 |
| shed mass, impact target (kg) | 0 |
| whole detachments (kg) | 47.91 |
| parcel breakups by air (count) | 37 |
| parcel breakups by impact (count) | 721 |
| breakups at min_diameter (count) | 0 |
| liquid KE change by PBF/solids/XSPH | 270.1 |
| liquid KE lost by PBF/solids/XSPH (losers only) | 1532 |
| reservoir now | 1.246 |
| closure residual (rel. to inputs) | -2.4e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| GPU h=0.10 6 m/s | 0.0493 / 0.268 / 0.9 | 0.469 / 5.69 / 86.5 | 1.00 | 0.80 | 0.43 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| GPU h=0.05 3 m/s | 23.15 | 0.00018 | 0 | 596 | 3.38 mm | 1.05e+03 um | 2 | 0/0/0/0/0/0/0/7/93/0 | 0.07737 | 0 | 0.01547 | 5 | -1.1e-09 | -5.3e-09 |
| GPU h=0.05 6 m/s | 36.98 | 0.21 | 0 | 1.1e+07 | 3.88 mm | 126 um | 1421 | 0/0/0/0/0/1/3/4/12/79 | 15.96 | 0 | 14.17 | 1668 | -1.1e-07 | -3.9e-09 |

| run | alpha_w 10/50/90% (by mass) | X 10/50/90% | mass with phi > 1 | mass with X > 1 | mass with X > 10 |
|---|---|---|---|---|---|
| GPU h=0.05 6 m/s | 0.0393 / 0.122 / 0.285 | 0.216 / 0.461 / 7.27 | 1.00 | 0.23 | 0.08 |

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

## Cause: jet into a pool with pathways switched off (1 s, h = 0.1)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| GPU 6 m/s, all on | 58.18 | 0.00188 | 0 | 5.56e+04 | 3 mm | 677 um | 4 | 0/0/0/0/0/0/6/24/0/70 | 11.62 | 0 | 8.582 | 174 | -6.4e-09 | -8.5e-09 |
| GPU 6 m/s, eta_c = 0 | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 0.02947 | 0 | 0 | 0 | 0.0e+00 | -4.5e-09 |
| GPU 6 m/s, no impact targets | 58.18 | 0.0058 | 0 | 7.58e+04 | 6.03 mm | 508 um | 7 | 0/0/0/0/0/0/3/0/0/97 | 12.08 | 0 | 7.989 | 17 | -2.7e-09 | -2.0e-09 |
| GPU 6 m/s, eta_c = 0, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 0.02947 | 0 | 0 | 0 | 0.0e+00 | -4.5e-09 |
| GPU 15 m/s, all on | 58.18 | 0.0126 | 0 | 1.3e+07 | 0.729 mm | 130 um | 13 | 0/0/0/0/1/17/62/5/5/10 | 26.62 | 0 | 20.95 | 4562 | -2.2e-08 | -2.9e-09 |
| GPU 15 m/s, eta_c = 0 | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 2.366 | 0 | 0 | 33 | -2.3e-09 | -2.8e-10 |
| GPU 15 m/s, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 26.77 | 0 | 17.39 | 1135 | -3.7e-09 | -7.6e-09 |
| GPU 15 m/s, eta_c = 0, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 2.345 | 0 | 0 | 23 | -3.9e-09 | -1.1e-09 |
