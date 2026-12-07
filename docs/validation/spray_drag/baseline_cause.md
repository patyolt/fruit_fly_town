# Spray study (CPU)

## Cause: jet into a pool with pathways switched off (1 s, h = 0.1)

| run | total kg | spray mass fraction | mist / spray | droplets | d32 | d_min | parcels | size bins % (<10,20,50,100,200,500um,1,2,5,>5mm) | shed kg (air target) | shed kg (impact target) | whole detach kg | parcel breakups | mass drift | reservoir closure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| CPU 6 m/s, all on | 58.18 | 0.00145 | 0 | 1.78e+08 | 0.143 mm | 76.3 um | 4 | 0/0/0/49/0/1/50/0/0/0 | 0.9571 | 9.484 | 5.835 | 103 | -3.7e-09 | -7.5e-09 |
| CPU 6 m/s, eta_c = 0 | 58.18 | 1.53e-06 | 0 | 341 | 0.814 mm | 518 um | 2 | 0/0/0/0/0/0/100/0/0/0 | 0.03682 | 0.04452 | 0 | 0 | -4.2e-10 | 4.8e-09 |
| CPU 6 m/s, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 16.2 | 0 | 10.56 | 0 | -2.5e-09 | -8.0e-10 |
| CPU 6 m/s, eta_c = 0, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 0.1067 | 0 | 0 | 0 | -1.5e-09 | -9.4e-10 |
| CPU 15 m/s, all on | 58.18 | 0.0703 | 0 | 1.01e+08 | 0.755 mm | 160 um | 65 | 0/0/0/0/0/31/16/2/13/37 | 12.84 | 26.85 | 27.92 | 982 | -2.3e-08 | -1.6e-08 |
| CPU 15 m/s, eta_c = 0 | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 1.942 | 0.1151 | 0 | 162 | -9.9e-09 | 1.6e-09 |
| CPU 15 m/s, no impact targets | 58.18 | 0.000512 | 0 | 106 | 8.13 mm | 8.13e+03 um | 1 | 0/0/0/0/0/0/0/0/0/100 | 30.99 | 0 | 18.42 | 141 | -3.6e-09 | -2.1e-08 |
| CPU 15 m/s, eta_c = 0, no impact targets | 58.18 | 0 | 0 | 0 | 0 mm | 1e+15 um | 0 | 0/0/0/0/0/0/0/0/0/0 | 2.18 | 0 | 0 | 10 | -3.4e-09 | 3.9e-09 |
