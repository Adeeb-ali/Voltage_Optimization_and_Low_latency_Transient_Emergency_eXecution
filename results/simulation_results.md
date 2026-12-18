# VOLTE final simulation results (HW engine core, double precision)

432 test cases per condition (36 angles x 3 speeds x 2 loads x drive/brake), detailed virtual motor.
Cut = reduction of peak demagnetising current vs. shorting immediately.

| condition | engine motor values | all-off: cases > 900 V | table cut | engine cut | engine vs table | engine worse-than-short (max) | engine max Vdc | near-best 5 % |
|---|---|---|---|---|---|---|---|---|
| nominal | nominal | 76 / 432 | 12.71 % | 23.37 % | **12.52 % lower** | 7 (0.23 %) | 870.0 V | 100.0 % |
| hot_magnets | nominal | 63 / 432 | 13.64 % | 21.77 % | **9.86 % lower** | 25 (1.57 %) | 870.0 V | 100.0 % |
| hot_magnets | adapted (+5 % error) | 63 / 432 | 13.64 % | 22.93 % | **11.14 % lower** | 20 (0.76 %) | 870.0 V | 100.0 % |
| L_minus20 | nominal | 78 / 432 | 12.37 % | 19.95 % | **8.98 % lower** | 23 (3.26 %) | 870.0 V | 100.0 % |
| L_minus20 | adapted (+5 % error) | 78 / 432 | 12.37 % | 22.89 % | **12.27 % lower** | 13 (0.71 %) | 870.0 V | 100.0 % |
| hot_and_L | nominal | 59 / 432 | 13.75 % | 21.77 % | **9.64 % lower** | 12 (0.91 %) | 870.0 V | 100.0 % |
| hot_and_L | adapted (+5 % error) | 59 / 432 | 13.75 % | 23.39 % | **11.50 % lower** | 13 (0.30 %) | 870.0 V | 100.0 % |
| unusual_currents | nominal | 89 / 432 | 11.69 % | 23.38 % | **13.51 % lower** | 15 (0.28 %) | 870.0 V | 99.5 % |
| angle_error_3deg | nominal | 76 / 432 | 12.72 % | 23.17 % | **12.29 % lower** | 10 (0.23 %) | 870.0 V | 100.0 % |
| unbalanced | nominal | 75 / 432 | 12.51 % | 22.92 % | **12.20 % lower** | 15 (0.27 %) | 870.0 V | 100.0 % |
| combined | nominal | 79 / 432 | 13.38 % | 23.36 % | **11.97 % lower** | 9 (0.24 %) | 870.0 V | 99.8 % |
| combined | adapted (+5 % error) | 79 / 432 | 13.38 % | 23.36 % | **11.97 % lower** | 9 (0.40 %) | 870.0 V | 99.8 % |
