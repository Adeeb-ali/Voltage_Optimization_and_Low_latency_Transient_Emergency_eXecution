# VOLTE board results (PYNQ-Z2, 100 MHz)

> **Older build.** These results are from the first board build (one fault type, 82-cycle latency, WNS +0.041 ns). The current results are in [`board_results_optimisation.md`](board_results_optimisation.md).

Bitstream: `jupyter/volte/volte.bit` (timing met, WNS +0.041 ns). Notebook: `jupyter/volte/volte_board_test.ipynb`.
Raw data: `jupyter/volte/results_board.json`, per-fault nominal results in `jupyter/volte/results_board_nominal_cases.csv`.

432 faults per condition (36 angles × 3 speeds × 2 loads × drive/brake), phase-A top switch stuck ON.
Each fault is run on the on-chip virtual motor three times: short now, stored table (best of 32 patterns), VOLTE engine.

## Replay test

| | Result |
|---|---|
| Decisions bit-exact against the C++ engine | **256 / 256** |
| Engine latency | 82 cycles = 0.82 µs |

## Full sweep

| condition | table cut | engine cut | engine vs table | worse than short (max) | engine max Vdc | near-best 5 % | latency max | model table / engine cut | max board–model diff |
|---|---|---|---|---|---|---|---|---|---|
| nominal | 12.68 % | 23.36 % | 12.53 % lower | 10 (0.23 %) | 870.0 V | 100.0 % | 82 cyc | 12.71 % / 23.37 % | 1.40 % |
| hot_magnets | 13.61 % | 22.92 % | 11.16 % lower | 22 (0.76 %) | 870.0 V | 100.0 % | 82 cyc | 13.64 % / 22.93 % | 2.07 % |
| L_minus20 | 12.34 % | 22.88 % | 12.29 % lower | 15 (0.71 %) | 870.0 V | 100.0 % | 82 cyc | 12.37 % / 22.89 % | 1.94 % |
| hot_and_L | 13.73 % | 23.39 % | 11.52 % lower | 13 (0.26 %) | 870.0 V | 100.0 % | 82 cyc | 13.75 % / 23.39 % | 1.89 % |
| unusual_currents | 11.67 % | 23.37 % | 13.52 % lower | 12 (0.28 %) | 870.0 V | 99.5 % | 82 cyc | 11.69 % / 23.38 % | 1.44 % |
| angle_error_3deg\* | 12.69 % | 23.36 % | 12.53 % lower | 10 (0.23 %) | 870.0 V | 100.0 % | 82 cyc | 12.72 % / 23.17 % | 6.24 % |
| unbalanced | 12.48 % | 22.91 % | 12.22 % lower | 18 (0.27 %) | 870.0 V | 100.0 % | 82 cyc | 12.51 % / 22.92 % | 1.78 % |
| combined\* | 13.35 % | 23.48 % | 12.14 % lower | 16 (0.18 %) | 870.0 V | 99.8 % | 82 cyc | 13.38 % / 23.36 % | 5.12 % |

\* The simulation includes a rotor-angle measurement error. The on-chip virtual motor reports the true angle, so on the
board these conditions run without it, and board and model differ by design.

## Latency

| | Value |
|---|---|
| Decisions measured on the fast path | 345,600 |
| Worst-case engine latency | 82 cycles = 0.82 µs |
| Decision period budget | 100 cycles = 1.00 µs (18 % margin) |
| Worst DC link under the engine | 870.0 V (limit 900 V) |

## One fault in detail (nominal, case 78: 30,000 rpm, full load, drive, rotor 60°)

| strategy | board peak A | model peak A | diff | max Vdc V | cut |
|---|---|---|---|---|---|
| short now | 1505.7 | 1505.7 | +0.00 % | 800.0 | 0.0 % |
| stored table | 1235.6 | 1234.9 | +0.06 % | 837.2 | 17.9 % |
| VOLTE engine | 651.1 | 651.1 | −0.00 % | 838.4 | 56.8 % |
