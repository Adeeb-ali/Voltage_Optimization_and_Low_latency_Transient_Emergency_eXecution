# Optimisation branch: results

All numbers are from the C++ study (detailed reference motor, 432 faults per condition:
36 rotor angles x 3 speeds x 2 loads x drive/brake) unless marked as HLS.
"Cut" is the mean reduction of the peak demagnetising current against shorting at once.
Raw outputs are in the `*.txt` files next to this one.

## 1. How much better could it get? (`headroom_nominal.txt`)

Reference controllers that know the true motor, nominal motor, 100 us window:

| Controller | Cut | Worse than short |
|---|---|---|
| Stored table, 32 options | 12.71 % | 8 |
| Best open-loop option per fault (6561) | 12.94 % | 0 |
| **VOLTE engine** | **23.38 %** | 7 |
| Look-ahead 3 / 4 periods | 23.49 / 23.50 % | 3 / 2 |
| Exact rollout, 2 periods | 23.98 % | 2 |

The engine reaches about 97.5 % of the best controller found. A 250 us window or a deeper
look-ahead adds under 0.7 points, so it is not worth the hardware.

## 2. Published fault reactions (`literature_rivals.txt`, nominal motor)

| Method | Cut | Worse than short |
|---|---|---|
| All switches off, 20 us | 1.44 % | 167 |
| Speed threshold (2025) | 2.78 % | 75 |
| Stepwise two-phase short (2022) | 4.47 % | 20 |
| Stored table, 32 options | 12.74 % | 8 |
| **VOLTE engine** | **23.37 %** | 7 |

## 3. Closed-loop table rival (`closed_table_vguard860.txt`)

A table that is fed back every period (DAgger-trained, 30 KB to 3.9 MB). It needs a voltage guard:
without one it reaches 963 V. With the guard at 860 V, the best size (30 KB) gets 19.1 to 21.4 %.
The engine is 1.2 to 4.4 % better and has fewer faults that end worse than short. Larger tables
do worse, because most of their cells are seen too rarely in training.

## 4. Safety rule: "leave the short only for a clear gain" (`safety_rules.txt`)

Totals over all 8 conditions:

| Rule | Worse than short | Max worse | Cut lost |
|---|---|---|---|
| none | 102 | 0.76 % | 0 |
| **margin 0.2 % of J(short)** | **23** | 0.32 % | **at most 0.19 pt** |
| margin 0.5 % | 4 | 0.10 % | 1.1 pt |
| margin 1 % | 0 | 0 | 6.9 pt |

Hardware uses a shift: `relsh = 9` gives J/512 = 0.195 %.

## 5. Two more fault types (`fault_types.txt`)

Each fault type has its own fair 32-option table (stuck OFF: chosen from 18^4 = 104,976 options).

| Fault | Engine cut | Better than table | Worse than short | Max Vdc engine / table |
|---|---|---|---|---|
| Phase-A top stuck ON | 22.9 to 23.4 % | 11.1 to 13.5 % | 7 to 20 | 870 V / up to 910 V |
| **Phase-A top stuck OFF** | **37.5 to 39.5 %** | **24.6 to 26.7 %** | **0** | 870.1 V / up to 906 V |
| Phase-B sensor +20 % / +40 A, reconstructed | 22.9 to 23.4 % | 11.1 to 13.5 % | 10 to 25 | 870 V |
| Same sensor fault, raw | 21.2 to 22.3 % | 9.8 to 12.0 % | 39 to 55 | 872 V |

With the top switch stuck OFF, the 9 states with A on its bottom switch alone give only 23 %. The 9 states
with A off are chosen in about 20 % of decisions, so the engine evaluates all 18.

## 6. Hardware (HLS, xc7z020, 100 MHz)

| | Board version (main) | Optimisation |
|---|---|---|
| Engine latency, stuck ON | 82 cycles | **81 cycles (0.81 us)** |
| Engine latency, stuck OFF | - | **90 cycles (0.90 us)** |
| Engine LUT estimate | 46 % | 46 % |
| Co-simulation | pass | pass, 80 to 89 cycles |
| Replay vectors bit-exact | 256/256 | 256/256 |
| On-chip closed loop, stuck ON / OFF | 23.29 % / - | 23.29 % / 39.16 % (model 23.30 / 39.19 %) |

What kept the latency inside 1 us with twice the candidates:
- an exact digit-by-digit square root (12 pipeline stages instead of 21),
- floating-leg cases worked out side by side instead of one after another,
- the best candidate picked inside the candidate pipeline,
- the safety margin done as a shift.

The pipeline changes give the same decisions as before: 0 differences on 200,000 random states per fault type.
The square root now rounds down exactly. The library one rounded, so a magnitude can differ by 1 LSB (0.00024 A).
The fixed-point engine still matches the double-precision engine: 23.37 % in both, 99.91 % identical decisions.

The block design adds AXI-Lite register slices in front of both cores. The old worst timing path was
the control bus into the engine's registers.
