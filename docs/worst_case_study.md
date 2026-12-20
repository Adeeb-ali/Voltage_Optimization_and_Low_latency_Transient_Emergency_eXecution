# Worst cases: what can be improved, and the robust engine

All numbers in this file are from the C++ model (`model/worstcase.cpp`, `model/probe_worst.cpp`)
and the HLS flow (C-simulation, synthesis, RTL co-simulation) of the fixed-point engine. 432 test faults per condition, phase-A top
switch stuck ON, cut = mean of (short peak − method peak) / short peak, peak = max(−i_d).
Sections 1–7 are **simulation** results; §8 has the Vivado and board results of the robust build.

## 1. The question

The engine's average cut is about 23 %, but on the single worst fault of a condition (30,000 rpm,
rotor at 50–60° or 300–320°) it cut 0–14 %. Is that a weakness of the engine, or a limit of
physics?

## 2. Finding: the worst-peak faults cannot be cut by any controller

`probe_worst` takes one fault and searches far beyond what the engine can do: all 6,561 patterns
of four 5 µs segments, and long sequences (20 × 5 µs, 40 × 2 µs, 60 × 5 µs of any of the 9 leg
states) found by coordinate descent with 32 random restarts, each followed by the short, all on
the true (detailed) motor.

| Fault (nominal motor, 30,000 rpm) | Short peak | Best 4 × 5 µs pattern | Best long sequence found |
|---|---|---|---|
| load 1.0, braking, 60° (highest peak of the condition) | 1531.7 A | 1531.7 A (0 %) | 1531.7 A (0 %) |
| load 1.0, driving, 300° | 1505.7 A | 1505.7 A (0 %) | 1505.7 A (0 %) |
| load 0.5, braking, 50° | 1361.1 A | 1361.1 A (0 %) | 1361.1 A (0 %) |
| load 0.5, driving, 320° | 1353.9 A | 1353.9 A (0 %) | 1353.9 A (0 %) |

The reference controller `roll2` (true motor, exact cost, no time limit) also gets 0 % on the
dead-zone faults. The same dq state at the instant of the fault occurs at six rotor angles 60°
apart, with the same short peak (1531.7 A at full-load braking). Whether it can be cut depends on
where the stuck phase sits relative to the stator flux: at 300° (braking) the search finds a
25 µs sequence that cuts it by 23 %, at 60° every sequence tried only raises it. **On the dead-zone faults 0 % is the optimum**, and the engine
already takes it (it shorts at once). No published method can do better there, because none can
do better than the optimum.

So the highest peak of a condition, at its dead-zone angles, is a physical limit of the stuck-ON
fault, not of VOLTE.

## 3. What is a real weakness

Two things were improvable:

1. **Faults where the engine makes things worse than the short.** With the nominal motor values,
   the engine was worse than the short in 7–25 faults per condition, by up to 3.26 % (L_minus20);
   with its optional margin (J/512), 2–10 faults, up to 2.31 %.
2. **Motor values that are wrong.** When the engine is not told that the inductance fell 20 %, its
   cut fell to 19.95 % (19.84 % with the margin), below the 20 % minimum of the brief. Told the
   true values, it stays near 23.3 % (`ENGL=0.8` in `worstcase`).

## 4. Tried and rejected: estimating L and ψ online

The engine model is linear in g = 1/L and Ich = ψ/L, so a 2-parameter least-squares fit on the
measured 1 µs current steps (5 accumulators, one divide) can estimate both. Averaged over all
faults, the ψ/L estimate tracks the truth well (relative to nominal: ×1.243 for L −20 %, true
×1.25; ×0.904 for hot magnets, true ×0.90). **Per fault** it does not: even with perfect sensors
the spread is about ±100 A on 630 A, because the motor is salient (L_d 38 µH, L_q 46 µH) and has a
5th flux harmonic, which the 2-parameter model does not have. Used inside the engine it lowered
the nominal cut from 23.3 % to about 19 %. Kept in `worstcase.cpp` (`ADAPT=1`) as evidence.

## 5. The robust engine

Instead of estimating the motor, the engine scores every candidate under three motor models:

- model 0: the nominal values;
- model 1: inductance low (L × 0.8);
- model 2: magnet flux low (ψ × 0.9).

For each model m it computes the regret J_m(state) − J_m(short). It leaves the short only for a
state whose regret is below −margin under **all three** models, and whose DC link stays below the
limit under all three; among those it takes the lowest nominal J. Margin = max(1 A, J/1024).

Results, engine **not told** the motor values (simulation, 432 faults per condition, with the
measurement errors of each condition: angle error, current deviation; `model/literature`):

| Condition | Old engine: cut | Old: faults worse than short | **Robust: cut** | **Robust: worse** |
|---|---|---|---|---|
| nominal | 23.37 % | 7 | 22.62 % | **0** |
| hot_magnets | 21.77 % | 25 | 22.72 % | **0** |
| L_minus20 | **19.95 %** | 23 (up to 3.26 %) | **21.36 %** | **0** |
| hot_and_L | 21.77 % | 12 | 22.44 % | **0** |
| unusual_currents | 23.38 % | 15 | 22.77 % | **0** |
| angle_error_3deg | 23.17 % | 10 | 22.40 % | **0** |
| unbalanced | 22.92 % | 15 | 22.36 % | **0** |
| combined | 23.36 % | 9 | 22.75 % | **0** |
| **range** | **19.95–23.38 %** | **7–25 per condition** | **21.36–22.77 %** | **0 in all 3,456** |

"Old engine" is the engine as on the board (margin off, as in README §4.4). With the old engine's
optional margin (J/512) it still had 2–10 worse faults per condition, up to 2.31 % (L_minus20).

The robust engine gives up 0.5–0.8 points where the nominal values are right, and gains up to
1.4 points where they are wrong. It meets the brief's 20 % minimum and its "never worse than the
short" excellent target in every condition, **without being told** the motor values.

Inductance and flux sweep (true motor changed, engine not told; `worstcase`, ideal sensors; old
engine with margin J/512, robust with J/1024):

| True motor | Old engine | Robust engine |
|---|---|---|
| L × 0.75 | 18.68 %, 18 worse (2.85 %) | 20.53 %, 5 worse (0.70 %) |
| L × 0.80 | 19.84 %, 10 worse (2.31 %) | 21.34 %, 0 worse |
| L × 0.85 | 20.84 %, 6 worse (0.96 %) | 21.84 %, 0 worse |
| L × 0.90 | 21.80 %, 2 worse (0.13 %) | 22.26 %, 0 worse |
| L × 0.95 | 22.72 %, 3 worse (0.11 %) | 22.44 %, 0 worse |
| L × 1.05 | 22.66 %, 6 worse (0.28 %) | 22.75 %, 0 worse |
| L × 1.10 | 21.86 %, 8 worse (0.55 %) | 22.58 %, 0 worse |
| L × 1.20 | 20.06 %, 23 worse (1.68 %) | 21.10 %, 6 worse (0.37 %) |
| ψ × 0.85 | 20.71 %, 17 worse (1.29 %) | 21.83 %, 2 worse (0.38 %) |
| ψ × 0.95 | 22.73 %, 6 worse (0.24 %) | 22.85 %, 0 worse |
| ψ × 1.05 | 22.70 %, 2 worse (0.11 %) | 22.38 %, 0 worse |
| ψ × 1.10 | 21.89 %, 4 worse (0.19 %) | 22.17 %, 0 worse |

Never worse than the short from L × 0.8 to L × 1.1 and from ψ × 0.95 to ψ × 1.1; outside that,
at most 0.70 % worse (the brief allows 2 %), where the old engine reached 2.85 %.

## 6. Hardware form

Three full models would need 27 candidate evaluations per microsecond. The IP does it in the
original pipeline with four observations:

1. **Only clamped leg states.** With the robust check on, the candidates are the four states whose
   three legs are all clamped (0, 1, 3, 4). The OFF-leg states add nothing to the stuck-ON cut: the
   plain engine restricted to clamped states gets 23.36 % against 23.25 % (nominal, ideal sensors), and the robust
   engine gets the same cuts and 0 worse faults with or without them.
2. **Linear models.** With all legs clamped, model 1 (L low) changes every current step by the
   factor aL = kL1/kL, and model 2 (ψ low) adds a back-emf term. Over the compute-delay period and
   the candidate period this collapses to
   `y1 = (1 − aL)·x0 + aL·y` and `y2 = y + C`, `C = kd2·Σ sin(θ_j − k·120°)`, where x0 is the
   measured state and y the nominal prediction. Every model constant depends only on x0 and the
   angle chain, so it is ready before the compute-delay step ends.
3. **Terminal term only.** The end-of-period −i_d never exceeds Ich + |i + Ich·e^{jθ}|, so each
   model's J is max(start, Ich_m + |i_αβ(y_m) + Ich_m·e^{jθ}|): one multiply level and a square
   root, in the same pipeline slot as the nominal candidate. The models use an 18-bit square root
   (0.03 A steps; the accept margin is at least 1 A).
4. **Short selection.** The plain engine keeps its original in-pipeline choice; the robust choice
   is a two-level tree over the four states.

The stuck-OFF fault keeps one model (it was already never worse). `nmod = 1` gives the original
engine's decisions bit for bit.

Fixed-point check (HLS C-simulation, `hls/tb/tb_engine.cpp`, engine with nominal values, nmod 3,
margin J/1024):

| Run | Double reference | Fixed point (IP) | Decisions equal | Worse than short | Max Vdc |
|---|---|---|---|---|---|
| nominal | 22.62 % | 22.63 % | 99.67 % of 43,632 | 0 | 870.0 V |
| unusual_currents | 22.77 % | 22.77 % | 99.65 % of 43,632 | 0 | 869.9 V |
| L_minus20 (not told) | 21.36 % | 21.36 % | 99.56 % of 43,632 | 0 | 869.9 V |

Random states, both faults, nmod 1 and 3: 200 / 200 decisions equal, max J difference 0.083 A.

HLS synthesis of the on-chip IP (`volte_engine_axis`, xc7z020, 100 MHz target):

| | Original engine | Robust engine |
|---|---|---|
| Latency, robust mode (4 candidates) | – | **78 cycles (0.78 µs)** |
| Latency, plain stuck ON (9 candidates) | 81 cycles | about 83 cycles (between the two reported ends) |
| Latency, stuck OFF (18 candidates) | 90 cycles | 92 cycles (0.92 µs) |
| DSP (HLS estimate) | 92 | 110 |
| Estimated Fmax | – | 114 MHz |

Design path, for the record: the first version (exact models for the OFF-leg states, 19 pipeline
slots) needed 104–114 cycles and 150 DSPs and did not fit; restricting to clamped states, the
linear collapse, dropping the end term and the short square root brought it to the numbers above.
LUT multipliers for the one-off constants were tried and dropped (11 ns for 25 × 18 bits).

RTL co-simulation (`hls/run.sh engine cosim`, Verilog, 200 random states, both faults, nmod 1
and 3): **Pass**, 200 / 200 decisions equal to the double reference, latency 77–90 cycles
(average 84). Report: `hls/reports/engine/volte_engine_cosim.rpt`.

Vivado (whole design with the virtual motor, after place and route and the timing fix): 172 / 220
DSP, 30,990 LUT, WNS +0.183 ns, WHS +0.028 ns at 100 MHz ([`vivado/reports_robust/`](../vivado/reports_robust)).
On the board the decision takes 77–82 cycles (0.77–0.82 µs, hardware counter).

## 7. Against the published methods (same 432 faults, adapted to the stuck switch)

| Condition | Method | Cut | Faults worse than short |
|---|---|---|---|
| nominal | short now (direct ASC, gate-driver default) | 0 % | 0 |
| nominal | all switches off 20 µs (freewheel) | 1.44 % | 167 |
| nominal | freewheel then short, by speed (2025) | 2.78 % | 75 |
| nominal | stepwise two-phase short (2022) | 4.47 % | 20 |
| nominal | stored table, 32 options | 12.74 % | 8 |
| nominal | **VOLTE robust** | **22.62 %** | **0** |
| L_minus20 | freewheel then short, by speed (2025) | 1.68 % | 99 |
| L_minus20 | stepwise two-phase short (2022) | 3.77 % | 35 |
| L_minus20 | stored table, 32 options | 12.39 % | 22 |
| L_minus20 | **VOLTE robust, not told** | **21.36 %** | **0** |
| hot_magnets | stepwise two-phase short (2022) | 5.05 % | 20 |
| hot_magnets | stored table, 32 options | 13.67 % | 12 |
| hot_magnets | **VOLTE robust, not told** | **22.72 %** | **0** |

Every other method that leaves the short (the published reactions and the project's stored
table) makes some faults worse; the robust engine makes none worse in any of the
8 × 432 = 3,456 faults, and its average cut is 4.5–5.7 times that of the best published reaction
adapted to this fault (the stepwise two-phase short).

## 8. Board results (robust bitstream `volte_robust.bit`, engine not told the motor values)

First motor, all 8 conditions × 432 faults: robust engine **21.34–22.75 %**, **1 fault worse** than the
short (L_minus20, 0.16 %), DC link ≤ 870.0 V. The same bitstream with the robust check off (margin
J/512): 19.82–23.24 %, 30 faults worse (max 2.20 %). Board and simulation agree within 0.02 points.
Formula EV motor (published values, `model/motor_fev.cpp`): see the README §4.2; per-fault CSV files in
[`jupyter/volte2/board_run_robust/`](../jupyter/volte2/board_run_robust).

## 8a. Build and test on the board

The robust engine is the same IP (`hls/ip/volte_engine_axis.zip`, `volte_engine_axis:1.0`) with five
more AXI-Lite registers after the old ones (old offsets unchanged):

| Register | Offset | Type | Value (driver `set_engine(..., nmod=3)`) |
|---|---|---|---|
| nmod | 0x68 | 2 bits | 1 = plain engine, 3 = robust |
| Ich1 | 0x70 | ap_fixed<25,13> | ψ / (0.8 L) |
| aL | 0x78 | ap_fixed<18,2> | 1 / 0.8 |
| Ich2 | 0x80 | ap_fixed<25,13> | 0.9 ψ / L |
| kd2 | 0x88 | ap_fixed<25,13> | (h/L) · ω · ψ · (0.9 − 1) |

1. Vivado: `cd vivado && vivado -mode batch -source scripts/build.tcl` (fresh project from
   `hls/ip/*.zip`), or in the existing project: refresh the IP catalog, upgrade `volte_engine_0`
   (Report IP Status → Upgrade Selected), re-generate the bitstream. Apply the same timing script
   as before if WNS is small (`vivado/timing_fix/overconstrain.tcl`).
2. Copy the bitstream and hardware handoff to the board as `jupyter/volte2/volte_robust.bit` and
   `volte_robust.hwh` (same base name).
3. Jupyter, in `volte2`: `%run robust_board_test.py` (all 8 conditions, about the time of the
   earlier full runs ×3) or `%run robust_board_test.py nominal L_minus20` for a quick check.
   It prints cut, faults worse than the short, max DC link and latency for the old and the robust
   engine, both not told the motor values, and writes `robust_board_results.json`.

With the old bitstream, `nmod=3` raises an error instead of running the plain engine silently.

## 9. Reproduce

```
cd model && make worstcase probe_worst literature
RELSH=9 TMAX=100 ./worstcase                                   # old engine
HWROBUST=3 RELSH=10 TMAX=100 ./worstcase                       # robust engine (shared reference)
LSCALE=0.8 HWROBUST=3 RELSH=10 TMAX=100 ./worstcase nominal    # sweep point
ROLL=1 TMAX=100,300 ./worstcase nominal L_minus20              # roll2 on the worst 10 %
CASE=114 ./probe_worst nominal                                 # exhaustive search on one fault
cd ../hls && ./run.sh engine csim                              # fixed point vs double
```
