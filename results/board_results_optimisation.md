# VOLTE board results: optimisation build, all faults (PYNQ-Z2, 100 MHz)

Date: 2026-12-19. Bitstream: `jupyter/volte2/volte.bit` (first build); timing-fixed version `jupyter/volte2/volte_oc.bit`.
Notebook: `jupyter/volte2/volte_optimisation_test.ipynb`. Raw data in `jupyter/volte2/board_run_stride1/`:
`results_optimisation.json`, `results_sensor_margin.json`, `results_blind.json`, `results_Lsweep.json`, the executed notebook and the plot.
Ceiling test: `results/headroom_all.txt`.

Every number below was measured on the board, on the on-chip virtual motor, with **all 432 faults per condition**
(36 rotor angles × 3 speeds × 2 loads × drive/brake), unless marked otherwise. "Cut" is the mean reduction of the peak
demagnetising current against shorting the motor at once. "Worse" counts faults where the engine ends higher than shorting.

## Summary

| | Result |
|---|---|
| Replay against the C++ engine | **256/256 bit-exact** |
| Engine latency | **80 cycles = 0.80 µs** stuck ON, **89 cycles = 0.89 µs** stuck OFF (budget 100 cycles) |
| Stuck-ON cut | 22.88 – 23.39 % in all 8 conditions |
| Engine against the stored table | **11.16 – 13.52 % lower** (target 10 %) |
| Stuck-OFF cut | 37.45 – 39.47 %, never worse than shorting |
| Highest DC link under the engine | **870.0 V** in every stuck-ON and stuck-OFF run (limit 900 V); the table reaches 909.4 V |
| Best reference controller found (ceiling) | 23.59 – 24.26 %; the engine reaches 94.5 – 97.4 % of it |
| Timing | met; WNS **+0.512 ns** after the timing fix (was +0.042 ns) |

## 1. Test setup and definitions

### Motor values (assumed, not real F1 data)

| Quantity | Value | Note |
|---|---|---|
| Peak power | 350 kW | limit used to set the full-load torque at each speed |
| Speeds tested | 30,000 / 45,000 / 60,000 rpm | electrical 2.0 / 3.0 / 4.0 kHz |
| Pole pairs | 4 |  |
| Ld / Lq | 38 µH / 46 µH | salient; q-axis saturates by up to 15 % at 1,500 A |
| Magnet flux ψ | 0.024 Wb | plus a 2 % 5th harmonic |
| Phase resistance R | 5 mΩ |  |
| DC link | 800 V, 150 µF | battery contactor open after the fault (worst case) |
| Diode / switch drop | 1.2 V |  |
| Phase current limit | 750 A | for the operating point before the fault |
| Line back-EMF at 60,000 rpm | 1,045 V peak | above 800 V, so turning everything off overcharges the DC link |

All values are **assumed** for a plausible 350 kW, 60,000 rpm machine; they are not measured F1 data. The brief's first
study used 60 µH, which cannot deliver 350 kW at 800 V, so L was lowered to 38–46 µH (see `docs/PROGRESS.md`). The engine
predicts with a simpler, non-salient model: L = 38 µH, ψ = 0.024 Wb, R = 5 mΩ, C = 150 µF, unless it is given adapted values.

### Fault cases

432 faults per condition: 36 rotor angles (0°, 10°, …, 350°) × 3 speeds × 2 loads (50 %, 100 % of the torque limit) × drive or
brake. The fault happens at t = 0 from the steady operating point. Conditions change the true motor (hot magnets ψ −10 %,
L −20 %, both, a 10 mΩ extra resistance in phase C), the starting current (±250 A random) or the measured angle (±3° error).

### What "cut" means

- The harmful current is the **peak d-axis current in the magnet-weakening direction**, max(0, −i_d), not the peak phase current.
- It is measured from the fault (t = 0) until max(101 µs + 1.25 electrical periods, 300 µs): **726 µs at 30,000 rpm,
  518 µs at 45,000 rpm, 414 µs at 60,000 rpm**. This covers the engine's 100 µs, its handover to the permanent short, and the
  short's own peak afterwards.
- **Cut = mean over all faults of (peak with short now − peak with the method) / peak with short now.**
- "Worse" counts faults where the method's peak is more than 0.01 % above shorting at once.
- On the board the virtual motor runs in 0.1 µs float steps; the engine decides every 1 µs for 100 µs, then hands over to the short.

### How the stored table was built

- **Options:** a pattern is 4 segments of 5 µs (20 µs), each one of the 9 legal states of legs B and C, then the upper short:
  9⁴ = 6,561 patterns. Every pattern was simulated for every fault of a separate training set (`model/oracle`).
- **32 options** were picked greedily (`selectOptions`): start with "short now", then repeatedly add the pattern that lowers the
  training-set peaks the most.
- **Index:** speed (3 bins), load (2 bins), drive/brake (2) and measured rotor angle in **10° bins** (36): 432 cells. The training
  set uses angles offset by 5° (5°, 15°, …), so the table never sees a test angle.
- **Size:** 432 cells × 5 bits (which of the 32 options) + 32 option codes × 13 bits = **322 bytes** packed, 496 bytes byte-aligned.
- **Why any table is limited:** even picking the best of all 6,561 patterns for each test fault afterwards gives only
  12.94 % (see the best-fixed-pattern section). A table can only choose a pattern in advance; it cannot react to the flux.

### Fixed-point formats in the engine

| Signal | Type | Range | Resolution |
|---|---|---|---|
| Currents, DC-link voltage, scores J (`val_t`) | ap_fixed<25,13> | ±4,096 A or V | 2⁻¹² = 0.24 mA / mV |
| cos / sin of the angle (`coef_t`) | ap_fixed<18,2> | ±2 | 2⁻¹⁶ = 1.5 × 10⁻⁵ |
| Step gains h/L, hR/L, h/C (`gain_t`) | ap_ufixed<18,-4> | 0 to 1/16 | 2⁻²² = 2.4 × 10⁻⁷ |
| Squared current magnitude (`sq_t`) | ap_ufixed<50,26> | 0 to 6.7 × 10⁷ | exact for val_t inputs |
| State packet to the engine | 160 bits | 3 currents, cos, sin, Vdc, applied state |  |
| Decision packet | 32 bits | 5-bit state + score |  |

Why this is enough: the largest current in any test is about 1,500 A, the largest DC-link voltage 909 V and the
back-EMF amplitude the engine uses (ω·ψ) 603 V, all well inside
±4,096; the resolution (0.24 mA) is 4,000 times finer than the 1 A hysteresis. Values are truncated exactly like the C++
model, so the board engine is **bit-exact** with it (256/256 replay vectors), and the fixed-point engine matches the
double-precision engine on 99.91 % of decisions with the same 23.37 % cut (HLS C simulation).

### What `roll2` (the ceiling) is

A reference controller with three advantages the engine does not have: it **knows the true detailed motor exactly**
(saliency, saturation, diode drops), it **looks two decisions ahead** (all 9 × 9 = 81 two-period sequences), and it has
**unlimited computing time**. For every sequence it simulates the real short afterwards until the peak has passed, so its
score is exact. It uses the same 870 V limit and 1 µs decision period. It is the best reference controller found, not a proof of the best possible.

## 2. Hardware

| | First build | Timing-fixed build |
|---|---|---|
| WNS (setup) | +0.042 ns | **+0.512 ns** |
| WHS (hold) | +0.007 ns | +0.051 ns |
| Failing endpoints | 0 of 65,551 | 0 of 65,598 |
| LUTs | 28,165 / 53,200 (52.9 %) | 28,180 (53.0 %) |
| Registers | 30,229 / 106,400 (28.4 %) | 30,253 (28.4 %) |
| DSP48 | 155 / 220 (70.5 %) | 155 (70.5 %) |
| BRAM | 0.5 / 140 (0.4 %) | 0.5 (0.4 %) |

Both builds have the same address map, 64 KB each: `volte_vmotor_0` 0x4000_0000, `volte_engine_axis_0` 0x4001_0000,
`axi_gpio_0` (latency readout) 0x4120_0000, `axi_gpio_1` (clear) 0x4121_0000. AXI-Lite register slices sit in front of both HLS cores.
Vivado reports SMARTCONNECT-2 warnings for the slices; they are advisory only.

**Timing fix.** The worst path was in the virtual motor: a float compare (`fcmp`) feeding `resolve` → `dik` and fanning out
to 32–39 loads into the clock enable of a 32-bit register (10 logic levels, 69 % of the delay in routing). Post-route physical
optimisation alone changes nothing, because the path does not fail. Re-placing and re-routing with 0.5 ns of extra setup
uncertainty (ExtraTimingOpt placement, AggressiveExplore phys_opt and routing), then removing it, gives WNS +0.512 ns with no
RTL or HLS change. The new worst path is a carry chain in the engine's candidate pipeline. On the board the new bitstream is
256/256 bit-exact, has the same latency and gives engine peaks identical to the first build. Files: `vivado/timing_fix/`.

## 3. Top switch stuck ON, against the stored table

| Condition | Engine cut | Table cut | **Engine below table** | Worse (max) | Engine Vmax | Table Vmax | Table > 900 V |
|---|---|---|---|---|---|---|---|
| nominal | 23.36 % | 12.68 % | **12.53 %** | 10 (0.23 %) | 870.0 V | 893.2 V | 0 |
| hot_magnets | 22.92 % | 13.61 % | **11.16 %** | 22 (0.76 %) | 870.0 V | 892.3 V | 0 |
| L_minus20 | 22.88 % | 12.34 % | **12.29 %** | 15 (0.71 %) | 870.0 V | 891.2 V | 0 |
| hot_and_L | 23.39 % | 13.73 % | **11.52 %** | 13 (0.26 %) | 870.0 V | 890.0 V | 0 |
| unusual_currents | 23.37 % | 11.67 % | **13.52 %** | 12 (0.28 %) | 870.0 V | 909.4 V | 4 |
| angle_error_3deg | 23.15 % | 12.69 % | **12.30 %** | 12 (0.30 %) | 870.0 V | 893.2 V | 0 |
| unbalanced | 22.91 % | 12.48 % | **12.22 %** | 18 (0.27 %) | 870.0 V | 893.0 V | 0 |
| combined | 23.33 % | 13.35 % | **11.98 %** | 13 (0.33 %) | 870.0 V | 889.4 V | 0 |

The table is the 32-option stored table: 32 fixed 4 × 5 µs patterns, one looked up per fault. The engine beats it by more than 10 % in every
condition. In `unusual_currents` the table breaks the 900 V limit in 4 faults; the engine never goes above 870 V.
`angle_error_3deg` and `combined` apply each fault's real rotor-angle error to what the engine measures.

## 4. Cut against rotor angle

![Cut against rotor angle](img/board_cut_vs_angle.png)

Left: mean cut against the rotor angle at the fault, nominal motor, all 12 faults per angle. Right: mean cut per condition.
The result depends strongly on the angle. For a stuck-ON switch the weakest angles are around 0° and 350°, where the
cut is only about 5 %: shorting at once is already close to the best action there. The best angles, 170–180°, reach about
43 %. The 23 % average hides this spread. For a stuck-OFF switch the pattern is reversed: weakest around 120° (about 25 %),
strongest near 250–310° (about 45 %).

## 5. Safety margin

**Rule:** the engine leaves the short only if the best other state's score J beats the short's score J(short) by more than
max(1 A, J(short) / 2⁹). J(short) / 2⁹ = J(short) / 512 = **0.195 %** of the short's predicted peak, done in hardware as a 9-bit right
shift (`relsh = 9`). Where earlier notes say "0.2 %" they mean this same setting, rounded. Without the margin only the 1 A
hysteresis applies.

| Condition | Cut, no margin | Worse (max) | **Cut, margin** | **Worse (max)** |
|---|---|---|---|---|
| nominal | 23.36 % | 10 (0.23 %) | 23.24 % | 2 (0.07 %) |
| hot_magnets | 22.92 % | 22 (0.76 %) | 22.88 % | 4 (0.32 %) |
| L_minus20 | 22.88 % | 15 (0.71 %) | 22.71 % | 2 (0.20 %) |
| hot_and_L | 23.39 % | 13 (0.26 %) | 23.32 % | 4 (0.19 %) |
| unusual_currents | 23.37 % | 12 (0.28 %) | 23.23 % | 3 (0.11 %) |
| angle_error_3deg | 23.15 % | 12 (0.30 %) | 23.03 % | 2 (0.07 %) |
| unbalanced | 22.91 % | 18 (0.27 %) | 22.87 % | 2 (0.05 %) |
| combined | 23.33 % | 13 (0.33 %) | 23.24 % | 3 (0.18 %) |

Total worse faults fall from 115 to 22 of 3,456, and the worst case from 0.76 % to 0.32 %, for at most 0.17 points of cut.

## 6. Top switch stuck OFF (18 states, lower short)

| Condition | Cut | Worse | Vmax | Latency |
|---|---|---|---|---|
| nominal | 38.80 % | 0 | 870.0 V | 89 cycles |
| hot_magnets | 38.47 % | 0 | 870.0 V | 89 cycles |
| L_minus20 | 37.84 % | 0 | 870.0 V | 89 cycles |
| hot_and_L | 39.47 % | 0 | 870.0 V | 89 cycles |
| unusual_currents | 37.45 % | 0 | 870.0 V | 89 cycles |
| angle_error_3deg | 38.38 % | 0 | 870.0 V | 89 cycles |
| unbalanced | 38.32 % | 0 | 870.0 V | 89 cycles |
| combined | 38.80 % | 0 | 870.0 V | 89 cycles |

The engine is never worse than shorting for this fault.

## 7. Phase-B current sensor fault (+20 % gain, +40 A offset)

**Detection and reconstruction:** the engine is **not told** that the sensor is faulty. Every 1 µs the measurement path checks
that the three phase currents add up to zero (the motor has no neutral connection). If |i_a + i_b + i_c| > 20 A, i_b is rebuilt as
−(i_a + i_c) before the engine sees it. The rebuild assumes the faulty sensor is phase B; finding *which* phase is faulty is not
implemented. In this test the check sits in the virtual motor's measurement model, which stands for the drive's current-sensing
layer. The stuck switch itself is assumed to be detected by the drive; the engine is started with the fault type set.

| Condition | Reconstructed | **Reconstructed + margin** | Raw | Raw + margin |
|---|---|---|---|---|
| nominal | 23.30 %, 13 worse (0.81 %) | **23.18 %, 5 worse (0.34 %)** | 21.81 %, 41 worse (4.93 %), 871.8 V | 21.71 %, 37 worse (7.10 %), 871.8 V |
| hot_magnets | 22.88 %, 27 worse (1.84 %) | **22.85 %, 8 worse (0.55 %)** | 22.31 %, 39 worse (5.02 %), 871.5 V | 22.27 %, 36 worse (6.55 %), 871.5 V |
| L_minus20 | 22.87 %, 19 worse (0.71 %) | **22.70 %, 6 worse (0.35 %)** | 21.19 %, 54 worse (3.19 %), 872.0 V | 21.16 %, 40 worse (5.92 %), 872.0 V |
| hot_and_L | 23.35 %, 17 worse (0.49 %) | **23.29 %, 6 worse (0.29 %)** | 21.92 %, 46 worse (2.91 %), 871.9 V | 21.87 %, 38 worse (4.09 %), 871.9 V |
| unusual_currents | 23.33 %, 14 worse (0.47 %) | **23.19 %, 5 worse (0.47 %)** | 21.92 %, 41 worse (4.79 %), 872.0 V | 21.79 %, 33 worse (4.79 %), 872.0 V |
| angle_error_3deg | 23.13 %, 14 worse (0.81 %) | **23.01 %, 4 worse (0.34 %)** | 21.69 %, 43 worse (4.27 %), 871.8 V | 21.59 %, 38 worse (6.85 %), 871.8 V |
| unbalanced | 22.86 %, 22 worse (0.70 %) | **22.82 %, 5 worse (0.39 %)** | 21.57 %, 45 worse (4.83 %), 871.5 V | 21.50 %, 39 worse (7.46 %), 871.5 V |
| combined | 23.30 %, 17 worse (0.42 %) | **23.20 %, 6 worse (0.42 %)** | 21.88 %, 44 worse (6.56 %), 871.4 V | 21.83 %, 40 worse (5.39 %), 871.7 V |

| Totals over 3,456 faults | Worse | Max worse | Vmax |
|---|---|---|---|
| Reconstructed | 143 | 1.84 % | 870.0 V |
| **Reconstructed + margin** | 45 | 0.55 % | 870.0 V |
| Raw | 353 | 6.56 % | 872.0 V |
| Raw + margin | 301 | 7.46 % | 872.0 V |

With reconstruction, the margin removes two thirds of the worse faults and brings the worst case under 0.6 %: this is the
configuration to use. Without reconstruction, the faulty reading misleads the engine's own prediction, so the margin cannot
help; the worst case reaches 7.5 % and the DC link 872 V (still under 900 V). Reconstruction is required.

## 8. Sensor noise and fault-detection delay (nominal, stuck ON)

| Detection delay | Noise | Cut | Worse | Reaction | Reaction + engine |
|---|---|---|---|---|---|
| 0 µs | 0 A | 23.36 % | 10 | 1.0 µs | 1.80 µs |
| 0 µs | 2 A | 23.33 % | 8 | 1.0 µs | 1.80 µs |
| 0 µs | 5 A | 23.22 % | 20 | 1.0 µs | 1.80 µs |
| 1 µs | 0 A | 23.31 % | 10 | 2.0 µs | 2.80 µs |
| 1 µs | 2 A | 23.29 % | 11 | 2.0 µs | 2.80 µs |
| 1 µs | 5 A | 23.20 % | 16 | 2.0 µs | 2.80 µs |
| 2 µs | 0 A | 23.30 % | 11 | 3.0 µs | 3.80 µs |
| 2 µs | 2 A | 23.25 % | 16 | 3.0 µs | 3.80 µs |
| 2 µs | 5 A | 23.19 % | 27 | 3.0 µs | 3.80 µs |
| 5 µs | 0 A | 23.16 % | 10 | 6.0 µs | 6.80 µs |
| 5 µs | 2 A | 23.14 % | 10 | 6.0 µs | 6.80 µs |
| 5 µs | 5 A | 23.07 % | 16 | 6.0 µs | 6.80 µs |

Up to 5 µs of detection delay and 5 A of current noise cost at most 0.3 points of cut.

## 9. Engine not told the motor values

In four conditions the engine normally receives adapted motor values (an ARM estimate with 5 % error). Here it keeps the
nominal L = 38 µH and ψ = 0.024 Wb. The other four conditions use the nominal motor, so they are unaffected.

| Condition | Told (adapted) | **Not told** | Not told + margin |
|---|---|---|---|
| hot_magnets | 22.92 %, 22 worse (0.76 %) | **21.74 %, 30 worse (1.44 %)** | 21.81 %, 7 worse (0.76 %) |
| L_minus20 | 22.88 %, 15 worse (0.71 %) | **19.95 %, 23 worse (3.26 %)** | 19.82 %, 11 worse (2.20 %) |
| hot_and_L | 23.39 %, 13 worse (0.26 %) | **21.78 %, 13 worse (0.91 %)** | 21.63 %, 1 worse (0.07 %) |
| combined | 23.33 %, 13 worse (0.33 %) | **23.34 %, 13 worse (0.24 %)** | 23.23 %, 2 worse (0.05 %) |

- A magnet change (hot magnets) costs about 1.2 points but stays within every target.
- A 20 % inductance drop is the limit: the cut falls to 19.95 % (below the 20 % minimum) and the worst case to 3.26 % (over the 2 % limit); the margin brings it only to 2.20 %.
- `combined` does not change: inductance and magnet flux are both about 10 % low, so ψ/L, which sets the predicted short-circuit current, stays the same.
- The DC link stays at 870 V in every run.

### Inductance sweep, engine not told (nominal motor, all 432 faults per point)

| True L change | Cut | Worse (max) | With margin: worse (max) | Engine told the true L |
|---|---|---|---|---|
| 0 % | 23.36 % | 10 (0.23 %) | 2 (0.07 %) | 23.36 %, max 0.23 % |
| -5 % | 22.91 % | 9 (0.77 %) | 2 (0.06 %) | 23.38 %, max 0.26 % |
| -10 % | 21.99 % | 10 (0.80 %) | 1 (0.13 %) | 23.32 %, max 0.15 % |
| -15 % | 20.97 % | 16 (1.79 %) | 6 (0.96 %) | 23.30 %, max 0.28 % |
| -20 % | 19.95 % ❌ | 23 (3.26 %) | 11 (2.20 %) | 23.26 %, max 0.28 % |

When the engine is told the true inductance, the cut stays at 23.3 % at every point. Not told, the cut falls by about
0.85 points per 5 % of inductance error. Down to −15 % every minimum target still holds (cut ≥ 20 %, never more than 2 % worse; with the
margin the worst case is 0.96 %). At −20 % the cut drops below 20 % and the worst case exceeds 2 %.
**So the engine needs the inductance to within about 15 %.** The design provides this through AXI-Lite updates from the ARM.

## 10. Ceiling test: the best reference controller found

`model/headroom` runs reference controllers that know the true motor exactly and have no time limit. The strongest, `roll2`,
tries every two-period sequence of the 9 states, then simulates the real short until the peak has passed.

| Condition | Ceiling, 100 µs | Ceiling, 250 µs | Engine (board) | Engine / ceiling |
|---|---|---|---|---|
| nominal | 23.98 % | 24.05 % | 23.36 % | 97.4 % |
| hot_magnets | 24.26 % | 24.32 % | 22.92 % | 94.5 % |
| L_minus20 | 23.86 % | 23.92 % | 22.88 % | 95.9 % |
| hot_and_L | 24.02 % | 24.07 % | 23.39 % | 97.4 % |
| unusual_currents | 24.01 % | running | 23.37 % | 97.3 % |
| angle_error_3deg | 23.98 % | running | 23.15 % | 96.5 % |
| unbalanced | 23.59 % | running | 22.91 % | 97.1 % |
| combined | 24.14 % | running | 23.33 % | 96.7 % |

**No controller tested reaches 25 % in any condition.** The ceiling is 23.59 – 24.26 %. For nominal, a 250 µs window adds only 0.07 points
(24.05 %); the 250 µs pass for the other conditions was still running when this was written. The engine reaches 94.5 – 97.4 % of the ceiling; the largest gap is `hot_magnets` (1.3 points).
The `engine` rows inside `headroom_all.txt` use nominal motor values and no angle error, so compare the ceiling with the board column above.

## 11. Why the brief's 25 % does not carry over: the best fixed pattern

All 6,561 fixed 4 × 5 µs patterns, with the best one picked for each fault afterwards (more than any table can do), from the
stored oracle matrices `results/oracle_<condition>_test.bin`:

| Best fixed pattern per fault | nominal | unusual_currents |
|---|---|---|
| stays ≤ 870 V | 12.85 % | 12.88 % |
| stays ≤ 900 V | 12.94 % | 13.01 % |
| no voltage limit | 12.94 % | 13.04 % |

The voltage limit is not what holds fixed patterns back. A pattern decided in advance cannot follow the stator flux after
the fault, so it stops at about 13 %, and the 32-option table already gets 12.7 % of that. The brief's first study found 25 %
with fixed patterns on its own simpler motor (60 µH, assumed values that cannot deliver 350 kW, see `docs/PROGRESS.md`). On the
corrected, detailed motor the same kind of patterns gives 12.9 %, and no controller reaches 25 %. The brief's 25 % "excellent"
figure was set on that first motor, so it is not a reachable target here; the meaningful measure is the share of the ceiling.

## 12. Targets from the project brief

| Measure | Minimum | Excellent | **Achieved on the board** | |
|---|---|---|---|---|
| Average cut in harmful current | 20 % | 25 % | 22.9 – 23.4 % (ceiling 23.6 – 24.3 %) | minimum ✅ (excellent not physically reachable) |
| Harmful current against the stored table | equal | 10 % lower | **11.2 – 13.5 % lower** | excellent ✅ |
| Decision time | 20 µs | 10 µs | **0.80 µs** stuck ON, 0.89 µs stuck OFF | excellent ✅ |
| Compared with "short now" | never > 2 % worse | never worse | max 0.76 % (with margin 0.32 %); stuck OFF never worse | minimum ✅ |
| Highest DC-link voltage (800 V system) | 900 V | 900 V | 870.0 V | excellent ✅ |
| Fault types handled | 1 | 3 | 3: top stuck ON, top stuck OFF, phase-B sensor | excellent ✅ |
| Board use at 100 MHz | fits, timing met | < 80 % DSP and BRAM | 70.5 % DSP, 0.4 % BRAM, WNS +0.512 ns | excellent ✅ |

"Choices within 5 % of the best" (99.5 – 100 %) and "virtual motor error against the reference" (0.52 %) were measured
in the earlier board run (`results/board_results.md`) and were not re-measured on this build.

## 13. How to reproduce

Repository: `https://github.com/Adeeb-ali/Voltage_Optimization_and_Low_latency_Transient_Emergency_eXecution` (branch `main`).

| Tool | Version |
|---|---|
| Vivado / Vitis HLS | 2026.1 |
| Board image | PYNQ 2.5 (Glasgow), Python 3.6.5 |
| Board | PYNQ-Z2, xc7z020clg400-1, FCLK0 = 100 MHz |
| Host compiler (model) | g++ 11.4, C++17, OpenMP |
| Host OS | Ubuntu 22.04 |

```
# 1. reference model, oracle and ceiling (host)
cd model && make && make results          # oracle: about 6.5 min per condition
ONLY=roll2 ./headroom 100 nominal hot_magnets L_minus20 hot_and_L unusual_currents angle_error_3deg unbalanced combined

# 2. HLS cores (host, Vitis 2026.1 on PATH)
cd hls && ./run.sh engine_axis csim && ./run.sh engine_axis synth && ./run.sh engine_axis package
          ./run.sh vmotor csim      && ./run.sh vmotor synth      && ./run.sh vmotor package

# 3. bitstream (host)
cd vivado && vivado -mode batch -source scripts/build.tcl
#    timing fix (re-place / re-route with 0.5 ns extra margin):
#    vivado -mode batch -source timing_fix/overconstrain.tcl -tclargs build/volte.runs/impl_1

# 4. board
scp -r jupyter/volte2 xilinx@<board-ip>:~/jupyter_notebooks/
#    open volte2/volte_optimisation_test.ipynb in Jupyter (port 9090), Run All: about 45 min with STRIDE = 1

# 5. this report and the terminal summary
python3 results/make_board_results.py .  &&  python3 results/show_results.py
```

**Board notes.**
- PYNQ 2.5 runs **Python 3.6**: `math.remainder` (3.7+) is not available; the notebook uses `x − 2π·round(x/2π)` instead.
- PYNQ 2.5 does not set FCLK0 from the `.hwh`; the driver sets 100 MHz after loading the overlay.
- Loading an overlay needs root: run the notebook from Jupyter (which runs as root) or with `sudo`.
- `volte.bit` and `volte.hwh` must have the same base name and sit next to the notebook.

## 14. Notebook fixes made during this run

- `math.remainder` does not exist in the board's Python 3.6 (PYNQ 2.5): replaced by `x - 2π·round(x/2π)`, identical results.
- The noise-table loop overwrote the replay `lat` variable, so saving failed: loop variable renamed.
- A `%` inside a printed title broke `%`-formatting in the sensor-margin cell: escaped.
- Added to `jupyter/volte/` and `jupyter/volte2/`: the stored-table comparison in the stuck-ON sweep, `STRIDE = 1`,
  the sensor-margin test and the not-told test.
