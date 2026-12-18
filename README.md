# VOLTE — Voltage Optimization and Low-latency Transient Emergency eXecution

A closed-loop **safe-shutdown engine for a high-speed motor drive**, built and tested on a **PYNQ-Z2** (Zynq-7020) FPGA.
When an inverter switch fails, VOLTE re-decides the healthy switches every **1 µs** to steer the motor flux down before shorting it, so the current surge that can demagnetise the magnets is **about 23 % smaller** than shorting at once.
The motor is **simulated on the same chip, with assumed values**: no real motor, no real F1 data.

![One fault on the board: shorting at once peaks at 1,506 A, the VOLTE engine at 651 A](results/video/current.gif)

<sub>One fault at a favourable angle (57 % lower); the average over 3,456 faults is 23 % lower. Measured on the PYNQ-Z2.</sub>

The whole test system runs on one chip: a detailed **virtual motor + fault injector**, the **VOLTE engine**, and a **hardware latency monitor**, connected by direct wires. The ARM core only configures the run and reads results from Jupyter.

> **Headline board results** (PYNQ-Z2, 100 MHz, bitstream `jupyter/volte2/volte_oc.bit`, 432 faults × 8 motor conditions per test):
> - Peak demagnetising current cut by **22.9–23.4 %** compared with shorting immediately (top switch stuck ON), in every condition.
> - That is **11.2–13.5 % lower than the 32-option stored table**, beating the 10 % target that decides whether an FPGA is justified.
> - Engine decision time **80 cycles = 0.80 µs** (stuck ON) and **89 cycles = 0.89 µs** (stuck OFF), budget 1 µs. **Fault detection is not included** in these times.
> - **Three fault types** on the board: top switch stuck ON, top switch stuck OFF (37.5–39.5 % cut, never worse than shorting), and a phase-B current-sensor fault.
> - The engine is **given the motor values** (L, ψ) by the ARM. Not told about a 20 % inductance drop, its cut falls to **19.95 %** and its worst case to **3.26 % worse** than shorting, both outside the targets; it needs L to within about 15 %.
> - The best reference controller found (knows the true motor, unlimited time) reaches 23.6–24.3 %; the engine gets **94.5–97.4 %** of it. The brief's 25 % was measured on a simpler motor model and is not reached by any controller here ([why](#46-why-the-first-studys-25--does-not-apply)).
> - DC link never above **870 V** (limit 900 V). Timing met with **+0.512 ns** slack. Replay decisions **256/256 bit-exact** with the C++ model.
>
> Full results, definitions, assumed motor values and reproduction steps: [`results/board_results_optimisation.md`](results/board_results_optimisation.md).
> Terminal summary (before vs now): `python3 results/show_results.py`.

**Use this:** folder [`jupyter/volte2/`](jupyter/volte2) and bitstream **`volte_oc.bit`** (timing-fixed). `volte.bit` in the same folder is the first build of the same design and gives identical results. `jupyter/volte/` is the older build, kept for reference.

This is an independent student project. It is not affiliated with, endorsed by or made with any Formula 1 team, manufacturer or the FIA; "F1" only describes the class of motor (power and speed) that the assumed values aim at.

## Evidence: where every number comes from

Every board number in this README can be checked against a file in this repository. **Board** means measured on the PYNQ-Z2; **simulation** means the C++ model on a PC.

| Claim | Source | Evidence file |
|---|---|---|
| 256/256 decisions bit-exact with the C++ engine | board | [executed board notebook, section 1 "Replay"](jupyter/volte2/board_run_stride1/volte_optimisation_test.ipynb) · test vectors [`golden_replay.csv`](jupyter/volte2/golden_replay.csv) |
| 80 cycles (stuck ON), 89 cycles (stuck OFF) | board, hardware counter | [executed board notebook, section 1 "Replay"](jupyter/volte2/board_run_stride1/volte_optimisation_test.ipynb) · co-simulation 80–89: [`hls/reports/engine/lat.rpt`](hls/reports/engine/lat.rpt) |
| 22.9–23.4 % cut, 11.2–13.5 % below the stored table, Vmax 870 V | board, 3,456 faults | [`results_optimisation.json`](jupyter/volte2/board_run_stride1/results_optimisation.json) |
| Stuck OFF 37.5–39.5 %, sensor fault, safety margin | board | same file, plus [`results_sensor_margin.json`](jupyter/volte2/board_run_stride1/results_sensor_margin.json) |
| Engine not told the motor values, inductance sweep | board | [`results_blind.json`](jupyter/volte2/board_run_stride1/results_blind.json) · [`results_Lsweep.json`](jupyter/volte2/board_run_stride1/results_Lsweep.json) |
| 1,506 A → 651 A (one fault), 909 V vs 870 V | board waveforms, 1 µs samples | [`case78_current.csv`](results/video/case78_current.csv) · [`table_909V_voltage.csv`](results/video/table_909V_voltage.csv) · [`capture_summary.json`](results/video/capture_summary.json) |
| Cut against rotor angle | board | [`results/img/board_cut_vs_angle.png`](results/img/board_cut_vs_angle.png), drawn by the notebook |
| Best reference controller found: 23.6–24.3 % | simulation | [`results/headroom_all.txt`](results/headroom_all.txt) |
| Best fixed pattern only 12.9 % | simulation | oracle matrices, see [report §11](results/board_results_optimisation.md) |
| Timing +0.512 ns, 155 DSP, 2.17 W | Vivado, for `volte_oc.bit` | [`vivado/reports/`](vivado/reports) |
| Fixed point matches double precision (99.91 % identical decisions) | HLS C simulation | [`hls/reports/`](hls/reports) |

**How VOLTE compares with published methods** (full study with 12 sources: [`docs/comparative_study.md`](docs/comparative_study.md)):

| Approach | Handles a failed switch | Closed loop | Needs | Main weakness |
|---|---|---|---|---|
| Direct short (industry standard, gate-driver ASC) | yes | no | nothing | large current surge: the baseline VOLTE cuts by 23 % on average |
| All switches off (freewheeling) | yes | no | nothing | overcharges the DC link at high speed (up to 1,018 V here) |
| Freewheeling mixed into the short | not stated | yes | current sensing | designed for a healthy inverter; tested at ≤ 2,400 rpm |
| Two-phase short first | not stated | by rotor position | rotor position | tested on a healthy 15 kW drive |
| Steer to a safe area, then short | no (needs a working inverter) | yes | offline flux maps | needs time and full control before shorting |
| 32-option stored table | yes | no | 322-byte table | 12.7 % cut; reached 909 V |
| **VOLTE** | **yes (stuck ON, stuck OFF, sensor)** | **yes, every 1 µs** | **L and ψ within ~15 %, an FPGA** | **simulated motor only; no guaranteed bound; worst-fault cut 0–14 %** |

The published methods were tested on real motors at low speed; VOLTE on a simulated motor at 30,000–60,000 rpm, so the numbers are not directly comparable. The study says where each method is better.

**The board check, run in Jupyter on the PYNQ-Z2** (screenshot of the run):

![Jupyter on the PYNQ-Z2: 256/256 bit-exact decisions, 80 cycles = 0.80 us, short now 1506 A, VOLTE 651 A](docs/img/board_jupyter_run.png)

**Check it yourself on a PYNQ-Z2 in 2 minutes:** copy `jupyter/volte2/` to the board, open a notebook in that folder and run:

```python
from volte_driver import *
vol = Volte("volte_oc.bit")
words, expected = load_golden(); golden_engine_params(vol); vol.clear_latency()
got = vol.replay(words); lat = vol.latency()
print("bit-exact %d / %d, latency %d cycles" % (int(np.sum(got == expected)), len(expected), lat["max"]))
cases = load_cases(); cond = cases["conditions"][0]; k = cond["cases"][78]
print("short now %.0f A, VOLTE %.0f A" % (vol.run(cond, k, MODE_OPEN, 0, log=False)["pk"], vol.run(cond, k, MODE_CLOSED, log=False)["pk"]))
```

Expected output: `bit-exact 256 / 256, latency 80 cycles` and `short now 1506 A, VOLTE 651 A`. The run is deterministic, so you get the same numbers.

---

## Contents

- [Evidence: where every number comes from](#evidence-where-every-number-comes-from)
1. [The problem](#1-the-problem)
2. [The idea: steer the flux, then short](#2-the-idea-steer-the-flux-then-short)
3. [System architecture](#3-system-architecture)
4. [Results](#4-results)
5. [Targets from the project brief](#5-targets-from-the-project-brief)
6. [Repository layout](#6-repository-layout)
7. [How to reproduce](#7-how-to-reproduce)
8. [Design notes and lessons](#8-design-notes-and-lessons)
9. [Limitations](#9-limitations)

---

## 1. The problem

A Formula 1 MGU-K-class motor can deliver up to 350 kW at up to 60,000 rpm. While it spins it keeps generating voltage, even after an inverter fault. The two standard reactions both cause damage:

| Standard shutdown | What goes wrong |
|---|---|
| Turn all switches off | Above a certain speed the back-EMF charges the DC link far above the 900 V limit (up to 1018 V in this model) |
| Short the motor (active short circuit) | A current surge of up to about 1,500 A can demagnetise the magnets and stress the power stage |

The first study (see [`docs/project_brief.pdf`](docs/project_brief.pdf)) picked the best of 32 fixed 20 µs switching patterns and found a 25 % cut on its simplified motor model. But a **stored lookup table got within about 1 point of it**, so the FPGA was not justified. Beating the table by **10 %** was set as the deciding target.

**Assumed motor values** (simulated, not real F1 data): 4 pole pairs, Ld / Lq = 38 / 46 µH with q-axis saturation, magnet flux ψ = 0.024 Wb (+2 % 5th harmonic), R = 5 mΩ, 800 V DC link with 150 µF and the battery contactor open, 750 A phase limit, 30,000–60,000 rpm. Full table: [report §1](results/board_results_optimisation.md#1-test-setup-and-definitions).

## 2. The idea: steer the flux, then short

After an upper active short, the stator flux rotates on a circle, so the peak demagnetising current is roughly

```
peak(-id) ≈ (ψ_pm + |ψ_stator|) / L_d
```

So the best shutdown first steers the stator flux toward zero and *then* shorts. A fixed pattern can't do this well, because the right switch sequence depends on the exact rotor angle, currents and DC-link voltage at every moment. A closed loop can.

**Every 1 µs, the engine:**
1. **Compensates its own compute delay** by predicting the measured state to the end of the current period.
2. **Predicts each of the 9 legal leg states** of the healthy legs B and C (top / bottom / off, with phase A clamped high) for one period. It uses a phase-variable PMSM model with closed-form diode and floating-phase logic (2 Euler sub-steps).
3. **Scores** each state by the peak demagnetising current it implies if the motor were shorted afterwards: `J = max(peak −id during the period, I_ch + |ψ/L|)`.
4. **Rejects** any state that pushes the DC link above 870 V, applies the best one, and stays in the short unless leaving it gains more than 1 A (hysteresis).

For a top switch stuck **OFF** the engine scores 18 states and ends in the lower short instead.

After 100 µs the engine hands over to a permanent short. By then the flux has been steered down, so the short is gentle.

The engine runs in fixed point (`ap_fixed<25,13>` for A/V, `ap_fixed<18,2>` for cos/sin), and its motor values (L, ψ, R, C, speed) are written over AXI-Lite. That lets the ARM side adapt them online, for example for hot magnets or a lower inductance.

## 3. System architecture

```
                         ┌───────────────────────── PYNQ-Z2 (xc7z020) ──────────────────────────┐
 Jupyter on ARM ─AXI-Lite─┤                                                                       │
 (volte_driver.py)        │  volte_vmotor (HLS, float)          volte_latmon (Verilog)            │
                          │  virtual motor + fault injector ──state 160b──►┐                     │
                          │  saliency, saturation, 5th harmonic,           ├──► volte_engine_axis  │
                          │  diode drops, unbalance, DC link   ◄─decision──┘    (HLS, fixed point) │
                          │        │ m_axi                         cycle counter   9 candidates/µs │
                          │        ▼                               (GPIO readout)                  │
                          │   DDR: waveform log / replay vectors                                   │
                          └───────────────────────────────────────────────────────────────────────┘
```

| Block | Source | Role |
|---|---|---|
| `volte_vmotor` | [`hls/src/volte_vmotor.cpp`](hls/src/volte_vmotor.cpp), [`vmotor_core.hpp`](hls/src/vmotor_core.hpp) | Detailed virtual motor, a different and richer model than the engine uses, so the test is fair. 0.1 µs steps. Modes: 0 closed loop with the engine, 1 open loop (short now / stored-table pattern), 2 replay of DDR vectors |
| `volte_engine_axis` | [`hls/src/volte_engine_axis.cpp`](hls/src/volte_engine_axis.cpp), [`engine_hw.hpp`](hls/src/engine_hw.hpp), [`engine_core.hpp`](hls/src/engine_core.hpp) | The VOLTE engine: free running, AXI-Stream in/out, motor values on AXI-Lite |
| `volte_latmon` | [`vivado/rtl/volte_latmon.v`](vivado/rtl/volte_latmon.v) | Hand-written Verilog latency monitor on the fast path: counts cycles from state accepted to decision valid (last / max / count) |
| `volte_engine` | [`hls/src/volte_engine.cpp`](hls/src/volte_engine.cpp) | AXI-Lite variant of the same engine, used for C/RTL co-simulation and latency measurement |

The ARM core stays **out of the fast path**, because Linux can't guarantee a microsecond response.

**Address map:** vmotor `0x4000_0000`, engine `0x4001_0000`, latency GPIO `0x4120_0000`, clear GPIO `0x4121_0000`. The vmotor DDR master goes through `S_AXI_HP0`.

## 4. Results

All numbers in this section come from the newest board run (optimisation build, `STRIDE = 1`, all faults), saved in [`jupyter/volte2/board_run_stride1/`](jupyter/volte2/board_run_stride1). Details for every table: [`results/board_results_optimisation.md`](results/board_results_optimisation.md).

### 4.1 Test set

There are 8 motor conditions with **432 faults each** (36 rotor angles × 3 speeds {30k, 45k, 60k rpm} × 2 loads {50 %, 100 %} × drive/brake), **3,456 faults per fault type**. Every fault is run three ways on the board:
- **short now**, the standard reaction
- **the 32-option stored table**: 32 fixed 4 × 5 µs patterns, one chosen per fault from a 322-byte table indexed by speed, load, drive/brake and rotor angle (built on separate training angles)
- **VOLTE engine**

| Condition | What changes |
|---|---|
| nominal | nothing: the reference motor exactly as designed |
| hot_magnets | true magnet flux −10 % |
| L_minus20 | true inductance −20 % |
| hot_and_L | both of the above |
| unusual_currents | motor unchanged; starting current off by up to ±250 A |
| angle_error_3deg | motor unchanged; measured rotor angle off by up to ±3° |
| unbalanced | +10 mΩ in phase C (damaged winding) |
| combined | flux −10 %, L −10 %, ±150 A, ±2° |

**The engine is given the motor values.** When the true motor changes, the ARM writes "adapted" values (L, ψ) to the engine with a deliberate **+5 % estimation error**. §4.4 shows what happens when it is not told.

*Cut* = mean over all faults of the reduction in peak demagnetising current, max(0, −i_d), compared with shorting immediately, measured from the fault until the short's own peak has passed (414–726 µs). *Worse* = faults where the method's peak is above shorting at once.

### 4.2 Top switch stuck ON (on the board)

| Condition | Table cut | **Engine cut** | Engine vs table | Worse than short (max) | Engine Vmax | Table Vmax |
|---|---|---|---|---|---|---|
| nominal | 12.68 % | **23.36 %** | **12.53 % lower** | 10 (0.23 %) | 870.0 V | 893.2 V |
| hot_magnets | 13.61 % | **22.92 %** | **11.16 % lower** | 22 (0.76 %) | 870.0 V | 892.3 V |
| L_minus20 | 12.34 % | **22.88 %** | **12.29 % lower** | 15 (0.71 %) | 870.0 V | 891.2 V |
| hot_and_L | 13.73 % | **23.39 %** | **11.52 % lower** | 13 (0.26 %) | 870.0 V | 890.0 V |
| unusual_currents | 11.67 % | **23.37 %** | **13.52 % lower** | 12 (0.28 %) | 870.0 V | 909.4 V |
| angle_error_3deg | 12.69 % | **23.15 %** | **12.30 % lower** | 12 (0.30 %) | 870.0 V | 893.2 V |
| unbalanced | 12.48 % | **22.91 %** | **12.22 % lower** | 18 (0.27 %) | 870.0 V | 893.0 V |
| combined | 13.35 % | **23.33 %** | **11.98 % lower** | 13 (0.33 %) | 870.0 V | 889.4 V |

The table breaks the 900 V limit in 4 `unusual_currents` faults; the engine never goes above 870 V. With the optional safety margin (leave the short only if the gain beats J/512), the worse cases fall from 115 to 22 and the worst from 0.76 % to 0.32 %, for at most 0.17 points less cut.

The cut depends strongly on the rotor angle at the fault: about **5 % near 0° / 350°** (shorting is already close to best there) and up to **43 % at 170–180°**. The 23 % average hides this spread:

![cut against rotor angle](results/img/board_cut_vs_angle.png)

**Latency** (hardware counter on the fast path): every decision took **80 cycles = 0.80 µs** for stuck ON and **89 cycles = 0.89 µs** for stuck OFF, against a budget of 100 cycles. This is the engine's decision time only; **detecting the fault is not included**. With 0–5 µs of detection delay and up to 5 A of sensor noise the cut stays at 23.1–23.4 %.

The same limit in one fault, recorded on the board (`unusual_currents` fault 134, where the stored table goes highest):

![DC-link voltage on the board: the stored table reaches 909 V, over the 900 V limit; VOLTE stays at 870 V](results/video/voltage.gif)

<sub>In this fault VOLTE keeps the voltage under the limit, but its peak current (1,591 A) is higher than the table's (1,492 A); both are below shorting at once (1,774 A).</sub>

**Replay test:** 256 raw state packets streamed from DDR through the engine: **256/256 decisions bit-exact** with the C++ engine, on both bitstreams.

### 4.3 Other fault types

| Fault | Cut | Worse than short | Vmax |
|---|---|---|---|
| Top switch stuck OFF (18 states, lower short), 8 conditions | 37.45–39.47 % | **0** of 3,456 | 870.0 V |
| Phase-B sensor +20 % gain, +40 A offset, rebuilt from the current sum, with margin | 22.70–23.29 % | 45 of 3,456 (max 0.55 %) | 870.0 V |
| Same sensor fault, **not** rebuilt | 21.19–22.31 % | 353 of 3,456 (max 6.56 %) | 872.0 V |

For the sensor fault the engine is not told anything: a sum check (|i_a + i_b + i_c| > 20 A) rebuilds i_b, assuming the faulty sensor is known to be phase B. Without the rebuild the result is outside the "never more than 2 % worse" target.

### 4.4 Engine not told the motor values

| Condition | Told (adapted values) | **Not told** |
|---|---|---|
| hot_magnets | 22.92 %, worst 0.76 % | 21.74 %, worst 1.44 % |
| L_minus20 | 22.88 %, worst 0.71 % | **19.95 %, worst 3.26 %** ❌ |
| hot_and_L | 23.39 %, worst 0.26 % | 21.78 %, worst 0.91 % |
| combined | 23.33 %, worst 0.33 % | 23.34 %, worst 0.24 % |

Inductance sweep, not told: L −5 % → 22.91 %, −10 % → 21.99 %, −15 % → 20.97 % (worst 1.79 %), −20 % → 19.95 % (worst 3.26 %). **The engine needs the inductance to within about 15 %**; at −20 % it misses both the 20 % cut minimum and the 2 % worst-case limit. Told the true L, it stays at 23.3 % at every point.

### 4.5 Ceiling: the best reference controller found

`roll2` (in `model/headroom.cpp`) knows the true detailed motor, tries every two-period sequence of the 9 states every 1 µs, scores each exactly by simulating the short afterwards, and has no time limit. It reaches **23.59–24.26 %**; the engine reaches **94.5–97.4 %** of it. This is the best controller found, not a proof of the best possible.

<img src="results/video/bars.png" width="480" alt="Nominal motor: stored table 12.7 %, VOLTE 23.4 %, best reference controller found 24.0 %">

### 4.6 Why the first study's 25 % does not apply

The brief's 25 % came from fixed patterns on its first, **simplified motor model** (60 µH, values that cannot deliver 350 kW at 800 V). On the corrected, detailed motor (saliency, saturation, diode drops):
- the best of all 6,561 fixed patterns, chosen for each fault *afterwards* (more than any table can do), gives only **12.9 %**;
- the best reference controller found gives 23.6–24.3 %; **no controller reaches 25 %**.

So 25 % is not a reachable target on this motor. The meaningful measures are the gap to the table (11.2–13.5 %) and the share of the ceiling (94.5–97.4 %).

### 4.7 One fault in detail (earlier board run)

Nominal motor, 30,000 rpm, full load, drive, rotor at 60° ([`results/board_results.md`](results/board_results.md)). This is from the earlier build; the newest run did not save single-fault peaks, but its nominal mean cut is the same 23.36 %:

| Strategy | Board peak (A) | Model peak (A) | Max Vdc (V) | Cut |
|---|---|---|---|---|
| short now | 1505.7 | 1505.7 | 800.0 | 0 % |
| stored table | 1235.6 | 1234.9 | 837.2 | 17.9 % |
| **VOLTE engine** | **651.1** | **651.1** | 838.4 | **56.8 %** |

The engine charges the DC link a little (to 838 V, well under 870 V) to steer the flux down. Then it settles into the short at about 70 µs, and the current stays flat at about 650 A instead of swinging to 1,500 A. This fault is at a favourable angle; the average over all angles is 23 %.

### 4.8 FPGA implementation — [`vivado/reports/`](vivado/reports) (for `volte_oc.bit`)

| | Value |
|---|---|
| Device | xc7z020clg400-1 (PYNQ-Z2) |
| Clock | 100 MHz (FCLK0) |
| Timing | **met**: WNS +0.512 ns, WHS +0.051 ns, 0 failing endpoints of 65,598 |
| LUTs | 28,180 / 53,200 (53.0 %) |
| Registers | 30,253 / 106,400 (28.4 %) |
| DSP48 | 155 / 220 (70.5 %): engine 90, virtual motor 65 |
| BRAM | 0.5 / 140 (0.4 %) |
| On-chip power | 2.17 W (Vivado estimate) |

The engine alone uses 9,772 LUTs and 90 DSPs. The timing fix re-placed and re-routed the same netlist with 0.5 ns of extra setup margin (WNS +0.042 → +0.512 ns, no RTL or HLS change); script in [`vivado/timing_fix/`](vivado/timing_fix).

## 5. Targets from the project brief

| Measure | Minimum | Excellent | **Achieved (board)** | |
|---|---|---|---|---|
| Average cut in harmful current | 20 % | 25 % | 22.9–23.4 % (best controller found: 23.6–24.3 %) | minimum ✅; excellent not reached by any controller on this motor |
| Choices within 5 % of the best | 90 % | 95 % | 99.5–100 % (earlier build, not re-measured) | excellent ✅ |
| Harmful current compared with the 32-option stored table | equal | 10 % lower | **11.2–13.5 % lower** | excellent ✅ |
| Decision time | 20 µs | 10 µs | **0.80 µs** stuck ON, 0.89 µs stuck OFF (fault detection not included) | excellent ✅ |
| Compared with "short now" | never > 2 % worse | never worse | at most 0.76 % worse (0.32 % with margin); stuck OFF never worse | minimum ✅ |
| Highest DC-link voltage (800 V system) | 900 V | 900 V | 870 V | excellent ✅ |
| Fault types handled | 1 | 3 | 3: top stuck ON, top stuck OFF, phase-B sensor | excellent ✅ |
| Virtual motor error against the reference | 5 % | 2 % | 0.52 % (float port against double reference, simulation) | excellent ✅ |
| Board use at 100 MHz | fits, timing met | < 80 % DSP and BRAM | 70.5 % DSP, 0.4 % BRAM, WNS +0.512 ns | excellent ✅ |

These targets hold **when the engine is given the motor values** (with 5 % error). Not told about a 20 % inductance drop, the cut (19.95 %) and the worst case (3.26 %) both miss their minimums (§4.4).

Verification stages from the brief:

| Stage | Pass when | Result |
|---|---|---|
| 1. Reference model | halving the step changes the peak by < 1 % | < 0.01 % ✅ |
| 2. Table comparison | engine ≥ 10 % lower than the table in one realistic condition | 11.2–13.5 % lower in all 8 ✅ |
| 3. HLS C simulation | 95 % of choices within 5 % of best | fixed point matches double: 99.91 % identical decisions, cut 23.37 % against 23.37 % ✅ |
| 4. Co-simulation | same choices, ≤ 1,000 clocks | 80–89 clocks ✅ |
| 5. Vivado | timing met at 100 MHz, < 80 % DSP/BRAM | ✅ |
| 6. Board | slowest case ≤ 10 µs, measured with a hardware counter | 0.80 / 0.89 µs ✅ |
| 7. Hard conditions | heat, wrong motor values, noise | heat, wrong values, unbalance, angle error, 0–5 A noise, 0–5 µs detection delay ✅ |

## 6. Repository layout

```
.
├── model/                  C++17 reference model and studies (no Xilinx tools needed)
│   ├── motor.hpp             detailed PMSM + inverter with stuck switch, diode/floating-phase logic
│   ├── cases.hpp             432-fault test set and the 8 conditions
│   ├── check_model.cpp       stage 1: time-step convergence
│   ├── check_vm.cpp          float virtual-motor port vs the double reference
│   ├── oracle.cpp            exhaustive search over all 6,561 open-loop options
│   ├── study.cpp/.hpp        stored-table selection and comparison
│   ├── headroom.cpp          ceiling test (roll2 reference controller)
│   ├── mpc.hpp, mpc_eval.cpp closed-loop engine study
│   ├── export_cases.cpp      final evaluation, writes the board test set and simulation_results.md
│   └── Makefile
├── hls/                    Vitis HLS (2026.1): engine and virtual motor sources, testbenches, run.sh, packaged IP, reports
├── vivado/                 Vivado (2026.1)
│   ├── scripts/build.tcl     project → block design → bitstream → reports
│   ├── scripts/volte_bd.tcl  block design (PS7, IPs, SmartConnect, register slices, address map)
│   ├── rtl/volte_latmon.v    latency monitor
│   ├── timing_fix/           re-place / re-route script and its reports
│   └── reports/              timing, utilization, power of volte_oc.bit
├── jupyter/volte2/         ← copy this folder to the board (current build)
│   ├── volte_oc.bit / .hwh   overlay to use (timing-fixed)
│   ├── volte.bit / .hwh      first build of the same design, identical results
│   ├── volte_driver.py       PYNQ driver (register maps, fixed-point formats, run/replay/latency)
│   ├── volte_optimisation_test.ipynb  the full board test
│   ├── volte_cases.json      test set with simulation reference results
│   ├── golden_replay.csv     256 state packets + expected decisions
│   └── board_run_stride1/    results of the full run (JSON, executed notebook, plot)
├── jupyter/volte/          older build (one fault type), kept for reference
├── results/                board_results_optimisation.md (current), board_results.md (older build),
│                           simulation_results.md, headroom_all.txt, make_board_results.py, show_results.py
└── docs/                   project brief, development log, figures
```

## 7. How to reproduce

**Requirements:**
- `g++` with OpenMP (tested with 11.4), for the model
- AMD Vitis / Vivado 2026.1, for HLS and the bitstream
- a PYNQ-Z2 with PYNQ 2.5 (Python 3.6.5)

Keep the repository in a path **without spaces**, because Vitis rejects them.

### Model and simulation results
```bash
cd model
make            # build all programs
make check      # stage 1 + virtual-motor port check
make results    # exhaustive oracle (about 6.5 min per condition), then the final evaluation
ONLY=roll2 ./headroom 100 nominal hot_magnets L_minus20 hot_and_L unusual_currents angle_error_3deg unbalanced combined
```

### HLS
```bash
cd hls
export XILINX_VITIS=/path/to/Vitis/2026.1   # or source its settings64.sh
./run.sh engine csim            # fixed-point engine against the double engine (full test set)
./run.sh engine cosim           # RTL co-simulation, latency in reports/engine
./run.sh vmotor csim            # virtual motor: open loop, closed loop, replay
./run.sh engine_axis synth && ./run.sh engine_axis package
./run.sh vmotor synth && ./run.sh vmotor package
```

### Bitstream
```bash
cd vivado
vivado -mode batch -source scripts/build.tcl     # about 20 min; writes output/volte.bit, .hwh and reports
vivado -mode batch -source timing_fix/overconstrain.tcl -tclargs build/volte.runs/impl_1   # timing fix → *_oc.bit
```
Place-and-route results can differ slightly between runs and machines; the engine's decisions do not (the replay test checks this).

### Board
Copy `jupyter/volte2/` to `~/jupyter_notebooks/` on the PYNQ-Z2. Open `volte_optimisation_test.ipynb` in Jupyter and run all cells: about 45 min with `STRIDE = 1` (all faults), about 12 min with `STRIDE = 4`.

```python
from volte_driver import *
vol = Volte("volte_oc.bit")                     # loads the overlay, sets FCLK0 = 100 MHz
cases = load_cases(); cond = cases["conditions"][0]; k = cond["cases"][0]
r = vol.run(cond, k, MODE_CLOSED)               # VOLTE engine on the virtual motor
print(r["pk"], r["vmax"], vol.latency())        # peak demag current, max Vdc, engine latency
```

The board run is deterministic: the test cases are fixed in `volte_cases.json` and the sensor noise comes from a seeded hardware LFSR, so rerunning the notebook gives the same numbers. Both bitstreams gave identical engine peaks.

Board notes: PYNQ 2.5 runs Python 3.6 (`math.remainder` is not available; the notebook uses `x − 2π·round(x/2π)`); PYNQ 2.5 does not set FCLK0 from the `.hwh`, so the driver sets 100 MHz; loading an overlay needs root (Jupyter runs as root).

Regenerate the report and the terminal summary: `python3 results/make_board_results.py . && python3 results/show_results.py`.

## 8. Design notes and lessons

- **Closed loop beats a table because the table can't react.** Re-deciding every 1 µs from the measured state lets the engine follow the flux, which the table can't do. The table's 32 options are fixed patterns, and even all 6,561 open-loop options reach only about 13 %.
- **Shared angle chain.** The rotor angle and back-EMF don't depend on the switch state. The engine computes them once per decision instead of once per candidate, and the result is bit-identical.
- **No wide dividers.** The engine takes leg codes from 16-entry lookup tables instead of `st/3`, `st%3`. An earlier virtual-motor build decoded the option code with a 32-bit signed divide and failed timing at −1.39 ns. The current version uses a narrow 13-bit divide and passes.
- **Stream ordering in HLS.** In replay mode the write to the engine and the read of its decision have no data dependence. HLS was free to schedule the read first, which deadlocked on the board, while C-sim and a pre-loaded co-sim both passed. The exchange is now in a `PROTOCOL fixed` region with an explicit wait, and it is checked by RTL co-simulation.
- **PYNQ 2.5 clocks.** The overlay does not program FCLK0 from the `.hwh` on this PYNQ version, so the board stayed at 62.5 MHz. The driver now sets 100 MHz explicitly.
- **Fair test.** The virtual motor uses a richer model than the engine (saliency Ld 38 / Lq 46 µH, q-axis saturation, 2 % 5th-harmonic flux, 1.2 V diode drops, unbalanced winding). The stored table is chosen on training angles that are never used for testing.

## 9. Limitations

- The motor is **simulated** on the FPGA with **assumed** values (ψ = 0.024 Wb, Ld / Lq = 38 / 46 µH, 4 pole pairs, 800 V, 150 µF with the battery contactor open), within public F1 speed and power limits. They are not real MGU-K data, and no real motor was tested.
- The engine relies on **being given the motor values**. It needs the inductance to within about 15 %; at −20 % unknown to it, it misses the cut and worst-case targets.
- Fault **detection** is not part of the measured latency, and is not implemented: the engine is started with the fault type set. The sensor-fault rebuild assumes the faulty sensor is known to be phase B.
- The ceiling (`roll2`) is the best reference controller found, not a proven optimum.
- The cut varies strongly with rotor angle at the fault (about 5 % to 43 %); the 23 % is an average.
- This is a research and test-bench prototype. It must **not** be connected to a real high-voltage motor without qualified supervision and independent hardware protection.

## License

MIT, see [`LICENSE`](LICENSE).

## Author

Adeeb Ali
