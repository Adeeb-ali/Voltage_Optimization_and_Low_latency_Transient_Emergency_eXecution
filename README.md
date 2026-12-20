# VOLTE — Voltage Optimization and Low-latency Transient Emergency eXecution

A closed-loop **safe-shutdown engine for a high-speed motor drive with a failed inverter switch**, built and tested on a **PYNQ-Z2** (Zynq-7020) FPGA. Every 1 µs it chooses the switch state of the healthy legs that steers the motor flux down before shorting the motor, so the current surge that can demagnetise the magnets is smaller than shorting at once.

The motors are **simulated on the same chip**: no real motor was tested, and no real F1 data was used.

![One fault on the board: shorting at once against the VOLTE robust engine](docs/img/fault_current.png)

<sub>Board, first motor, one fault at a favourable angle: peak 1,506 A → 677 A (55 % lower). The mean over all faults is 22.4 % (bullets below), and the weak angles are in §5.1.</sub>

**Headline numbers** (engine not told the true motor values):
- **First motor (assumed values), board:** peak demagnetising current **21.3–22.8 % lower** than shorting at once in all 8 conditions (mean 22.4 %); **1 of 3,456 faults worse** than shorting, by 0.16 %.
- **Formula EV motor (published values), board:** **12.3–14.3 % lower** in 7 of 8 conditions with **0 faults worse**; with unbalanced phase resistance 9.8 % and **58 faults worse** (up to 6.6 %). Board and simulation agree within 0.02 points (§4.5).
- **Decision time on the board:** **77–82 clock cycles = 0.77–0.82 µs** at 100 MHz, measured by a hardware counter (fault detection not included).
- **DC link:** at most **870 V** (limit 900 V) on the first motor and **595 V** (limit 620 V) on the Formula EV motor.
- **Against the 32-pattern stored table** (first motor, simulation): **+9.5 points** of cut (22.4 % against 12.9 %), with 0 instead of 115 worse faults; the table reached 909 V on the board.
- **Hardware:** timing met at 100 MHz (WNS +0.183 ns), 172 of 220 DSP, 2.23 W (Vivado).

**39-second summary** (board data; [full-quality MP4](results/video/volte_summary.mp4), rebuilt by [`make_summary_video.py`](results/video/make_summary_video.py)):

<img src="results/video/volte_summary.gif" width="540" alt="Summary video: one fault on the board, 1,506 A against 677 A; decision in 0.82 µs; comparison with published methods; 1 of 3,456 faults worse than the short">

**Use this:** folder [`jupyter/volte2/`](jupyter/volte2) with bitstream **`volte_robust.bit`** (robust engine). `volte_oc.bit` in the same folder is the earlier engine without the robust check.

This is an independent student project. It is not affiliated with, endorsed by or made with any Formula 1 team, manufacturer or the FIA; "F1" and "MGU-K-class" describe the class of motor (power and speed) that the assumed values aim at.

---

## Contents

1. [The problem](#1-the-problem)
2. [How it works](#2-how-it-works)
3. [Test setup](#3-test-setup)
4. [Results](#4-results)
5. [Results in detail](#5-results-in-detail)
6. [Gaps in this work](#6-gaps-in-this-work)
7. [Repository layout](#7-repository-layout)
8. [How to reproduce](#8-how-to-reproduce)
9. [Lessons learned](#9-lessons-learned)
10. [License and author](#10-license-and-author)

---

## 1. The problem

An MGU-K-class motor delivers up to about 350 kW at up to 60,000 rpm. While it spins it keeps generating voltage, even after an inverter switch has failed. The two standard reactions both cause damage:

| Standard shutdown | What goes wrong |
|---|---|
| Turn all switches off (freewheel) | Above a certain speed the back-EMF charges the DC link far above its limit (up to 1,018 V against 900 V in this model) |
| Short the motor (active short circuit, the gate-driver default) | A current surge of up to about 1,500 A, which can demagnetise the magnets and stress the power stage |

The decision has to be fast: at 60,000 rpm with 4 pole pairs one electrical cycle lasts **250 µs**, so the flux moves noticeably within a few microseconds. A normal drive control loop (tens of microseconds) is too slow to steer it; the decision has to be made in hardware, every microsecond.

## 2. How it works

```mermaid
flowchart LR
    F[Switch fault<br/>detected] --> S[Capture state<br/>currents, angle, Vdc]
    S --> P[Predict every legal<br/>state of the healthy legs]
    P --> M[Check each state with<br/>3 motor models]
    M --> C[Choose the state with the<br/>lowest predicted peak]
    C --> D[Drive the switches]
    D -->|every 1 µs, for 100 µs| S
    D -->|after 100 µs| A[Permanent short]
```

**The main idea.** After a short, the stator flux rotates on a circle, so the peak demagnetising current is roughly `(ψ_pm + |ψ_stator|) / L_d`. Steering the stator flux toward zero *before* shorting makes the short gentle. The right switch sequence depends on the exact rotor angle, currents and DC-link voltage at every moment, so a fixed pattern cannot do it well; a closed loop can.

Every 1 µs the engine predicts the measured state to the end of its own compute delay, then predicts each legal state of the healthy legs B and C for one period (9 states for a switch stuck ON, 18 for stuck OFF) and scores it by the peak demagnetising current it implies if the motor were shorted afterwards. Any state that would push the DC link above the limit is rejected.

**The robust rule.** The engine's motor values (inductance L, magnet flux ψ) can be wrong. So every candidate is scored with three models: the nominal motor, inductance 20 % low, and magnet flux 10 % low. The engine **leaves the short only if all three models agree** that the candidate beats the short by a margin (J/1024). With the robust check on, the 4 states with all legs clamped are the candidates; the two extra models follow from the nominal prediction by a linear step, so they fit in the same pipeline slot (details: [`docs/worst_case_study.md`](docs/worst_case_study.md) §6).

```mermaid
flowchart LR
    ARM[ARM + Jupyter<br/>volte_driver.py] -- AXI-Lite --> VM
    ARM -- AXI-Lite --> EN
    VM[volte_vmotor, HLS float<br/>virtual motor + fault injector<br/>saliency, saturation, 5th harmonic,<br/>diode drops, unbalance, DC link] -- state, AXI-Stream --> LM[volte_latmon<br/>Verilog cycle counter]
    LM --> EN[volte_engine_axis, HLS fixed point<br/>robust engine, 0.77–0.82 µs]
    EN -- decision, AXI-Stream --> LM
    LM --> VM
    VM -- m_axi --> DDR[(DDR<br/>waveform log)]
```

The ARM core stays out of the fast path, because Linux cannot guarantee a microsecond response; it configures a run and reads the results. Address map: vmotor `0x4000_0000`, engine `0x4001_0000`, latency GPIO `0x4120_0000`, clear GPIO `0x4121_0000`.

## 3. Test setup

### 3.1 Two motors

| | First motor | Formula EV motor |
|---|---|---|
| Source | **assumed** values, aimed at an MGU-K-class motor | **published** values: Ibrahim, Järg, Seppago, Rassõlkin, *Sensors* 25(10):3156, 2025, [doi:10.3390/s25103156](https://doi.org/10.3390/s25103156), Table 1 |
| Pole pairs | 4 | 5 |
| L_d / L_q | 38 / 46 µH, q-axis saturation | 120 / 240 µH (q-axis saturation assumed) |
| Magnet flux ψ | 0.024 Wb (+2 % 5th harmonic) | 0.048 Wb (+2 % 5th harmonic, assumed) |
| R | 5 mΩ | 100.87 mΩ |
| Speeds tested | 30,000 / 45,000 / 60,000 rpm | 10,000 / 15,000 / 20,000 rpm (max 20,000) |
| Power, current | 350 kW, 750 A | 35 kW, 21 N·m; 58 A (**assumed**, so the motor reaches 21 N·m) |
| DC link, capacitor | 800 V, 150 µF, battery contactor open | **assumed:** 550 V (Formula Student allows at most 600 V), 32 µF (scaled with power) |
| Engine limit / over-voltage count | 870 V / 900 V | 600 V / 620 V (same ratios to the DC link) |

In both cases the engine uses a simpler model (one inductance, no saturation, no harmonics) than the virtual motor, so the test is not tuned to the engine.

### 3.2 Faults and conditions

8 motor conditions with **432 faults each** (36 rotor angles × 3 speeds × 2 loads × drive/brake), **3,456 faults per motor**:

| Condition | What changes in the true motor (the engine is not told) |
|---|---|
| nominal | nothing |
| hot_magnets | magnet flux −10 % |
| L_minus20 | inductance −20 % |
| hot_and_L | both of the above |
| unusual_currents | starting current off by up to I_max/3 (±250 A on the first motor) |
| angle_error_3deg | measured rotor angle off by up to ±3° |
| unbalanced | phase C resistance + 2 × R (damaged winding) |
| combined | flux −10 %, L −10 %, current ±I_max/5, angle ±2° |

Fault types: top switch **stuck ON** (main test), top switch **stuck OFF**, and a **phase-B current-sensor fault** (earlier engine, §5.6).

### 3.3 Methods compared

| Method | What it does |
|---|---|
| Short now | Industry default (gate-driver active short), the baseline |
| All switches off 20 µs | Freewheel, then short |
| Freewheel, then short by speed (after Ferrari et al. 2025) | Freewheel time chosen per speed on training faults |
| Stepwise two-phase short (after Chen et al. 2023) | Two-phase short first, length chosen per speed and rotor sector on training faults |
| Stored table (this project's first study) | 32 fixed 4 × 5 µs patterns, one chosen per fault from a 322-byte table |
| VOLTE engine | The earlier closed-loop engine (one model) |
| **VOLTE robust engine** | The engine with the three-model check (this build) |
| Ceiling reference (`roll2`) | Knows the true motor, exhaustive two-step look-ahead, unlimited time (simulation) |

The published methods were designed for a healthy inverter; here they are **adapted by this project** to a stuck switch and tuned on separate training angles (full study with 12 sources: [`docs/comparative_study.md`](docs/comparative_study.md)).

**Cut** = mean over all faults of the reduction in peak demagnetising current, max(0, −i_d), compared with shorting at once, measured until the short's own peak has passed. **Worse** = faults where the method's peak is above shorting at once.

## 4. Results

### 4.1 First motor, board (`volte_robust.bit`), engine not told the motor values

| Condition | Earlier engine: cut | Earlier: worse (max) | **Robust: cut** | **Robust: worse (max)** | Robust max Vdc |
|---|---|---|---|---|---|
| nominal | 23.24 % | 2 (0.07 %) | **22.62 %** | **0** | 870.0 V |
| hot_magnets | 21.81 % | 7 (0.76 %) | **22.71 %** | **0** | 870.0 V |
| L_minus20 | 19.82 % | 11 (2.20 %) | **21.34 %** | 1 (0.16 %) | 869.9 V |
| hot_and_L | 21.63 % | 1 (0.07 %) | **22.42 %** | **0** | 869.9 V |
| unusual_currents | 23.23 % | 3 (0.11 %) | **22.75 %** | **0** | 869.9 V |
| angle_error_3deg | 23.03 % | 2 (0.07 %) | **22.39 %** | **0** | 870.0 V |
| unbalanced | 22.87 % | 2 (0.05 %) | **22.35 %** | **0** | 870.0 V |
| combined | 23.23 % | 2 (0.05 %) | **22.74 %** | **0** | 870.0 V |
| **all 3,456 faults** | **19.8–23.2 %** | **30 (max 2.20 %)** | **21.3–22.8 %** | **1 (0.16 %)** | **870.0 V** |

"Earlier engine" is the same bitstream with the robust check off (one model, margin J/512). The robust check gives up about 0.5 points where the motor values are right and gains up to 1.5 points where they are wrong; the worst condition rises above the 20 % target. Simulation of the same faults: 21.36–22.77 %, 0 worse ([`results/literature_rivals.txt`](results/literature_rivals.txt)).

### 4.2 Formula EV motor (published values), engine not told the motor values

| Condition | Stepwise short (sim) | VOLTE engine (sim) | **Robust (sim)** | **Robust (board)** |
|---|---|---|---|---|
| nominal | 0.63 %, 9 worse (max 2.32 %) | 13.63 %, 36 worse (max 2.42 %) | **13.33 %, 0 worse** | **13.34 %, 0 worse** |
| hot_magnets | 0.65 %, 9 worse (max 2.69 %) | 14.15 %, 59 worse (max 4.14 %) | **14.28 %, 0 worse** | **14.27 %, 0 worse** |
| L_minus20 | 0.57 %, 10 worse (max 1.86 %) | 12.94 %, 9 worse (max 1.02 %) | **12.28 %, 0 worse** | **12.30 %, 0 worse** |
| hot_and_L | 0.59 %, 9 worse (max 2.00 %) | 13.86 %, 33 worse (max 1.40 %) | **13.34 %, 0 worse** | **13.36 %, 0 worse** |
| unusual_currents | 0.63 %, 10 worse (max 2.23 %) | 13.68 %, 55 worse (max 2.29 %) | **13.41 %, 0 worse** | **13.42 %, 0 worse** |
| angle_error_3deg | 0.70 %, 9 worse (max 2.18 %) | 13.58 %, 37 worse (max 3.00 %) | **13.29 %, 0 worse** | **13.30 %, 0 worse** |
| unbalanced | 0.35 %, 26 worse (max 4.02 %) | 8.88 %, 115 worse (max 16.79 %) | 9.76 %, 58 worse (max 6.59 %) | 9.76 %, 58 worse (max 6.60 %) |
| combined | 0.70 %, 10 worse (max 2.77 %) | 14.29 %, 54 worse (max 2.24 %) | **14.03 %, 0 worse** | **14.04 %, 0 worse** |

"VOLTE engine (sim)" is the one-model engine with its margin off. Simulation: [`results/fev_motor/summary.csv`](results/fev_motor/summary.csv) and one CSV per condition with every fault; board: [`jupyter/volte2/board_run_robust/`](jupyter/volte2/board_run_robust). The cut is lower than on the first motor because this motor turns slower and has far more resistance relative to its inductance. With unbalanced phase resistance the engine, which assumes balanced phases, makes 58 faults worse (§6).

### 4.3 Comparison with other methods (absolute points)

![Cut by method on both motors, with the number of worse faults on each bar](results/img/cut_by_method.png)

<sub>Simulation, mean of 8 conditions × 432 faults per motor; the number on each bar is the count of faults worse than shorting at once, out of 3,456.</sub>

| Method | First motor: cut, worse | Formula EV: cut, worse | Robust engine ahead by (points) |
|---|---|---|---|
| Short now | 0 %, 0 | 0 %, 0 | +22.4 / +13.0 |
| All switches off 20 µs | 1.2 %, 1,388 | 0.1 %, 1,589 | +21.2 / +12.9 |
| Freewheel, then short by speed | 2.6 %, 647 | 0.1 %, 440 | +19.8 / +12.9 |
| Stepwise two-phase short | 4.4 %, 203 | 0.6 %, 92 | +18.0 / +12.4 |
| Stored table (32 patterns) | 12.9 %, 115 | not run | +9.5 / – |
| VOLTE engine (one model) | 22.5 %, 116 | 13.1 %, 398 | −0.1 / −0.2 |
| **VOLTE robust engine** | **22.4 %, 0** | **13.0 %, 58** | – |
| Ceiling reference `roll2` (first motor) | 23.6–24.3 % | not run | −1.2 to −1.9 |

Results reported by the authors themselves, on their own real motors with a healthy inverter: Choi & Kim 2022, peak 52 A → 40 A (−23 %); Chen et al. 2023, "almost no transient current" on a 15 kW rig. These are not on the same motor or fault, so they are context, not a direct comparison.

### 4.4 Hardware

| | Earlier build (`volte_oc.bit`) | **Robust build (`volte_robust.bit`)** |
|---|---|---|
| Engine latency, HLS (stuck ON / OFF) | 81 / 90 cycles | 78 (robust mode) / 92 cycles |
| Engine latency, board counter | 80 / 89 cycles | **77–82 cycles** (stuck ON, both modes) |
| RTL co-simulation | pass | pass, 200/200 decisions equal to the reference |
| DSP48 (whole design) | 155 / 220 (70.5 %) | **172 / 220 (78.2 %)** |
| LUT | 28,180 / 53,200 (53.0 %) | 30,990 / 53,200 (58.3 %) |
| Registers | 30,253 (28.4 %) | 32,013 (30.1 %) |
| BRAM | 0.5 / 140 | 0.5 / 140 |
| Timing at 100 MHz (WNS / WHS) | +0.512 / +0.051 ns | **+0.183 / +0.028 ns** |
| On-chip power (Vivado) | 2.17 W | 2.23 W |

Reports: [`vivado/reports_robust/`](vivado/reports_robust), [`vivado/reports/`](vivado/reports), [`hls/reports/`](hls/reports).

### 4.5 Board against simulation

| Check | Result |
|---|---|
| Robust engine, first motor, mean cut per condition | board within 0.02 points of simulation (e.g. 21.34 % against 21.36 %) |
| Formula EV motor, short-circuit peak per fault | board within 0.002 A of simulation |
| Formula EV motor, robust cut | board within 0.02 points of simulation in all 8 conditions |
| Fixed point against double precision (HLS C simulation) | 99.6 % identical decisions, cut 22.63 % against 22.62 % |
| Replay of 256 state packets (earlier engine) | 256/256 decisions bit-exact |

## 5. Results in detail

### 5.1 Cut against rotor angle

![Robust engine cut against rotor angle on both motors](results/img/cut_vs_angle.png)

<sub>Board, nominal condition: the solid line is the mean of the 12 faults at each angle, the dashed line the lowest. On the Formula EV motor the cut is close to 0 % from 310° to 30°; on the first motor some faults get 0 % over a wider band.</sub>

The cut depends strongly on where the rotor is when the fault happens. Near the angles where the cut is 0 %, an exhaustive search (all 6,561 four-segment patterns and long sequences up to 60 × 5 µs, `model/probe_worst.cpp`) found no sequence that beats shorting at once, so the engine shorts there ([`docs/worst_case_study.md`](docs/worst_case_study.md) §2).

### 5.2 Formula EV motor: sensitivity to the assumed values

The DC-link capacitor and the engine window are assumptions. Simulation, nominal condition: 32 µF → 13.3 %, 60 µF → 15.1 %, 100 µF → 15.9 %; engine window 100 µs → 13.3 %, 300 µs → 15.8 %; 0 worse faults in every case.

### 5.3 Inductance and flux sweep (first motor, simulation)

| True motor | Earlier engine | Robust engine |
|---|---|---|
| L × 0.75 | 18.68 %, 18 worse (2.85 %) | 20.53 %, 5 worse (0.70 %) |
| L × 0.80 | 19.84 %, 10 worse (2.31 %) | 21.34 %, 0 worse |
| L × 0.90 | 21.80 %, 2 worse | 22.26 %, 0 worse |
| L × 1.10 | 21.86 %, 8 worse | 22.58 %, 0 worse |
| L × 1.20 | 20.06 %, 23 worse (1.68 %) | 21.10 %, 6 worse (0.37 %) |
| ψ × 0.85 | 20.71 %, 17 worse (1.29 %) | 21.83 %, 2 worse (0.38 %) |
| ψ × 1.10 | 21.89 %, 4 worse | 22.17 %, 0 worse |

Outside the range covered by the three models (L × 0.75, L × 1.2, ψ × 0.85) a few faults are worse again. Full sweep: [`docs/worst_case_study.md`](docs/worst_case_study.md) §5.

### 5.4 Ceiling reference

`roll2` (`model/headroom.cpp`) knows the true detailed motor, tries every two-period sequence every 1 µs, scores each exactly, and has no time limit: 23.6–24.3 % on the first motor. The robust engine reaches 21.3–22.8 % on the board. This is the best reference controller found, not a proven maximum.

### 5.5 One fault, step by step

First motor, nominal, 30,000 rpm, full load, drive, rotor at 60° (board, [`one_fault_current.csv`](jupyter/volte2/board_run_robust/one_fault_current.csv), 1 µs samples; the headline figure):

| Strategy | Board peak | Max Vdc | Cut |
|---|---|---|---|
| Short at once | 1,506 A | 800 V | 0 % |
| VOLTE robust engine | 677 A | 838 V | 55.0 % |

The engine charges the DC link a little (to 838 V, under the 870 V limit) while it steers the flux down, then settles into the short at about 60 µs; the current then stays near 650 A instead of swinging to 1,506 A. This fault is at a favourable angle; the mean over all faults is 22.4 %.

### 5.6 Other fault types (earlier engine, board)

| Fault | Cut | Worse than short | Max Vdc |
|---|---|---|---|
| Top switch stuck OFF (18 states, lower short), 8 conditions | 37.45–39.47 % | 0 of 3,456 | 870.0 V |
| Phase-B sensor +20 % gain, +40 A offset, rebuilt from the current sum | 22.70–23.29 % | 45 of 3,456 (max 0.55 %) | 870.0 V |
| Same sensor fault, not rebuilt | 21.19–22.31 % | 353 of 3,456 (max 6.56 %) | 872.0 V |

Measured with `volte_oc.bit` and the engine told the motor values ([`results/board_results_optimisation.md`](results/board_results_optimisation.md)). The robust build keeps the stuck-OFF path unchanged.

## 6. Gaps in this work

| Gap | What is missing | Why it matters | What would fix it |
|---|---|---|---|
| No real motor | Both motors are models running on the FPGA (hardware-in-the-loop style) | Real machines have effects no model has | A test on a real motor and inverter, or a commercial real-time simulator |
| No real sensors | Currents, angle and voltage come from the virtual motor; noise and delay are simulated | Real sensors add filtering delay and offsets | Connect real current and position sensors to the engine |
| Fault detection not built | The engine is told the fault type and starts at once | Detection takes time (gate-driver desaturation detection: about 1–3 µs) | Add a detector and measure the cut with its delay (earlier engine on the board with a simulated 0–5 µs delay: 23.1–23.4 %) |
| Unbalanced resistance | Formula EV motor: 58 worse faults, up to 6.6 % | A damaged winding is a realistic second fault | A fourth model with unbalanced resistance, or detect the unbalance |
| Robustness range | Checked at the three model values and a sweep; outside L × 0.8–1.1 and ψ × 0.9–1.1 a few faults are worse (max 0.70 %) | Larger parameter errors happen with temperature and ageing | Wider model set, or an online estimate of L and ψ |
| Assumed Formula EV values | DC voltage, capacitor and current limit are not in the paper | The cut moves from 13.3 % to about 16 % with the capacitor | Use a motor with a full published drive specification, or measured values |
| Rivals reimplemented | The published methods were adapted by this project to a stuck switch | Their authors may tune them better | Ask the authors, or test their own code on the same faults |
| Ceiling | `roll2` is the best reference found | The true maximum may be higher | A longer look-ahead search on a sample of faults |
| 1 worse fault on the board | First motor, L_minus20: 0.16 % worse, where simulation predicted 0 | Small differences between fixed-point motor and model | Find the fault in the board CSV and compare step by step |

**Next steps**, in order:
1. Fix the unbalanced-resistance weakness (fourth model) and re-run both motors.
2. Add a fault-detection delay and real sensor noise to the board test.
3. Test on a motor with a full published drive specification.
4. A real motor test.

## 7. Repository layout

```
.
├── model/                  C++17 reference model and studies (no Xilinx tools needed)
│   ├── motor.hpp, cases.hpp  detailed PMSM + inverter with stuck switch; 432-fault test set, 8 conditions
│   ├── motor_fev.cpp         Formula EV motor study, writes results/fev_motor/*.csv and the board test set
│   ├── literature.cpp        published methods adapted to a stuck switch, and both VOLTE engines
│   ├── worstcase.cpp         worst-case study, robust engine, parameter sweeps
│   ├── probe_worst.cpp       exhaustive search on single faults
│   ├── headroom.cpp          ceiling reference (roll2)
│   ├── oracle.cpp, study.*   exhaustive open-loop options, stored table
│   └── export_cases.cpp      first-motor board test set
├── hls/                    Vitis HLS 2026.1: engine and virtual motor sources, testbenches, run.sh, packaged IP, reports
├── vivado/                 Vivado 2026.1: build.tcl, block design, latency monitor RTL, timing fix, reports
├── jupyter/volte2/         ← copy this folder to the board
│   ├── volte_robust.bit/.hwh  robust engine (use this)
│   ├── volte_oc.bit/.hwh      earlier engine
│   ├── volte_driver.py        PYNQ driver
│   ├── robust_board_test.py   board test: old against robust engine, CSV for every fault
│   ├── capture_robust_fault.py one-fault waveform
│   ├── volte_cases.json, volte_cases_fev.json  test sets for both motors
│   ├── board_run_robust/      board results of this build (CSV, JSON)
│   └── board_run_stride1/     board results of the earlier build
├── results/                simulation results, fev_motor/ CSVs, figures and the scripts that draw them
└── docs/                   comparative study, worst-case study, project brief, figures
```

## 8. How to reproduce

Requirements: `g++` with OpenMP, AMD Vitis and Vivado 2026.1, a PYNQ-Z2 with PYNQ 2.5. Keep the repository in a path without spaces (Vitis rejects them).

**Model**
```bash
cd model && make
./literature                 # first motor: all methods, both engines -> results/literature_rivals.txt
./motor_fev                  # Formula EV motor -> results/fev_motor/*.csv, jupyter/volte2/volte_cases_fev.json
HWROBUST=3 RELSH=10 TMAX=100 LSCALE=0.8 ./worstcase nominal   # one point of the sweep
```

**HLS**
```bash
cd hls && export XILINX_VITIS=/path/to/Vitis/2026.1
./run.sh engine csim && ./run.sh engine cosim       # fixed point against double; RTL co-simulation
./run.sh engine_axis synth && ./run.sh engine_axis package
```

**Vivado**
```bash
cd vivado
vivado -mode batch -source scripts/build.tcl -tclargs robust      # -> output_robust/volte_robust.bit
cd build_robust/volte.runs/impl_1 && vivado -mode batch -source ../../../timing_fix/overconstrain.tcl -tclargs .
```

**Board** (copy `jupyter/volte2/` to `~/jupyter_notebooks/`; loading an overlay needs root, Jupyter runs as root)
```python
%run robust_board_test.py                                   # first motor, all 8 conditions, about 36 min
%run robust_board_test.py --cases volte_cases_fev.json      # Formula EV motor
%run capture_robust_fault.py                                # one-fault waveform
```
Then `python3 results/make_readme_figures.py` redraws the figures from the CSV files. The board run is deterministic (fixed test sets, seeded noise).

## 9. Lessons learned

- **Stream ordering in HLS.** In replay mode, the write to the engine and the read of its decision had no data dependence, so HLS scheduled the read first. It deadlocked on the board while C simulation and a pre-loaded co-simulation passed. The exchange now sits in a `PROTOCOL fixed` region with an explicit wait, checked by RTL co-simulation.
- **PYNQ 2.5 clock.** The overlay does not program FCLK0 from the `.hwh` on this PYNQ version, so the design ran at 62.5 MHz. The driver now sets 100 MHz explicitly.
- **Timing fix without touching the design.** Two builds missed timing by 0.04–0.10 ns. Re-placing and re-routing the same netlist with 0.5 ns of extra setup margin, then checking against the real constraint, gave +0.51 and +0.18 ns ([`vivado/timing_fix/overconstrain.tcl`](vivado/timing_fix/overconstrain.tcl)).
- **Fitting three models into one pipeline slot.** The first robust version (exact models for every state) needed 104–114 cycles and 150 DSPs. Restricting to clamped states made the extra models linear in the nominal prediction; dropping a term that never decides and an 18-bit square root brought it to 78 cycles and 110 DSPs. LUT multipliers were tried and dropped: 11 ns for a 25 × 18-bit product.
- **No wide dividers.** A 32-bit signed divide in the virtual motor failed timing by 1.39 ns; lookup tables and a narrow divide fixed it.
- **An online estimator that looked right on average but not per fault.** A least-squares fit of L and ψ tracked the mean well, but the per-fault spread (about ±100 A on 630 A, from saliency and the 5th harmonic) lowered the cut; the three-model check replaced it.
- **Fair tests.** The virtual motor is richer than the engine's model, the stored table and the published methods are tuned on angles never used for testing, and the engine is not told when the true motor changes.

## 10. License and author

MIT, see [`LICENSE`](LICENSE). This is a research and test-bench prototype: do not connect it to a real high-voltage motor without qualified supervision and independent hardware protection.

Author: Adeeb Ali
