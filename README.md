# VOLTE — Voltage Optimization and Low-latency Transient Emergency eXecution

A closed-loop **safe-shutdown engine for a high-speed motor drive**, built and tested on a **PYNQ-Z2** (Zynq-7020) FPGA.

When one inverter switch fails (phase-A top switch stuck ON), VOLTE takes over the five healthy switches. Every **1 µs** it predicts all 9 legal switch states, picks the one that keeps the magnet-weakening (demagnetising) current lowest without letting the DC link go over the voltage limit, and after 100 µs hands over to a permanent short.

The whole test system runs on one chip: a detailed **virtual motor + fault injector**, the **VOLTE engine**, and a **hardware latency monitor**, connected by direct wires. The ARM core only configures the run and reads results from Jupyter.

> **Headline board results (PYNQ-Z2, 100 MHz, optimisation build, 432 faults × 8 motor conditions per test):**
> - Peak demagnetising current cut by **22.9–23.4 %** compared with shorting immediately, in every motor condition.
> - That is **11.2–13.5 % lower than the best stored table**, which beats the 10 % target that decides whether an FPGA is justified.
> - Engine decision latency is **80 clock cycles = 0.80 µs** (stuck ON) and **89 cycles = 0.89 µs** (stuck OFF), against a 1 µs budget.
> - **Three fault types** on the board: top switch stuck ON, top switch stuck OFF (37.5–39.5 % cut, never worse than shorting), and a phase-B current-sensor fault.
> - The best controller found (perfect motor knowledge, unlimited time) reaches 23.6–24.3 %; the engine gets **94.5–97.4 %** of it.
> - DC link never above **870 V** (limit 900 V). Timing met with **+0.512 ns** slack.
> - Replay decisions are **256/256 bit-exact** with the C++ model.
>
> Full results, definitions, assumed motor values and reproduction steps: [`results/board_results_optimisation.md`](results/board_results_optimisation.md).
> Terminal summary (before vs now): `python3 results/show_results.py`.

---

## Contents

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

The first study (see [`docs/project_brief.pdf`](docs/project_brief.pdf)) picked the best of 32 fixed 20 µs switching patterns and found a 25 % cut. But a **stored lookup table got within about 1 point of it**, so the FPGA was not justified. Beating the table by **10 %** was set as the deciding target.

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

### 4.1 Test set

There are 8 motor conditions with **432 faults each** (36 rotor angles × 3 speeds {30k, 45k, 60k rpm} × 2 loads {50 %, 100 %} × drive/brake), **3,456 faults in total**. Every fault is run three ways on the board:
- **short now**, the standard reaction
- **stored table**, the best of 32 pre-computed 4 × 5 µs patterns chosen on separate training angles
- **VOLTE engine**

| Condition | True motor change |
|---|---|
| nominal | — |
| hot_magnets | magnet flux −10 % |
| L_minus20 | inductance −20 % |
| hot_and_L | both |
| unusual_currents | ±250 A random current offset at fault time |
| angle_error_3deg | ±3° rotor-angle measurement error |
| unbalanced | +10 mΩ in phase C (damaged winding) |
| combined | flux −10 %, L −10 %, ±150 A, ±2° |

When the motor parameters change, the engine runs with ARM-side "adapted" values that carry a deliberate **+5 % estimation error**.

### 4.2 On the board (PYNQ-Z2, 100 MHz) — [`results/board_results.md`](results/board_results.md)

| Condition | Table cut | **Engine cut** | Engine vs table | Worse than short (max) | Max Vdc | Near-best 5 % | Latency |
|---|---|---|---|---|---|---|---|
| nominal | 12.68 % | **23.36 %** | **12.53 % lower** | 10 (0.23 %) | 870.0 V | 100.0 % | 82 cyc |
| hot_magnets | 13.61 % | **22.92 %** | **11.16 % lower** | 22 (0.76 %) | 870.0 V | 100.0 % | 82 cyc |
| L_minus20 | 12.34 % | **22.88 %** | **12.29 % lower** | 15 (0.71 %) | 870.0 V | 100.0 % | 82 cyc |
| hot_and_L | 13.73 % | **23.39 %** | **11.52 % lower** | 13 (0.26 %) | 870.0 V | 100.0 % | 82 cyc |
| unusual_currents | 11.67 % | **23.37 %** | **13.52 % lower** | 12 (0.28 %) | 870.0 V | 99.5 % | 82 cyc |
| angle_error_3deg\* | 12.69 % | **23.36 %** | **12.53 % lower** | 10 (0.23 %) | 870.0 V | 100.0 % | 82 cyc |
| unbalanced | 12.48 % | **22.91 %** | **12.22 % lower** | 18 (0.27 %) | 870.0 V | 100.0 % | 82 cyc |
| combined\* | 13.35 % | **23.48 %** | **12.14 % lower** | 16 (0.18 %) | 870.0 V | 99.8 % | 82 cyc |

*Cut* = mean reduction of peak demagnetising current compared with shorting immediately. *Engine vs table* = total peak current of the engine compared with the stored table. *Near-best 5 %* = share of faults where the engine is within 5 % of the best of the three strategies.

\* The on-chip virtual motor reports the true rotor angle, so on the board these two conditions run without the angle-measurement error. The simulation numbers in §4.4 include it.

**Board against simulation:**
- Mean engine cut agrees with the double-precision simulation to within **0.01 percentage points**.
- The largest single-fault difference is 1.4–2.1 %. It comes from the float virtual motor and the fixed-point engine.

**Latency** (hardware counter on the fast path, 345,600 decisions measured): every decision took **82 cycles = 0.82 µs**, against a budget of 100 cycles = 1 µs (18 % margin). This matches C/RTL co-simulation exactly.

**Replay test:** 256 raw state packets were streamed from DDR through the engine. All **256/256 decisions are bit-exact** with the C++ engine.

### 4.3 One fault in detail

Nominal motor, 30,000 rpm, full load, drive, rotor at 60°:

| Strategy | Board peak (A) | Model peak (A) | Max Vdc (V) | Cut |
|---|---|---|---|---|
| short now | 1505.7 | 1505.7 | 800.0 | 0 % |
| stored table | 1235.6 | 1234.9 | 837.2 | 17.9 % |
| **VOLTE engine** | **651.1** | **651.1** | 838.4 | **56.8 %** |

![one fault on the board](docs/img/board_one_fault.png)

The engine charges the DC link a little (to 838 V, well under 870 V) to steer the flux down. Then it settles into the short at about 70 µs, and the current stays flat at about 650 A instead of swinging to 1,500 A.

![nominal sweep on the board](docs/img/board_nominal_sweep.png)

### 4.4 Simulation (double precision) — [`results/simulation_results.md`](results/simulation_results.md)

The simulation also shows why **online motor values matter**. With nominal (wrong) values the engine loses 1–3 points under parameter changes. With adapted values (+5 % error) it recovers fully:

| Condition | Engine values | Table cut | Engine cut | Engine vs table |
|---|---|---|---|---|
| L_minus20 | nominal | 12.37 % | 19.95 % | 8.98 % lower |
| L_minus20 | adapted | 12.37 % | 22.89 % | **12.27 % lower** |
| hot_and_L | nominal | 13.75 % | 21.77 % | 9.64 % lower |
| hot_and_L | adapted | 13.75 % | 23.39 % | **11.50 % lower** |

"All switches off" exceeds 900 V in 59–89 of 432 faults per condition. The engine never exceeds 870 V.

### 4.5 FPGA implementation — [`vivado/reports/`](vivado/reports)

| | Value |
|---|---|
| Device | xc7z020clg400-1 (PYNQ-Z2) |
| Clock | 100 MHz (FCLK0) |
| Timing | **met**: WNS +0.041 ns, hold +0.008 ns, 0 failing endpoints |
| LUTs | 27,043 / 53,200 (50.8 %) |
| Registers | 29,446 / 106,400 (27.7 %) |
| DSP48 | 145 / 220 (65.9 %): engine 86, virtual motor 59 |
| BRAM | 0.5 / 140 (0.4 %) |
| On-chip power | 2.19 W |

The engine alone uses 9,155 LUTs and 86 DSPs. The 9 candidates share one II=1 pipeline, and the angle/back-EMF chain is computed once and shared by all candidates.

## 5. Targets from the project brief

| Measure | Minimum | Excellent | **Achieved (board)** | |
|---|---|---|---|---|
| Average cut in harmful current | 20 % | 25 % | 22.9–23.5 % | minimum ✅ |
| Choices within 5 % of the best | 90 % | 95 % | 99.5–100 % | excellent ✅ |
| Harmful current compared with the stored table | equal | 10 % lower | **11.2–13.5 % lower** | excellent ✅ |
| Decision time | 20 µs | 10 µs | **0.82 µs** (fault detection not included) | excellent ✅ |
| Compared with "short now" | never > 2 % worse | never worse | at most 0.76 % worse (10–22 of 432 faults) | minimum ✅ |
| Highest DC-link voltage (800 V system) | 900 V | 900 V | 870 V | excellent ✅ |
| Fault types handled | 1 | 3 | 1 (top switch stuck ON) | minimum ✅ |
| Virtual motor error against the reference | 5 % | 2 % | 0.52 % (float port against double reference) | excellent ✅ |
| Board use at 100 MHz | fits, timing met | < 80 % DSP and BRAM | 65.9 % DSP, 0.4 % BRAM, timing met | excellent ✅ |

Verification stages from the brief:

| Stage | Pass when | Result |
|---|---|---|
| 1. Reference model | halving the step changes the peak by < 1 % | < 0.01 % ✅ |
| 2. Table comparison | engine ≥ 10 % lower than the table in one realistic condition | 11–13.5 % lower in all 8 ✅ |
| 3. HLS C simulation | 95 % of choices within 5 % of best | fixed point matches double: 99.91 % identical decisions, cut 23.37 % against 23.37 % ✅ |
| 4. Co-simulation | same choices, ≤ 1,000 clocks | 82 clocks ✅ |
| 5. Vivado | timing met at 100 MHz, < 80 % DSP/BRAM | ✅ |
| 6. Board | slowest case ≤ 10 µs, measured with a hardware counter | 0.82 µs ✅ |
| 7. Hard conditions | heat, wrong motor values, noise | heat, wrong values, unbalance, angle error ✅; sensor noise not yet tested |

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
│   ├── mpc.hpp, mpc_eval.cpp closed-loop engine study
│   ├── export_cases.cpp      final evaluation, writes the board test set and simulation_results.md
│   └── Makefile
├── hls/                    Vitis HLS (2026.1)
│   ├── src/                  engine (core, HW wrapper, AXI-Lite and AXI-Stream tops) and virtual motor
│   ├── tb/                   C-sim / co-sim testbenches
│   ├── hls_*.cfg             one config per component
│   ├── run.sh                ./run.sh <component> csim|synth|cosim|package
│   ├── ip/                   packaged IP used by the Vivado build
│   └── reports/              synthesis and co-simulation reports
├── vivado/                 Vivado (2026.1)
│   ├── scripts/build.tcl     project → block design → bitstream → reports
│   ├── scripts/volte_bd.tcl  block design (PS7, IPs, SmartConnects, fast path, address map)
│   ├── rtl/volte_latmon.v    latency monitor
│   └── reports/              timing, utilization, power of the shipped bitstream
├── jupyter/volte/          copy this folder to the board
│   ├── volte.bit / .hwh      overlay
│   ├── volte_driver.py       PYNQ driver (register maps, fixed-point formats, run/replay/latency)
│   ├── volte_board_test.ipynb  the hardware test, with outputs from the board run
│   ├── volte_cases.json      test set with simulation reference results
│   ├── golden_replay.csv     256 state packets + expected decisions
│   └── results_board.*       results written by the notebook
├── results/                simulation_results.md, board_results.md
└── docs/                   project brief, development log, figures
```

## 7. How to reproduce

**Requirements:**
- `g++` with OpenMP, for the model
- AMD Vitis / Vivado 2026.1, for HLS and the bitstream
- a PYNQ-Z2 with PYNQ ≥ 2.5

Keep the repository in a path **without spaces**, because Vitis rejects them.

### Model and simulation results
```bash
cd model
make            # build all programs
make check      # stage 1 + virtual-motor port check
make results    # exhaustive oracle (about 6.5 min per condition), then the final evaluation
```

### HLS
```bash
cd hls
export XILINX_VITIS=/path/to/Vitis/2026.1   # or source its settings64.sh
./run.sh engine csim            # fixed-point engine against the double engine (full test set)
./run.sh engine cosim           # RTL co-simulation, latency in reports/engine
./run.sh vmotor csim            # virtual motor: open loop, closed loop, replay
./run.sh vmotor_replay cosim    # replay path in RTL
./run.sh engine_axis synth && ./run.sh engine_axis package
./run.sh vmotor synth && ./run.sh vmotor package
```

### Bitstream
```bash
cd vivado
vivado -mode batch -source scripts/build.tcl   # about 20 min; writes output/volte.bit, .hwh and reports
```

### Board
Copy `jupyter/volte/` to `~/jupyter_notebooks/` on the PYNQ-Z2. Open `volte_board_test.ipynb` and run all cells. The full sweep takes about 8 minutes.

```python
from volte_driver import *
vol = Volte()                                   # loads volte.bit, sets FCLK0 = 100 MHz
cases = load_cases(); cond = cases["conditions"][0]; k = cond["cases"][0]
r = vol.run(cond, k, MODE_CLOSED)               # VOLTE engine on the virtual motor
print(r["pk"], r["vmax"], vol.latency())        # peak demag current, max Vdc, engine latency
```

## 8. Design notes and lessons

- **Closed loop beats a table because the table can't react.** Re-deciding every 1 µs from the measured state lets the engine follow the flux, which the table can't do. The table's 32 options are fixed patterns, and even all 6,561 open-loop options reach only about 13 %.
- **Shared angle chain.** The rotor angle and back-EMF don't depend on the switch state. The engine computes them once per decision instead of once per candidate, and the result is bit-identical.
- **No wide dividers.** The engine takes leg codes from 16-entry lookup tables instead of `st/3`, `st%3`. An earlier virtual-motor build decoded the option code with a 32-bit signed divide and failed timing at −1.39 ns. The current version uses a narrow 13-bit divide and passes.
- **Stream ordering in HLS.** In replay mode the write to the engine and the read of its decision have no data dependence. HLS was free to schedule the read first, which deadlocked on the board, while C-sim and a pre-loaded co-sim both passed. The exchange is now in a `PROTOCOL fixed` region with an explicit wait, and it is checked by RTL co-simulation.
- **PYNQ 2.5 clocks.** The overlay does not program FCLK0 from the `.hwh` on this PYNQ version, so the board stayed at 62.5 MHz. The driver now sets 100 MHz explicitly.
- **Fair test.** The virtual motor uses a richer model than the engine (saliency Ld 38 / Lq 46 µH, q-axis saturation, 2 % 5th-harmonic flux, 1.2 V diode drops, unbalanced winding). The stored table is chosen on training angles that are never used for testing.

## 9. Limitations

- Motor values are **assumed** (ψ = 0.024 Wb, L ≈ 40 µH, 4 pole pairs, 800 V, 150 µF with the battery contactor open), within public F1 speed and power limits. They are not real MGU-K data.
- One fault type (top switch stuck ON). Switch-stuck-OFF and sensor faults are not yet covered.
- Fault **detection** time is not part of the measured latency.
- Sensor noise is not yet tested. On the board, the angle-error conditions run with the true angle.
- This is a research and test-bench prototype. It must **not** be connected to a real high-voltage motor without qualified supervision and independent hardware protection.

## Author

Adeeb Ali
