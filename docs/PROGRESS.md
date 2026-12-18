# VOLTE progress log

## 2026-12-17 ~18:05 — setup + Stage 1 (reference model)
- Folders: VOLTE/{HLS, vivado, jupyter, model, results}
- Tools found: Vitis/Vivado 2026.1 (v++, vitis-run, vivado). Target part PYNQ-Z2 = xc7z020clg400-1.
- Wrote detailed C++ virtual motor (model/motor.hpp): saliency (Ld 38 / Lq 46 uH), 2% 5th-harmonic flux,
  q-axis saturation, diode drops, floating-phase/diode logic, 150 uF DC link with battery open.
- Parameter fix vs the PDF: 60 uH at 60k rpm / 4 pole pairs cannot deliver 350 kW at 800 V.
  Using psi=0.024 Wb, L~40 uH -> 350 kW feasible at 45k-60k rpm, line emf 1045 V at 60k (> 800 V, so "all off" is dangerous, matching the brief).
- Option space: 4 segments x 5 us, 9 legal states of legs B/C (A-top stuck on) = 6561 options, then upper ASC.
- Stage 1 PASS: halving dt changes peak demag current by < 0.03 % (target < 1 %).
- Short-now baseline at 60k rpm full load: peak demag current ~1100 A. All-off: up to 1500 A and 1018 V (fails 900 V).
- Exhaustive oracle (432 cases x 6561 options) takes 6.5 min per condition; running all 8 conditions now.

Next: choose 32 options, build stored table, compare engine vs table (Stage 2 decision).

## 2026-12-17 18:28 — Stage 2 decided: LIVE ENGINE WINS (new closed-loop design)
- Reproduced the brief's problem: with fixed 20 us open-loop patterns (32 of 6561), engine = 12.87 % cut,
  stored table = 12.74 %, exhaustive best = 12.94 %. Table is within 0.14 % -> FPGA not justified that way.
- Physics insight: after an upper short, stator flux rotates on a circle, so peak demag current
  = (psi_pm + |psi_stator|) / Ld. The shutdown should first steer |psi| toward zero, then short.
- New engine (VOLTE v2): closed-loop, every 1 us predicts the 9 legal leg states (A-top stuck),
  scores each by max(peak -id, Ich + |psi/L|), rejects any with Vdc > 870 V, 1 A hysteresis
  so it only leaves the short when it truly helps. Hands over to permanent short after 100 us.
- Hardware-friendly core (HLS/src/engine_core.hpp, non-salient, Euler, closed-form diode logic)
  performs as well as the detailed model engine.

Preliminary results (rows 5-8 from the detailed-model engine; a consistent re-run with the HW core follows) (432 test cases per condition, detailed virtual motor, harmful current = peak demag current):
| condition | table cut | engine cut | engine vs table |
|---|---|---|---|
| nominal | 12.7 % | 23.4 % | 12.5 % lower |
| hot magnets (params adapted) | 13.6 % | 22.9 % | 11.1 % lower |
| L -20 % (params adapted, 5 % error) | 12.4 % | 22.9 % | 12.3 % lower |
| hot + L -20 % (adapted) | 13.8 % | 23.4 % | 11.5 % lower |
| unusual currents (+-250 A) | 11.7 % (5 cases > 900 V!) | 23.0 % | 13.1 % lower |
| angle error 3 deg | 12.7 % | 22.8 % | 11.9 % lower |
| unbalanced winding | 12.5 % | 22.6 % | 11.9 % lower |
| combined | 13.4 % | 23.0 % | 11.6 % lower |
- Engine never exceeds 870 V. Worst case vs "short now": <= 0.8 % worse (minimum target <= 2 % met; "never worse" not yet).
- Without parameter adaptation, L -20 % gives only 7-9 % -> engine needs online motor values (AXI-Lite).

Next: HLS fixed-point engine (Stage 3), C-sim vs double reference, synthesis latency (target < 100 clocks per 1 us decision).

## 2026-12-18 — Stage 3/4: HLS engine
- Fixed-point engine (val_t ap_fixed<25,13>, coef_t ap_fixed<18,2>, gain_t ap_ufixed<18,-4>), 2 Euler sub-steps per 1 us.
- C-sim on the detailed virtual motor: fixed-point cut 23.37 % = double cut 23.37 %, 99.91 % identical decisions, max J error 0.09 A.
- Co-simulation: 82 cycles latency (target <= 1000), interval 125.
- Shared angle / back-emf chain for all 9 candidates; 9 candidates on one II=1 pipeline.

## 2026-12-18 — Stage 5: on-chip test system
- volte_vmotor (float virtual motor + fault injector, modes closed loop / open loop / replay), volte_engine_axis,
  volte_latmon (Verilog cycle counter on the fast path), AXI GPIO readout, DDR via HP0.
- First GUI build failed timing (WNS -1.391 ns) on a 32-bit divide decoding the option code in the old vmotor;
  replaced by a 13-bit divide, clock_uncertainty 30 %. Rebuilt: timing met, WNS +0.041 ns, 65.9 % DSP, 0.4 % BRAM.

## 2026-12-18 — Stage 6: board
- Open/closed loop matched the model on the first run; replay mode hung. Cause: HLS scheduled the decision read
  before the packet write (no data dependence between the two streams). Fixed with a PROTOCOL fixed region + ap_wait,
  confirmed in RTL co-simulation, rebuilt bitstream: replay 256/256 bit-exact.
- PYNQ 2.5 left FCLK0 at 62.5 MHz; driver now sets 100 MHz.
- Full sweep, 8 conditions x 432 faults: engine cut 22.9-23.5 %, 11.2-13.5 % lower than the stored table,
  latency 82 cycles = 0.82 us on all 345,600 decisions, Vdc <= 870 V. See results/board_results.md.

