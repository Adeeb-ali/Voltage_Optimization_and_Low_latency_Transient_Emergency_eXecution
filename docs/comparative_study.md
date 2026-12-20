# Comparative study: VOLTE against published shutdown strategies

This compares VOLTE with the safe-state strategies found in papers, patents and gate-driver documentation
(search done December 2026). It covers what each approach does, what it needs, what it was shown to do,
and where VOLTE is better **or worse**.

**Read this first: the numbers are not directly comparable.** Every paper uses a different motor, speed and
test rig, and most report results on **real motors at low speed** (1,500–2,400 rpm, 15–35 kW). VOLTE's
results come from a **simulated motor with assumed values** at 30,000–60,000 rpm, run in real time on an FPGA.
A fair head-to-head needs the published methods coded into the same model; that has not been done yet
(see "Next step" at the end).

## 1. The approaches

| # | Approach | Examples | What it does |
|---|---|---|---|
| A | **Direct active short circuit (ASC)** | Industry standard. Gate drivers with a dedicated ASC input: TI UCC5870-Q1 [1], Infineon EiceDRIVER 1EDI3025AS / 1EDI3035AS [2]. NXP safety concept: a high-side short failure → short all three phases to the high side [3] | Turn on all upper (or all lower) switches at once. Holds the voltage, but causes a current surge |
| B | **Freewheeling / active open circuit (AOC)** | Discussed in [4], [5], [6] | Turn every switch off. Low current, but at high speed the back-EMF overcharges the DC link |
| C | **Mixed: freewheeling injected into ASC** | Choi & Kim 2022 [7], Choi & Kim 2024 (closed loop, d-axis current feedback with a high-pass filter) [4], Ferrari et al. 2025 [6], Bosch patent [8] | Alternate ASC and freewheeling during the transient to add damping, with the freewheeling time limited to avoid overvoltage |
| D | **Two-phase short as a step** | Chen et al. 2023 [9] | Short two phases first, then all three, timed by the rotor magnet position |
| E | **Choose the switching instant** | Patents [10]; worst-angle study by Lai et al. 2026 [11] | Trigger the ASC at a favourable rotor angle |
| F | **Steer the current into a safe area before the ASC** | Olson et al. 2024 [5] | Use offline flux maps to find the initial currents that keep the ASC transient within demagnetisation and torque bounds, then drive the motor there with flux-vector control before shorting |
| G | **Stored table of fixed patterns** | This project's first study (`docs/project_brief.pdf`) | Look up a pre-computed 4 × 5 µs switching pattern for the operating point, then short |
| H | **Convert an asymmetric fault into a symmetric short** | Welchko et al. 2003 [12] | After a single-phase fault, deliberately apply a three-phase short, which is less severe |
| **V** | **VOLTE** | this repository | Every 1 µs, predict all legal states of the healthy switches, pick the one with the lowest predicted demagnetising current that keeps the DC link ≤ 870 V; hand over to the short after 100 µs |

## 2. Side by side

| | Handles a **failed (stuck) switch**? | Closed loop? | Decision rate | Needs | Reported result | Validated on |
|---|---|---|---|---|---|---|
| A Direct ASC | Yes: it is the standard reaction [3] | No | Hardware, immediate | Nothing | Baseline: the surge it causes is what the others try to reduce | Production hardware (gate drivers rated ASIL-D [1]) |
| B Freewheeling | Yes | No | Immediate | Nothing | Lower current, but overvoltage at high speed [4], [6] | Papers, real motors |
| C FW + ASC | Not stated: the papers describe a controller-initiated safe state | Yes in [4] | Drive control loop | Current sensing; analytic steady-state current [7] or filter tuning [4] | Peak 52 A → 40 A (−23 %) [7]; damping shown at 2,400 rpm [4] | Real motors |
| D Two-phase step | Not stated | Position-triggered | Drive control loop | Rotor position | "Almost no transient current" on a 15 kW rig [9] | Real motor, 15 kW |
| E Timing | Not stated | No | Waits for the angle | Rotor position | Peak depends strongly on the trigger angle [10], [11] | Simulation / patents |
| F Safe area first | No: needs a healthy, controllable inverter to steer the flux before the ASC | Yes | Drive control loop (dSPACE) | Offline flux maps of the motor | Demagnetisation and torque **guaranteed** within bounds for the tested points [5] | Real motor, 35 kW, 1,500 rpm |
| G Stored table | Yes | No | Lookup | Offline table (322 bytes) | 12.7 % lower peak than ASC (nominal, board) | This project, simulated motor |
| H Asym → sym | Yes (single-phase faults) | No | Immediate | Fault detection | Less severe than the asymmetric fault [12] | Paper |
| **V VOLTE** | **Yes: stuck ON, stuck OFF, phase-B sensor fault, using only the 5 healthy switches** | **Yes** | **Every 1 µs; decision in 0.80 µs** | Motor values L, ψ (within about 15 %); an FPGA | **22.9–23.4 % lower** than ASC on average, **11.2–13.5 % below the table**, DC link ≤ 870 V | **FPGA hardware, simulated motor**, 30,000–60,000 rpm |

## 3. Where VOLTE is stronger

1. **Built for a failed switch.** Approaches C, D and F, in the sources we read, start a safe state from a
   *healthy* inverter that the controller can still command fully. Approach F explicitly needs time and a
   controllable inverter to steer the flux before shorting. VOLTE works with one switch stuck ON or OFF and
   only five usable switches, which is the situation where the controller can no longer rely on normal
   modulation.
2. **Re-decides every microsecond.** The published closed-loop methods run inside a normal drive control loop
   (for example a dSPACE controller in [5]). VOLTE predicts all candidate states and decides every 1 µs, in
   0.80 µs, measured by a hardware counter. At 60,000 rpm one electrical period is only 250 µs, so a fast loop
   matters more than at the 1,500–2,400 rpm of the published experiments.
3. **Voltage limit built into every decision.** Freewheeling methods (B, C) must compute a freewheeling time to
   avoid overvoltage. VOLTE rejects any state that would push the DC link above 870 V, every microsecond; on
   the board it never exceeded 870 V, while the stored table reached 909 V.
4. **No offline motor maps.** Approach F needs measured flux maps of the machine. VOLTE needs only L and ψ,
   and tolerates errors of about 15 % in L.
5. **Hardware evidence.** Decisions are bit-exact with the reference model (256/256), latency is measured on
   the chip, and all results and waveforms are in the repository.

## 4. Where other approaches are stronger (honest limits of VOLTE)

1. **Real motors.** The published methods were tested on real 15–35 kW motors. VOLTE has only been tested on
   a simulated motor with assumed values.
2. **Guarantees.** Approach F gives a demagnetisation bound for its tested operating area. VOLTE gives an
   average improvement but no bound. At each condition's single worst fault (the highest short-circuit peak)
   the cut is only 0–14 %, and 0 % in 3 of 8 conditions (simulation, `volte_cases.json`); in a few faults it is
   slightly worse than shorting at once (max 0.76 %, 0.32 % with the margin).
3. **Simplicity and certification.** A direct ASC through the gate driver needs no model, no FPGA and no
   software, and comes in parts rated for ASIL-D. VOLTE adds an FPGA, a motor model and parameters that must
   be kept up to date.
4. **Fault detection.** Gate drivers detect a shorted switch themselves (for example desaturation detection).
   VOLTE assumes the fault is already detected.
5. **Possibly lower transients.** The two-phase method [9] reports almost no transient current on its rig. If
   that holds for a stuck switch at high speed, it could beat VOLTE's 23 %. This has not been tested.

## 5. Why someone would choose VOLTE

Choose VOLTE when **all** of these hold: the motor runs at very high speed (where freewheeling overcharges the
DC link and a plain short gives a large surge), a **power switch itself has failed** so the normal controller
cannot steer the motor, the DC-link limit must hold with margin, and an FPGA is acceptable. In that situation
the sources we found offer a direct short (VOLTE: about 23 % lower peak current on average) or a fixed stored
pattern (VOLTE: 11–13.5 % lower than the table, and it respects the voltage limit where the table does not).

Choose a gate-driver ASC when simplicity and certification matter more than the surge. Choose approach F when
the inverter is still healthy and flux maps are available, and a guaranteed bound is required.

## 6. Same faults, same metric (done)

The freewheeling-by-speed scheme (C) and the two-phase step (D) are now coded into the same C++ model,
adapted to the stuck switch and tuned on training angles (`model/literature.cpp`, `model/motor_fev.cpp`),
and run on the same 3,456 faults per motor. Mean cut and faults worse than the short (simulation):

| Method | First motor (assumed values) | Formula EV motor (published values) |
|---|---|---|
| All switches off 20 µs | 1.2 %, 1,388 worse | 0.1 %, 1,589 worse |
| Freewheel, then short by speed (C) | 2.6 %, 647 worse | 0.1 %, 440 worse |
| Two-phase step (D) | 4.4 %, 203 worse | 0.6 %, 92 worse |
| Stored table (G) | 12.9 %, 115 worse | not run |
| VOLTE robust engine | 22.4 %, 0 worse | 13.0 %, 58 worse (all in the unbalanced condition) |

On the board the robust engine reached 21.3–22.8 % with 1 worse fault on the first motor. See the README §4.3.
Points 2 and 5 of §4 are updated by these results: the robust engine is worse than the short in 1 of
3,456 board faults (first motor), and the two-phase step adapted to a stuck switch reached 4.4 %.

## Sources

1. TI, *UCC5870-Q1 / UCC21710-Q1 application report SLUA963B* (ASC function): https://www.ti.com/document-viewer/lit/html/SLUA963B/GUID-EB676672-3A42-4F46-B00C-410FCDE60426 , datasheet https://ti.com/lit/pdf/SLUSD86
2. Infineon, EiceDRIVER 1EDI3035AS datasheet (secondary-side ASC pin): https://www.mouser.com/datasheet/2/196/Infineon_1EDI3035AS_DataSheet_v01_00_EN-3536855.pdf ; 1EDI3050AS: https://www.infineon.com/part/1EDI3050AS
3. NXP, *Safety concept overview, HV traction inverter*: https://my.avnet.com/wcm/connect/c7840908-f6bd-4df7-a07e-dd380d7f9bdc/nxp-SAFETY-CONCEPT-OVERVIEW-HV-TRACTION-INVERTER.pdf ; TI, *Towards functional safety in traction inverters*: https://www.ti.com/lit/an/sdaa370/sdaa370.pdf
4. J. Choi, Y. Kim, "Discontinuous Active Short Circuit Strategy for Improved Safe State of PMSMs," *IEEE Trans. Transportation Electrification*, vol. 11, no. 1, 2025. https://ieeexplore.ieee.org/document/10496307
5. G. Falk Olson, A. Bojoi, P. Pescetto, S. Ferrari, L. Peretti, G. Pellegrino, "Active Short-Circuit Strategy for PMSMs Enabling Bounded Transient Torque and Demagnetization Current," *IEEE Access*, vol. 12, 2024. https://ieeexplore.ieee.org/document/10630509
6. S. Ferrari, P. Pescetto, G. Pellegrino, "Influence of PMSM Parameters on the Active Open- vs Short-Circuit Fault-Reaction Strategy," IEEE IEMDC 2025. https://ieeexplore.ieee.org/document/11061135
7. J. Choi, Y. Kim, "Active Short Circuit Control Method to Reduce Overcurrent and Oscillation Current in PMSM," *Trans. Korean Inst. Power Electronics*, vol. 27, no. 4, 2022. https://koreascience.or.kr/article/JAKO202223458363137.page
8. Robert Bosch GmbH, "Controller and a method to drive an inverter circuit for a permanent-magnet synchronous motor," US 2017/0353140 A1. https://patents.google.com/patent/US20170353140A1/en
9. S. Chen, X. Hao, C. Gao, Z. Jiang, "An Effective Nontransient Active Short-Circuit Method for PMSM in Electric Vehicles," *IEEE Trans. Industrial Electronics*, vol. 70, no. 4, 2023. https://ieeexplore.ieee.org/document/9782092
10. "Device and method for operating an electric machine," US patent 9,821,661 (switching from idling to ASC at a chosen rotor position). https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9821661
11. L. Lai et al., "Investigation of the Impact of Active Short Circuit on Traction Inverter," IPEC-Nagasaki 2026. https://research.chalmers.se/en/publication/553306
12. B. Welchko, T. Jahns, W. Soong, J. Nagashima, "IPM synchronous machine drive response to symmetrical and asymmetrical short circuit faults," *IEEE Trans. Energy Conversion*, 2003. https://minds.wisc.edu/items/cd7c26cd-bcb8-4333-bb11-7d270d2863a4

Paywalled papers were read at abstract level (and full text where open access, as for [5]); quoted results are
those stated by the authors.
