# Demo video: clips and on-screen text

Square video, 1080 × 1080, 30 fps, about 40 s. All plot clips come from board waveforms recorded on the PYNQ-Z2 with
`volte_oc.bit` (`jupyter/volte2/capture_video_data.py`); rebuild them with `python3 make_video_clips.py`.

| Time | Clip | On-screen text |
|---|---|---|
| 0–3 s | Last frame of `current.mp4` (freeze frame) | An inverter switch fails at 30,000 rpm. Which shutdown is safest? |
| 3–12 s | `current.mp4` | Short now: 1,506 A. VOLTE: 651 A. Small line: *One fault. Average over 3,456 faults: 23 % lower.* |
| 12–20 s | `voltage.mp4` | Another fault: the stored table reaches 909 V. VOLTE stays at 870 V. Limit: 900 V |
| 20–28 s | Board shot, then the Jupyter screen | Decision in 0.8 µs on a PYNQ-Z2. Small line: *fault detection not included* |
| 28–38 s | `bars.png` | VOLTE reaches 95–97 % of the best reference controller found |
| 38–41 s | Name and link | Simulated motor, assumed values. Code on GitHub |

## Where each number comes from

| Number | Source |
|---|---|
| 1,506 A / 651 A | Nominal fault case 78 (30,000 rpm, full load, drive, rotor 60°), `case78_current.csv`, `capture_summary.json` |
| 909 V / 870 V | `unusual_currents` fault 134, the highest of the 4 faults where the stored table passes 900 V, `table_909V_voltage.csv` |
| 23 % average | Board run, all 8 conditions: 22.9–23.4 % (`results/board_results_optimisation.md`) |
| 0.8 µs | Latency monitor: 80 cycles at 100 MHz, stuck-ON fault (`capture_summary.json`) |
| 12.7 / 23.4 / 24.0 % | Nominal motor: stored table and VOLTE on the board; reference controller `roll2` in simulation (`results/headroom_all.txt`) |
| 95–97 % | Engine cut divided by the reference controller's cut, over the 8 conditions: 94.5–97.4 % |

## Things to keep honest

- Case 78 is a favourable angle (57 % cut on this fault). Always show the 23 % average next to it.
- In fault 134 VOLTE keeps the voltage under the limit, but its peak current (1,591 A) is higher than the stored table's
  (1,492 A); both are below shorting at once (1,774 A). The voltage clip shows the voltage limit only; don't use it to claim
  a lower current.
- The motor is simulated with assumed values. Say "simulated motor", never "F1 system".
- The 0.8 µs is the engine's decision time; detecting the fault is not included.
