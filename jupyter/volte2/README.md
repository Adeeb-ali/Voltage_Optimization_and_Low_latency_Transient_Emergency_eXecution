# VOLTE — PYNQ-Z2 board folder (optimisation build)

Copy this folder to `~/jupyter_notebooks/` on the PYNQ-Z2, open **`volte_optimisation_test.ipynb`** in Jupyter and run all
cells (Cell → Run All). With `STRIDE = 1` (all 432 faults per condition) the whole notebook takes about 45 minutes; set
`STRIDE = 4` in the first cell for a run of about 12 minutes.

| File | What it is |
|---|---|
| `volte_oc.bit`, `volte_oc.hwh` | **Use this.** Overlay (timing-fixed, WNS +0.512 ns); the driver loads it by default |
| `volte.bit`, `volte.hwh` | First build of the same overlay: virtual motor + VOLTE engine (stuck ON / stuck OFF) + latency monitor, 100 MHz, WNS +0.042 ns |
| `volte_driver.py` | Python driver: register maps, fixed-point formats, run / replay / latency |
| `volte_optimisation_test.ipynb` | Replay, all fault types, safety margin, table comparison, noise / delay, sensor margin, engine not told the motor values, inductance sweep |
| `volte_board_test.ipynb` | The original board test (replay, one fault in detail, full sweep, latency) |
| `volte_cases.json` | 8 conditions × 432 faults with the simulation reference results |
| `golden_replay.csv` | 256 state packets + the decisions the C++ engine gives for them |
| `board_run_stride1/` | Results of the full board run: JSON files, the executed notebook and the plot |
| `board_run/` | An earlier quick run (`STRIDE = 4`) |

Address map: `volte_vmotor_0` 0x4000_0000, `volte_engine_axis_0` 0x4001_0000, `axi_gpio_0` (latency) 0x4120_0000,
`axi_gpio_1` (clear) 0x4121_0000. The driver finds the IP blocks by type, so it also works with other address maps.

Notes
* PYNQ 2.5 runs Python 3.6: `math.remainder` is not available, so the notebook wraps angles with `x - 2*pi*round(x/(2*pi))`.
* PYNQ 2.5 does not set FCLK0 from the `.hwh`; the driver sets 100 MHz after loading the overlay.
* Loading an overlay needs root: run the notebook from Jupyter, which runs as root.
* If a run ever times out, re-create `Volte()` (this reloads the bitstream and resets the hardware).

Full results: `../../results/board_results_optimisation.md`.
