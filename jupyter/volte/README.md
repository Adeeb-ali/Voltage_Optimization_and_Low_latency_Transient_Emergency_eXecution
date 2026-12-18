# VOLTE — PYNQ-Z2 board folder

Copy this folder to `~/jupyter_notebooks/` on the PYNQ-Z2, open **`volte_board_test.ipynb`** in Jupyter and run all cells
(Cell → Run All). The whole notebook takes about 8 minutes; set `RUN_ALL = False` in section 4b for a 1-minute run.
The notebook in this repository contains the outputs of the board run.

| File | What it is |
|---|---|
| `volte.bit`, `volte.hwh` | Overlay: virtual motor + VOLTE engine + latency monitor (100 MHz, timing met) |
| `volte_driver.py` | Python driver: register maps, fixed-point formats, run / replay / latency |
| `volte_board_test.ipynb` | The hardware test: replay bit-exactness, one fault in detail, full sweep, latency |
| `volte_cases.json` | 8 conditions × 432 faults with the simulation reference results |
| `golden_replay.csv` | 256 state packets + the decisions the C++ engine gives for them |
| `results_board*.{json,csv}` | Written by the notebook (section 6) |

Use from your own code:

```python
from volte_driver import *
vol = Volte()                                     # loads volte.bit, sets FCLK0 = 100 MHz
cases = load_cases()
cond = cases["conditions"][0]; k = cond["cases"][0]
r = vol.run(cond, k, MODE_CLOSED)                 # VOLTE engine on the virtual motor
print(r["pk"], r["vmax"], vol.latency())          # peak demag current, max Vdc, engine latency
```

Notes
* The driver finds the IP blocks by type, so it works with the GUI block design (`design_1`) and the scripted one (`volte`).
* `angle_error_3deg` / `combined`: the on-chip virtual motor reports the true rotor angle, so these conditions run
  on the board without the 3° measurement error that the simulation includes.
* PYNQ 2.5 does not set FCLK0 from the `.hwh`; the driver sets 100 MHz after loading the overlay.
* If a run ever times out, re-create `Volte()` (this reloads the bitstream and resets the hardware).
