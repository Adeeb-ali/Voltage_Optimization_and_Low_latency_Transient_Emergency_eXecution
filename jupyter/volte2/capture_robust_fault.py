"""One fault on the board (robust bitstream): short at once against the robust engine.
Writes board_run_robust/one_fault_current.csv (1 us samples) and one_fault_current.txt (the fault).
Fault: first motor, nominal condition, case 78 (30,000 rpm, full load, drive, rotor at 60 deg).
usage: sudo python3 capture_robust_fault.py   (or %run in Jupyter)"""
import math
import os
from volte_driver import *

os.makedirs("board_run_robust", exist_ok=True)
vol = Volte("volte_robust.bit")
cond = {c["name"]: c for c in load_cases()["conditions"]}["nominal"]
k = cond["cases"][78]
s = vol.run(cond, k, MODE_OPEN, 0, log=True)
e = vol.run(cond, k, MODE_CLOSED, log=True, nmod=3, relsh=10, told=False)
n = min(len(s["t_us"]), len(e["t_us"]))
with open("board_run_robust/one_fault_current.csv", "w") as f:
    f.write("t_us,demag_short_A,demag_robust_A,vdc_short_V,vdc_robust_V\n")
    for i in range(n):
        f.write("%.2f,%.3f,%.3f,%.2f,%.2f\n" % (s["t_us"][i], max(0.0, -s["id"][i]), max(0.0, -e["id"][i]),
                                                s["vdc"][i], e["vdc"][i]))
with open("board_run_robust/one_fault_current.txt", "w") as f:
    f.write("Nominal, %.0f rpm, load %.0f %%, %s, rotor %.0f deg: peak %.0f A -> %.0f A (%.1f %% lower), max Vdc %.0f V"
            % (k["rpm"], 100 * k["load"], "drive" if k["mode"] > 0 else "brake", math.degrees(k["theta"]),
               s["pk"], e["pk"], 100 * (s["pk"] - e["pk"]) / s["pk"], e["vmax"]))
print(open("board_run_robust/one_fault_current.txt").read())
