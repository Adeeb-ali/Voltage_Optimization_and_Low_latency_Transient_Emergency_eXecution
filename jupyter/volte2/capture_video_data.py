"""Record board waveforms for the demo video (run from Jupyter in the volte2 folder).
Writes video/case78_current.csv and video/table_909V_voltage.csv, plus video/capture_summary.json."""
import os, json, math
import numpy as np
from volte_driver import *

def _wrap(x):
    return x - 2 * math.pi * round(x / (2 * math.pi))

def meas_for(k):
    return dict(angle_err_deg=math.degrees(_wrap(k["theta_meas"] - k["theta"])))

def write_csv(path, cols, header):
    n = min(len(c) for c in cols)
    with open(path, "w") as f:
        f.write(header + "\n")
        for i in range(n):
            f.write(",".join("%.4f" % c[i] for c in cols) + "\n")

os.makedirs("video", exist_ok=True)
vol = Volte("volte_oc.bit")
cases = load_cases()
by = {c["name"]: c for c in cases["conditions"]}
summary = {}

# 1. nominal fault case 78: short now vs engine
cond = by["nominal"]; k = cond["cases"][78]
s = vol.run(cond, k, MODE_OPEN, 0, log=True)
tb = vol.run(cond, k, MODE_OPEN, k["table_opt"], log=True)
e = vol.run(cond, k, MODE_CLOSED, log=True, meas=meas_for(k))
dm = lambda r: np.maximum(0.0, -r["id"])
write_csv("video/case78_current.csv", [s["t_us"], dm(s), dm(tb), dm(e), s["vdc"], tb["vdc"], e["vdc"]],
          "t_us,demag_short_A,demag_table_A,demag_engine_A,vdc_short_V,vdc_table_V,vdc_engine_V")
summary["case78"] = dict(rpm=k.get("rpm"), theta_deg=math.degrees(k["theta"]), pk_short=s["pk"], pk_table=tb["pk"],
                         pk_engine=e["pk"], vmax_engine=e["vmax"], vmax_table=tb["vmax"])

# 2. unusual_currents: the fault where the stored table reaches the highest DC-link voltage
cond = by["unusual_currents"]
vt = [vol.run(cond, k, MODE_OPEN, k["table_opt"], log=False)["vmax"] for k in cond["cases"]]
j = int(np.argmax(vt)); k = cond["cases"][j]
s = vol.run(cond, k, MODE_OPEN, 0, log=True)
tb = vol.run(cond, k, MODE_OPEN, k["table_opt"], log=True)
e = vol.run(cond, k, MODE_CLOSED, log=True, meas=meas_for(k))
write_csv("video/table_909V_voltage.csv", [s["t_us"], tb["vdc"], e["vdc"], dm(s), dm(tb), dm(e)],
          "t_us,vdc_table_V,vdc_engine_V,demag_short_A,demag_table_A,demag_engine_A")
summary["unusual_max_table_v"] = dict(case=j, w=k["w"], theta_deg=math.degrees(k["theta"]), vmax_table=tb["vmax"],
                                      vmax_engine=e["vmax"], pk_short=s["pk"], pk_table=tb["pk"], pk_engine=e["pk"],
                                      table_over_900=int(sum(v > 900 for v in vt)))
summary["latency"] = vol.latency()
json.dump(summary, open("video/capture_summary.json", "w"), indent=1, default=float)
print(json.dumps(summary, indent=1, default=float))
