"""Board test of the robust engine (run from Jupyter in the volte2 folder, robust bitstream loaded).

For every condition and all 432 faults it runs, on the virtual motor:
  short   : short at once
  old     : plain engine (nmod 1, margin J/512), NOT told the motor values
  robust  : robust engine (nmod 3, margin J/1024), NOT told the motor values
and prints cut, faults worse than the short (and by how much), highest DC-link voltage and latency.
Writes robust_board_results.json.

usage (Jupyter):  %run robust_board_test.py            all 8 conditions
                  %run robust_board_test.py nominal L_minus20
"""
import sys, json, math, time
from volte_driver import *

BIT = "volte_robust.bit"


def _wrap(x):
    return x - 2 * math.pi * round(x / (2 * math.pi))


def meas_for(k):
    return dict(angle_err_deg=math.degrees(_wrap(k["theta_meas"] - k["theta"])))


def summarise(pk_short, pk, vmax):
    n = len(pk)
    cut = sum((s - p) / s for s, p in zip(pk_short, pk)) / n
    worse = [(p - s) / s for s, p in zip(pk_short, pk) if p > s * 1.0001]
    return dict(cut=100 * cut, worse=len(worse), max_worse=100 * max(worse) if worse else 0.0, vmax=max(vmax))


def main(names):
    vol = Volte(BIT)
    if not vol.robust:
        raise RuntimeError("%s has no robust-engine registers; build and load the robust bitstream" % BIT)
    cases = load_cases()
    out = {}
    print("%-18s %-8s %8s %7s %10s %9s" % ("condition", "engine", "cut", "worse", "max worse", "max Vdc"))
    for cond in cases["conditions"]:
        if names and cond["name"] not in names:
            continue
        t0 = time.time()
        ps, res = [], {"old": ([], []), "robust": ([], [])}
        vol.clear_latency()
        for k in cond["cases"]:
            m = meas_for(k)
            ps.append(vol.run(cond, k, MODE_OPEN, 0, log=False)["pk"])
            for name, nmod, relsh in (("old", 1, 9), ("robust", 3, 10)):
                r = vol.run(cond, k, MODE_CLOSED, log=False, meas=m, nmod=nmod, relsh=relsh, told=False)
                res[name][0].append(r["pk"]); res[name][1].append(r["vmax"])
        out[cond["name"]] = {}
        for name in ("old", "robust"):
            s = summarise(ps, *res[name])
            out[cond["name"]][name] = s
            print("%-18s %-8s %7.2f%% %7d %9.2f%% %8.1fV" % (cond["name"], name, s["cut"], s["worse"], s["max_worse"], s["vmax"]))
        out[cond["name"]]["latency"] = vol.latency()
        out[cond["name"]]["seconds"] = time.time() - t0
    json.dump(out, open("robust_board_results.json", "w"), indent=1, default=float)
    print("latency (last condition):", vol.latency())
    print("written robust_board_results.json")


if __name__ == "__main__":
    main(sys.argv[1:])
