"""Board test of the robust engine (run from Jupyter in the volte2 folder, robust bitstream loaded).

For every condition and all 432 faults it runs, on the virtual motor:
  short   : short at once
  old     : plain engine (nmod 1, margin J/512), NOT told the motor values
  robust  : robust engine (nmod 3, margin J/1024), NOT told the motor values
and prints cut, faults worse than the short (and by how much), highest DC-link voltage and latency.
Writes robust_board_results.json.

usage (Jupyter):  %run robust_board_test.py            all 8 conditions
                  %run robust_board_test.py nominal L_minus20
                  %run robust_board_test.py --cases volte_cases_fev.json nominal   (second motor)
Every fault is also written to robust_board_<cases>_<condition>.csv.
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


def main(argv):
    path = "volte_cases.json"
    if "--cases" in argv:
        i = argv.index("--cases"); path = argv[i + 1]; argv = argv[:i] + argv[i + 2:]
    names = argv
    tag = path.replace("volte_cases", "").replace(".json", "").strip("_") or "first_motor"
    vol = Volte(BIT)
    if not vol.robust:
        raise RuntimeError("%s has no robust-engine registers; build and load the robust bitstream" % BIT)
    cases = load_cases(path)
    out = {}
    print("%-18s %-8s %8s %7s %10s %9s" % ("condition", "engine", "cut", "worse", "max worse", "max Vdc"))
    for cond in cases["conditions"]:
        if names and cond["name"] not in names:
            continue
        t0 = time.time()
        ps, res = [], {"old": ([], []), "robust": ([], [])}
        vol.clear_latency()
        csv = open("robust_board_%s_%s.csv" % (tag, cond["name"]), "w")
        csv.write("fault,rpm,load,mode,theta_deg,short_peak_A,old_peak_A,old_vmax_V,robust_peak_A,robust_vmax_V,"
                  "old_cut_percent,robust_cut_percent\n")
        for i, k in enumerate(cond["cases"]):
            m = meas_for(k)
            ps.append(vol.run(cond, k, MODE_OPEN, 0, log=False)["pk"])
            row = []
            for name, nmod, relsh in (("old", 1, 9), ("robust", 3, 10)):
                r = vol.run(cond, k, MODE_CLOSED, log=False, meas=m, nmod=nmod, relsh=relsh, told=False)
                res[name][0].append(r["pk"]); res[name][1].append(r["vmax"]); row += [r["pk"], r["vmax"]]
            s0 = ps[-1]
            csv.write("%d,%.0f,%.2f,%s,%.1f,%.3f,%.3f,%.2f,%.3f,%.2f,%.3f,%.3f\n" % (
                i, k["rpm"], k["load"], "drive" if k["mode"] > 0 else "brake", math.degrees(k["theta"]) % 360,
                s0, row[0], row[1], row[2], row[3], 100 * (s0 - row[0]) / s0, 100 * (s0 - row[2]) / s0))
        csv.close()
        out[cond["name"]] = {}
        for name in ("old", "robust"):
            s = summarise(ps, *res[name])
            out[cond["name"]][name] = s
            print("%-18s %-8s %7.2f%% %7d %9.2f%% %8.1fV" % (cond["name"], name, s["cut"], s["worse"], s["max_worse"], s["vmax"]))
        out[cond["name"]]["latency"] = vol.latency()
        out[cond["name"]]["seconds"] = time.time() - t0
    json.dump(out, open("robust_board_results_%s.json" % tag, "w"), indent=1, default=float)
    print("latency (last condition):", vol.latency())
    print("written robust_board_results_%s.json and the per-fault CSV files" % tag)


if __name__ == "__main__":
    main(sys.argv[1:])
