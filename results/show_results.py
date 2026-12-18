#!/usr/bin/env python3
"""Print the VOLTE board results as terminal tables: before (first board build) vs now (optimisation build).
usage: python3 results/show_results.py        (run from VOLTE_repo)"""
import json, os, re, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
J = lambda p: json.load(open(os.path.join(ROOT, p)))
OLD = {r["name"]: r for r in J("jupyter/volte/results_board.json")["results"]}
NEW = J("jupyter/volte2/board_run_stride1/results_optimisation.json")
R = NEW["results"]
SM = J("jupyter/volte2/board_run_stride1/results_sensor_margin.json")["results"]
BL = J("jupyter/volte2/board_run_stride1/results_blind.json")
by = lambda rows: {r["cond"]: r for r in rows}
ON, ONM, OFF = by(R["top_on"]), by(R["top_on_margin"]), by(R["top_off"])
SR, SRM, RAW = by(SM["sensor_recon"]), by(SM["sensor_recon_margin"]), by(SM["sensor_raw"])
CONDS = [r["cond"] for r in R["top_on"]]

H = open(os.path.join(ROOT, "results/headroom_all.txt")).read()
CEIL = {}
sec = H.split("tmax 100 us")[1].split("headroom:")[0]
for m in re.finditer(r"\[(\w+)\] 432 cases[^\n]*\n((?:  [^\n]*\n)*)", sec):
    r = re.search(r"roll2\s+cut\s+([\d.]+)", m.group(2))
    if r:
        CEIL[m.group(1)] = float(r.group(1))

USE_COLOR = sys.stdout.isatty()
G = (lambda s: "\033[32m" + s + "\033[0m") if USE_COLOR else (lambda s: s)
Y = (lambda s: "\033[33m" + s + "\033[0m") if USE_COLOR else (lambda s: s)
B = (lambda s: "\033[1m" + s + "\033[0m") if USE_COLOR else (lambda s: s)
ANSI = re.compile(r"\033\[[0-9;]*m")
vis = lambda s: len(ANSI.sub("", s))


def table(title, head, rows, align=None):
    n = len(head)
    align = align or ["<"] + [">"] * (n - 1)
    wd = [max(vis(str(r[i])) for r in [head] + rows) for i in range(n)]
    pad = lambda s, i: (str(s) + " " * (wd[i] - vis(str(s)))) if align[i] == "<" else (" " * (wd[i] - vis(str(s))) + str(s))
    line = lambda l, m, r: l + m.join("─" * (w + 2) for w in wd) + r
    print("\n" + B(title))
    print(line("┌", "┬", "┐"))
    print("│" + "│".join(" " + pad(B(h), i) + " " for i, h in enumerate(head)) + "│")
    print(line("├", "┼", "┤"))
    for r in rows:
        if r is None:
            print(line("├", "┼", "┤")); continue
        print("│" + "│".join(" " + pad(c, i) + " " for i, c in enumerate(r)) + "│")
    print(line("└", "┴", "┘"))


def delta(new, old, unit="", better="up", fmt="%+.2f"):
    d = new - old
    if abs(d) < 1e-9:
        return "same"
    good = (d > 0) == (better == "up")
    s = (fmt % d) + unit
    return G(s + " ✓") if good else Y(s)


print(B("VOLTE on the PYNQ-Z2: before (first board build, 2026-12-18) vs now (optimisation build, 2026-12-19)"))
print("All board numbers: 432 faults per condition, on the on-chip virtual motor.")

# 1. hardware
table("1. Hardware", ["", "Before", "Now", "Change"], [
    ["Timing slack WNS", "+0.041 ns", "+0.512 ns", G("12x more margin ✓")],
    ["Hold slack WHS", "+0.008 ns", "+0.051 ns", G("+0.043 ns ✓")],
    ["Engine latency, stuck ON", "82 cycles (0.82 µs)", "80 cycles (0.80 µs)", G("-2 cycles ✓")],
    ["Engine latency, stuck OFF", "not supported", "89 cycles (0.89 µs)", G("new ✓")],
    ["Replay bit-exact", "256 / 256", NEW["replay_bit_exact"].replace("/", " / "), "same"],
    ["LUTs", "27,043 (50.8 %)", "28,165 (52.9 %)", Y("+2.1 pt")],
    ["DSP48", "145 (65.9 %)", "155 (70.5 %)", Y("+4.6 pt (still < 80 %)")],
    ["BRAM", "0.5 (0.4 %)", "0.5 (0.4 %)", "same"],
    ["Fault types on the board", "1", "3", G("+2 ✓")],
])

# 2. stuck ON vs table
rows = []
for c in CONDS:
    o, n = OLD[c], ON[c]
    rows.append([c, "%.2f %%" % o["engine_cut"], "%.2f %%" % n["cut"], "%.2f %%" % n["table_cut"],
                 "%.2f %%" % n["eng_vs_table"], "%d (%.2f %%)" % (o["worse"], o["worst"]),
                 "%d (%.2f %%)" % (ONM[c]["worse"], ONM[c]["max_worse"]), delta(-ONM[c]["worse"], -o["worse"], "", fmt="%+d")])
table("2. Top switch stuck ON (engine vs stored table; 'now' worse cases use the J/512 = 0.195 % safety margin)",
      ["Condition", "Cut before", "Cut now", "Table cut", "Engine < table", "Worse before", "Worse now", "Fewer worse"], rows)
print("   Cut is unchanged on purpose (same engine decisions). angle_error / combined now include the real angle error.")
print("   Total worse-than-short faults: %d before -> %s now; worst case %.2f %% -> %.2f %%." % (
    sum(OLD[c]["worse"] for c in CONDS), G(str(sum(ONM[c]["worse"] for c in CONDS))),
    max(OLD[c]["worst"] for c in CONDS), max(ONM[c]["max_worse"] for c in CONDS)))

# 3. new fault types
rows = []
for c in CONDS:
    rows.append([c, "%.2f %% / %d" % (OFF[c]["cut"], OFF[c]["worse"]),
                 "%.2f %% / %d (%.2f %%)" % (SR[c]["cut"], SR[c]["worse"], SR[c]["max_worse"]),
                 "%.2f %% / %d (%.2f %%)" % (SRM[c]["cut"], SRM[c]["worse"], SRM[c]["max_worse"]),
                 "%.2f %% / %d (%.2f %%)" % (RAW[c]["cut"], RAW[c]["worse"], RAW[c]["max_worse"])])
table("3. New fault types on the board (cut / worse (max worse)); before: not tested on the board",
      ["Condition", "Stuck OFF", "Sensor, reconstr.", "Sensor, reconstr. + margin", "Sensor, raw"], rows)

# 4. ceiling
rows = [[c, "%.2f %%" % CEIL[c], "%.2f %%" % ON[c]["cut"], "%.1f %%" % (100 * ON[c]["cut"] / CEIL[c]),
         "%.2f pt" % (CEIL[c] - ON[c]["cut"])] for c in CONDS if c in CEIL]
table("4. Ceiling test (best any controller can do, 100 µs) - new", ["Condition", "Ceiling", "Engine", "Share of ceiling", "Gap"], rows)
print("   No controller reaches 25 %: the brief's 25 % came from a simpler motor where fixed patterns alone gave 25 %;")
print("   here the best fixed pattern of all 6,561 gives only 12.94 %.")

# 5. not told
bl = by(BL["blind"])
rows = [[c, "%.2f %% (max %.2f %%)" % (ON[c]["cut"], ON[c]["max_worse"]),
         ("%.2f %% (max %.2f %%)" % (bl[c]["cut"], bl[c]["max_worse"])),
         G("OK") if bl[c]["cut"] >= 20 and bl[c]["max_worse"] <= 2 else Y("fails a minimum")] for c in bl]
table("5. Engine NOT told the motor values (keeps nominal L, psi) - new", ["Condition", "Told", "Not told", "Verdict"], rows)

# 5b. inductance sweep
LS = J("jupyter/volte2/board_run_stride1/results_Lsweep.json")
rows = [[b["cond"].replace("L ", "").replace("+0 %", "0 %"), "%.2f %% (max %.2f %%)" % (t["cut"], t["max_worse"]),
         "%.2f %% (max %.2f %%)" % (b["cut"], b["max_worse"]), "%d (max %.2f %%)" % (m["worse"], m["max_worse"]),
         G("OK") if b["cut"] >= 20 and b["max_worse"] <= 2 else Y("fails a minimum")]
        for t, b, m in zip(LS["Lsweep_told"], LS["Lsweep_blind"], LS["Lsweep_blind_m"])]
table("5b. Inductance sweep, nominal motor (engine told vs NOT told the true L) - new",
      ["True L", "Told", "Not told", "Not told + margin: worse", "Verdict"], rows)
print("   The engine needs the inductance to within about 15 %.")

# 6. targets
table("6. Targets from the brief", ["Measure", "Target (min / excellent)", "Before", "Now", "Status"], [
    ["Average cut", "20 % / 25 %", "22.9 - 23.5 %", "22.9 - 23.4 %", "minimum (25 % above ceiling)"],
    ["Engine vs table", "equal / 10 % lower", "11.2 - 13.5 %", "11.2 - 13.5 %", G("excellent")],
    ["Decision time", "20 / 10 µs", "0.82 µs", "0.80 µs", G("excellent, faster")],
    ["vs short now", "≤ 2 % / never worse", "max 0.76 %", "max 0.32 % (margin)", G("minimum, 2.4x better")],
    ["DC link", "900 V", "870 V", "870 V", G("excellent")],
    ["Fault types", "1 / 3", "1", "3", G("minimum -> excellent")],
    ["Board use", "fits / < 80 % DSP", "65.9 % DSP", "70.5 % DSP", G("excellent")],
    ["Timing slack", "met", "+0.041 ns", "+0.512 ns", G("12x more margin")],
], align=["<", "<", "<", "<", "<"])
print()
