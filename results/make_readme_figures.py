"""Figures for the README, drawn from result files in this repository.

  results/img/cut_by_method.png    cut by method, both motors (simulation, mean of 8 conditions),
                                   faults worse than shorting written on each bar
  results/img/cut_vs_angle.png     robust engine cut against rotor angle, both motors (board)
  docs/img/fault_current.png       one fault on the board: short now against the robust engine

usage: python3 results/make_readme_figures.py      (from the repository root)
"""
import csv
import os
import re
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

BLUE, ORANGE, GREY = "#257de0", "#f47230", "#9c9c9c"
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
BOARD = "jupyter/volte2/board_run_robust"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": TEXT2, "axes.labelcolor": TEXT, "xtick.color": TEXT2,
                     "ytick.color": TEXT2, "axes.spines.top": False, "axes.spines.right": False})


def first_motor_methods():
    rows = defaultdict(list)
    for line in open("results/literature_rivals.txt"):
        m = re.match(r"(\S+)\s+(.+?)\s+(-?[\d.]+)%\s+(\d+)\s+(\d+)", line)
        if m:
            rows[m.group(2)].append((float(m.group(3)), int(m.group(4))))
    return {k: (sum(c for c, _ in v) / len(v), sum(w for _, w in v)) for k, v in rows.items()}


def fev_methods():
    rows = defaultdict(list)
    for r in csv.DictReader(open("results/fev_motor/summary.csv")):
        rows[r["method"]].append((float(r["cut_percent"]), int(r["faults_worse_than_short"])))
    return {k: (sum(c for c, _ in v) / len(v), sum(w for _, w in v)) for k, v in rows.items()}


def cut_by_method():
    a, b = first_motor_methods(), fev_methods()
    methods = [("All switches off 20 µs", "all off (freewheel 20 us)", "all off 20 us"),
               ("Freewheel, then short\nby speed (2025)", "speed threshold (2025)", "freewheel then short by speed (2025)"),
               ("Stepwise two-phase\nshort (2022)", "stepwise short (2022)", "stepwise two-phase short (2022)"),
               ("Stored table\n(32 patterns)", "stored table (32 opt.)", None),
               ("VOLTE robust", "VOLTE robust engine", "VOLTE robust engine")]
    fig, ax = plt.subplots(figsize=(10.5, 4.4), dpi=150)
    wbar, gap = 0.38, 0.04
    for i, (label, ka, kb) in enumerate(methods):
        for j, (src, key, col) in enumerate(((a, ka, BLUE), (b, kb, ORANGE))):
            x = i + (j - 0.5) * (wbar + gap)
            if key is None:
                ax.text(x, 0.4, "not run", ha="center", va="bottom", color=TEXT2, fontsize=8, rotation=90)
                continue
            cut, worse = src[key]
            ax.bar(x, max(cut, 0.0), wbar, color=col, edgecolor="white", linewidth=2)
            ax.text(x, max(cut, 0.0) + 0.4, "%.1f %%\n%d\nworse" % (cut, worse), ha="center", va="bottom",
                    color=TEXT, fontsize=7.5, linespacing=1.1)
    ax.set_xticks(range(len(methods)))
    ax.set_xticklabels([m[0] for m in methods], fontsize=9)
    ax.set_ylabel("Cut in peak demagnetising current\nvs shorting at once (%)")
    ax.set_ylim(0, 28)
    ax.yaxis.grid(True, color=GRID)
    ax.set_axisbelow(True)
    ax.legend(handles=[Patch(color=BLUE, label="First motor (assumed values)"),
                       Patch(color=ORANGE, label="Formula EV motor (published values)")],
              frameon=False, loc="upper left", fontsize=9)
    ax.set_title("Simulation, mean of 8 conditions × 432 faults; worse = faults above shorting at once (of 3,456)",
                 fontsize=9, color=TEXT2, loc="left")
    fig.tight_layout()
    fig.savefig("results/img/cut_by_method.png")
    plt.close(fig)


def angle_means(path):
    s = defaultdict(list)
    for r in csv.DictReader(open(path)):
        s[round(float(r["theta_deg"])) % 360].append(float(r["robust_cut_percent"]))
    xs = sorted(s)
    return xs, [sum(s[x]) / len(s[x]) for x in xs], [min(s[x]) for x in xs]


def cut_vs_angle():
    fig, ax = plt.subplots(figsize=(9, 3.8), dpi=150)
    for name, col, label in (("first_motor", BLUE, "First motor"), ("fev", ORANGE, "Formula EV motor")):
        path = os.path.join(BOARD, "robust_board_%s_nominal.csv" % name)
        if not os.path.exists(path):
            continue
        xs, mean, low = angle_means(path)
        ax.plot(xs, mean, color=col, linewidth=2, label=label + ": mean of 12 faults")
        ax.plot(xs, low, color=col, linewidth=1, linestyle="--", label=label + ": lowest of 12")
    ax.axhline(0, color=TEXT2, linewidth=0.8)
    ax.set_xlim(0, 355)
    ax.set_ylim(-2, 58)
    ax.legend(frameon=False, fontsize=8, loc="upper right", ncol=2)
    ax.set_xticks(range(0, 361, 60))
    ax.set_xlabel("Rotor angle at the fault (electrical degrees)")
    ax.set_ylabel("Robust engine cut (%)")
    ax.yaxis.grid(True, color=GRID)
    ax.set_axisbelow(True)
    ax.set_title("Board, nominal condition, 12 faults per angle (3 speeds × 2 loads × drive/brake)",
                 fontsize=9, color=TEXT2, loc="left")
    fig.tight_layout()
    fig.savefig("results/img/cut_vs_angle.png")
    plt.close(fig)


def fault_current():
    path = os.path.join(BOARD, "one_fault_current.csv")
    if not os.path.exists(path):
        return
    r = list(csv.DictReader(open(path)))
    t = [float(x["t_us"]) for x in r]
    fig, ax = plt.subplots(figsize=(9, 3.6), dpi=150)
    for key, col, label in (("demag_short_A", ORANGE, "Short at once"), ("demag_robust_A", BLUE, "VOLTE robust engine")):
        y = [float(x[key]) for x in r]
        ax.plot(t, y, color=col, linewidth=2)
        k = max(range(len(y)), key=lambda i: y[i])
        ax.annotate("%s: peak %.0f A" % (label, y[k]), (t[k], y[k]), xytext=(8, 6), textcoords="offset points",
                    color=TEXT, fontsize=9)
    ax.axvspan(0, 100, color=GRID, zorder=0)
    ax.text(50, ax.get_ylim()[1] * 0.04, "engine active (100 µs)", ha="center", color=TEXT2, fontsize=8)
    ax.set_xlabel("Time after the fault (µs)")
    ax.set_ylabel("Demagnetising current, max(0, −i_d) (A)")
    ax.yaxis.grid(True, color=GRID)
    ax.set_axisbelow(True)
    ax.set_ylim(0, max(float(x["demag_short_A"]) for x in r) * 1.18)
    meta = open(path.replace(".csv", ".txt")).read().strip() if os.path.exists(path.replace(".csv", ".txt")) else ""
    meta = meta.replace(" -> ", " → ").split(": peak")[0]
    ax.set_title("Board (PYNQ-Z2), first motor, one fault: " + meta, fontsize=9, color=TEXT2, loc="left")
    fig.tight_layout()
    fig.savefig("docs/img/fault_current.png")
    plt.close(fig)


if __name__ == "__main__":
    os.makedirs("results/img", exist_ok=True)
    cut_by_method()
    cut_vs_angle()
    fault_current()
    print("figures written")
