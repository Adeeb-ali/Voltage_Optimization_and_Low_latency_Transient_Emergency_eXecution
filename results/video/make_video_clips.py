"""Make the demo-video clips from board waveforms (PYNQ-Z2, volte_oc.bit).

Inputs (recorded on the board by jupyter/volte2/capture_video_data.py):
  case78_current.csv      nominal motor, 30,000 rpm, full load, drive, rotor at 60 deg
  table_909V_voltage.csv  unusual_currents fault 134, where the stored table reaches the highest DC-link voltage
Outputs (1080 x 1080, 30 fps): current.mp4, voltage.mp4, bars.png, current.gif
Run: python3 make_video_clips.py   (needs numpy, matplotlib; ffmpeg on PATH or the imageio-ffmpeg package)
"""
import os, shutil, subprocess
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter

HERE = os.path.dirname(os.path.abspath(__file__))
FFMPEG = shutil.which("ffmpeg")
if FFMPEG is None:
    import imageio_ffmpeg
    FFMPEG = imageio_ffmpeg.get_ffmpeg_exe()
plt.rcParams["animation.ffmpeg_path"] = FFMPEG

BG, INK, INK2, GRID = "#191919", "#efefef", "#9c9c9c", "#383838"
VOLTE, TABLE, SHORT, LIMIT = "#338ced", "#e76624", "#9c9c9c", "#eb6263"
FPS, ANIM_S, HOLD_S = 30, 6, 2

plt.rcParams.update({"font.size": 15, "xtick.labelsize": 14, "ytick.labelsize": 14, "font.family": "DejaVu Sans", "text.color": INK,
                     "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
                     "axes.edgecolor": GRID, "figure.facecolor": BG, "axes.facecolor": BG})


def load(name):
    with open(os.path.join(HERE, name)) as f:
        head = f.readline().strip().split(",")
    d = np.loadtxt(os.path.join(HERE, name), delimiter=",", skiprows=1)
    return {h: d[:, i] for i, h in enumerate(head)}


def axes(title, sub, foot="Measured on a PYNQ-Z2 FPGA. Simulated motor, assumed values."):
    fig = plt.figure(figsize=(6, 6), dpi=180)                       # 1080 x 1080 px
    ax = fig.add_axes([0.16, 0.17, 0.78, 0.64])
    fig.text(0.05, 0.93, title, fontsize=21, weight="bold", color=INK)
    fig.text(0.05, 0.905, sub, fontsize=13, color=INK2, va="top")
    fig.text(0.05, 0.02, foot, fontsize=11, color=INK2)
    ax.grid(color=GRID, lw=0.8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    return fig, ax


def animate(fig, t, lines, ends, out):
    """Draw each (line, y) up to frame k; reveal the end labels during the hold."""
    nA, nH = FPS * ANIM_S, FPS * HOLD_S

    def update(k):
        n = max(2, int(len(t) * min(k + 1, nA) / nA))
        for ln, y in lines:
            ln.set_data(t[:n], y[:n])
        for a in ends:
            a.set_visible(k >= nA)
        return [ln for ln, _ in lines] + ends

    FuncAnimation(fig, update, frames=nA + nH, blit=True).save(
        out, writer=FFMpegWriter(fps=FPS, bitrate=5000, codec="libx264", extra_args=["-pix_fmt", "yuv420p"]))
    plt.close(fig)


def current_clip():
    d = load("case78_current.csv")
    t, s, e = d["t_us"], d["demag_short_A"], d["demag_engine_A"]
    fig, ax = axes("Magnet-weakening current", "One fault: 30,000 rpm, full load, rotor at 60°")
    ax.set_xlim(0, t[-1]); ax.set_ylim(0, 1700)
    ax.set_xlabel("Time after the fault (µs)"); ax.set_ylabel("Current (A)")
    l1, = ax.plot([], [], color=SHORT, lw=2.5, label="Short now")
    l2, = ax.plot([], [], color=VOLTE, lw=2.5, label="VOLTE engine")
    ax.legend(loc="upper left", frameon=False, labelcolor=INK)
    i1, i2 = int(np.argmax(s)), int(np.argmax(e))
    a1 = ax.annotate("peak %.0f A" % s[i1], (t[i1], s[i1]), xytext=(8, 6), textcoords="offset points", color=INK, fontsize=15)
    a2 = ax.annotate("peak %.0f A" % e[i2], (t[i2], e[i2]), xytext=(8, 8), textcoords="offset points", color=INK, fontsize=15)
    animate(fig, t, [(l1, s), (l2, e)], [a1, a2], os.path.join(HERE, "current.mp4"))


def voltage_clip():
    d = load("table_909V_voltage.csv")
    keep = d["t_us"] <= 200
    t, vt, ve = d["t_us"][keep], d["vdc_table_V"][keep], d["vdc_engine_V"][keep]
    fig, ax = axes("DC-link voltage", "Another fault (unusual starting current), 30,000 rpm")
    ax.set_xlim(0, t[-1]); ax.set_ylim(780, 940)
    ax.set_xlabel("Time after the fault (µs)"); ax.set_ylabel("Voltage (V)")
    ax.axhline(900, color=LIMIT, ls="--", lw=2)
    ax.text(t[-1], 897, "900 V limit", color=INK, ha="right", va="top", fontsize=14)
    l1, = ax.plot([], [], color=TABLE, lw=2.5, label="Stored table")
    l2, = ax.plot([], [], color=VOLTE, lw=2.5, label="VOLTE engine")
    ax.legend(loc="lower right", frameon=False, labelcolor=INK)
    a1 = ax.annotate("%.0f V" % vt.max(), (t[int(np.argmax(vt))], vt.max()), xytext=(10, 4), textcoords="offset points", color=INK, fontsize=15)
    a2 = ax.annotate("%.0f V" % ve.max(), (t[int(np.argmax(ve))], ve.max()), xytext=(10, -22), textcoords="offset points", color=INK, fontsize=15)
    animate(fig, t, [(l1, vt), (l2, ve)], [a1, a2], os.path.join(HERE, "voltage.mp4"))


def bars():
    # nominal motor, mean over its 432 faults: board results and the roll2 ceiling (results/headroom_all.txt)
    names = ["32-option\nstored table", "VOLTE\nengine", "Best reference\ncontroller found"]
    vals = [12.68, 23.36, 23.98]
    cols = [TABLE, VOLTE, SHORT]
    fig, ax = axes("Average current cut", "Magnet-weakening current vs shorting at once.\nNominal motor, mean over 432 faults",
                   foot="Table and VOLTE: measured on the board.\nReference controller: simulation. Simulated motor, assumed values.")
    ax.grid(False); ax.grid(axis="y", color=GRID, lw=0.8); ax.set_axisbelow(True)
    b = ax.bar(names, vals, color=cols, width=0.6, edgecolor=BG, linewidth=2)
    for r, v in zip(b, vals):
        ax.text(r.get_x() + r.get_width() / 2, v + 0.5, "%.1f %%" % v, ha="center", color=INK, fontsize=18, weight="bold")
    ax.set_ylim(0, 28); ax.set_ylabel("Cut (%)")
    ax.tick_params(axis="x", colors=INK, labelsize=13)
    fig.savefig(os.path.join(HERE, "bars.png"), dpi=180, facecolor=BG)
    plt.close(fig)


def gif():
    src, out = os.path.join(HERE, "current.mp4"), os.path.join(HERE, "current.gif")
    vf = "fps=12,scale=600:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=64[p];[b][p]paletteuse"
    subprocess.run([FFMPEG, "-y", "-loglevel", "error", "-i", src, "-vf", vf, out], check=True)


if __name__ == "__main__":
    current_clip(); voltage_clip(); bars(); gif()
    for f in ("current.mp4", "voltage.mp4", "bars.png", "current.gif"):
        print("%-12s %6.0f kB" % (f, os.path.getsize(os.path.join(HERE, f)) / 1024))
