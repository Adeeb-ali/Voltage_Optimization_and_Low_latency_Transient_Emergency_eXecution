"""Square summary video (1080 x 1080, 30 fps, 39 s) from board data in this repository.
Writes results/video/volte_summary.mp4 (and the clips in results/video/summary_build/).
Make the README GIF with:
  ffmpeg -i volte_summary.mp4 -vf "fps=8,scale=540:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer:bayer_scale=4" volte_summary.gif
usage: python3 results/video/make_summary_video.py   (needs matplotlib and imageio-ffmpeg)"""
import csv
import os
import subprocess

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.image as mpimg
from matplotlib.animation import FuncAnimation, FFMpegWriter
import imageio_ffmpeg

FF = imageio_ffmpeg.get_ffmpeg_exe()
plt.rcParams["animation.ffmpeg_path"] = FF
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(HERE, "summary_build")
os.makedirs(OUT, exist_ok=True)
FPS, S = 30, 10.8  # 1080 px at dpi 100
BG, TEXT, TEXT2 = "#0f1724", "#f5f7fa", "#a9b4c2"
BLUE, ORANGE, GRID = "#338ced", "#e76624", "#2a3546"
plt.rcParams.update({"font.family": "DejaVu Sans"})


CONSOLE = [
    ("xilinx@pynq:~$ sudo python3 robust_board_test.py", "#7ee787"),
    ("condition          engine        cut   worse", "#a9b4c2"),
    ("nominal            robust     22.62%       0", "#f5f7fa"),
    ("hot_magnets        robust     22.71%       0", "#f5f7fa"),
    ("L_minus20          robust     21.34%       1", "#f5f7fa"),
    ("unusual_currents   robust     22.75%       0", "#f5f7fa"),
    ("combined           robust     22.74%       0", "#f5f7fa"),
    ("latency: last 77, max 82 cycles  (0.77 / 0.82 us)", "#338ced"),
]


def card(name, lines, img=None, img_box=None, console=False):
    """lines: list of (y, text, size, color, weight)"""
    fig = plt.figure(figsize=(S, S), dpi=100, facecolor=BG)
    if console:
        ax = fig.add_axes([0.07, 0.2, 0.86, 0.4], facecolor="#06090f")
        ax.set_xticks([]); ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_color("#2a3546")
        for i, (t, col) in enumerate(CONSOLE):
            ax.text(0.03, 0.9 - i * 0.115, t, transform=ax.transAxes, family="DejaVu Sans Mono", fontsize=17, color=col, va="center")
        fig.text(0.93, 0.185, "PYNQ-Z2 board output (excerpt), robust engine", ha="right", fontsize=13, color=TEXT2)
    for y, t, size, col, w in lines:
        fig.text(0.5, y, t, ha="center", va="center", fontsize=size, color=col, weight=w, wrap=True)
    if img:
        ax = fig.add_axes(img_box)
        ax.imshow(mpimg.imread(img))
        ax.axis("off")
    path = os.path.join(OUT, name + ".png")
    fig.savefig(path, facecolor=BG)
    plt.close(fig)
    return path


def still_clip(png, seconds, name):
    out = os.path.join(OUT, name + ".mp4")
    subprocess.run([FF, "-y", "-loglevel", "error", "-loop", "1", "-i", png, "-t", str(seconds), "-r", str(FPS),
                    "-vf", "scale=1080:1080,fade=t=in:st=0:d=0.4,fade=t=out:st=%.2f:d=0.4" % (seconds - 0.4),
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", out], check=True)
    return out


def waveform_clip(name):
    r = list(csv.DictReader(open(os.path.join(REPO, "jupyter/volte2/board_run_robust/one_fault_current.csv"))))
    t = [float(x["t_us"]) for x in r]
    ys = [float(x["demag_short_A"]) for x in r]
    yr = [float(x["demag_robust_A"]) for x in r]
    fig = plt.figure(figsize=(S, S), dpi=100, facecolor=BG)
    fig.text(0.5, 0.93, "One fault, measured on the FPGA board", ha="center", fontsize=30, color=TEXT, weight="bold")
    fig.text(0.5, 0.885, "30,000 rpm · full load · rotor at 60°", ha="center", fontsize=20, color=TEXT2)
    ax = fig.add_axes([0.13, 0.27, 0.82, 0.55], facecolor=BG)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(TEXT2)
    ax.tick_params(colors=TEXT2, labelsize=16)
    ax.set_xlim(0, t[-1]); ax.set_ylim(0, 1750)
    ax.yaxis.grid(True, color=GRID); ax.set_axisbelow(True)
    ax.set_xlabel("Time after the fault (µs)", color=TEXT2, fontsize=18)
    ax.set_ylabel("Demagnetising current (A)", color=TEXT2, fontsize=18)
    ax.axvspan(0, 100, color=GRID, zorder=0)
    ax.text(50, 60, "engine\nactive", ha="center", color=TEXT2, fontsize=14)
    ls, = ax.plot([], [], color=ORANGE, lw=4)
    lr, = ax.plot([], [], color=BLUE, lw=4)
    t1 = fig.text(0.13, 0.17, "", fontsize=26, color=ORANGE, weight="bold")
    t2 = fig.text(0.13, 0.115, "", fontsize=26, color=BLUE, weight="bold")
    t3 = fig.text(0.5, 0.045, "", ha="center", fontsize=17, color=TEXT2)
    n_draw, n_hold = 7 * FPS, 4 * FPS
    ks, kr = max(range(len(ys)), key=lambda i: ys[i]), max(range(len(yr)), key=lambda i: yr[i])

    def update(f):
        m = min(len(t), int(len(t) * min(1.0, (f + 1) / n_draw)))
        ls.set_data(t[:m], ys[:m]); lr.set_data(t[:m], yr[:m])
        if m > ks:
            t1.set_text("Short at once (industry default): 1,506 A")
        if m >= len(t) - 1:
            t2.set_text("VOLTE robust engine: 677 A  (55 % lower)")
            t3.set_text("A favourable fault. Mean over 3,456 faults: 22.4 % lower.")
        return ls, lr, t1, t2, t3

    out = os.path.join(OUT, name + ".mp4")
    FuncAnimation(fig, update, frames=n_draw + n_hold, blit=False).save(
        out, writer=FFMpegWriter(fps=FPS, bitrate=6000, codec="libx264", extra_args=["-pix_fmt", "yuv420p"]),
        savefig_kwargs={"facecolor": BG})
    plt.close(fig)
    return out


def main():
    clips = []
    clips.append(still_clip(card("c1", [
        (0.62, "An inverter switch fails", 46, TEXT, "bold"),
        (0.545, "at 30,000 rpm.", 46, TEXT, "bold"),
        (0.43, "Short the motor at once, and the current surge\ncan demagnetise its magnets.", 24, TEXT2, "normal"),
        (0.30, "Can an FPGA do better in under a microsecond?", 26, BLUE, "bold"),
    ]), 4.5, "s1"))
    clips.append(waveform_clip("s2"))
    clips.append(still_clip(card("c3", [
        (0.86, "Every 1 µs, the FPGA:", 36, TEXT, "bold"),
        (0.76, "predicts every switch state of the healthy legs", 22, TEXT2, "normal"),
        (0.715, "checks each one with 3 motor models", 22, TEXT2, "normal"),
        (0.67, "and steers the flux down before shorting", 22, TEXT2, "normal"),
        (0.13, "Decision in 0.82 µs on a PYNQ-Z2 (Zynq-7020)", 28, BLUE, "bold"),
        (0.08, "hardware counter · fault detection not included", 17, TEXT2, "normal"),
    ], console=True), 6, "s3"))
    clips.append(still_clip(card("c4", [
        (0.9, "Against published methods", 36, TEXT, "bold"),
        (0.85, "same 3,456 faults per motor · simulation", 20, TEXT2, "normal"),
        (0.2, "VOLTE robust: 22.4 % lower (first motor), 13.0 % (Formula EV motor)", 18, TEXT, "normal"),
        (0.155, "Best published method adapted to a stuck switch: 4.4 % and 0.6 %", 18, TEXT2, "normal"),
    ], img=os.path.join(REPO, "results/img/cut_by_method.png"), img_box=[0.03, 0.26, 0.94, 0.52]), 7, "s4"))
    clips.append(still_clip(card("c5", [
        (0.72, "Safe when the motor values are wrong", 31, TEXT, "bold"),
        (0.6, "1 of 3,456 faults worse than the short", 34, BLUE, "bold"),
        (0.545, "(by 0.16 %, on the board)", 22, TEXT2, "normal"),
        (0.42, "Earlier engine: 30 faults worse, up to 2.2 %", 24, TEXT2, "normal"),
        (0.3, "Board matches simulation within 0.02 points", 24, TEXT2, "normal"),
    ]), 5.5, "s5"))
    clips.append(still_clip(card("c6", [
        (0.68, "VOLTE", 64, TEXT, "bold"),
        (0.6, "FPGA safe-shutdown engine for high-speed motors", 24, TEXT2, "normal"),
        (0.47, "Code, results and every fault as CSV on GitHub:", 22, TEXT, "normal"),
        (0.425, "github.com/Adeeb-ali", 26, BLUE, "bold"),
        (0.25, "Motors are simulated on the FPGA; no real motor was tested.", 18, TEXT2, "normal"),
        (0.215, "Independent student project, not affiliated with any F1 team.", 18, TEXT2, "normal"),
        (0.12, "Adeeb Ali", 26, TEXT, "bold"),
    ]), 5, "s6"))
    lst = os.path.join(OUT, "list.txt")
    with open(lst, "w") as f:
        for c in clips:
            f.write("file '%s'\n" % c)
    final = os.path.join(HERE, "volte_summary.mp4")
    subprocess.run([FF, "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", lst, "-c:v", "libx264",
                    "-pix_fmt", "yuv420p", "-r", str(FPS), "-movflags", "+faststart", final], check=True)
    print(final)


if __name__ == "__main__":
    main()
