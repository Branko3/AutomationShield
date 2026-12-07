"""
Grafi korak-odzivov iz step logov v ../data (izpis skice FLOAT_StepResponse).

Zagon:  python plot_koraki.py
Rezultat: ../docs/img/vsi_koraki_navzgor.png in ../docs/img/vsi_koraki_navzdol.png

Odvisnosti: numpy, matplotlib.
"""
import glob
import os
import re

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(HERE, "..", "data")
IMG_DIR = os.path.join(HERE, "..", "docs", "img")

TS = 0.025                  # vzorcenje v logu (s)
MM_PER_PCT = 3.75           # 1 % visine = 3,75 mm
PRE_S = 0.5                 # koliko sekund pred stepom narisemo
SMOOTH_S = 0.3              # okno glajenja za izracun hitrosti (s)
TOP_PCT = 99.0              # graf konca, ko valj doseze vrh
BOTTOM_PCT = 0.5            # graf konca, ko valj doseze dno

COL_T, COL_REF, COL_YFILT, COL_UAPP, COL_STEP, COL_MODE = 0, 1, 4, 6, 7, 8
STEP_COLORS = {5: "tab:green", 10: "tab:orange", 20: "tab:red"}
REF_STYLES = {10: "-", 20: "--", 40: ":"}
REF_NAMES = {10: "polna 10 %", 20: "črtkana 20 %", 40: "pikčasta 40 %"}


def load_log(path):
    """Vrne tabelo vrstic t_ms,ref,r,y_raw,y_filt,u_ctrl,u_app,step,mode."""
    rows = []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if re.match(r"^\d+,", line):
                parts = line.strip().split(",")
                if len(parts) == 9:
                    rows.append([float(p) for p in parts])
    return np.array(rows)


def smooth(x, seconds):
    n = max(1, int(round(seconds / TS)) | 1)
    padded = np.pad(x, n // 2, mode="edge")
    return np.convolve(padded, np.ones(n) / n, mode="valid")


def find_steps(log):
    """Poisce stepe z zamrznjenim regulatorjem (mode 1) in vrne seznam odsekov za risanje."""
    steps = []
    mode, step = log[:, COL_MODE], log[:, COL_STEP]
    i = 0
    while i < len(log):
        if mode[i] == 1 and step[i] != 0:
            start = i
            while i < len(log) and mode[i] == 1 and step[i] == step[start]:
                i += 1
            steps.append(cut_step(log, start, i))
        else:
            i += 1
    return steps


def cut_step(log, start, end):
    value = log[start, COL_STEP]
    y = log[:, COL_YFILT]
    reached = np.where((y[start:end] >= TOP_PCT) if value > 0 else (y[start:end] <= BOTTOM_PCT))[0]
    stop = start + reached[0] + 1 if len(reached) else end
    t_ms = log[:, COL_T]
    first = int(np.searchsorted(t_ms, t_ms[start] - PRE_S * 1000.0))
    t = (t_ms[first:stop] - t_ms[start]) / 1000.0
    y_seg = y[first:stop]
    # hitrost racunamo na enakomerni mrezi 25 ms, ker je log pred stepom redkejsi
    t_grid = np.arange(t[0], t[-1], TS)
    speed = np.gradient(smooth(np.interp(t_grid, t, y_seg), SMOOTH_S), t_grid)
    return {
        "step": value,
        "ref": log[start, COL_REF],
        "t": t,
        "y": y_seg,
        "t_speed": t_grid,
        "speed": speed,
        "u": log[first:stop, COL_UAPP],
        "fan": float(np.median(log[start:end, COL_UAPP])),
        "fan_before": float(log[max(start - 1, 0), COL_UAPP]),
        "t_end": float(t[-1]),
        "reached_end": len(reached) > 0,
    }


def plot_steps(steps, direction, path):
    title_steps = "+5, +10, +20 %" if direction > 0 else "-5, -10, -20 %"
    word = "NAVZGOR" if direction > 0 else "NAVZDOL"
    fig, (ax_y, ax_v, ax_u) = plt.subplots(3, 1, figsize=(12, 10), sharex=True,
                                           gridspec_kw={"height_ratios": [3, 2, 1.3]})
    for s in sorted(steps, key=lambda s: (s["ref"], abs(s["step"]))):
        color = STEP_COLORS.get(int(abs(s["step"])), "gray")
        style = REF_STYLES.get(int(round(s["ref"])), "-")
        label = f"ref {s['ref']:.0f} %, {s['step']:+.0f} % (vent. {s['fan']:.0f} %)"
        ax_y.plot(s["t"], s["y"], color=color, linestyle=style, label=label)
        ax_v.plot(s["t_speed"], s["speed"], color=color, linestyle=style)
        ax_u.plot(s["t"], s["u"], color=color, linestyle=style)

    refs = ", ".join(f"{REF_NAMES[r]}" for r in sorted(REF_NAMES))
    ax_y.set_title(f"Vsi koraki {word} ({title_steps})\n(barva: velikost koraka, črta: referenca – {refs})")
    ax_y.set_ylabel("višina [%]")
    ax_y.set_ylim(-5, 105)
    ax_y.legend(fontsize=8, ncol=3)
    ax_v.set_ylabel("hitrost [%/s]")
    ax_v.axhline(0, color="gray", linewidth=0.8)
    ax_v.secondary_yaxis("right", functions=(lambda v: v * MM_PER_PCT, lambda v: v / MM_PER_PCT)
                         ).set_ylabel("hitrost [mm/s]")
    ax_u.set_ylabel("moč ventilatorja\nu_app [%]")
    ax_u.set_ylim(0, 70)
    ax_u.set_xlabel("čas od začetka koraka [s]")
    for ax in (ax_y, ax_v, ax_u):
        ax.axvline(0, color="black", linewidth=0.8)
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def print_table(steps):
    """Tabela za docs/meritve.md: najvecja hitrost in cas do vrha / dna."""
    print("| Referenca [%] | Step [%] | Ventilator pred stepom [%] | Ventilator med stepom [%] | Najvecja hitrost [%/s] | Cas do vrha / dna [s] |")
    print("|---|---|---|---|---|---|")
    for s in sorted(steps, key=lambda s: (s["step"] < 0, s["ref"], abs(s["step"]))):
        peak = s["speed"][np.argmax(np.abs(s["speed"]))]
        time_to_end = f"{s['t_end']:.1f}" if s["reached_end"] else "ni dosegel"
        print(f"| {s['ref']:.0f} | {s['step']:+.0f} | {s['fan_before']:.1f} | {s['fan']:.1f} | {peak:.0f} | {time_to_end} |")


def main():
    steps = []
    for path in sorted(glob.glob(os.path.join(DATA_DIR, "step_*.txt"))):
        found = find_steps(load_log(path))
        print(f"{os.path.basename(path)}: {len(found)} stepov")
        steps += found
    print_table(steps)
    os.makedirs(IMG_DIR, exist_ok=True)
    plot_steps([s for s in steps if s["step"] > 0], +1, os.path.join(IMG_DIR, "vsi_koraki_navzgor.png"))
    plot_steps([s for s in steps if s["step"] < 0], -1, os.path.join(IMG_DIR, "vsi_koraki_navzdol.png"))
    print("Slike zapisane v", os.path.normpath(IMG_DIR))


if __name__ == "__main__":
    main()
