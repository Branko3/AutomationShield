"""
Identifikacija modela valja iz APRBS testov (ukaz a2 v skici FLOAT_StepResponse).

Zagon:  python ident_aprbs.py ../data/aprbs_*.txt
        Poleg izpisa parametrov zapise sliko ../docs/img/aprbs_ident.png (meritev proti modelu).
Vhod:   logi v formatu t_ms,ref,r,y_raw,y_filt,u_ctrl,u_app,step,mode; uporabijo se vrstice z mode = 4.
Model:  G(s) = K / ( s (tau1 s + 1)(tau2 s + 1) ), vhod: ventilator [%] okoli lebdenja, izhod: visina [%].
        tau2 = K u0 / (2 g) in beta = g / (K u0)^2 (zveza iz clanka Takacs et al., IFAC 2020),
        torej sta prosta samo K in tau1; u0 je povprecni ventilator med APRBS (lebdenje).
Metoda: podatki se razrezejo na okna po 3 s (prekrivanje pol okna). V vsakem oknu so zacetna stanja
        in odmik lebdenja linearni parametri (najmanjsi kvadrati), K in tau1 pa poiscemo z least_squares.

Odvisnosti: numpy, scipy.
"""
import os
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.linalg import expm
from scipy.optimize import least_squares

TS = 0.025                       # vzorcenje v logu (s)
HEIGHT_M = 0.00375               # 1 % visine = 3,75 mm
G_PCT = 9.81 / HEIGHT_M          # tezni pospesek v %/s^2 (2616)
WINDOW_S = 3.0
WINDOW = int(WINDOW_S / TS)      # 120 vzorcev
HOP = WINDOW // 2

COL_T, COL_YRAW, COL_UAPP, COL_MODE = 0, 3, 6, 8


def load_aprbs(path):
    """Vrne seznam odsekov (y_raw, u_app), kjer je mode = 4 brez prekinitev."""
    rows = []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if re.match(r"^\d+,", line):
                parts = line.strip().split(",")
                if len(parts) == 9:
                    rows.append([float(p) for p in parts])
    log = np.array(rows)
    segments, start = [], None
    for i in range(len(log) + 1):
        in_aprbs = i < len(log) and log[i, COL_MODE] == 4
        if in_aprbs and start is None:
            start = i
        elif not in_aprbs and start is not None:
            seg = log[start:i]
            dt = np.median(np.diff(seg[:, COL_T])) / 1000.0
            if abs(dt - TS) > 0.005:
                print(f"Opozorilo: {path}: vzorcenje {dt * 1000:.0f} ms namesto 25 ms, odsek preskocen")
            elif len(seg) >= WINDOW:
                segments.append((seg[:, COL_YRAW], seg[:, COL_UAPP]))
            start = None
    return segments


def discrete_model(gain, tau1, u0):
    """ZOH diskretizacija modela v prostoru stanj x = [dh, dh', dv]."""
    tau2 = gain * u0 / (2.0 * G_PCT)
    A = np.array([[0, 1, 0], [0, -1 / tau2, 1 / tau2], [0, 0, -1 / tau1]])
    B = np.array([[0], [0], [gain / tau1]])
    M = np.zeros((4, 4))
    M[:3, :3] = A * TS
    M[:3, 3:] = B * TS
    E = expm(M)
    return E[:3, :3], E[:3, 3]


def simulate(Ad, Bd, x0, u):
    x, out = np.array(x0, dtype=float), np.empty(len(u))
    for k, uk in enumerate(u):
        out[k] = x[0]
        x = Ad @ x + Bd * uk
    return out


def window_residual(Ad, Bd, y, u, u0):
    """Odstopanje modela v enem oknu; zacetna stanja in odmik lebdenja sta resena z najmanjsimi kvadrati."""
    du = u - u0
    basis = np.column_stack([
        simulate(Ad, Bd, [1, 0, 0], np.zeros(len(u))),   # zacetna visina
        simulate(Ad, Bd, [0, 1, 0], np.zeros(len(u))),   # zacetna hitrost valja
        simulate(Ad, Bd, [0, 0, 1], np.zeros(len(u))),   # zacetna hitrost zraka
        simulate(Ad, Bd, [0, 0, 0], np.ones(len(u))),    # odmik lebdenja
    ])
    forced = simulate(Ad, Bd, [0, 0, 0], du)
    params, *_ = np.linalg.lstsq(basis, y - forced, rcond=None)
    return y - forced - basis @ params


def all_windows(segments):
    windows = []
    for y, u in segments:
        for start in range(0, len(y) - WINDOW + 1, HOP):
            windows.append((y[start:start + WINDOW], u[start:start + WINDOW]))
    return windows


def residuals(theta, windows, u0):
    Ad, Bd = discrete_model(theta[0], theta[1], u0)
    return np.concatenate([window_residual(Ad, Bd, y, u, u0) for y, u in windows])


def fit(windows, u0):
    best = None
    for gain0 in (3.0, 4.5, 6.0):
        for tau0 in (0.3, 0.7, 1.2):
            result = least_squares(residuals, [gain0, tau0], args=(windows, u0),
                                   bounds=([0.5, 0.05], [20.0, 5.0]))
            if best is None or result.cost < best.cost:
                best = result
    return best


def plot_fit(tests, gain, tau1, u0, path):
    """Za vsak test: visina in ventilator; model je izracunan po oknih (zacetna stanja iz najmanjsih kvadratov)."""
    Ad, Bd = discrete_model(gain, tau1, u0)
    fig, axes = plt.subplots(2, len(tests), figsize=(5 * len(tests), 6), sharex=True, squeeze=False)
    for col, (name, segments) in enumerate(tests):
        y, u = segments[0]
        t = np.arange(len(y)) * TS
        model = np.full(len(y), np.nan)
        for start in range(0, len(y) - WINDOW + 1, WINDOW):
            sl = slice(start, start + WINDOW)
            model[sl] = y[sl] - window_residual(Ad, Bd, y[sl], u[sl], u0)
        ax_y, ax_u = axes[0, col], axes[1, col]
        ax_y.plot(t, y, color="0.65", lw=0.8, label="meritev")
        ax_y.plot(t, model, color="C3", lw=1.3, label="model")
        ax_y.set_title(name)
        ax_y.set_ylabel("višina [%]")
        ax_y.grid(alpha=0.3)
        ax_u.plot(t, u, color="C0", lw=1)
        ax_u.set_ylabel("ventilator u_app [%]")
        ax_u.set_xlabel("čas [s]")
        ax_u.grid(alpha=0.3)
    axes[0, 0].legend(loc="upper right")
    fig.suptitle(f"APRBS: meritev in model (K = {gain:.2f}, τ1 = {tau1:.3f} s); model po oknih 3 s")
    fig.tight_layout()
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main(paths):
    segments = []
    tests = []
    for path in paths:
        found = load_aprbs(path)
        print(f"{path}: {len(found)} odsekov APRBS")
        segments += found
        if found:
            tests.append((os.path.basename(path).replace(".txt", ""), found))
    if not segments:
        print("Ni podatkov APRBS (mode = 4). Naredi test z ukazom a2 v FLOAT_StepResponse.")
        return
    u0 = float(np.mean(np.concatenate([u for _, u in segments])))
    windows = all_windows(segments)
    best = fit(windows, u0)
    gain, tau1 = best.x
    tau2 = gain * u0 / (2 * G_PCT)
    beta = G_PCT / (gain * u0) ** 2
    rms = np.sqrt(2 * best.cost / sum(len(y) for y, _ in windows))

    print(f"\nOken: {len(windows)} po {WINDOW_S:.0f} s")
    print(f"Lebdenje u0 = {u0:.1f} %  (povprecni ventilator med APRBS)")
    print(f"K    = {gain:.2f} %/s na 1 % ventilatorja")
    print(f"tau1 = {tau1:.3f} s   (ventilator)")
    print(f"tau2 = {tau2:.3f} s   (valj, izracun)")
    print(f"beta = {beta:.3f} 1/%   (izracun)")
    print(f"Napaka fita (rms) = {rms:.3f} %")
    print(f"K/tau1 = {gain / tau1:.2f} 1/s^2   (to razmerje je bolje dolocljivo kot K in tau1 posebej)")
    img = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "img", "aprbs_ident.png")
    plot_fit(tests, gain, tau1, u0, os.path.normpath(img))
    print(f"G(s) = {gain:.2f} / ( s (({tau1:.3f}) s + 1)({tau2:.3f} s + 1) ) = "
          f"{gain / (tau1 * tau2):.1f} / ( s (s + {1 / tau1:.2f})(s + {1 / tau2:.1f}) )")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    main(sys.argv[1:])
