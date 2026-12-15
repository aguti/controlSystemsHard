#!/usr/bin/env python3
"""Analyses and plots a log of the 'run' mode (lpctl.py rec ... run).

  plot_run.py logs/swing_1.csv [-o logs/swing_1.png]
Only uses the samples under control (state 9 swing, 10 balance, 11 fault, 12 brake).
"""
import argparse
import csv
import math
import numpy as np

CNT_PER_M = 4160 / 0.435
RAD_PER_CNT = 2 * math.pi / 2400
W0 = 10.698


def load(fn):
    r = list(csv.DictReader(open(fn)))
    a = np.array([[int(x[k]) for k in ("t_ms", "pos", "pend", "vref", "vel", "u_x1000", "flags")] for x in r])
    st = a[:, 6] >> 4
    a = a[st >= 9]
    st = a[:, 6] >> 4
    t = (a[:, 0] - a[0, 0]) / 1000.0
    x = a[:, 1] / CNT_PER_M
    phi = a[:, 2] * RAD_PER_CNT
    th = (phi - math.pi + math.pi) % (2 * math.pi) - math.pi
    acc = a[:, 3] / 1000.0
    u = a[:, 5] / 1000.0
    return t, x, phi, th, acc, u, st


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("-o", "--out")
    a = ap.parse_args()
    t, x, phi, th, acc, u, st = load(a.file)
    # amplitude of each half swing (angle from the bottom at the turning points)
    w = np.gradient(phi, t)
    turns = np.where(np.diff(np.sign(w)) != 0)[0]
    amp = [abs(math.degrees(phi[i])) for i in turns if abs(phi[i]) > 0.05]
    E = 0.5 * w ** 2 + W0 ** 2 * (np.cos(th) - 1)
    print(f"time under control: {t[-1]:.1f} s, states: {sorted(set(st.tolist()))}")
    print(f"x: min {x.min()*100:.1f} cm, max {x.max()*100:.1f} cm | duty max {np.abs(u).max():.2f} | requested a max {np.abs(acc).max():.2f} m/s²")
    print("amplitude at the turning points (degrees from the bottom):", " ".join(f"{v:.0f}" for v in amp[:25]))
    last = t > t[-1] - 5
    print(f"last 5 s: mean amplitude {np.mean([abs(math.degrees(phi[i])) for i in turns if t[i] > t[-1]-5]):.1f} deg, "
          f"mean E/(2w0²) {np.mean(E[last])/(2*W0**2):.3f}")
    bal = st == 10
    if bal.any():
        tb = t[bal]
        print(f"balance: first catch at {tb[0]:.2f} s, total time balancing {bal.sum()/500:.1f} s")
        sel = bal & (t > tb[0] + 2)
        if sel.any():
            print(f"  steady state: theta {np.degrees(np.sqrt(np.mean(th[sel]**2))):.2f} deg RMS, x {np.sqrt(np.mean(x[sel]**2))*1000:.1f} mm RMS (mean {np.mean(x[sel])*1000:.1f} mm)")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    f, ax = plt.subplots(5, 1, sharex=True, figsize=(11, 11))
    ax[0].plot(t, np.degrees(th)); ax[0].set_ylabel("theta [deg]\n(0 upright, ±180 down)")
    ax[1].plot(t, x * 100); ax[1].set_ylabel("cart x [cm]")
    for s in (-1, 1):
        ax[1].axhline(s * 21.75, color="r", ls="--", lw=0.8)
        ax[1].axhline(s * 19, color="orange", ls=":", lw=0.8)
    ax[2].plot(t, acc); ax[2].set_ylabel("requested a [m/s²]")
    ax[3].plot(t, u); ax[3].set_ylabel("duty")
    ax[4].plot(t, E / (2 * W0 ** 2)); ax[4].set_ylabel("E / (2 w0²)\n(0 upright, -1 down)"); ax[4].set_xlabel("t [s]")
    for a_ in ax:
        a_.grid(alpha=0.3)
    f.tight_layout()
    out = a.out or a.file.replace(".csv", ".png")
    f.savefig(out, dpi=100)
    print("figure:", out)


if __name__ == "__main__":
    main()
