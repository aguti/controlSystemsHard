#!/usr/bin/env python3
"""Respuesta en frecuencia aceleración del carro -> ángulo del péndulo (colgando), por senos escalonados.

Requiere el carro centrado (x = 0, p. ej. tras 'home'). Para cada frecuencia manda 'sine A f', registra
y calcula por lock-in la amplitud y fase del ángulo y de la aceleración real del carro respecto a la pedida.

  sweep.py -o logs/sweep_1.csv            # mide y guarda la tabla
  sweep.py --plot logs/sweep_1.csv        # sólo dibuja
"""
import argparse
import csv
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from lpctl import open_port, send, read_lines  # noqa: E402

CNT_PER_M = 4160 / 0.435
RAD_PER_CNT = 2 * math.pi / 2400
W0, B, C = 10.698, -10.304, 0.1676
FREQS = [2, 3, 4, 5, 6, 7, 8, 9, 10, 10.5, 11, 11.5, 12, 13, 14, 15, 16, 18, 20, 23, 26, 30]


def lockin(t, y, f):
    c = np.exp(-2j * np.pi * f * t)
    return 2 * np.mean((y - y.mean()) * c)


def measure(s, f, dur_ms):
    A = min(4.0, 0.008 * (2 * math.pi * f) ** 2)
    send(s, f"sinems {dur_ms}")
    s.reset_input_buffer()
    send(s, f"sine {A:.3f} {f}")
    rows = []
    for l in read_lines(s, dur_ms / 1000 + 0.8):
        if l.startswith("D,"):
            p = l.split(",")
            if len(p) == 8:
                rows.append([int(v) for v in p[1:]])
        elif l.startswith(("S,", "X,")):
            print("  aviso:", l)
    r = np.array(rows, float)
    t = r[:, 0] / 1000
    m = (t > 1.0) & (t < dur_ms / 1000 - 0.3)          # régimen permanente
    a_cmd = r[:, 3] / 1000
    x = r[:, 1] / CNT_PER_M
    phi = r[:, 2] * RAD_PER_CNT
    dt = np.median(np.diff(t))
    from scipy.signal import savgol_filter
    a_real = savgol_filter(x, 11, 3, deriv=2, delta=dt)
    za = lockin(t[m], a_cmd[m], f)
    zr = lockin(t[m], a_real[m], f)
    zp = lockin(t[m], phi[m], f)
    return A, zr / za, zp / za, abs(zp), r


def model_hanging(f):
    s = 2j * np.pi * f
    return -B / (s * s + C * s + W0 * W0)          # phi / a  (rad por m/s^2)


def plot(fn):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    d = list(csv.DictReader(open(fn)))
    f = np.array([float(x["f"]) for x in d])
    G = np.array([complex(x["G_re"]) + 1j * float(x["G_im"]) for x in d])   # phi / a_real
    H = np.array([complex(x["H_re"]) + 1j * float(x["H_im"]) for x in d])   # a_real / a_cmd
    fm = np.linspace(1.5, 32, 400)
    Gm = model_hanging(fm)
    fig, ax = plt.subplots(3, 1, figsize=(9, 10), sharex=True)
    ax[0].semilogy(fm, np.abs(Gm), "k--", label="modelo rígido")
    ax[0].semilogy(f, np.abs(G), "o-", label="medido")
    ax[0].set_ylabel("|phi / a_real| [rad/(m/s²)]"); ax[0].legend()
    ax[1].plot(fm, np.degrees(np.angle(Gm)), "k--")
    ax[1].plot(f, np.degrees(np.angle(G)), "o-"); ax[1].set_ylabel("fase phi/a_real [deg]")
    ax[2].plot(f, np.abs(H), "o-", label="|a_real/a_pedida|")
    ax[2].plot(f, np.degrees(np.angle(H)) / 100, "s-", label="fase/100 [deg]")
    ax[2].set_ylabel("lazo interno"); ax[2].legend(); ax[2].set_xlabel("f [Hz]")
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    out = fn.replace(".csv", ".png")
    fig.savefig(out, dpi=100)
    print("figura:", out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", "--out", default="logs/sweep.csv")
    ap.add_argument("--plot")
    ap.add_argument("--dur", type=int, default=4000)
    ap.add_argument("--port", default="/dev/ttyACM0")
    a = ap.parse_args()
    if a.plot:
        plot(a.plot)
        return
    s = open_port(a.port, 460800)
    send(s, "pset runlog 2")
    out = []
    print(f"{'f':>5} {'A':>5} | {'|a_r/a_c|':>9} {'fase':>7} | {'|phi/a_r|':>9} {'fase':>7} {'modelo':>9} {'fase':>7} | {'amp phi':>8}")
    for f in FREQS:
        A, H, Gc, amp, _ = measure(s, f, a.dur)
        G = Gc / H                       # phi / a_real
        Gm = model_hanging(f)
        print(f"{f:5.1f} {A:5.2f} | {abs(H):9.3f} {math.degrees(np.angle(H)):7.1f} | {abs(G):9.5f} {math.degrees(np.angle(G)):7.1f} "
              f"{abs(Gm):9.5f} {math.degrees(np.angle(Gm)):7.1f} | {math.degrees(amp):6.2f}°", flush=True)
        out.append((f, A, H.real, H.imag, G.real, G.imag))
        time.sleep(1.5)
    with open(a.out, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["f", "A", "H_re", "H_im", "G_re", "G_im"])
        w.writerows(out)
    print("tabla:", a.out)
    plot(a.out)


if __name__ == "__main__":
    main()
