#!/usr/bin/env python3
"""Generates every figure of the report from the rig logs (logs/) and the simulation (tools/sim/).
Run from the project root:

    python3 doc/figs/make_figs.py          # all figures
    python3 doc/figs/make_figs.py cmp      # simulation vs. rig comparisons only
    python3 doc/figs/make_figs.py push     # disturbance rejection figures only

Figures are written to doc/figs/*.pdf. Their labels are in Spanish because the report is in Spanish.
"""
import csv
import glob
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy import signal
from scipy.signal import savgol_filter

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OUT = os.path.join(ROOT, "doc", "figs")
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, os.path.join(ROOT, "tools", "sim"))
os.chdir(ROOT)

from plot_run import load as load_run  # noqa: E402

CNT_PER_M = 4160 / 0.435
RAD_PER_CNT = 2 * math.pi / 2400

# Plain colour palette, consistent across the whole report
C1, C2, C3, C4, CG = "#1f5aa6", "#d0612a", "#2f8f5b", "#8a4fa3", "#777777"
plt.rcParams.update({
    "font.family": "serif", "font.size": 9, "axes.titlesize": 9, "axes.labelsize": 9,
    "legend.fontsize": 8, "xtick.labelsize": 8, "ytick.labelsize": 8,
    "axes.grid": True, "grid.alpha": 0.3, "axes.spines.top": False, "axes.spines.right": False,
    "lines.linewidth": 1.1, "savefig.bbox": "tight", "figure.dpi": 150,
})
W1, W2 = 6.3, 3.1   # page width and half page width (inches)


def save(fig, name):
    fig.savefig(os.path.join(OUT, name))
    plt.close(fig)
    print("  ", name)


def load_raw(fn):
    r = list(csv.DictReader(open(fn)))
    a = np.array([[int(x[k]) for k in ("t_ms", "pos", "pend", "vref", "vel", "u_x1000", "flags")] for x in r], float)
    return a


# ---------------------------------------------------------------- 1. homing
def fig_homing():
    fig, ax = plt.subplots(2, 1, figsize=(W1, 3.6), sharex=False)
    a = load_raw("logs/ohome_2.csv")
    t = a[:, 0] / 1000
    ax[0].plot(t, a[:, 5] / 1000, color=C1)
    ax[0].set_ylabel("duty")
    ax[0].set_title("(a) Homing en lazo abierto, sin encoder: secuencia por tiempos")
    for x0, lab in [(0.1, "busca A"), (2.4, "A$\\to$B"), (4.9, "B$\\to$A"), (7.2, "centra")]:
        ax[0].text(x0, 0.36, lab, fontsize=7.5, color=CG)
    ax[0].set_ylim(-0.45, 0.45)
    a = load_raw("logs/home_2.csv")
    t = a[:, 0] / 1000
    ax[1].plot(t, a[:, 1] / CNT_PER_M * 100, color=C1, label="posición $x$")
    ax[1].axhline(0, color=CG, lw=0.6)
    ax[1].set_ylabel("$x$ [cm]")
    ax[1].set_xlabel("t [s]")
    ax2 = ax[1].twinx()
    ax2.plot(t, a[:, 3], color=C2, lw=0.8, ls="--", label="consigna de velocidad")
    ax2.set_ylabel("$v_{ref}$ [cuentas/s]", color=C2)
    ax2.grid(False)
    ax[1].set_title("(b) Homing con encoder: tope 1, separación, tope 2, separación y centrado")
    h1, l1 = ax[1].get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax[1].legend(h1 + h2, l1 + l2, loc="lower right")
    fig.tight_layout()
    save(fig, "homing.pdf")


# ---------------------------------------------------------------- 2. travel
def fig_travel():
    r = list(csv.DictReader(open("logs/travel_10.csv")))
    c = np.array([int(x["cycle"]) for x in r])
    l1 = np.array([int(x["lim1_trip"]) for x in r])
    l2 = np.array([int(x["lim2_trip"]) for x in r])
    travel = np.array([int(x["travel"]) for x in r])
    fig, ax = plt.subplots(1, 2, figsize=(W1, 2.3))
    ax[0].plot(c, l1 + 2080, "o-", color=C1, ms=3, label="LIM1 (+2080)")
    ax[0].plot(c, l2 - 2080, "s-", color=C2, ms=3, label="LIM2 ($-$2080)")
    ax[0].set_xlabel("ciclo")
    ax[0].set_ylabel("posición de disparo [cuentas]")
    ax[0].legend()
    ax[0].set_title("Repetibilidad de cada final")
    ax[1].bar(c, travel - 4160, color=C3)
    ax[1].set_xlabel("ciclo")
    ax[1].set_ylabel("recorrido $-$ 4160 [cuentas]")
    ax[1].set_title(f"Recorrido: media {travel.mean():.1f}, desv. {travel.std(ddof=1):.1f} cuentas")
    fig.tight_layout()
    save(fig, "travel.pdf")


# ---------------------------------------------------------------- 3. cart identification
def cart_sim(params, t, p, u):
    K, tau, u0 = params
    x, v = p[0], 0.0
    out = np.empty_like(p)
    dt, j, tt = 0.0005, 0, t[0]
    for i in range(len(t)):
        while tt < t[i]:
            ui = u[max(j, 0)]
            ue = ui - u0 * np.sign(v) if abs(v) > 1 else (np.sign(ui) * max(abs(ui) - u0, 0))
            v += dt * (K * ue - v) / tau
            if abs(v) < 1 and abs(ui) <= u0:
                v = 0.0
            x += dt * v
            tt += dt
        j = i
        out[i] = x
    return out


def fig_id_cart():
    from params import K_CART, TAU_CART, U0_CART
    fig, ax = plt.subplots(1, 2, figsize=(W1, 2.6))
    cols = plt.cm.viridis(np.linspace(0.05, 0.85, 5))
    for k, d in enumerate([0.15, 0.2, 0.3, 0.4, 0.5]):
        a = load_raw(f"logs/id_cart_{d}.csv")
        t, p, u = a[:, 0] / 1000, a[:, 1], a[:, 5] / 1000
        m = t < 0.9
        t, p, u = t[m], p[m], u[m]
        s = cart_sim((K_CART, TAU_CART, U0_CART), t, p, u)
        ax[0].plot(t, (p - p[0]) / CNT_PER_M * 100, color=cols[k], label=f"u = {d}")
        ax[0].plot(t, (s - p[0]) / CNT_PER_M * 100, color=cols[k], ls="--", lw=0.8)
        v = savgol_filter(p, 9, 2, deriv=1, delta=np.median(np.diff(t)))
        ax[1].plot(t, v, color=cols[k])
        ax[1].plot(t, np.gradient(s, t), color=cols[k], ls="--", lw=0.8)
    ax[0].set_xlabel("t [s]")
    ax[0].set_ylabel("desplazamiento [cm]")
    ax[0].legend(ncol=1, loc="upper left")
    ax[0].set_title("Posición: medida (—) y modelo (- -)")
    ax[1].set_xlabel("t [s]")
    ax[1].set_ylabel("velocidad [cuentas/s]")
    ax[1].set_title("Velocidad: medida (—) y modelo (- -)")
    fig.tight_layout()
    save(fig, "id_cart.pdf")

    # steady-state speed vs. duty (linear with a dead zone)
    fig, ax = plt.subplots(figsize=(W2, 2.4))
    us, vs = [], []
    for f in sorted(glob.glob("logs/id_cart_*.csv")):
        a = load_raw(f)
        t, p, u = a[:, 0] / 1000, a[:, 1], a[:, 5] / 1000
        m = (t > 0.22) & (t < 0.38) & (u != 0)
        if m.sum() < 5:
            continue
        vv = np.polyfit(t[m], p[m], 1)[0]
        us.append(np.median(u[m]))
        vs.append(vv)
    us, vs = np.array(us), np.array(vs)
    uu = np.linspace(-0.55, 0.55, 200)
    ax.plot(uu, K_CART * np.sign(uu) * np.maximum(np.abs(uu) - U0_CART, 0), color=C2, label="modelo $K(u-u_0\\,\\mathrm{sgn}\\,v)$")
    ax.plot(us, vs, "o", color=C1, ms=4, label="medida")
    ax.set_xlabel("duty $u$")
    ax.set_ylabel("$v$ de régimen [cuentas/s]")
    ax.legend(loc="upper left")
    save(fig, "cart_static.pdf")


# ---------------------------------------------------------------- 4. pendulum identification
def fig_id_pend():
    from params import W0, C_VISC, FC, B
    a = load_raw("logs/pend_free_1.csv")
    t = a[:, 0] / 1000
    phi = a[:, 2] * RAD_PER_CNT
    x = a[:, 1] / CNT_PER_M
    dt = np.median(np.diff(t))
    acc = savgol_filter(x, 31, 3, deriv=2, delta=dt)
    ph_, dph = phi[0], 0.0
    sim = np.empty_like(phi)
    for i in range(len(t)):
        sim[i] = ph_
        h = dt / 4
        for _ in range(4):
            dd = -W0**2 * np.sin(ph_) - C_VISC * dph - FC * np.tanh(dph / 0.05) - B * acc[i] * np.cos(ph_)
            dph += h * dd
            ph_ += h * dph
    fig, ax = plt.subplots(2, 1, figsize=(W1, 3.4), sharex=True, gridspec_kw=dict(height_ratios=[1, 2.2]))
    ax[0].plot(t, acc, color=C2)
    ax[0].set_ylabel("$a$ carro [m/s²]")
    ax[0].set_title("Golpe de carro (duty 0,5 durante 120 ms) y oscilación libre del péndulo colgando")
    ax[1].plot(t, np.degrees(phi), color=C1, label="medida (encoder)")
    ax[1].plot(t, np.degrees(sim), color=C2, ls="--", lw=0.9, label="modelo identificado")
    ax[1].set_ylabel("$\\varphi$ [°]")
    ax[1].set_xlabel("t [s]")
    ax[1].legend()
    ax[1].set_xlim(0, 8)
    fig.tight_layout()
    save(fig, "id_pend.pdf")


# ---------------------------------------------------------------- 5. swing-up
def fig_swing():
    fig, ax = plt.subplots(2, 2, figsize=(W1, 3.6), sharex=True)
    for j, (fn, tit, ref) in enumerate([("logs/swing_1.csv", "Objetivo 90°", 90), ("logs/swing_150.csv", "Objetivo 150°", 150)]):
        t, x, phi, th, acc, u, st = load_run(fn)
        m = t < 12
        ax[0, j].plot(t[m], np.degrees(np.abs(np.abs(th[m]) - math.pi)) * np.sign(np.sin(phi[m])), color=C1, lw=0.8)
        ax[0, j].axhline(ref, color=C2, ls="--", lw=0.8)
        ax[0, j].axhline(-ref, color=C2, ls="--", lw=0.8)
        ax[0, j].set_title(tit)
        ax[1, j].plot(t[m], x[m] * 100, color=C3)
        ax[1, j].set_xlabel("t [s]")
    ax[0, 0].set_ylabel("ángulo desde abajo [°]")
    ax[1, 0].set_ylabel("$x$ [cm]")
    fig.tight_layout()
    save(fig, "swing.pdf")


# ---------------------------------------------------------------- 6. nominal simulation
def fig_sim():
    import sim
    from ctrl import Gains
    lg, _ = sim.run(8, gains=Gains(brk_on=0), delay_ticks=1, noise_cnt=1)
    t = lg[:, 0]
    fig, ax = plt.subplots(3, 1, figsize=(W1, 4.0), sharex=True)
    ax[0].plot(t, np.degrees(lg[:, 3]), color=C1)
    ax[0].set_ylabel("$\\theta$ [°]\n(0 = arriba)")
    ax[0].axhspan(-20, 20, color=C3, alpha=0.12)
    ax[1].plot(t, lg[:, 1] * 100, color=C3)
    ax[1].axhline(19, color=C2, ls=":", lw=0.8)
    ax[1].axhline(-19, color=C2, ls=":", lw=0.8)
    ax[1].set_ylabel("$x$ [cm]")
    ax[2].plot(t, lg[:, 6], color=C4)
    ax[2].set_ylabel("duty")
    ax[2].set_xlabel("t [s]")
    st = lg[:, 7]
    tc = t[np.argmax(st == 2)]
    for a_ in ax:
        a_.axvline(tc, color=CG, ls="--", lw=0.8)
    ax[0].text(tc + 0.1, 120, "captura → LQR", fontsize=7.5, color=CG)
    ax[0].set_title("Simulación nominal (con resonancia, rozamiento estático, ruido de 1 cuenta y 1 ms de retardo)")
    fig.tight_layout()
    save(fig, "sim_nominal.pdf")


# ---------------------------------------------------------------- 7. first full runs
def spectrum(acc, fs=500):
    f = np.fft.rfftfreq(len(acc), 1 / fs)
    A = np.abs(np.fft.rfft((acc - acc.mean()) * np.hanning(len(acc)))) * 2 / len(acc) * 2
    return f, A


def balance_seg(fn, skip=5, dur=None):
    t, x, phi, th, acc, u, st = load_run(fn)
    t0 = t[st == 10][0]
    m = (st == 10) & (t > t0 + skip)
    if dur:
        m &= t < t0 + skip + dur
    return t[m] - t[m][0], x[m], th[m], acc[m], u[m]


def fig_full12():
    fig, ax = plt.subplots(2, 2, figsize=(W1, 3.8))
    for j, (fn, lab, c) in enumerate([("logs/full_1.csv", "full_1: R = 0,05, $k_v$ = 10/K, sin integral", C2),
                                      ("logs/full_2.csv", "full_2: R = 0,2, $k_v$ = 3/K, con integral", C1)]):
        t, x, th, acc, u = balance_seg(fn, 8, 15)
        m = t < 1
        ax[0, j].plot(t[m], acc[m], color=c)
        ax[0, j].set_title(lab, fontsize=8)
        ax[0, j].set_xlabel("t [s]")
        ax[0, j].set_ylim(-12, 12)
        f, A = spectrum(acc)
        ax[1, 0].plot(f, A, color=c, label=fn.split("/")[1][:-4])
        ax[1, 1].plot(t, x * 1000, color=c, label=fn.split("/")[1][:-4])
    ax[0, 0].set_ylabel("$a$ pedida [m/s²]")
    ax[1, 0].set_xlim(0, 30)
    ax[1, 0].set_xlabel("f [Hz]")
    ax[1, 0].set_ylabel("amplitud [m/s²]")
    ax[1, 0].legend()
    ax[1, 0].set_title("Espectro de la aceleración pedida")
    ax[1, 1].set_xlabel("t [s]")
    ax[1, 1].set_ylabel("$x$ [mm]")
    ax[1, 1].legend()
    ax[1, 1].set_title("Posición del carro en equilibrio")
    fig.tight_layout()
    save(fig, "full12.pdf")


# ---------------------------------------------------------------- 8. frequency sweep
def fig_sweep():
    from params import W0, C_VISC, B, FR_RES, ZR_RES
    d = list(csv.DictReader(open("logs/sweep_1.csv")))
    f = np.array([float(x["f"]) for x in d])
    G = np.array([float(x["G_re"]) + 1j * float(x["G_im"]) for x in d])
    H = np.array([float(x["H_re"]) + 1j * float(x["H_im"]) for x in d])
    ok = np.abs(G) > 1e-5
    ff = np.logspace(np.log10(1.8), np.log10(32), 400)
    s = 2j * np.pi * ff
    rig = -B / (s * s + C_VISC * s + W0 ** 2)
    wr = 2 * np.pi * FR_RES
    R = wr ** 2 / (s * s + 2 * ZR_RES * wr * s + wr ** 2)
    fig, ax = plt.subplots(2, 2, figsize=(W1, 4.0), sharex="col")
    ax[0, 0].loglog(f[ok], np.abs(G[ok]), "o", color=C1, ms=3.5, label="medida")
    ax[0, 0].loglog(ff, np.abs(rig), color=CG, ls="--", label="péndulo rígido")
    ax[0, 0].loglog(ff, np.abs(rig * R), color=C2, label="rígido × resonancia")
    ax[0, 0].set_ylabel("$|\\varphi/a|$ [rad/(m/s²)]")
    ax[0, 0].legend()
    ax[0, 0].set_title("Respuesta $\\varphi/a$ (varilla colgando)")
    ph = lambda z: np.degrees(np.unwrap(np.angle(z)))
    ax[1, 0].semilogx(f[ok], np.degrees(np.angle(G[ok] / -1)) , "o", color=C1, ms=3.5)
    ax[1, 0].semilogx(ff, np.degrees(np.angle(rig / -1)), color=CG, ls="--")
    ax[1, 0].semilogx(ff, np.degrees(np.unwrap(np.angle(rig * R / -1))), color=C2)
    ax[1, 0].set_ylabel("fase [°] (signo de $b$ quitado)")
    ax[1, 0].set_xlabel("f [Hz]")
    Rm = G[ok] / (-B / ((2j * np.pi * f[ok]) ** 2 + C_VISC * 2j * np.pi * f[ok] + W0 ** 2))
    m = f[ok] <= 16
    ax[0, 1].semilogx(f[ok][m], np.abs(Rm[m]), "o", color=C1, ms=3.5, label="medida / rígido")
    ax[0, 1].semilogx(ff, np.abs(R), color=C2, label=f"$R(s)$: {FR_RES:.1f} Hz, $\\zeta$ = {ZR_RES:.2f}")
    ax[0, 1].semilogx(f, np.abs(H), "^", color=C3, ms=3, label="$a_{real}/a_{pedida}$")
    ax[0, 1].set_ylabel("ganancia")
    ax[0, 1].legend(fontsize=7)
    ax[0, 1].set_title("Cociente medida/modelo: resonancia")
    ax[1, 1].semilogx(f[ok][m], np.degrees(np.angle(Rm[m])), "o", color=C1, ms=3.5)
    ax[1, 1].semilogx(ff, np.degrees(np.angle(R)), color=C2)
    ax[1, 1].semilogx(f, np.degrees(np.angle(H)), "^", color=C3, ms=3)
    ax[1, 1].set_ylabel("fase [°]")
    ax[1, 1].set_xlabel("f [Hz]")
    for a_ in ax[:, 1]:
        a_.axvspan(10, 12.5, color=C2, alpha=0.1)
    fig.tight_layout()
    save(fig, "sweep.pdf")


# ---------------------------------------------------------------- 9. compensator comparison (results of robust.py / mc_res.py)
def fig_robust():
    rows = [("actual (R=0,2)", 21, 8.09, 7.05), ("R = 0,5", 21, 7.57, 0.26), ("R = 1", 22, 7.37, 0.23),
            ("R = 2", 22, 7.05, 0.19), ("paso bajo 8 Hz", 21, 7.26, 6.91), ("paso bajo 6 Hz", 12, 6.97, 6.86),
            ("paso bajo 4 Hz", 0, np.nan, np.nan), ("notch 14,5 Hz Q2", 24, 7.09, 0.26), ("notch 13 Hz Q1", 24, 6.14, 0.25),
            ("R=1 + paso bajo 6", 15, 6.76, 0.20), ("R=1 + notch 13 Q1", 24, 0.31, 0.18), ("R=1 + obs. 10 Hz", 24, 0.29, 0.15),
            ("R=1 + notch 12 Q0,7", 24, 0.25, 0.13)]
    lab = [r[0] for r in rows]
    y = np.arange(len(rows))[::-1]
    fig, ax = plt.subplots(1, 2, figsize=(W1, 3.3), sharey=True)
    ax[0].barh(y, [r[1] for r in rows], color=[C3 if r[1] >= 24 else C2 for r in rows])
    ax[0].axvline(27, color=CG, ls="--", lw=0.8)
    ax[0].set_yticks(y)
    ax[0].set_yticklabels(lab)
    ax[0].set_xlabel("plantas que equilibran (de 27)")
    ax[1].barh(y, [r[2] for r in rows], color=[C3 if r[2] < 1 else C2 for r in rows])
    ax[1].set_xlabel("peor desv. de $a$ en equilibrio [m/s²]")
    ax[1].axvline(1, color=CG, ls=":", lw=0.8)
    fig.suptitle("Robustez frente a la resonancia (malla de 27 plantas: $b$, $\\zeta_r$, $f_r$ variados)", fontsize=9)
    fig.tight_layout()
    save(fig, "robust.pdf")


# ---------------------------------------------------------------- 10. notch: response and effect on the rig
def fig_notch():
    import design
    b, a = signal.iirnotch(design.NOTCH_F, design.NOTCH_Q, fs=1000)
    w, h = signal.freqz(b, a, worN=4096, fs=1000)
    fig, ax = plt.subplots(1, 3, figsize=(W1, 2.4))
    m = (w > 0.5) & (w < 60)
    ax[0].semilogx(w[m], 20 * np.log10(np.abs(h[m])), color=C1)
    ax[0].set_ylabel("ganancia [dB]")
    ax[0].set_xlabel("f [Hz]")
    ax[0].set_title("Notch 12 Hz, Q = 0,7")
    ax[1].semilogx(w[m], np.degrees(np.angle(h[m])), color=C1)
    ax[1].set_ylabel("fase [°]")
    ax[1].set_xlabel("f [Hz]")
    ax[1].set_title("Fase del notch")
    for fn, c, lab in [("logs/full_2.csv", C2, "full_2"), ("logs/full_3.csv", C1, "full_3 (notch)")]:
        t, x, th, acc, u = balance_seg(fn, 5, 20)
        f, A = spectrum(acc)
        ax[2].plot(f, A, color=c, label=lab)
    ax[2].set_xlim(0, 30)
    ax[2].set_xlabel("f [Hz]")
    ax[2].set_ylabel("amplitud de $a$ [m/s²]")
    ax[2].legend()
    ax[2].set_title("Maqueta: espectro de $a$")
    fig.tight_layout()
    save(fig, "notch.pdf")


def fig_full23_time():
    fig, ax = plt.subplots(2, 1, figsize=(W1, 3.0), sharex=True)
    for fn, c, lab in [("logs/full_2.csv", C2, "full_2 (sin notch)"), ("logs/full_3.csv", C1, "full_3 (R = 1 + notch)")]:
        t, x, th, acc, u = balance_seg(fn, 5, 3)
        ax[0].plot(t, acc, color=c, label=lab)
        ax[1].plot(t, u, color=c)
    ax[0].set_ylabel("$a$ pedida [m/s²]")
    ax[1].set_ylabel("duty")
    ax[1].set_xlabel("t [s]")
    ax[0].legend(loc="upper right")
    fig.tight_layout()
    save(fig, "full23_time.pdf")


# ---------------------------------------------------------------- 11. after the catch
def fig_catch():
    fig, ax = plt.subplots(1, 2, figsize=(W1, 2.5))
    for fn, c, lab in [("logs/full_3.csv", C2, "full_3: LQR suave"), ("logs/full_5.csv", C1, "full_5: rígido → suave en 1 s"),
                       ("logs/full_video_3.csv", C3, "full_video_3: ídem")]:
        t, x, phi, th, acc, u, st = load_run(fn)
        i0 = np.argmax(st == 10)
        m = (t >= t[i0] - 0.3) & (t < t[i0] + 4)
        ax[0].plot(t[m] - t[i0], x[m] * 100, color=c, label=lab)
        ax[1].plot(t[m] - t[i0], np.degrees(th[m]), color=c)
    ax[0].axvline(0, color=CG, ls="--", lw=0.8)
    ax[1].axvline(0, color=CG, ls="--", lw=0.8)
    ax[0].set_xlabel("t desde la captura [s]")
    ax[0].set_ylabel("$x$ [cm]")
    ax[0].legend(fontsize=7)
    ax[1].set_xlabel("t desde la captura [s]")
    ax[1].set_ylabel("$\\theta$ [°]")
    ax[1].set_ylim(-20, 20)
    fig.tight_layout()
    save(fig, "catch.pdf")


# ---------------------------------------------------------------- 12. static friction
def fig_stiction():
    d = np.array([0.04, 0.05, 0.06, 0.07, 0.08, 0.09, 0.10, 0.12])
    pos = np.array([1, 3, 4, 55, 85, 117, 141, 206])
    neg = np.array([2, 4, 4, 54, 89, 122, 155, 217])
    fig, ax = plt.subplots(figsize=(W2, 2.3))
    ax.plot(d, pos, "o-", color=C1, ms=3.5, label="duty > 0")
    ax.plot(d, neg, "s--", color=C2, ms=3.5, label="duty < 0")
    ax.axvspan(0.06, 0.07, color=C3, alpha=0.15)
    ax.text(0.0605, 170, "arranque", fontsize=7.5, color=C3)
    ax.set_xlabel("duty constante durante 0,4 s")
    ax.set_ylabel("desplazamiento [cuentas]")
    ax.legend()
    save(fig, "stiction.pdf")


# ---------------------------------------------------------------- 13. final result
def fig_final():
    t, x, phi, th, acc, u, st = load_run("logs/full_video_3.csv")
    fig, ax = plt.subplots(4, 1, figsize=(W1, 5.4), sharex=True)
    ax[0].plot(t, np.degrees(th), color=C1)
    ax[0].set_ylabel("$\\theta$ [°]")
    ins = ax[0].inset_axes([0.45, 0.25, 0.5, 0.6])
    m = st == 10
    ins.plot(t[m], np.degrees(th[m]), color=C1, lw=0.6)
    ins.set_ylim(-3, 3)
    ins.set_title("detalle en equilibrio", fontsize=7)
    ins.tick_params(labelsize=6)
    ax[1].plot(t, x * 100, color=C3)
    ax[1].axhline(19, color=C2, ls=":", lw=0.8)
    ax[1].axhline(-19, color=C2, ls=":", lw=0.8)
    ax[1].set_ylabel("$x$ [cm]")
    ax[2].plot(t, acc, color=C4, lw=0.7)
    ax[2].set_ylabel("$a$ pedida [m/s²]")
    ax[3].plot(t, u, color=C2, lw=0.7)
    ax[3].set_ylabel("duty")
    ax[3].set_xlabel("t [s]")
    fig.tight_layout()
    save(fig, "final.pdf")


# ---------------------------------------------------------------- 14. evolution
def fig_evolution():
    names = ["full_1", "full_2", "full_3", "full_video_3"]
    lab = ["1", "2", "3", "F"]
    a_std, th_std, xm, xmax = [], [], [], []
    for n in names:
        t, x, phi, th, acc, u, st = load_run(f"logs/{n}.csv")
        i0 = np.argmax(st == 10)
        s = (st == 10) & (t > t[i0] + 5)
        a_std.append(acc[s].std())
        th_std.append(np.degrees(th[s]).std())
        xm.append(abs(x[s].mean()) * 1000)
        xmax.append(np.abs(x[i0:i0 + 1500]).max() * 100)
    fig, ax = plt.subplots(1, 4, figsize=(W1, 2.2))
    for a_, v, tit, c in zip(ax, [a_std, th_std, xm, xmax],
                             ["desv. de $a$ [m/s²]", "desv. de $\\theta$ [°]", "|media de $x$| [mm]", "$x$ máx. tras captura [cm]"],
                             [C4, C1, C3, C2]):
        a_.bar(range(4), v, color=c)
        a_.set_xticks(range(4))
        a_.set_xticklabels(lab)
        a_.set_title(tit, fontsize=7.5)
    fig.text(0.5, -0.03, "1 = full_1 (inicial)   2 = full_2 (integral, $k_v$ = 3/K, R = 0,2)   3 = full_3 (R = 1 + notch)   F = final (+ ganancias rígidas tras la captura)",
             ha="center", fontsize=7)
    fig.tight_layout()
    save(fig, "evolution.pdf")


# ---------------------------------------------------------------- 15. gains after the catch (simulation)
def fig_sched():
    rows = [("sin cambio", 8.3, 13.4, 19.0), ("$q_x$=600, $q_v$=20\n1 s", 7.0, 11.3, 16.2), ("$q_x$=600, $q_v$=20\n0,5 s", 7.4, 11.9, 16.4),
            ("$q_x$=2000, $q_v$=50\n1 s", 6.5, 10.4, 15.6), ("$q_x$=2000, $q_v$=50\nR=0,3, 1 s", 6.1, 10.1, 15.1)]
    x = np.arange(len(rows))
    fig, ax = plt.subplots(figsize=(W1, 2.3))
    for k, (lab, c) in enumerate([("mediana", C3), ("percentil 90", C1), ("peor caso", C2)]):
        ax.bar(x + (k - 1) * 0.26, [r[k + 1] for r in rows], 0.26, color=c, label=lab)
    ax.axhline(19, color=CG, ls=":", lw=0.8)
    ax.text(3.6, 19.3, "corte 19 cm", fontsize=7, color=CG)
    ax.set_xticks(x)
    ax.set_xticklabels([r[0] for r in rows], fontsize=7)
    ax.set_ylabel("$x$ máx. tras captura [cm]")
    ax.legend(ncol=3, loc="upper right", fontsize=7)
    ax.set_ylim(0, 22)
    save(fig, "sched.pdf")




# ================================================================ simulation vs. rig comparisons
def _gains(cfg):
    """Controller configurations used in each rig test."""
    import design
    from ctrl import Gains
    from params import K_CART
    import numpy as _np
    q0, r0, qi0 = design.Q, design.R, design.QI
    try:
        if cfg == "full_1":      # R = 0.05, no integral, kv = 10/K, no notch
            design.R = _np.array([[0.05]])
            k = tuple(design.lqr(integral=0)[0])
            return Gains(k=k, kv=10 / K_CART, afilt=(), k2=(), brk_on=0)
        if cfg == "full_2":      # R = 0.2, integral, kv = 3/K, no notch
            design.R = _np.array([[0.2]])
            k = tuple(design.lqr()[0])
            return Gains(k=k, afilt=(), k2=(), brk_on=0)
        if cfg == "full_3":      # R = 1 + notch, no post-catch gains
            return Gains(k2=(), brk_on=0)
        if cfg == "final":       # full_video_3: stiff gains after the catch, no brake
            return Gains(brk_on=0)
        return Gains()           # current (with brake)
    finally:
        design.Q, design.R, design.QI = q0, r0, qi0


def _sim(cfg, T, **kw):
    import sim
    g = _gains(cfg)
    for k_, v_ in kw.pop("g", {}).items():
        setattr(g, k_, v_)
    lg, _ = sim.run(T, gains=g, delay_ticks=1, noise_cnt=1, **kw)
    return lg


def fig_cmp_swing():
    from params import K_CART
    fig, ax = plt.subplots(2, 2, figsize=(W1, 3.8), sharex=True)
    for j, (fn, eref, ref) in enumerate([("logs/swing_1.csv", -0.5, 90), ("logs/swing_150.csv", -0.067, 150)]):
        t, x, phi, th, acc, u, st = load_run(fn)
        lg = _sim("full_1", 8, g=dict(e_ref=eref, e_step=0.0, th_catch=0.0))
        ts = lg[:, 0]
        from_down = lambda th_: 180 - np.degrees(np.abs(th_))
        m = t < 8
        ax[0, j].plot(t[m], from_down(th[m]) * np.sign(np.sin(phi[m])), color=C1, lw=0.9, label="maqueta")
        ax[0, j].plot(ts, from_down(lg[:, 3]) * np.sign(np.sin(lg[:, 3] + math.pi)), color=C2, lw=0.9, ls="--", label="simulación")
        ax[0, j].set_title(f"Objetivo {ref}°")
        ax[1, j].plot(t[m], x[m] * 100, color=C1, lw=0.9)
        ax[1, j].plot(ts, lg[:, 1] * 100, color=C2, lw=0.9, ls="--")
        ax[1, j].set_xlabel("t [s]")
        # steady-state amplitudes
        s = t > 4
        ss = ts > 4
        print(f"     swing {ref}: amplitude rig {from_down(th[s]).max():.1f}, sim {from_down(lg[ss, 3]).max():.1f}; "
              f"x rig [{x[m].min()*100:.1f}, {x[m].max()*100:.1f}] sim [{lg[:,1].min()*100:.1f}, {lg[:,1].max()*100:.1f}] cm")
    ax[0, 0].set_ylabel("ángulo desde abajo [°]")
    ax[1, 0].set_ylabel("$x$ [cm]")
    ax[0, 0].legend(loc="lower right", fontsize=7)
    fig.tight_layout()
    save(fig, "cmp_swing.pdf")


def fig_cmp_full():
    t, x, phi, th, acc, u, st = load_run("logs/full_video_3.csv")
    lg = _sim("final", 6)
    ts = lg[:, 0]
    fig, ax = plt.subplots(3, 1, figsize=(W1, 4.6), sharex=True)
    m = t < 6
    ax[0].plot(t[m], np.degrees(th[m]), color=C1, lw=0.9, label="maqueta (full_video_3)")
    ax[0].plot(ts, np.degrees(lg[:, 3]), color=C2, lw=0.9, ls="--", label="simulación nominal")
    ax[0].set_ylabel("$\\theta$ [°] (0 arriba)")
    ax[0].legend(loc="upper right", fontsize=7)
    ax[1].plot(t[m], x[m] * 100, color=C1, lw=0.9)
    ax[1].plot(ts, lg[:, 1] * 100, color=C2, lw=0.9, ls="--")
    ax[1].set_ylabel("$x$ [cm]")
    ax[2].plot(t[m], u[m], color=C1, lw=0.7)
    ax[2].plot(ts, lg[:, 6], color=C2, lw=0.7, ls="--")
    ax[2].set_ylabel("duty")
    ax[2].set_xlabel("t [s]")
    tr = t[np.argmax(st == 10)]
    tsim = ts[np.argmax(lg[:, 7] == 2)]
    for a_ in ax:
        a_.axvline(tr, color=C1, lw=0.6, ls=":")
        a_.axvline(tsim, color=C2, lw=0.6, ls=":")
    print(f"     full run: catch rig {tr:.3f} s, simulation {tsim:.3f} s")
    fig.tight_layout()
    save(fig, "cmp_full.pdf")


def fig_cmp_vib():
    fig, ax = plt.subplots(1, 2, figsize=(W1, 2.6))
    for j, (cfg, fn, tit) in enumerate([("full_2", "logs/full_2.csv", "Control anterior (R = 0,2, sin notch)"),
                                        ("full_3", "logs/full_3.csv", "Control con R = 1 + notch")]):
        t, x, th, acc, u = balance_seg(fn, 5, 20)
        f, A = spectrum(acc)
        ax[j].plot(f, A, color=C1, label=f"maqueta: desv. {acc.std():.2f} m/s²")
        for err, c, lab in [({}, C2, "sim. nominal"), (dict(zr=0.7), C4, "sim. $\\zeta_r\\times0,7$")]:
            lg = _sim(cfg, 25, err=err)
            s = (lg[:, 7] == 2) & (lg[:, 0] > 8)
            a_s = lg[s, 5][::2]                      # at 500 Hz, like the log
            fs_, As = spectrum(a_s)
            ax[j].plot(fs_, As, color=c, lw=0.9, ls="--", label=f"{lab}: desv. {a_s.std():.2f} m/s²")
            print(f"     vib {cfg} {lab}: peak {fs_[np.argmax(As)]:.1f} Hz, std {a_s.std():.2f}")
        print(f"     vib {cfg} rig: peak {f[np.argmax(A)]:.1f} Hz, std {acc.std():.2f}")
        ax[j].set_xlim(0, 25)
        ax[j].set_xlabel("f [Hz]")
        ax[j].set_title(tit, fontsize=8)
        ax[j].legend(fontsize=6.5, loc="upper left")
    ax[0].set_ylabel("amplitud de $a$ [m/s²]")
    ax[1].set_ylim(0, 0.12)
    fig.tight_layout()
    save(fig, "cmp_vib.pdf")


def fig_cmp_catch():
    fig, ax = plt.subplots(1, 2, figsize=(W1, 2.6), sharey=True)
    rng = np.random.default_rng(3)
    for j, (cfg, fns, tit) in enumerate([("full_3", ["logs/full_3.csv"], "LQR suave (R = 1)"),
                                          ("final", ["logs/full_5.csv", "logs/full_video_3.csv"], "Rígido → suave en 1 s")]):
        for k in range(20):
            err = dict(K=rng.uniform(0.85, 1.15), tau=rng.uniform(0.8, 1.25), u0=rng.uniform(0.6, 1.4), b=rng.uniform(0.9, 1.3),
                       c=rng.uniform(0.5, 2), fc=rng.uniform(0.5, 2), fr=rng.uniform(0.85, 1.15), zr=rng.uniform(0.5, 1.5))
            lg = _sim(cfg, 6, err=err, seed=k)
            st_ = lg[:, 7]
            if not np.any(st_ == 2):
                continue
            i0 = np.argmax(st_ == 2)
            m = (lg[:, 0] >= lg[i0, 0] - 0.3) & (lg[:, 0] < lg[i0, 0] + 3.5)
            ax[j].plot(lg[m, 0] - lg[i0, 0], lg[m, 1] * 100, color=CG, lw=0.5, alpha=0.45,
                       label="simulación (20 plantas)" if k == 0 else None)
        for fn, c in zip(fns, [C1, C3]):
            t, x, phi, th, acc, u, st = load_run(fn)
            i0 = np.argmax(st == 10)
            m = (t >= t[i0] - 0.3) & (t < t[i0] + 3.5)
            ax[j].plot(t[m] - t[i0], x[m] * 100, color=c, lw=1.4, label="maqueta: " + fn.split("/")[1][:-4])
        ax[j].axvline(0, color=CG, ls="--", lw=0.8)
        ax[j].set_title(tit, fontsize=8)
        ax[j].set_xlabel("t desde la captura [s]")
        ax[j].legend(fontsize=6.5, loc="lower right")
    ax[0].set_ylabel("$x$ [cm]")
    fig.tight_layout()
    save(fig, "cmp_catch.pdf")


if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "cmp":
    for fn in [fig_cmp_swing, fig_cmp_full, fig_cmp_vib, fig_cmp_catch]:
        fn()


# ================================================================ disturbance rejection
ST_COL = {10: C3, 12: C2, 9: C1}       # balance, brake, swing-up (log state codes)


def _shade_states(ax, t, st):
    """Shades the brake (orange) and swing-up (blue) intervals after the first catch."""
    i = np.r_[0, np.where(np.diff(st) != 0)[0] + 1, len(st)]
    first = np.argmax(st == 10)
    for a, b in zip(i[:-1], i[1:]):
        if a < first or st[a] == 10:
            continue
        ax.axvspan(t[a], t[b - 1], color=ST_COL.get(int(st[a]), CG), alpha=0.25, lw=0)


def fig_push_gains():
    """Largest push held without falling when stiffening the LQR (results of push_eval.max_dw with each gain set)."""
    rows = [("actual\n$R=1$", 3.25, 3.00, 0.24), ("rígidas al\ndetectar el golpe", 3.25, 3.00, 5.46),
            ("LQR\n$R=0,2$", 3.25, 3.25, 5.57), ("LQR\n$R=0,05$", 3.50, 3.25, 5.92), ("LQR\n$R=0,01$", 4.00, 2.50, 6.34)]
    x = np.arange(len(rows))
    fig, ax = plt.subplots(1, 2, figsize=(W1, 2.3), gridspec_kw=dict(width_ratios=[1.5, 1]))
    ax[0].bar(x - 0.18, [r[1] for r in rows], 0.36, color=C1, label="empujón $+$")
    ax[0].bar(x + 0.18, [r[2] for r in rows], 0.36, color=C4, label="empujón $-$")
    ax[0].set_xticks(x); ax[0].set_xticklabels([r[0] for r in rows], fontsize=6.5)
    ax[0].set_ylabel("$\\Delta\\omega$ máx. sin caer [rad/s]"); ax[0].set_ylim(0, 5)
    ax[0].legend(fontsize=7, ncol=2, loc="upper left")
    ax[1].bar(x, [r[3] for r in rows], 0.6, color=C2)
    ax[1].set_xticks(x); ax[1].set_xticklabels(["actual", "rígidas", "$R=0,2$", "$R=0,05$", "$R=0,01$"], fontsize=6.5, rotation=30)
    ax[1].set_ylabel("desv. de $a$, peor planta [m/s²]")
    fig.tight_layout()
    save(fig, "push_gains.pdf")


def fig_push_sim():
    """6 rad/s push in the nominal simulation, with and without brake."""
    from ctrl import Gains
    import sim
    fig, ax = plt.subplots(3, 1, figsize=(W1, 4.2), sharex=True)
    for brk, c, lab in ((0, CG, "sin frenado"), (1, C1, "con frenado")):
        lg, _ = sim.run(11, gains=Gains(brk_on=brk), delay_ticks=1, noise_cnt=1, push=(8.0, 6.0, 0.03))
        t = lg[:, 0] - 8.0
        m = t > -0.3
        ax[0].plot(t[m], np.degrees(lg[m, 3]), color=c, label=lab)
        ax[1].plot(t[m], lg[m, 1] * 100, color=c)
        ax[2].plot(t[m], lg[m, 5], color=c, lw=0.8)
        if brk:
            st = lg[:, 7].astype(int)
            _shade_states(ax[0], t, np.where(st == 4, 12, np.where(st == 2, 10, 9)) * m + 10 * ~m)
    for a_ in ax[1:2]:
        a_.axhline(19, color=C2, ls=":", lw=0.8); a_.axhline(-19, color=C2, ls=":", lw=0.8)
    ax[0].set_ylabel("$\\theta$ [°]"); ax[0].set_ylim(-200, 200); ax[0].legend(fontsize=7, loc="lower right")
    ax[1].set_ylabel("$x$ [cm]"); ax[2].set_ylabel("$a$ pedida [m/s²]")
    ax[2].set_xlabel("t desde el empujón [s]"); ax[2].set_xlim(-0.3, 3)
    fig.tight_layout()
    save(fig, "push_sim.pdf")


def _push_row(args):
    from ctrl import Gains, BALANCE, FAULT
    import sim
    brk, err, seed, dw = args
    lg, _ = sim.run(17, gains=Gains(brk_on=brk), err=err, seed=seed, delay_ticks=1, noise_cnt=1, push=(8.0, dw, 0.03))
    st = lg[:, 7]; a = lg[:, 0] >= 8.0
    if np.any(st[a] == FAULT):
        return 0                       # position cut-off
    if np.all(st[a] == BALANCE):
        return 2                       # held without falling
    return 1 if st[-1] == BALANCE else 0   # falls and recovers


def fig_push_map():
    """Outcome of pushes from 1 to 12 rad/s: nominal plant and 10 perturbed plants."""
    from multiprocessing import Pool
    from matplotlib.colors import ListedColormap
    dws = np.arange(1.0, 12.01, 0.5)
    rng = np.random.default_rng(11)
    plants = [({}, 0)]
    for k in range(10):
        plants.append((dict(K=rng.uniform(0.85, 1.15), tau=rng.uniform(0.8, 1.25), u0=rng.uniform(0.6, 1.4), b=rng.uniform(0.9, 1.3),
                            c=rng.uniform(0.5, 2), fc=rng.uniform(0.5, 2), fr=rng.uniform(0.85, 1.15), zr=rng.uniform(0.5, 1.5),
                            us=rng.uniform(0.9, 1.2)), k))
    cmap = ListedColormap([C2, "#9cc3e6", C3])
    fig, ax = plt.subplots(1, 2, figsize=(W1, 2.6), sharey=True)
    with Pool(12) as p:
        for j, brk in enumerate((0, 1)):
            r = p.map(_push_row, [(brk, e, sd, dw) for e, sd in plants for dw in dws])
            M = np.array(r).reshape(len(plants), len(dws))
            ax[j].pcolormesh(np.r_[dws - 0.25, dws[-1] + 0.25], np.arange(len(plants) + 1) - 0.5, M,
                             cmap=cmap, vmin=0, vmax=2, edgecolors="white", linewidth=0.3)
            ax[j].grid(False)
            ax[j].set_title(("sin frenado" if not brk else "con frenado") + f": {np.sum(M == 0)} cortes de {M.size}")
            ax[j].set_xlabel("empujón $\\Delta\\omega$ [rad/s]")
            print(f"     brk={brk}: held {np.sum(M == 2)}, recovered {np.sum(M == 1)}, cut-off {np.sum(M == 0)}")
    ax[0].set_yticks(range(len(plants))); ax[0].set_yticklabels(["nominal"] + [f"P{k + 1}" for k in range(10)], fontsize=7)
    ax[0].invert_yaxis()
    from matplotlib.patches import Patch
    fig.legend(handles=[Patch(color=C3, label="lo aguanta en equilibrio"), Patch(color="#9cc3e6", label="cae y lo vuelve a subir"),
                        Patch(color=C2, label="corte por posición")], ncol=3, loc="lower center", bbox_to_anchor=(0.5, -0.06), fontsize=7)
    fig.tight_layout()
    save(fig, "push_map.pdf")


def fig_push_hw():
    """Rig test with hand pushes (full_video_4)."""
    t, x, phi, th, acc, u, st = load_run("logs/full_video_4.csv")
    fig, ax = plt.subplots(3, 1, figsize=(W1, 4.6), sharex=True)
    ax[0].plot(t, np.degrees(th), color=C1, lw=0.8)
    ax[0].set_ylabel("$\\theta$ [°]"); ax[0].set_ylim(-200, 200)
    ax[1].plot(t, x * 100, color=C3, lw=0.9)
    for v in (-19, 19):
        ax[1].axhline(v, color=C2, ls=":", lw=0.8)
    ax[1].set_ylabel("$x$ [cm]")
    ax[2].plot(t, acc, color=C4, lw=0.5)
    ax[2].set_ylabel("$a$ pedida [m/s²]"); ax[2].set_xlabel("t [s]")
    for a_ in ax:
        _shade_states(a_, t, st)
    from matplotlib.patches import Patch
    ax[0].legend(handles=[Patch(color=C2, alpha=0.4, label="frenado"), Patch(color=C1, alpha=0.4, label="swing-up")],
                 fontsize=7, ncol=2, loc="lower left")
    fig.tight_layout()
    save(fig, "push_hw.pdf")


def push_events(fn="logs/full_video_4.csv"):
    """Table of the falls in a test: trigger, position, speed and recovery time."""
    t, x, phi, th, acc, u, st = load_run(fn)
    v = np.gradient(x, t)
    i = np.where((st[1:] == 12) & (st[:-1] == 10))[0] + 1
    ev = []
    for k in i:
        j = k + np.argmax(st[k:] == 10)
        ev.append(dict(t=t[k], th=np.degrees(th[k]), x=x[k] * 100, v=v[k], dt=t[j] - t[k],
                       xmax=np.abs(x[k:j + 300]).max() * 100, why="angle" if abs(th[k]) > math.radians(39) else "position"))
    return ev


def fig_push_zoom():
    """One recovery in detail: rig vs. simulation, aligned at the brake entry."""
    from ctrl import Gains
    import sim
    t, x, phi, th, acc, u, st = load_run("logs/full_video_4.csv")
    ev = [e for e in push_events() if e["why"] == "angle"]
    e = ev[1]
    k0 = np.argmin(np.abs(t - e["t"]))
    sgn = np.sign(e["th"])
    lg, _ = sim.run(11, gains=Gains(), delay_ticks=1, noise_cnt=1, push=(8.0, 6.0 * sgn, 0.03))
    s0 = np.argmax(lg[:, 7] == 4)
    fig, ax = plt.subplots(3, 1, figsize=(W1, 4.0), sharex=True)
    m = (t > t[k0] - 0.4) & (t < t[k0] + 1.4)
    th_ = t[m] - t[k0]
    ms = (lg[:, 0] > lg[s0, 0] - 0.4) & (lg[:, 0] < lg[s0, 0] + 1.4)
    ts = lg[ms, 0] - lg[s0, 0]
    ax[0].plot(th_, np.degrees(th[m]), color=C1, label="maqueta")
    ax[0].plot(ts, np.degrees(lg[ms, 3]), color=C2, ls="--", label="simulación")
    ax[1].plot(th_, (x[m] - x[k0]) * 100, color=C1)
    ax[1].plot(ts, (lg[ms, 1] - lg[s0, 1]) * 100, color=C2, ls="--")
    ax[2].plot(th_, acc[m], color=C1, lw=0.7)
    ax[2].plot(ts, lg[ms, 5], color=C2, ls="--", lw=0.7)
    stm = st[m]
    _shade_states(ax[0], th_, np.where(np.arange(len(stm)) < 1, 10, stm))
    ax[0].set_ylabel("$\\theta$ [°]"); ax[0].legend(fontsize=7, loc="lower right")
    ax[1].set_ylabel("$x - x_{frenado}$ [cm]"); ax[2].set_ylabel("$a$ pedida [m/s²]")
    ax[2].set_xlabel("t desde la entrada al frenado [s]")
    fig.tight_layout()
    save(fig, "push_zoom.pdf")
    return e


if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "push":
    for fn in [fig_push_gains, fig_push_sim, fig_push_map, fig_push_hw, fig_push_zoom]:
        fn()
    for e in push_events():
        print("    t {t:5.2f}  {why:<8} theta {th:6.1f}  x {x:6.1f} cm  v {v:5.2f} m/s  recovery {dt:4.2f} s  max x {xmax:5.1f}".format(**e))


if __name__ == "__main__" and len(sys.argv) == 1:
    print("figures in", OUT)
    for fn in [fig_homing, fig_travel, fig_id_cart, fig_id_pend, fig_swing, fig_sim, fig_full12, fig_sweep, fig_robust,
               fig_notch, fig_full23_time, fig_catch, fig_stiction, fig_final, fig_evolution, fig_sched]:
        fn()
    for fn in [fig_cmp_swing, fig_cmp_full, fig_cmp_vib, fig_cmp_catch]:
        fn()
    for fn in [fig_push_gains, fig_push_sim, fig_push_map, fig_push_hw, fig_push_zoom]:
        fn()
