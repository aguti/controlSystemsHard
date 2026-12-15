#!/usr/bin/env python3
"""Simulación de la maqueta + controlador (ctrl.py).

Planta continua integrada a 0,1 ms: carro identificado (duty -> velocidad, rozamiento seco) y
péndulo identificado acoplado por la aceleración real del carro. Medidas cuantificadas en cuentas.

  sim.py                       # escenario nominal, figura en logs/sim_nominal.png
  sim.py --mc 30               # Monte Carlo con errores de modelo
"""
import argparse
import math
import numpy as np

import params as P
from ctrl import Controller, Gains, SWING, BALANCE, FAULT

SUB = 10


def run(T=15.0, gains=None, err=None, seed=0, phi0=0.0, noise_cnt=0, delay_ticks=0, verbose=False, zero_err=0.0, res=True,
        stribeck=True, push=None):
    """push = (t0, dw, dur): empujón en la varilla, cambio total de velocidad angular dw (rad/s)
    repartido uniformemente en dur segundos a partir de t0."""
    """err: factores multiplicativos de la planta real frente al modelo del controlador."""
    rng = np.random.default_rng(seed)
    e = dict(K=1.0, tau=1.0, u0=1.0, w0=1.0, b=1.0, c=1.0, fc=1.0, fr=1.0, zr=1.0, us=1.0)
    if err:
        e.update(err)
    K, tau, u0 = P.K_CART * e['K'], P.TAU_CART * e['tau'], P.U0_CART * e['u0']
    us, uk0 = P.US_CART * e['u0'] * e['us'], P.UK0_CART * e['u0']
    if not stribeck:
        us, uk0 = u0, u0
    stuck = True
    w0, b, c, fc = P.W0 * e['w0'], P.B * e['b'], P.C_VISC * e['c'], P.FC * e['fc']
    wr, zr = 2 * math.pi * P.FR_RES * e['fr'], P.ZR_RES * e['zr']
    xp, vp = 0.0, 0.0               # pivote (cuentas, cuentas/s), unido al motor por la resonancia

    ctl = Controller(g=gains or Gains())
    x, v = 0.0, 0.0                 # cuentas, cuentas/s
    phi, w = phi0, 0.0
    ctl.reset(0, int(round(phi / P.RAD_PER_CNT)))
    n = int(T / P.TS)
    log = np.zeros((n, 9))
    upipe = [0.0] * (delay_ticks + 1)
    dt = P.TS / SUB
    for k in range(n):
        xc = int(math.floor(x + 0.5)) + (rng.integers(-noise_cnt, noise_cnt + 1) if noise_cnt else 0)
        pc = int(math.floor((phi - zero_err) / P.RAD_PER_CNT + 0.5))
        u = ctl.step(xc, pc)
        upipe.append(u)
        u_app = upipe.pop(0)
        for _ in range(SUB):
            # carro: rozamiento estático us, dinámico con efecto Stribeck
            if stuck:
                if abs(u_app) > us:
                    stuck = False
                    v = math.copysign(1e-3, u_app)
                acc = 0.0
                if stuck:
                    v = 0.0
            if not stuck:
                uf = u0 - (u0 - uk0) * math.exp(-abs(v) / P.VS_CART)
                acc = (K * (u_app - uf * math.copysign(1, v)) - v) / tau
                vn = v + dt * acc
                if vn * v <= 0 and abs(u_app) <= us:      # cruza por cero sin fuerza para seguir: se pega
                    stuck = True
                    acc, v = 0.0, 0.0
            if res:
                ap = wr * wr * (x - xp) + 2 * zr * wr * (v - vp)
                vp += dt * ap
                xp += dt * vp
                a_m = ap / P.CNT_PER_M
            else:
                a_m = acc / P.CNT_PER_M
            alpha = -w0**2 * math.sin(phi) - c * w - fc * math.tanh(w / 0.05) - b * a_m * math.cos(phi)
            if push and push[0] <= k * P.TS < push[0] + push[2]:
                alpha += push[1] / push[2]
            v += dt * acc
            x += dt * v
            w += dt * alpha
            phi += dt * w
        th = (phi - math.pi + math.pi) % (2 * math.pi) - math.pi
        log[k] = (k * P.TS, x / P.CNT_PER_M, v / P.CNT_PER_M, th, w, ctl.a_cmd, u, ctl.state, ctl.energy)
    return log, ctl


def summary(log):
    t, x, th, st, u = log[:, 0], log[:, 1], log[:, 3], log[:, 7], log[:, 6]
    bal = np.where(st == BALANCE)[0]
    fault = np.any(st == FAULT)
    t_catch = t[bal[0]] if len(bal) else None
    # equilibrio sostenido: los últimos 3 s en BALANCE
    held = len(bal) and np.all(st[-3000:] == BALANCE)
    last = slice(-3000, None)
    return dict(t_catch=t_catch, held=bool(held), fault=bool(fault),
                xmax=float(np.max(np.abs(x))), umax=float(np.max(np.abs(u))),
                th_rms_end=float(np.degrees(np.sqrt(np.mean(th[last] ** 2)))) if held else None,
                x_rms_end=float(np.sqrt(np.mean(x[last] ** 2)) * 1000) if held else None)


def plot(log, fn):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = log[:, 0]
    f, ax = plt.subplots(5, 1, sharex=True, figsize=(10, 11))
    ax[0].plot(t, np.degrees(log[:, 3])); ax[0].set_ylabel("theta [deg]\n(0 = arriba)")
    ax[0].axhline(0, color="k", lw=0.5)
    ax[1].plot(t, log[:, 1] * 100); ax[1].set_ylabel("x carro [cm]")
    for s in (-1, 1):
        ax[1].axhline(s * P.X_LIM_SWITCH * 100, color="r", ls="--", lw=0.8)
    ax[2].plot(t, log[:, 5]); ax[2].set_ylabel("a pedida [m/s²]")
    ax[3].plot(t, log[:, 6]); ax[3].set_ylabel("duty")
    ax[4].plot(t, log[:, 7]); ax[4].set_ylabel("estado\n1 swing 2 bal 3 fallo"); ax[4].set_xlabel("t [s]")
    for a in ax:
        a.grid(alpha=0.3)
    f.tight_layout()
    f.savefig(fn, dpi=110)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("-T", type=float, default=15)
    ap.add_argument("--mc", type=int, default=0)
    ap.add_argument("--plot", default="../../logs/sim_nominal.png")
    a = ap.parse_args()
    log, ctl = run(a.T, phi0=0.0)
    s = summary(log)
    print("nominal:", s)
    plot(log, a.plot)
    if a.mc:
        rng = np.random.default_rng(1)
        ok = 0
        worst = []
        for i in range(a.mc):
            err = dict(K=rng.uniform(0.8, 1.2), tau=rng.uniform(0.75, 1.3), u0=rng.uniform(0.5, 1.6),
                       w0=rng.uniform(0.95, 1.05), b=rng.uniform(0.8, 1.2), c=rng.uniform(0.5, 2), fc=rng.uniform(0.5, 2))
            lg, _ = run(a.T, err=err, seed=i, phi0=rng.uniform(-0.02, 0.02), noise_cnt=1, delay_ticks=1)
            s = summary(lg)
            ok += s['held'] and not s['fault']
            if not s['held'] or s['fault']:
                worst.append((i, {k: round(v, 2) for k, v in err.items()}, s))
        print(f"Monte Carlo: {ok}/{a.mc} equilibran al final sin fallo")
        for w in worst[:8]:
            print("  fallo", w)
