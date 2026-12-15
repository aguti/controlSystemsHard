#!/usr/bin/env python3
"""Ajusta v' = (K*(u - u0*sign(v)) - v)/tau a los escalones en lazo abierto (logs/id_cart_*.csv)."""
import csv, glob
import numpy as np
from scipy.optimize import least_squares

def load(f):
    r = list(csv.DictReader(open(f)))
    t = np.array([int(x['t_ms']) for x in r]) / 1000.0
    p = np.array([int(x['pos']) for x in r], float)
    u = np.array([int(x['u_x1000']) for x in r]) / 1000.0
    return t, p, u

data = [load(f) for f in sorted(glob.glob('logs/id_cart_*.csv'))]

def sim(params, t, p, u):
    K, tau, u0 = params
    x, v = p[0], 0.0
    out = np.empty_like(p)
    dt = 0.0005
    j = 0
    tt = t[0]
    for i in range(len(t)):
        while tt < t[i]:
            ui = u[max(j, 0)]
            ue = ui - u0 * np.sign(v) if abs(v) > 1 else (np.sign(ui) * max(abs(ui) - u0, 0))
            v += dt * (K * ue - v) / tau
            if abs(v) < 1 and abs(ui) <= u0: v = 0.0
            x += dt * v
            tt += dt
        j = i
        out[i] = x
    return out

def res(params):
    return np.concatenate([sim(params, *d) - d[1] for d in data])

r = least_squares(res, [8000, 0.05, 0.05], bounds=([1000, 0.005, 0], [30000, 0.5, 0.3]))
K, tau, u0 = r.x
rms = np.sqrt(np.mean(r.fun ** 2))
print(f"K = {K:.0f} cuentas/s por unidad de duty, tau = {tau*1000:.1f} ms, u0 (rozamiento seco) = {u0:.3f}, RMS = {rms:.1f} cuentas")
