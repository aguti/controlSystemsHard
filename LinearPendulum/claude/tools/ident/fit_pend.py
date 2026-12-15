#!/usr/bin/env python3
"""Identificación del péndulo colgando a partir de un golpe de carro (logs/pend_free_*.csv).

Modelo (phi = ángulo desde la posición colgando, rad; a = aceleración del carro, m/s^2):
    phi'' = -w0^2 sin(phi) - c phi' - fc*sign(phi') - b a cos(phi)
Para un péndulo rígido ideal b = 1/l_eff y w0^2 = g/l_eff  ->  b = w0^2/g.
"""
import csv, sys
import numpy as np
from scipy.optimize import least_squares
from scipy.signal import savgol_filter

CPR = 2400.0
CNT_PER_M = 4160 / 0.435
G = 9.81

f = sys.argv[1] if len(sys.argv) > 1 else 'logs/pend_free_1.csv'
r = list(csv.DictReader(open(f)))
t = np.array([int(x['t_ms']) for x in r]) / 1000.0
phi = np.array([int(x['pend']) for x in r]) * 2 * np.pi / CPR
x = np.array([int(x['pos']) for x in r]) / CNT_PER_M
dt = np.median(np.diff(t))

# aceleración del carro: derivada suavizada
a = savgol_filter(x, 31, 3, deriv=2, delta=dt)

# 1) libre: tras el pulso, picos -> frecuencia y decaimiento
t0 = t[np.argmax(np.abs(a) > 0.05 * np.max(np.abs(a)))] + 0.6
m = t > t0
tf, pf = t[m], phi[m] - np.mean(phi[-500:])
def damped(p, tt):
    A, s, w, ph = p
    return A * np.exp(-s * (tt - tf[0])) * np.cos(w * (tt - tf[0]) + ph)
z = np.where(np.diff(np.sign(pf)) != 0)[0]
w_guess = np.pi / np.median(np.diff(tf[z])) if len(z) > 3 else 10
fit = least_squares(lambda p: damped(p, tf) - pf, [np.max(np.abs(pf)), 0.3, w_guess, 0])
A, s, wd, ph = fit.x
w0 = np.hypot(wd, s)
zeta = s / w0
print(f"Oscilación libre: wd = {wd:.3f} rad/s ({wd/2/np.pi:.3f} Hz), sigma = {s:.3f} 1/s, "
      f"w0 = {w0:.3f} rad/s, zeta = {zeta:.4f}, RMS = {np.degrees(np.sqrt(np.mean(fit.fun**2))):.2f} deg")
print(f"  -> l_eff = g/w0^2 = {G/w0**2*100:.2f} cm   (amplitud inicial {np.degrees(abs(A)):.1f} deg)")

# 2) ajuste completo con el golpe (b) usando simulación
def sim(p):
    w0_, c_, b_, fc_ = p
    ph_, dph = phi[0], 0.0
    out = np.empty_like(phi)
    for i in range(len(t)):
        out[i] = ph_
        h = dt / 4
        for _ in range(4):
            dd = -w0_**2 * np.sin(ph_) - c_ * dph - fc_ * np.tanh(dph / 0.05) - b_ * a[i] * np.cos(ph_)
            dph += h * dd
            ph_ += h * dph
    return out
best = None
for sgn in (1, -1):
    p0 = [w0, 2 * s, sgn * w0**2 / G, 0.0]
    fr = least_squares(lambda p: sim(p) - phi, p0, bounds=([5, 0, -30, 0], [20, 5, 30, 5]), x_scale=[1, 0.1, 1, 0.1])
    if best is None or fr.cost < best.cost:
        best = fr
full = best
w0f, cf, bf, fcf = full.x
print(f"Ajuste completo: w0 = {w0f:.3f} rad/s, c = {cf:.4f} 1/s, fc = {fcf:.4f} rad/s^2, b = {bf:.3f} 1/m, "
      f"RMS = {np.degrees(np.sqrt(np.mean(full.fun**2))):.2f} deg")
print(f"  b ideal (w0^2/g) = {w0f**2/G:.3f} 1/m  -> l_eff por |b| = {100/abs(bf):.2f} cm, por w0 = {G/w0f**2*100:.2f} cm")
np.save('logs/pend_params.npy', np.array([w0f, cf, bf, fcf]))
