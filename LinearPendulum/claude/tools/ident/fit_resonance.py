#!/usr/bin/env python3
"""Fits R(s) = wr^2 / (s^2 + 2 zr wr s + wr^2) * exp(-s td) to the ratio measured / rigid model
(phi/a_real from the sweep) in 2-16 Hz. R models the compliance between the motor (where x is measured) and the pivot."""
import csv, math, sys
import numpy as np
from scipy.optimize import least_squares
sys.path.insert(0, 'tools/ident')
from sweep import model_hanging
fn = sys.argv[1] if len(sys.argv) > 1 else 'logs/sweep_1.csv'
d = list(csv.DictReader(open(fn)))
f = np.array([float(x['f']) for x in d])
G = np.array([float(x['G_re']) + 1j * float(x['G_im']) for x in d])
m = (f >= 2) & (f <= 16)
Rm = G[m] / model_hanging(f[m])
def R(p, ff):
    wr, zr, td = p
    s = 2j * np.pi * ff
    return wr**2 / (s * s + 2 * zr * wr * s + wr**2) * np.exp(-s * td)
def res(p):
    e = np.log(R(p, f[m])) - np.log(Rm)
    return np.concatenate([e.real, np.angle(np.exp(1j * e.imag))])
r = least_squares(res, [2 * np.pi * 15, 0.2, 0.002], bounds=([2 * np.pi * 5, 0.01, 0], [2 * np.pi * 40, 1.5, 0.02]))
wr, zr, td = r.x
print(f"resonance: fr = {wr/2/np.pi:.2f} Hz, zeta = {zr:.3f}, extra delay = {td*1000:.2f} ms")
for ff, rm, rf in zip(f[m], Rm, R(r.x, f[m])):
    print(f"  {ff:5.1f} Hz  measured |R|={abs(rm):5.2f} phase={math.degrees(np.angle(rm)):7.1f}   fit |R|={abs(rf):5.2f} phase={math.degrees(np.angle(rf)):7.1f}")
np.save('logs/resonance.npy', r.x)
