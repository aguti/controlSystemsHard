#!/usr/bin/env python3
"""Grafica un registro de pidctl.py: posición vs consigna y acción de control.
Uso: plot.py logs/final_60s.csv -o docs/respuesta.png [--t0 0 --t1 8] [--zoom]"""
import argparse, csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

CPR = 48 * 9.7
a = argparse.ArgumentParser()
a.add_argument("file"); a.add_argument("-o", "--out", required=True)
a.add_argument("--t0", type=float, default=0); a.add_argument("--t1", type=float, default=8)
a = a.parse_args()
r = [x for x in csv.DictReader(open(a.file)) if a.t0 <= int(x["t_ms"]) / 1000 <= a.t1]
t = [int(x["t_ms"]) / 1000 for x in r]
ref = [float(x["ref"]) * 360 / CPR for x in r]
pos = [int(x["pos"]) * 360 / CPR for x in r]
u = [int(x["u_x1000"]) / 1000 for x in r]

fig = plt.figure(figsize=(11, 7.5), constrained_layout=True)
gs = fig.add_gridspec(2, 2, height_ratios=[2, 1])
ax = fig.add_subplot(gs[0, 0]); az = fig.add_subplot(gs[0, 1]); au = fig.add_subplot(gs[1, :])
for axx in (ax, az):
    axx.step(t, ref, where="post", color="#888", lw=1.2, label="consigna")
    axx.plot(t, pos, color="#1f5fbf", lw=1.6, label="posición")
    axx.set_ylabel("ángulo de salida [°]"); axx.grid(alpha=.3)
ax.set_title("Escalón de 180° cada 2 s"); ax.legend(loc="upper left")
# zoom en el segundo escalón
z0 = a.t0 + 2.0
az.set_xlim(z0 - 0.02, z0 + 0.5)
yr = [p for tt, p in zip(t, pos) if z0 - 0.02 <= tt <= z0 + 0.5]
lvl = max(rr for tt, rr in zip(t, ref) if tt <= z0 + 0.01)
az.set_ylim(min(yr) - 5, lvl + 15)
az.axhspan(lvl - 0.05 * 180, lvl + 0.05 * 180, color="#2a2", alpha=.12, label="banda ±5 %")
az.axvline(z0 + 0.5, color="#c33", ls="--", lw=1, label="límite 0,5 s")
az.set_title("Detalle de un escalón"); az.legend(loc="lower right")
au.plot(t, u, color="#c7701f", lw=1); au.set_ylabel("duty [-1, 1]"); au.set_xlabel("t [s]"); au.grid(alpha=.3)
au.set_title("Acción de control")
fig.savefig(a.out, dpi=110)
print(a.out)
