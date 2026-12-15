#!/usr/bin/env python3
"""Rechazo de perturbaciones: máximo empujón recuperable (salto de velocidad angular de la varilla)."""
import math, sys
import numpy as np
from multiprocessing import Pool
import sim
from ctrl import Gains, BALANCE, FAULT

T_PUSH, DUR = 8.0, 0.03
DWS = np.arange(0.5, 8.01, 0.25)

def one(args):
    make, dw, sgn, err, seed = args
    g = make()
    lg, _ = sim.run(T_PUSH + 4, gains=g, err=err, seed=seed, delay_ticks=1, noise_cnt=1, push=(T_PUSH, sgn * dw, DUR))
    st = lg[:, 7]; t = lg[:, 0]
    after = t >= T_PUSH
    ok = (not np.any(st[after] == FAULT)) and np.all(st[t > T_PUSH + 3] == BALANCE)
    m = after & (t < T_PUSH + 3)
    return ok, np.degrees(np.abs(lg[m, 3])).max(), np.abs(lg[m, 1]).max() * 100

def max_dw(make, pool, err=None, seed=0):
    res = {}
    for sgn in (1, -1):
        r = pool.map(one, [(make, dw, sgn, err or {}, seed) for dw in DWS])
        best = 0.0
        for dw, (ok, thm, xm) in zip(DWS, r):
            if ok: best = dw
            else: break
        res[sgn] = (best, r)
    return res

if __name__ == "__main__":
    with Pool(12) as p:
        res = max_dw(Gains, p)
        for sgn, (best, r) in res.items():
            print(f"signo {sgn:+d}: máx. dw recuperable {best:.2f} rad/s")
            for dw, (ok, thm, xm) in zip(DWS, r):
                if dw > best + 1: break
                print(f"   dw {dw:4.2f}: {'OK ' if ok else 'FAL'} theta máx {thm:5.1f}°, x máx {xm:5.1f} cm")
