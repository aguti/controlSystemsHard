#!/usr/bin/env python3
"""Increasing pushes: is the rod held, recovered (falls and is swung up again) or does it fail?"""
import math, sys
import numpy as np
from functools import partial
from multiprocessing import Pool
import sim
from ctrl import Gains, BALANCE, FAULT, BRAKE
T0 = 8.0
DWS = np.arange(1.0, 12.01, 0.5)
def one(args):
    kw, dw, sgn, err, seed = args
    lg, _ = sim.run(T0 + 9, gains=Gains(**kw), err=err, seed=seed, delay_ticks=1, noise_cnt=1, push=(T0, sgn * dw, 0.03))
    st = lg[:, 7]; t = lg[:, 0]; a = t >= T0
    xm = np.abs(lg[a, 1]).max() * 100
    if np.any(st[a] == FAULT): return 'F', xm, None
    left = np.any(st[a] != BALANCE)
    if not left: return 'M', xm, None
    if st[-1] == BALANCE:
        i = np.where(a & (st != BALANCE))[0]; j = np.where((t > t[i[-1]]) )[0][0]
        return 'R', xm, t[i[-1]] - T0
    return 'N', xm, None
def table(kw, pool, err=None, seed=0, verbose=True):
    out = {}
    for sgn in (1, -1):
        r = pool.map(one, [(kw, dw, sgn, err or {}, seed) for dw in DWS])
        out[sgn] = r
        if verbose:
            print(f"   sign {sgn:+d}: " + " ".join(f"{dw:g}:{c}" for dw, (c, xm, tr) in zip(DWS, r)))
    return out
if __name__ == "__main__":
    with Pool(12) as p:
        for kw in (dict(brk_on=0), dict(brk_on=1)):
            print(kw or "default gains")
            r = table(kw, p)
            for sgn in (1, -1):
                rr = [(dw, x) for dw, x in zip(DWS, r[sgn]) if x[0] == 'R']
                if rr: print(f"   sign {sgn:+d} recoveries: max x {max(x[1] for _, x in rr):.1f} cm, time back to balance {np.median([x[2] for _, x in rr]):.1f} s (median)")
    print("M = held, R = falls and recovers by itself, F = fault (x cut-off), N = never balances again")
