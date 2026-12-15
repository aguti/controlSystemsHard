#!/usr/bin/env python3
"""Validación del frenado + re-swing: Monte Carlo de arranque (200 plantas) y malla de resonancia (27)."""
import math
import numpy as np
from multiprocessing import Pool
import sim
from ctrl import Gains, BALANCE, FAULT, BRAKE
from robust import GRID

def mc_one(args):
    kw, i = args
    rng = np.random.default_rng(7000 + i)
    err = dict(K=rng.uniform(0.85, 1.15), tau=rng.uniform(0.8, 1.25), u0=rng.uniform(0.6, 1.4), w0=rng.uniform(0.98, 1.02), b=rng.uniform(0.9, 1.3),
               c=rng.uniform(0.5, 2), fc=rng.uniform(0.5, 2), fr=rng.uniform(0.85, 1.15), zr=rng.uniform(0.5, 1.5), us=rng.uniform(0.9, 1.2))
    lg, _ = sim.run(14, gains=Gains(**kw), err=err, seed=i, phi0=rng.uniform(-0.02, 0.02), noise_cnt=1,
                    delay_ticks=int(rng.integers(1, 4)), zero_err=math.radians(rng.uniform(-1, 1)))
    st = lg[:, 7]
    return (not np.any(st == FAULT)) and np.all(st[-3000:] == BALANCE), bool(np.any(st == BRAKE)), np.abs(lg[:, 1]).max() * 100

def grid_one(args):
    kw, e = args
    lg, _ = sim.run(14, gains=Gains(**kw), err=e, delay_ticks=1, noise_cnt=1)
    st = lg[:, 7]; s = (lg[:, 0] > 7) & (st == BALANCE)
    return (s.sum() > 6500 and not np.any(st == FAULT)), (lg[s, 5].std() if s.sum() else np.nan)

if __name__ == "__main__":
    with Pool(12) as p:
        for name, kw in (("sin frenado", dict(brk_on=0)), ("con frenado", dict(brk_on=1))):
            r = p.map(mc_one, [(kw, i) for i in range(200)])
            g = p.map(grid_one, [(kw, e) for e in GRID])
            print(f"{name}: MC 200 equilibrio al final {sum(x[0] for x in r)}/200, con frenado {sum(x[1] for x in r)}, "
                  f"x máx {max(x[2] for x in r):.1f} cm | malla {sum(x[0] for x in g)}/27, a std peor {np.nanmax([x[1] for x in g if x[0]]):.2f}", flush=True)
