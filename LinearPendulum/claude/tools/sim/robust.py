#!/usr/bin/env python3
"""Evalúa configuraciones del control en una malla de plantas con resonancia (robustez)."""
import itertools, math, sys
import numpy as np
from multiprocessing import Pool
from scipy import signal
import design, sim
from ctrl import Gains, BALANCE
from params import TS, K_CART

GRID = [dict(b=b, zr=zr, fr=fr) for b in (0.9, 1.15, 1.3) for zr in (0.5, 1.0, 1.5) for fr in (0.85, 1.0, 1.15)]

def make(cfg):
    design.Q = np.diag(cfg.get('Q', (60, 4, 30, 0.5))); design.R = np.array([[cfg.get('R', 0.2)]])
    design.QI = cfg.get('QI', 20.0)
    if 'wop' in cfg: design.WO_PEND = 2 * np.pi * cfg['wop']
    K, _ = design.lqr()
    sos = []
    if cfg.get('lp'):
        sos += list(signal.butter(2, cfg['lp'], fs=1 / TS, output='sos'))
    if cfg.get('notch'):
        b, a = signal.iirnotch(cfg['notch'], cfg.get('nq', 2.0), fs=1 / TS)
        sos += list(signal.tf2sos(b, a))
    g = Gains(k=tuple(K), kv=cfg.get('kv', 3) / K_CART, afilt=tuple(map(tuple, sos)))
    if 'wop' in cfg:
        g.lp1, g.lp2 = design.observer_gains(design.WO_PEND)
    return g

def one(args):
    cfg, e = args
    g = make(cfg)
    lg, _ = sim.run(14, gains=g, err=e, delay_ticks=1, noise_cnt=1)
    st = lg[:, 7]; s = (lg[:, 0] > 7) & (st == BALANCE)
    held = s.sum() > 6500 and not np.any(st == 3)
    if not held:
        return None
    a = lg[s, 5]
    return a.std(), np.degrees(np.std(lg[s, 3])), np.std(lg[s, 1]) * 1000

def evaluate(cfg, pool):
    r = pool.map(one, [(cfg, e) for e in GRID])
    ok = [x for x in r if x is not None]
    worst = max(x[0] for x in ok) if ok else float('nan')
    return len(ok), worst, np.median([x[0] for x in ok]) if ok else float('nan'), np.median([x[2] for x in ok]) if ok else float('nan')

CFGS = [
    dict(name='actual'),
    dict(name='R=0.5', R=0.5), dict(name='R=1', R=1.0), dict(name='R=2', R=2.0),
    dict(name='LP 8Hz', lp=8), dict(name='LP 6Hz', lp=6), dict(name='LP 4Hz', lp=4),
    dict(name='notch 14.5 Q2', notch=14.5, nq=2), dict(name='notch 13 Q1', notch=13, nq=1),
    dict(name='R=1 + LP 6', R=1.0, lp=6), dict(name='R=1 + notch13', R=1.0, notch=13, nq=1),
    dict(name='R=2 + LP 6', R=2.0, lp=6), dict(name='R=1 obs10Hz', R=1.0, wop=10),
    dict(name='Qw alto', Q=(60, 4, 30, 5), R=1.0),
]
if __name__ == '__main__':
    sel = sys.argv[1:] 
    with Pool(12) as p:
        for c in CFGS:
            if sel and c['name'] not in sel: continue
            n, w, m, xs = evaluate(c, p)
            print(f"{c['name']:<18} equilibra {n:2d}/{len(GRID)} | a std peor {w:5.2f}  mediana {m:5.2f} m/s² | x std mediana {xs:4.1f} mm", flush=True)
