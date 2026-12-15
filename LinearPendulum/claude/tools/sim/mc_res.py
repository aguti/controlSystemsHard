import math, sys, numpy as np
from multiprocessing import Pool
import sim
from robust import make
from ctrl import BALANCE
CFGS = {'actual': dict(), 'R1+notch12Q0.7': dict(R=1.0, notch=12, nq=0.7), 'R1+notch13Q1': dict(R=1.0, notch=13, nq=1),
        'R1+obs10': dict(R=1.0, wop=10)}
def one(args):
    name, i = args
    rng = np.random.default_rng(5000 + i)
    err = dict(K=rng.uniform(0.85, 1.15), tau=rng.uniform(0.8, 1.25), u0=rng.uniform(0.5, 1.6), w0=rng.uniform(0.98, 1.02),
               b=rng.uniform(0.9, 1.3), c=rng.uniform(0.5, 2), fc=rng.uniform(0.5, 2), fr=rng.uniform(0.85, 1.15), zr=rng.uniform(0.5, 1.5))
    lg, _ = sim.run(16, gains=make(CFGS[name]), err=err, seed=i, phi0=rng.uniform(-0.02, 0.02), noise_cnt=1,
                    delay_ticks=int(rng.integers(1, 4)), zero_err=math.radians(rng.uniform(-1, 1)))
    st = lg[:, 7]; s = (lg[:, 0] > 10) & (st == BALANCE)
    if s.sum() < 5900 or np.any(st == 3):
        return None
    return lg[s, 5].std(), np.degrees(np.std(lg[s, 3])), abs(np.mean(lg[s, 1])) * 1000
with Pool(12) as p:
    for name in CFGS:
        r = p.map(one, [(name, i) for i in range(100)]); ok = [x for x in r if x]
        a = np.array([x[0] for x in ok])
        print(f"{name:<16} equilibra {len(ok):3d}/100 | a std: mediana {np.median(a):.2f}, p90 {np.percentile(a,90):.2f}, peor {a.max():.2f} m/s² | "
              f"vibración grande (a std>1): {np.sum(a>1)} | theta std mediana {np.median([x[1] for x in ok]):.2f} deg", flush=True)
