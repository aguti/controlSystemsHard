import numpy as np
from multiprocessing import Pool
import sim
def one(args):
    i, scen = args
    rng = np.random.default_rng(1000 + i)
    if scen == 'realistic':
        err=dict(K=rng.uniform(0.85,1.15),tau=rng.uniform(0.8,1.25),u0=rng.uniform(0.5,1.6),w0=rng.uniform(0.98,1.02),b=rng.uniform(0.85,1.15),c=rng.uniform(0.5,2),fc=rng.uniform(0.5,2))
        lg,_ = sim.run(15, err=err, seed=i, phi0=rng.uniform(-0.02,0.02), noise_cnt=1, delay_ticks=1)
    else:
        err=dict(K=rng.uniform(0.8,1.2),tau=rng.uniform(0.75,1.3),u0=rng.uniform(0.5,1.6),w0=rng.uniform(0.95,1.05),b=rng.uniform(0.8,1.2),c=rng.uniform(0.5,2),fc=rng.uniform(0.5,2))
        lg,_ = sim.run(15, err=err, seed=i, phi0=rng.uniform(-0.02,0.02), noise_cnt=2, delay_ticks=3)
    return scen, sim.summary(lg)
with Pool(10) as p:
    for scen in ('realistic', 'pessimistic'):
        R = [s for _, s in p.map(one, [(i, scen) for i in range(100)])]
        ok = [s for s in R if s['held'] and not s['fault']]
        tc = [s['t_catch'] for s in ok]
        print(f"{scen:11s}: {len(ok)}/100 balance | time to balance: median {np.median(tc):.2f} s, max {max(tc):.2f} s | "
              f"x max {np.median([s['xmax'] for s in ok])*100:.1f} cm (median), {max(s['xmax'] for s in ok)*100:.1f} cm (worst) | "
              f"steady state: x {np.mean([s['x_rms_end'] for s in ok]):.1f} mm RMS, theta {np.mean([s['th_rms_end'] for s in ok]):.2f} deg RMS", flush=True)
