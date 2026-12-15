import math, numpy as np
from multiprocessing import Pool
import sim
from ctrl import Gains
from params import K_CART
def mc(kvk, N=60):
    g = Gains(kv=kvk / K_CART)
    rng = np.random.default_rng(7); ok = 0; xs=[]; ths=[]; fails=[]
    for i in range(N):
        err=dict(K=rng.uniform(0.8,1.2),tau=rng.uniform(0.75,1.3),u0=rng.uniform(0.5,1.6),w0=rng.uniform(0.95,1.05),b=rng.uniform(0.8,1.2),c=rng.uniform(0.5,2),fc=rng.uniform(0.5,2))
        phi0=rng.uniform(-0.02,0.02)
        lg,_ = sim.run(15, gains=g, err=err, seed=i, phi0=phi0, noise_cnt=1, delay_ticks=1)
        s = sim.summary(lg)
        if s['held'] and not s['fault']: ok += 1; xs.append(s['x_rms_end']); ths.append(s['th_rms_end'])
        else: fails.append(i)
    lg,_ = sim.run(15, gains=g)
    sn = sim.summary(lg)
    return kvk, ok, N, np.mean(xs), np.mean(ths), fails, sn
with Pool(6) as p:
    for kvk, ok, N, xr, thr, fails, sn in p.imap(mc, [1, 2, 4, 6, 10, 15]):
        print(f"kv*K={kvk:>3}: {ok}/{N}  x_rms={xr:.1f} mm  th_rms={thr:.2f} deg  failures={fails}  | nominal catch={sn['t_catch']} x_rms={sn['x_rms_end'] and round(sn['x_rms_end'],1)} th_rms={sn['th_rms_end'] and round(sn['th_rms_end'],2)}", flush=True)
