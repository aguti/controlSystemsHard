import math, itertools, numpy as np
from multiprocessing import Pool
import design, sim
from ctrl import Gains

def mc(args):
    Q, R, thc, wc, N = args
    design.Q = np.diag(Q); design.R = np.array([[R]])
    K, poles = design.lqr()
    g = Gains(k=tuple(K), th_catch=math.radians(thc), w_catch=wc)
    rng = np.random.default_rng(1); ok = 0; xs = []; ths = []
    for i in range(N):
        err=dict(K=rng.uniform(0.8,1.2),tau=rng.uniform(0.75,1.3),u0=rng.uniform(0.5,1.6),w0=rng.uniform(0.95,1.05),b=rng.uniform(0.8,1.2),c=rng.uniform(0.5,2),fc=rng.uniform(0.5,2))
        phi0=rng.uniform(-0.02,0.02)
        lg,_ = sim.run(15, gains=g, err=err, seed=i, phi0=phi0, noise_cnt=1, delay_ticks=1)
        s = sim.summary(lg)
        if s['held'] and not s['fault']:
            ok += 1; xs.append(s['x_rms_end']); ths.append(s['th_rms_end'])
    return (Q, R, thc, wc, ok, N, np.mean(xs) if xs else None, np.mean(ths) if ths else None, K)

if __name__ == "__main__":
    combos = []
    for Q, R in [((60,4,30,0.5),0.05), ((60,4,30,0.5),0.2), ((60,4,30,0.5),0.5), ((20,2,30,0.5),0.2), ((100,10,50,1),0.5)]:
        for thc, wc in [(20,4), (12,3), (8,2.5)]:
            combos.append((Q, R, thc, wc, 40))
    with Pool(8) as p:
        for r in p.imap(mc, combos):
            Q,R,thc,wc,ok,N,xr,thr,K = r
            print(f"Q={Q} R={R} catch={thc}deg/{wc} -> {ok}/{N}  x_rms={xr and round(xr,1)} mm th_rms={thr and round(thr,2)} deg  K={np.round(K,2)}", flush=True)
