import numpy as np
from multiprocessing import Pool
import design, sim
from ctrl import Gains, BALANCE
from params import K_CART
def one(args):
    R, kvk, d, i = args
    design.Q=np.diag((60,4,30,0.5)); design.R=np.array([[R]])
    K,_=design.lqr(); g=Gains(k=tuple(K), kv=kvk/K_CART)
    rng=np.random.default_rng(1000+i)
    err=dict(K=rng.uniform(0.85,1.15),tau=rng.uniform(0.8,1.25),u0=rng.uniform(0.5,1.6),w0=rng.uniform(0.98,1.02),b=rng.uniform(0.85,1.15),c=rng.uniform(0.5,2),fc=rng.uniform(0.5,2))
    lg,_=sim.run(15, gains=g, err=err, seed=i, phi0=rng.uniform(-0.02,0.02), noise_cnt=1, delay_ticks=d)
    s=sim.summary(lg); ok=s['held'] and not s['fault']
    app=None
    if ok:
        m=(lg[:,0]>10)&(lg[:,7]==BALANCE); a=lg[m,5]; app=a.max()-a.min()
    return ok, s['t_catch'], s['xmax'], app, s['th_rms_end'], s['x_rms_end']
with Pool(11) as p:
    for R in (0.05, 0.2, 0.5):
        for d in (2, 9, 14):
            r=p.map(one, [(R,3,d,i) for i in range(60)])
            ok=[x for x in r if x[0]]
            print(f"R={R:<4} kv*K=3 delay={d:2d} ms: {len(ok)}/60 | worst xmax {max(x[2] for x in ok)*100:.1f} cm | a peak-to-peak median {np.median([x[3] for x in ok]):.1f} m/s² | th {np.mean([x[4] for x in ok]):.2f} deg RMS | x {np.mean([x[5] for x in ok]):.1f} mm RMS", flush=True)
