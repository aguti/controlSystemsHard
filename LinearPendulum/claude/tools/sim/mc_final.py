import math, numpy as np
from multiprocessing import Pool
import sim
from ctrl import BALANCE
def one(args):
    d, i = args
    rng=np.random.default_rng(2000+i)
    err=dict(K=rng.uniform(0.85,1.15),tau=rng.uniform(0.8,1.25),u0=rng.uniform(0.5,1.6),w0=rng.uniform(0.98,1.02),b=rng.uniform(0.85,1.15),c=rng.uniform(0.5,2),fc=rng.uniform(0.5,2))
    ze=math.radians(rng.uniform(-1,1))
    lg,_=sim.run(20, err=err, seed=i, phi0=rng.uniform(-0.02,0.02), noise_cnt=1, delay_ticks=d, zero_err=ze)
    s=sim.summary(lg); ok=s['held'] and not s['fault']
    app=xm=None
    if ok:
        m=(lg[:,0]>15)&(lg[:,7]==BALANCE); a=lg[m,5]; app=a.max()-a.min(); xm=abs(np.mean(lg[m,1]))*1000
    return ok, s['t_catch'], s['xmax'], app, xm
with Pool(11) as p:
    for d in (1, 5, 9, 14):
        r=p.map(one, [(d,i) for i in range(100)]); ok=[x for x in r if x[0]]
        print(f"retardo {d:2d} ms: {len(ok)}/100 | captura mediana {np.median([x[1] for x in ok]):.2f} s | xmax peor {max(x[2] for x in ok)*100:.1f} cm | a p-p mediana {np.median([x[3] for x in ok]):.1f} m/s² | |x medio| a los 15-20 s: mediana {np.median([x[4] for x in ok]):.1f} mm, peor {max(x[4] for x in ok):.1f} mm", flush=True)
