import math, numpy as np
from multiprocessing import Pool
import sim
from ctrl import Gains, BALANCE
def one(a):
    thc,wc,i=a
    rng=np.random.default_rng(7000+i)
    err=dict(K=rng.uniform(0.85,1.15),tau=rng.uniform(0.8,1.25),u0=rng.uniform(0.6,1.4),w0=rng.uniform(0.98,1.02),b=rng.uniform(0.9,1.3),
             c=rng.uniform(0.5,2),fc=rng.uniform(0.5,2),fr=rng.uniform(0.85,1.15),zr=rng.uniform(0.5,1.5),us=rng.uniform(0.9,1.2))
    g=Gains(th_catch=math.radians(thc),w_catch=wc)
    lg,_=sim.run(12,gains=g,err=err,seed=i,phi0=rng.uniform(-0.02,0.02),noise_cnt=1,delay_ticks=int(rng.integers(1,4)),zero_err=math.radians(rng.uniform(-1,1)))
    st=lg[:,7]; b=np.where(st==BALANCE)[0]
    if len(b)==0 or np.any(st==3) or st[-1]!=BALANCE: return None
    i0=b[0]; return lg[i0,0], np.abs(lg[i0:,1]).max()*100
with Pool(12) as p:
    for thc,wc in [(20,4),(15,4),(12,3),(10,2.5),(8,2)]:
        r=p.map(one,[(thc,wc,i) for i in range(100)]); ok=[x for x in r if x]
        tc=np.array([x[0] for x in ok]); xm=np.array([x[1] for x in ok])
        print(f"captura {thc:2d}° / {wc} rad/s: éxito {len(ok)}/100 | t captura mediana {np.median(tc):.2f} s, p90 {np.percentile(tc,90):.2f} | x max tras captura: mediana {np.median(xm):.1f}, p90 {np.percentile(xm,90):.1f}, peor {xm.max():.1f} cm",flush=True)
