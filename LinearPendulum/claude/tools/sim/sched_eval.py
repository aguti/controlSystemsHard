import math, numpy as np
from multiprocessing import Pool
import design, sim
from ctrl import Gains, BALANCE
from robust import GRID
def K(qx,qv,qth=30,qw=0.5,R=1.0):
    design.Q=np.diag((qx,qv,qth,qw)); design.R=np.array([[R]]); design.QI=20
    return tuple(design.lqr()[0])
KN=K(60,4)
C={'none': None, 'qx600 qv20 1s': (K(600,20),1000), 'qx600 qv20 0.5s': (K(600,20),500), 'qx2000 qv50 1s': (K(2000,50),1000),
   'qx2000 qv50 R.3 1s': (K(2000,50,R=0.3),1000)}
def one(a):
    name,i=a
    rng=np.random.default_rng(7000+i)
    err=dict(K=rng.uniform(0.85,1.15),tau=rng.uniform(0.8,1.25),u0=rng.uniform(0.6,1.4),w0=rng.uniform(0.98,1.02),b=rng.uniform(0.9,1.3),
             c=rng.uniform(0.5,2),fc=rng.uniform(0.5,2),fr=rng.uniform(0.85,1.15),zr=rng.uniform(0.5,1.5),us=rng.uniform(0.9,1.2))
    g=Gains(k=KN)
    if C[name]: g.k2,g.k2_ms=C[name]
    lg,_=sim.run(12,gains=g,err=err,seed=i,phi0=rng.uniform(-0.02,0.02),noise_cnt=1,delay_ticks=int(rng.integers(1,4)),zero_err=math.radians(rng.uniform(-1,1)))
    st=lg[:,7]; b=np.where(st==BALANCE)[0]
    if len(b)==0 or np.any(st==3) or st[-1]!=BALANCE: return None
    i0=b[0]; seg=lg[i0:i0+1500]
    return np.abs(lg[i0:,1]).max()*100, seg[:,5].std()
with Pool(12) as p:
    for name in C:
        r=p.map(one,[(name,i) for i in range(100)]); ok=[x for x in r if x]
        xm=np.array([x[0] for x in ok]); av=np.array([x[1] for x in ok])
        print(f"{name:<20} success {len(ok)}/100 | max x after catch: median {np.median(xm):.1f}, p90 {np.percentile(xm,90):.1f}, worst {xm.max():.1f} cm | a std 1.5 s after catch p90 {np.percentile(av,90):.2f}",flush=True)
