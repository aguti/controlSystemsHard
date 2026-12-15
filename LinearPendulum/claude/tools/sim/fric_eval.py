import numpy as np, sys
from multiprocessing import Pool
import sim
from ctrl import Gains, BALANCE
PLANTS=[dict(), dict(us=1.25), dict(us=0.85, u0=0.8), dict(b=1.15, zr=0.6), dict(fr=0.9, us=1.2), dict(K=0.9, tau=1.2, us=1.2)]
CANDS={
 'base': {},
 'fc1 v100': dict(fc_mode=1),
 'fc1 v30': dict(fc_mode=1, fc_v=30),
 'fc1 v30 k0.8': dict(fc_mode=1, fc_v=30, fc_k=0.8),
 'dith .03/4': dict(dith_a=0.03, dith_ms=4),
 'dith .05/4': dict(dith_a=0.05, dith_ms=4),
 'dith .05/2': dict(dith_a=0.05, dith_ms=2),
 'fc1 v30 + dith .03/4': dict(fc_mode=1, fc_v=30, dith_a=0.03, dith_ms=4),
}
def one(a):
    name,e,seed=a
    g=Gains(**CANDS[name])
    lg,_=sim.run(35, gains=g, err=e, delay_ticks=1, noise_cnt=1, seed=seed)
    st=lg[:,7]; s=(lg[:,0]>10)&(st==BALANCE)
    if s.sum()<24000 or np.any(st==3): return None
    return lg[s,1].std()*1000, np.ptp(lg[s,1])*1000, np.degrees(lg[s,3].std()), lg[s,5].std(), lg[s,6].std(), np.mean(np.abs(lg[s,2])<0.002)
with Pool(12) as p:
    for name in CANDS:
        r=p.map(one,[(name,e,i) for i,e in enumerate(PLANTS)])
        ok=[x for x in r if x]
        A=np.array(ok)
        print(f"{name:<22} {len(ok)}/{len(PLANTS)} | x std mean {A[:,0].mean():5.1f} worst {A[:,0].max():5.1f} mm | x p-p worst {A[:,1].max():5.1f} | th std {A[:,2].mean():.2f} | a std {A[:,3].mean():.2f} worst {A[:,3].max():.2f} | duty std {A[:,4].mean():.3f} | stuck {A[:,5].mean()*100:3.0f}%", flush=True)
