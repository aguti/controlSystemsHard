import numpy as np, itertools
from multiprocessing import Pool
import design, sim
from ctrl import Gains, BALANCE
from robust import GRID
def gains(qx,qv,qi):
    design.Q=np.diag((qx,qv,30,0.5)); design.R=np.array([[1.0]]); design.QI=qi
    K,poles=design.lqr(); return tuple(K), poles
def one(a):
    qx,qv,qi,e,T=a
    K,_=gains(qx,qv,qi)
    lg,_=sim.run(T, gains=Gains(k=K), err=e, delay_ticks=1, noise_cnt=1)
    st=lg[:,7]; s=(lg[:,0]>8)&(st==BALANCE)
    if s.sum()<(T-8)*1000*0.95 or np.any(st==3): return None
    return lg[s,1].std()*1000, lg[s,5].std(), np.abs(lg[:,1]).max()*100
combos=[(qx,qv,qi) for qx in (60,200,600) for qv in (4,20) for qi in (20,60)]
with Pool(12) as p:
    for qx,qv,qi in combos:
        K,poles=gains(qx,qv,qi)
        nom=p.map(one,[(qx,qv,qi,e,30) for e in [dict(),dict(us=1.25),dict(K=0.9,tau=1.2,us=1.2)]])
        rob=p.map(one,[(qx,qv,qi,e,14) for e in GRID])
        okn=[x for x in nom if x]; okr=[x for x in rob if x]
        print(f"qx={qx:<4} qv={qv:<3} QI={qi:<3} K={np.round(K,1)} | nominal: x std {np.mean([x[0] for x in okn]):5.1f} mm | resonance grid {len(okr)}/27, worst a std {max(x[1] for x in okr):.2f}, worst xmax {max(x[2] for x in okr):.1f} cm", flush=True)
