import numpy as np, itertools
from multiprocessing import Pool
import design, sim
from ctrl import Gains, BALANCE
from params import K_CART
def ev(args):
    Q, R, kvk = args
    design.Q=np.diag(Q); design.R=np.array([[R]])
    K,poles=design.lqr()
    g=Gains(k=tuple(K), kv=kvk/K_CART)
    res=[]
    for d in (4,9,14):
        lg,_=sim.run(12, gains=g, delay_ticks=d)
        st=lg[:,7]; s=(lg[:,0]>6)&(st==BALANCE)
        if s.sum()<5000 or sim.summary(lg)['fault']: res.append(None); continue
        a=lg[s,5]
        res.append((a.max()-a.min(), np.degrees(np.std(lg[s,3])), np.sqrt(np.mean(lg[s,1]**2))*1000))
    return Q,R,kvk,K,res
combos=[(Q,R,kv) for Q in [(60,4,30,0.5),(30,4,30,2),(30,8,10,1)] for R in [0.05,0.2,0.5,1.0,2.0] for kv in [10,3]]
with Pool(10) as p:
    for Q,R,kv,K,res in p.imap(ev, combos):
        txt="  ".join("FALLA" if r is None else f"d{d}: app={r[0]:4.1f} th={r[1]:.2f} x={r[2]:4.1f}" for d,r in zip((4,9,14),res))
        print(f"Q={Q} R={R:<4} kv={kv:<2} K={np.round(K,1)} | {txt}", flush=True)
