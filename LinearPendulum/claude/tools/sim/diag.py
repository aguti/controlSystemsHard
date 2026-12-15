import math, sys, numpy as np, sim
from ctrl import Gains
thc, wc = float(sys.argv[1]), float(sys.argv[2])
g = Gains(th_catch=math.radians(thc), w_catch=wc)
rng = np.random.default_rng(1)
for i in range(40):
    err=dict(K=rng.uniform(0.8,1.2),tau=rng.uniform(0.75,1.3),u0=rng.uniform(0.5,1.6),w0=rng.uniform(0.95,1.05),b=rng.uniform(0.8,1.2),c=rng.uniform(0.5,2),fc=rng.uniform(0.5,2))
    phi0=rng.uniform(-0.02,0.02)
    lg,_ = sim.run(15, gains=g, err=err, seed=i, phi0=phi0, noise_cnt=1, delay_ticks=1)
    s = sim.summary(lg)
    if s['held'] and not s['fault']: continue
    st=lg[:,7]; t=lg[:,0]; tr=[]
    for c in np.where(np.diff(st)!=0)[0]:
        tr.append('%.2fs %d->%d th=%.0f w=%.1f x=%.3f v=%.2f'%(t[c+1],st[c],st[c+1],np.degrees(lg[c+1,3]),lg[c+1,4],lg[c+1,1],lg[c+1,2]))
    E = lg[:,8]; Emax = E[st==1].max() if np.any(st==1) else None
    print(i, {k: round(v,2) for k,v in err.items()}, 'Emax_swing/2w0^2=%.2f'%(Emax/(2*10.698**2)), 'xmax=%.3f'%s['xmax'])
    for x in tr: print('     ', x)
