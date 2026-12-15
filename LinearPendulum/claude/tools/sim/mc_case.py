import sys, numpy as np, sim
def case(i, T=15, gains=None, png=None):
    rng=np.random.default_rng(1)
    for j in range(i+1):
        err=dict(K=rng.uniform(0.8,1.2),tau=rng.uniform(0.75,1.3),u0=rng.uniform(0.5,1.6),w0=rng.uniform(0.95,1.05),b=rng.uniform(0.8,1.2),c=rng.uniform(0.5,2),fc=rng.uniform(0.5,2))
        phi0=rng.uniform(-0.02,0.02)
    lg,_=sim.run(T,gains=gains,err=err,seed=i,phi0=phi0,noise_cnt=1,delay_ticks=1)
    if png: sim.plot(lg,png)
    return lg
if __name__=="__main__":
    i=int(sys.argv[1]); lg=case(i,png=f'/tmp/claude-1000/s/276278797483/scratchpad/case{i}.png')
    st=lg[:,7]; t=lg[:,0]
    for c in np.where(np.diff(st)!=0)[0]:
        print('t=%.3f estado %d->%d th=%.1f w=%.2f x=%.3f v=%.3f'%(t[c+1],st[c],st[c+1],np.degrees(lg[c+1,3]),lg[c+1,4],lg[c+1,1],lg[c+1,2]))
