import numpy as np, kin
from scipy.optimize import least_squares
TCP=95.0; Z0=15.0
def ik_full(target, yaw_deg, seeds=30, margin=8):
    lo,hi=kin.LIM[:,0]+np.radians(margin), kin.LIM[:,1]-np.radians(margin)
    t=np.radians(yaw_deg); cdir=np.array([np.cos(t),np.sin(t),0])
    best=None; rng=np.random.default_rng(1)
    def res(q):
        T=np.eye(4); T[2,3]=Z0
        for (xyz,rpy),qi in zip(kin.CHAIN,q): T=T@kin.X(xyz,rpy)@kin.Rz(qi)
        p=T[:3,3]+T[:3,2]*TCP; x=T[:3,0]
        return np.r_[p-target, 100*(T[:3,2]-[0,0,-1]), 100*min(np.linalg.norm(x-cdir),np.linalg.norm(x+cdir))]
    for i in range(seeds):
        r=least_squares(res,rng.uniform(lo,hi),bounds=(lo,hi),max_nfev=500)
        e=np.linalg.norm(r.fun)
        if best is None or e<best[0]: best=(e,r.x)
        if e<0.5: break
    return best[0]<0.5, best[1]
