import numpy as np
from scipy.optimize import least_squares
def X(xyz,rpy):
    r,p,y=rpy
    Rx=np.array([[1,0,0],[0,np.cos(r),-np.sin(r)],[0,np.sin(r),np.cos(r)]])
    Ry=np.array([[np.cos(p),0,np.sin(p)],[0,1,0],[-np.sin(p),0,np.cos(p)]])
    Rz=np.array([[np.cos(y),-np.sin(y),0],[np.sin(y),np.cos(y),0],[0,0,1]])
    T=np.eye(4); T[:3,:3]=Rz@Ry@Rx; T[:3,3]=xyz; return T
def Rz(q):
    T=np.eye(4); c,s=np.cos(q),np.sin(q); T[:2,:2]=[[c,-s],[s,c]]; return T
# myCobot 280 M5 chain from Elephant's URDF (metres -> mm)
CHAIN=[([0,0,131.56],[0,0,0]),([0,0,0],[0,1.5708,-1.5708]),([-110.4,0,0],[0,0,0]),
       ([-96,0,64.62],[0,0,-1.5708]),([0,-73.18,0],[1.5708,-1.5708,0]),([0,45.6,0],[-1.5708,0,0])]
LIM=np.radians([[-168,168],[-140,140],[-150,150],[-150,150],[-155,160],[-180,180]])
def fk(q, tcp=0.0, z0=0.0):
    T=np.eye(4); T[2,3]=z0
    for (xyz,rpy),qi in zip(CHAIN,q): T=T@X(xyz,rpy)@Rz(qi)
    p=T[:3,3]+T[:3,2]*tcp
    return p, T[:3,2]
def ik_down(target, tcp, z0, seeds=12, rng=np.random.default_rng(0), margin=np.radians(8)):
    lo,hi=LIM[:,0]+margin, LIM[:,1]-margin
    best=None
    def res(q):
        p,zax=fk(q,tcp,z0)
        return np.r_[p-target, 100*(zax-np.array([0,0,-1]))]
    for i in range(seeds):
        q0=rng.uniform(lo,hi)
        r=least_squares(res,q0,bounds=(lo,hi),xtol=1e-9,ftol=1e-9,max_nfev=400)
        err=np.linalg.norm(r.fun)
        if best is None or err<best[0]: best=(err,r.x)
        if err<0.5: break
    return best
