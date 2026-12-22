import numpy as np
from shapely.geometry import Polygon, box as sbox, Point
from shapely import affinity
# ---- robot-centred coordinates (mm): robot axis at (0,0), table z=0,
# +Y toward the table edge / front plate, -Y toward the back, +X = user's LEFT
# when standing at the table edge facing the robot.
CUBE=30.0
FINGER_OUT=37.0     # measured: fingers 70 mm across the outside when open (+2 mm)
FINGER_W=10.5       # finger half-width across the closing direction
BODY_C=47.0         # measured: whole hand 94 mm across when open
BODY_P=(-37.7,13.1) # gripper body extent across closing direction (asymmetric)
MARGIN=4.0
BASE=sbox(-75,-75,75,75)            # measured: square base, edge 73 mm from the axis
FRONT_PLATE=sbox(-72,20,72,115)     # existing yellow plate
def pol(r,th):  # th in degrees, measured from -Y toward +X
    t=np.radians(th); return np.array([r*np.sin(t), -r*np.cos(t)])
def tangent(th):
    t=np.radians(th); return np.array([np.cos(t), np.sin(t)])
def rect(c,u,a,b0,b1):
    """rectangle centred c, axis u: +-a along u, b0..b1 along perpendicular"""
    p=np.array([-u[1],u[0]])
    pts=[c+u*s+p*t for s,t in [(-a,b0),(a,b0),(a,b1),(-a,b1)]]
    return Polygon(pts)
def make_layout(bank_inner=(145,12,28.5,4), bank_outer=(205,24,20.5,5),
                towers=(175,-28,-30,3), station=(215,0)):
    P=[]
    r,t0,dt,n=bank_inner
    P+=[dict(kind='bank',r=r,th=t0+dt*k) for k in range(n)]
    r,t0,dt,n=bank_outer
    P+=[dict(kind='bank',r=r,th=t0+dt*k) for k in range(n)]
    r,t0,dt,n=towers
    P+=[dict(kind='tower',r=r,th=t0+dt*k) for k in range(n)]
    P.append(dict(kind='station',r=station[0],th=station[1]))
    for p in P:
        p['xy']=pol(p['r'],p['th']); p['c']=tangent(p['th'])   # fingers close tangentially
        if p['kind']=='station':
            # module: pocket toward the robot, sensor tower on the outside
            radial=-np.array([np.sin(np.radians(p['th'])),-np.cos(np.radians(p['th']))])  # toward robot
            p['obj']=rect(p['xy'],p['c'],25.4,-33.1-0,27.0) if False else None
            u=p['c']; pp=np.array([-u[1],u[0]])
            # local module x (tower at -x) maps to -radial(=outward)... build directly
            pts=[]
            for lx,ly in [(-33.1,-25.4),(27.0,-25.4),(27.0,25.4),(-33.1,25.4)]:
                pts.append(p['xy']+(-radial)*(-lx)*(-1)+u*ly) # placeholder, replaced below
            outward=-radial
            pts=[p['xy']+outward*(-lx)+u*ly for lx,ly in [(-33.1,-25.4),(27.0,-25.4),(27.0,25.4),(-33.1,25.4)]]
            p['obj']=Polygon(pts)
        else:
            p['obj']=rect(p['xy'],p['c'],CUBE/2+0.5,-(CUBE/2+0.5),CUBE/2+0.5)
        p['finger']=rect(p['xy'],p['c'],FINGER_OUT,-FINGER_W,FINGER_W)
        # body may face either way across the closing direction; keep the better one later
        p['body']=[rect(p['xy'],p['c'],BODY_C,*BODY_P), rect(p['xy'],p['c'],BODY_C,-BODY_P[1],-BODY_P[0])]
    return P
def check(P, rmin=140, rmax_bank=235, rmax_tower=200, verbose=True):
    bad=[]
    for i,p in enumerate(P):
        rr=p['r']
        if rr<rmin: bad.append((i,'too close %.0f'%rr))
        if p['kind'] in('bank','station') and rr>rmax_bank: bad.append((i,'too far %.0f'%rr))
        if p['kind']=='tower' and rr>rmax_tower: bad.append((i,'tower too far %.0f'%rr))
        if p['finger'].buffer(MARGIN).intersects(BASE) or p['finger'].intersects(FRONT_PLATE): bad.append((i,'fingers hit base/front plate'))
        for j,q in enumerate(P):
            if i==j: continue
            d=p['finger'].distance(q['obj'])
            if d<MARGIN: bad.append((i,'fingers %.1f mm from %s %d'%(d,q['kind'],j)))
        # body vs towers (towers are taller than the body bottom)
        tall=[q for j,q in enumerate(P) if q['kind']=='tower' and j!=i]
        if p['kind']=='station': pass
        ok=[all(b.distance(q['obj'])>=MARGIN for q in tall) for b in p['body']]
        if not any(ok): bad.append((i,'gripper body hits a tower'))
        p['body_side']=0 if ok[0] else 1
    if verbose:
        for i,p in enumerate(P):
            print('%2d %-7s r=%5.1f th=%6.1f  xy=(%6.1f,%6.1f)'%(i,p['kind'],p['r'],p['th'],*p['xy']))
        print('PROBLEMS:' if bad else 'all clear', *bad, sep='\n  ')
    return bad
if __name__=='__main__':
    check(make_layout())
