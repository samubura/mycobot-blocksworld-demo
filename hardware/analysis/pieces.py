import numpy as np, itertools
from shapely.geometry import Polygon, LineString
from shapely import affinity
import layout
def sector(r0,r1,t0,t1,n=90):
    th=np.radians(np.linspace(t0,t1,n))
    return Polygon([(r1*np.sin(t),-r1*np.cos(t)) for t in th]+[(r0*np.sin(t),-r0*np.cos(t)) for t in th[::-1]])
def fits(p,S=238):
    for a in range(0,90,2):
        b=affinity.rotate(p,a,origin='centroid').bounds
        if b[2]-b[0]<=S and b[3]-b[1]<=S: return a
    return None
def ray(th,r0=60,r1=320):
    t=np.radians(th); return LineString([(r0*np.sin(t),-r0*np.cos(t)),(r1*np.sin(t),-r1*np.cos(t))])
D=70.0
MOUNT=Polygon([(-72,-D-16.25),(72,-D-16.25),(72,-D+24.75),(-72,-D+24.75)])
BRIDGE=Polygon([(-72,-125),(72,-125),(72,-D-16),(-72,-D-16)])
OUT={'bank':233,'station':252,'tower':210}
def outline(P):
    # left: bank band; centre: up to station; right: tower band
    return dict(bank=sector(118,233,-10,114), tower=sector(140,210,-102,-5), station=sector(100,252,-16,20))
def seam_ok(th,P,clear=6.0):
    L=ray(th)
    return all(L.distance(p['obj'])>=clear for p in P)
P=layout.make_layout(); layout.check(P,verbose=False)
full=sector(118,233,-10,114).union(sector(140,210,-102,-5)).union(sector(100,252,-16,20)).union(BRIDGE).union(MOUNT)
cands=[t for t in np.arange(-100,114,0.5) if seam_ok(t,P)]
best=None
for c1,c2,c3 in itertools.combinations(cands,3):
    if not(-60<c1<-5 and 5<c2<70 and c2+20<c3<105): continue
    def wedge(t0,t1): return sector(0,400,t0,t1)
    pieces={'right':full.intersection(wedge(-110,c1)),'center':full.intersection(wedge(c1,c2)).union(MOUNT).union(BRIDGE),
            'left1':full.intersection(wedge(c2,c3)),'left2':full.intersection(wedge(c3,120))}
    pieces['right']=pieces['right'].difference(pieces['center']); pieces['left1']=pieces['left1'].difference(pieces['center'])
    if all(fits(p) is not None for p in pieces.values()):
        score=max(max(affinity.rotate(p,fits(p),origin='centroid').bounds[2:]) for p in pieces.values())
        if best is None or score<best[0]: best=(score,(c1,c2,c3))
print('candidate seam angles',len(cands)); print('best cuts',best)
