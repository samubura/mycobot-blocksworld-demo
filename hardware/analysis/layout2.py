"""Rotation-free clearance model from the measured gripper:
   fingers (low, near the cube): circle r=37 mm around the grasp point (70 mm open + margin)
   hand (higher up, incl. the servo box on the back): circle r=50 mm  -> matters only next to towers
   everything kept behind the robot's side-to-side line (180 deg), plate margin 10 mm."""
import numpy as np
from shapely.geometry import Point, Polygon, box as sbox
import layout
FINGER_R, HAND_R, MARGIN, PLATE_M = 37.0, 50.0, 4.0, 10.0
BASE = sbox(-75, -75, 75, 75)
FRONT = sbox(-400, 4, 400, 400)
def build(bank_inner, bank_outer, towers, station):
    P = layout.make_layout(bank_inner=bank_inner, bank_outer=bank_outer, towers=towers, station=station)
    for p in P:
        p['finger'] = Point(*p['xy']).buffer(FINGER_R, 48)
        p['hand'] = Point(*p['xy']).buffer(HAND_R, 48)
    return P
def check(P, rmin=160, rmax_bank=235, rmax_tower=215):
    bad = []
    for i, p in enumerate(P):
        if p['r'] < rmin: bad.append((i, 'too close'))
        if p['kind'] != 'tower' and p['r'] > rmax_bank: bad.append((i, 'too far'))
        if p['kind'] == 'tower' and p['r'] > rmax_tower: bad.append((i, 'tower too far'))
        if p['finger'].distance(BASE) < MARGIN: bad.append((i, 'fingers near base'))
        if p['obj'].buffer(PLATE_M).intersects(FRONT): bad.append((i, 'beyond 180 deg'))
        for j, q in enumerate(P):
            if i == j: continue
            if p['finger'].distance(q['obj']) < MARGIN: bad.append((i, 'fingers hit %d' % j))
            if q['kind'] == 'tower' and p['hand'].distance(q['obj']) < MARGIN: bad.append((i, 'hand hits tower %d' % j))
    return bad
