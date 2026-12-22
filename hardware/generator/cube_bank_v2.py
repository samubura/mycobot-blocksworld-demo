"""
Blocksworld workspace for a myCobot 280 (adaptive gripper) on the Elephant G base.
v2: arc layout sized to the robot's real reach.

Coordinates: robot-centred, millimetres. Robot axis at (0,0), table at z=0.
+Y points toward the table edge (where the yellow front plate and clamp are),
-Y toward the back. +X is the user's LEFT when standing at the table edge
facing the robot.

Layout (all positions checked for reach and gripper clearance):
  - 9 bank pockets on the LEFT, two arcs: r = 167 mm (4) and r = 225 mm (5), 59 mm apart
  - 3 tower bases on the RIGHT, arc r = 180 mm, 72 mm apart (towers up to 4 cubes)
  - colour station between them, r = 165 mm: a low block with the sensor lying face up; the robot
    holds the cube just above it. Grove end toward the M5's red port (robot turned so its screen
    faces the ring; 20 cm cable)
Everything stays behind the robot (180 degrees). The gripper may take cubes at any rotation
(checked with a 37 mm finger circle and a 50 mm hand circle), including at the colour station.

Printed as 4 plate pieces joined by dovetails, each <= 240 x 240 mm:
  plate_center (bolts under the two rear ears with the studs copied from the
  original yellow plate), plate_left1, plate_left2, plate_right.
Plus color_station, cube_30mm, fit_test.

Run: python cube_bank_v2.py base.3mf      (pip install manifold3d trimesh shapely matplotlib)
"""
import sys, json
import numpy as np
import trimesh
from shapely.geometry import Polygon, LineString
from shapely.geometry.polygon import orient
from shapely import affinity
from manifold3d import Manifold, Mesh, CrossSection, JoinType
from matplotlib.textpath import TextPath
from matplotlib.font_manager import FontProperties

# ------------------------------------------------------------- parameters
D_STUD = 57.0      # measured: robot axis to the REAR knob studs (base edge 73 mm - 16 mm)
CUBE = 30.0; CUBE_CHAMFER = 1.5
CLEAR = 0.4; POCKET_DEPTH = 4.5; POCKET_CHAMFER = 2.5   # 2 mm straight wall holds the cube, slope catches ~2.9 mm
SLAB_T = 4.0; DECK_T = 4.0                 # printed: slab z 0..4, deck z 4..8
BANK_INNER = (167.0, 20.27, 20.242, 4)       # radius, first angle, angle step, count (59 mm apart)
BANK_OUTER = (225.0, 23.90, 15.024, 5)
TOWERS = (180.0, -82.0, 23.0, 3)
STATION = (165.0, -10.0)                   # right in front of the M5's Grove port (robot turned around)
# seams between ring pieces: each is a list of radial segments (r_from, r_to, angle)
SEAMS = ([(0, 400, -25.0)],                                # towers | station
         [(0, 400, 8.5)],                                  # station | bank
         [(0, 196, 70.9), (196, 400, 46.4)])               # stepped seam: along the arc r=196 between the rows
MOUNT_SEAM_Y = -100.0                      # the mount piece ends here (straight seam)
DOVETAIL = dict(w0=10.0, w1=15.0, depth=9.0, clear=0.2)
PIN_D = 4.9; PIN_CB_D = 6.4; PIN_CB_DEPTH = 0.8
UNIT_W, UNIT_H, UNIT_T = 24.0, 32.0, 8.0; UNIT_CLEAR = 0.25
WINDOW_W, WINDOW_H, WINDOW_WALL = 20.0, 26.0, 1.2
LABEL_H = 8.0; LABEL_DEPTH = 0.6; GROOVE_W = 6.0
P_IN = CUBE / 2 + CLEAR


# ------------------------------------------------------------- 2-D helpers
def pol(r, th):
    t = np.radians(th); return np.array([r * np.sin(t), -r * np.cos(t)])


def sector(r0, r1, t0, t1, n=120):
    th = np.radians(np.linspace(t0, t1, n))
    return Polygon([(r1 * np.sin(t), -r1 * np.cos(t)) for t in th] +
                   [(r0 * np.sin(t), -r0 * np.cos(t)) for t in th[::-1]])


def cs_from_shapely(g):
    cs = CrossSection()
    for p in getattr(g, "geoms", [g]):
        if p.is_empty:
            continue
        ccw = lambda ring: np.asarray(orient(Polygon(ring), 1.0).exterior.coords)[:-1]
        part = CrossSection([ccw(p.exterior)])
        for h in p.interiors:
            part = part - CrossSection([ccw(h)])
        cs = cs + part
    return cs


# ------------------------------------------------------------- 3-D helpers
def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl(d, z0, z1, x, y, n=48):
    return Manifold.cylinder(z1 - z0, d / 2, d / 2, n).translate([x, y, z0])


def pocket_cut(top_z, depth, size, chamfer):
    s = size
    body = box(-s / 2, s / 2, -s / 2, s / 2, top_z - depth, top_z + 1)
    lo = box(-s / 2, s / 2, -s / 2, s / 2, top_z - chamfer, top_z - chamfer + 0.01)
    S = s + 2 * chamfer + 0.02
    hi = box(-S / 2, S / 2, -S / 2, S / 2, top_z + 0.01, top_z + 0.02)
    return body + Manifold.batch_hull([lo, hi])


def pin_hole(x, y, z_bottom, z_top, cb_top=True, cb_bottom=False):
    h = cyl(PIN_D, z_bottom - 1, z_top + 1, x, y)
    if cb_top:
        h += cyl(PIN_CB_D, z_top - PIN_CB_DEPTH, z_top + 1, x, y)
    if cb_bottom:
        h += cyl(PIN_CB_D, z_bottom - 1, z_bottom + PIN_CB_DEPTH, x, y)
    return h


def text_solid(txt, height, depth):
    tp = TextPath((0, 0), txt, size=height, prop=FontProperties(family="DejaVu Sans", weight="bold"))
    geom = None
    for p in tp.to_polygons():
        if len(p) >= 3:
            g = Polygon(p).buffer(0)
            geom = g if geom is None else geom.symmetric_difference(g)
    cs = cs_from_shapely(geom)
    b = cs.bounds()
    return cs.translate([-(b[0] + b[2]) / 2, -(b[1] + b[3]) / 2]).extrude(depth)


def to_trimesh(m):
    mm = m.to_mesh()
    return trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), process=True)


def from_trimesh(t):
    return Manifold(Mesh(vert_properties=np.asarray(t.vertices, dtype=np.float32),
                         tri_verts=np.asarray(t.faces, dtype=np.uint32)))


# ------------------------------------------------------------- layout
def positions():
    P = []
    for kind, (r, t0, dt, n) in (("bank", BANK_INNER), ("bank", BANK_OUTER), ("tower", TOWERS)):
        P += [dict(kind=kind, r=r, th=t0 + dt * k) for k in range(n)]
    P.append(dict(kind="station", r=STATION[0], th=STATION[1]))
    banks = sorted([p for p in P if p["kind"] == "bank"], key=lambda p: p["th"])
    for i, p in enumerate(banks):
        p["label"] = str(i + 1)
    towers = sorted([p for p in P if p["kind"] == "tower"], key=lambda p: -p["th"])
    for i, p in enumerate(towers):
        p["label"] = "T%d" % (i + 1)
    for p in P:
        p["xy"] = pol(p["r"], p["th"])
        p["yaw"] = p["th"]            # pocket square aligned with the tangent; gripper rz = this
    return P


# ------------------------------------------------------------- station (flat, sensor face up)
# M5Stack Unit Color, from M5Stack's own model (M5_Hardware/Products/U009_Unit_Color):
# 24 x 32 x 8 mm; LEGO holes 16 mm apart, 4 mm from the centre toward the Grove end;
# oval sensor window ~12 x 6 mm, 8 mm from the centre toward the other end.
# Station-local frame: origin = centre of the cube when it is held over the sensor,
# +x = away from the robot. The sensor's Grove end points at the robot (-x).
UNIT_W, UNIT_L, UNIT_T = 24.0, 32.0, 8.0
UNIT_CLEAR = 0.2
UNIT_CX = -8.0                    # unit centre (window sits at x = 0, under the cube centre)
UNIT_HOLES = [(UNIT_CX - 4.0, -8.0), (UNIT_CX - 4.0, 8.0)]
ST_FLOOR_T = 3.0                  # floor under the sensor; Technic pins go on into the plate
ST_TOP = ST_FLOOR_T + UNIT_T + 1.0   # block top: 1 mm above the sensor face
ST_X0, ST_X1 = UNIT_CX - UNIT_L / 2 - 2.0, P_IN + 3.0
ST_HW = P_IN + 3.0
ST_PINS = UNIT_HOLES              # the same two pins hold the sensor and the station
HOLD_GAP = 1.5                    # cube bottom this far above the block top when reading
# compatibility names used elsewhere
BACK_X0 = ST_X0
ST_FLOOR = ST_TOP + HOLD_GAP - (SLAB_T + DECK_T) * 0   # cube bottom above the plate top when held


def station():
    base = CrossSection.square([ST_X1 - ST_X0 - 6, 2 * ST_HW - 6]).translate([ST_X0 + 3, -ST_HW + 3])
    m = base.offset(3.0, JoinType.Round, 2.0, 48).extrude(ST_TOP)
    hx, hy = UNIT_L / 2 + UNIT_CLEAR, UNIT_W / 2 + UNIT_CLEAR
    m -= box(UNIT_CX - hx, UNIT_CX + hx, -hy, hy, ST_FLOOR_T, ST_TOP + 1)            # sensor recess
    lead = Manifold.batch_hull([box(UNIT_CX - hx, UNIT_CX + hx, -hy, hy, ST_TOP - 0.6, ST_TOP - 0.59),
                                box(UNIT_CX - hx - 0.8, UNIT_CX + hx + 0.8, -hy - 0.8, hy + 0.8, ST_TOP + 0.01, ST_TOP + 0.02)])
    m -= lead                                                                         # small lead-in chamfer
    m -= box(ST_X0 - 1, UNIT_CX - hx + 0.5, -7.0, 7.0, ST_FLOOR_T, ST_TOP + 1)       # slot for the Grove plug
    m -= box(UNIT_CX + hx - 0.5, UNIT_CX + hx + 4.0, -5.0, 5.0, ST_FLOOR_T + 3, ST_TOP + 1)  # finger notch to lift it out
    for (px, py) in ST_PINS:                                                          # pins: collar sits on the floor
        m -= cyl(PIN_D, -1, ST_FLOOR_T + 1, px, py)
        m -= cyl(PIN_CB_D, ST_FLOOR_T - PIN_CB_DEPTH, ST_FLOOR_T + 0.5, px, py)
    return m


def station_rot(p):
    """module local +x points AWAY from the robot, so the sensor housing faces the robot (short cable)"""
    outward = p["xy"] / np.linalg.norm(p["xy"])
    return np.degrees(np.arctan2(outward[1], outward[0]))


def local_to_global(p, lx, ly):
    a = np.radians(station_rot(p))
    return p["xy"] + np.array([lx * np.cos(a) - ly * np.sin(a), lx * np.sin(a) + ly * np.cos(a)])


# ------------------------------------------------------------- plate outline & pieces
def mount_poly():
    yo = 4.25 - D_STUD          # original local y -> global Y
    return Polygon([(-72, -20.6 + yo), (72, -20.6 + yo), (72, 20.5 + yo), (-72, 20.5 + yo)])


def full_outline():
    yo = 4.25 - D_STUD
    ymount = -20.5 + yo                       # outer edge of the copied mount region
    bridge = Polygon([(-72, -125), (72, -125), (72, ymount + 0.1), (-72, ymount + 0.1)])
    g = (sector(140, 254, 10, 92).union(sector(150, 212, -92, -24))
         .union(sector(118, 205, -24, 8)).union(sector(95, 160, -50, 50)).union(bridge))
    g = g.buffer(8).buffer(-8)                # close small notches
    keepout = Polygon([(-82, ymount), (82, ymount), (82, 200), (-82, 200)])   # robot base area
    front = Polygon([(-400, 5), (400, 5), (400, 400), (-400, 400)])           # stay within 180 degrees
    g = g.difference(keepout).difference(front).union(bridge)
    return g.buffer(-5).buffer(5), bridge


def wedge(t0, t1):
    return sector(0, 400, t0, t1)


def dovetail_poly(th, r, toward_positive=True):
    """trapezoid tab centred on the seam ray at angle th, radius r, sticking into the +theta side"""
    w0, w1, d = DOVETAIL["w0"], DOVETAIL["w1"], DOVETAIL["depth"]
    t = np.radians(th)
    s = np.array([np.sin(t), -np.cos(t)])          # along the seam (outward)
    n = np.array([np.cos(t), np.sin(t)])           # toward +theta
    if not toward_positive:
        n = -n
    c = s * r
    pts = [c - s * w0 / 2 - n * 1.0, c + s * w0 / 2 - n * 1.0, c + s * w0 / 2, c + s * w1 / 2 + n * d, c - s * w1 / 2 + n * d, c - s * w0 / 2]
    return Polygon(pts)


PIECE_NAMES = ("plate_right", "plate_center", "plate_left1", "plate_left2")
MOUNT_NAME = "plate_mount"


def dovetail_at(c, s, n):
    w0, w1, d = DOVETAIL["w0"], DOVETAIL["w1"], DOVETAIL["depth"]
    c, s, n = map(np.asarray, (c, s, n))
    return Polygon([c - s * w0 / 2 - n, c + s * w0 / 2 - n, c + s * w0 / 2, c + s * w1 / 2 + n * d,
                    c - s * w1 / 2 + n * d, c - s * w0 / 2])


def seam_angle(seam, r):
    for r0, r1, th in seam:
        if r0 <= r <= r1:
            return th
    return seam[-1][2]


def between(seamA, seamB):
    """region between two seams (A at the lower angle), built band by band"""
    radii = sorted({0.0, 400.0} | {float(x) for s in (seamA, seamB) for seg in s for x in seg[:2]})
    g = None
    for r0, r1 in zip(radii[:-1], radii[1:]):
        rm = (r0 + r1) / 2
        w = sector(r0, r1, seam_angle(seamA, rm), seam_angle(seamB, rm))
        g = w if g is None else g.union(w)
    return g.buffer(0.01).buffer(-0.01)


def build_pieces(P):
    full, bridge = full_outline()
    M = bridge.union(mount_poly()).intersection(Polygon([(-80, MOUNT_SEAM_Y), (80, MOUNT_SEAM_Y), (80, 0), (-80, 0)]))
    F = full.difference(M)
    seams = [[(0, 400, -179.0)]] + [list(sm) for sm in SEAMS] + [[(0, 400, 179.0)]]
    raw = {name: F.intersection(between(a, b)) for name, a, b in zip(PIECE_NAMES, seams[:-1], seams[1:])}
    objs = []
    for p in P:
        half = P_IN + POCKET_CHAMFER + 1.0 if p["kind"] != "station" else 36.0
        sq = Polygon([(-half, -half), (half, -half), (half, half), (-half, half)])
        objs.append(affinity.translate(affinity.rotate(sq, p["yaw"], origin=(0, 0)), *p["xy"]))
    joints = []
    for k, seam in enumerate(SEAMS):
        lo_piece, hi_piece = PIECE_NAMES[k], PIECE_NAMES[k + 1]
        placed = []
        for r0, r1, th in seam:
            cands = []
            for owner, recv, pos in ((lo_piece, hi_piece, True), (hi_piece, lo_piece, False)):
                for r in np.arange(max(r0, 100) + 9, min(r1, 260) - 9, 1.0):
                    tab = dovetail_poly(th, r, pos)
                    if full.buffer(-3).contains(tab) and all(tab.distance(o) >= 4.0 for o in objs):
                        cands.append((r, owner, recv, pos))
            if cands:
                cands.sort()
                picks = [cands[0], cands[-1]] if cands[-1][0] - cands[0][0] > 25 else [cands[len(cands) // 2]]
                placed += [(th, r, owner, recv, pos) for r, owner, recv, pos in picks]
        # dovetails on the arc part of a stepped seam (pointing in or out radially)
        for (ra0, ra1, tha), (rb0, rb1, thb) in zip(seam[:-1], seam[1:]):
            r_step = ra1
            lo_t, hi_t = sorted((tha, thb))
            arc_good = []
            for th in np.arange(lo_t + 3, hi_t - 3, 0.5):
                t = np.radians(th)
                c = np.array([r_step * np.sin(t), -r_step * np.cos(t)])
                tang = np.array([np.cos(t), np.sin(t)]); outw = np.array([np.sin(t), -np.cos(t)])
                for direction in (1, -1):
                    tab = dovetail_at(c, tang, outw * direction)
                    if full.buffer(-3).contains(tab) and all(tab.distance(o) >= 4.0 for o in objs):
                        arc_good.append((th, direction, tab))
            if arc_good:
                picks = [arc_good[0], arc_good[-1]] if arc_good[-1][0] - arc_good[0][0] > 8 else [arc_good[0]]
                for th, direction, tab in picks:
                    inner_piece = lo_piece if tha > thb else hi_piece      # piece that owns r < r_step here
                    outer_piece = hi_piece if inner_piece == lo_piece else lo_piece
                    owner, recv = (inner_piece, outer_piece) if direction == 1 else (outer_piece, inner_piece)
                    raw[owner] = raw[owner].union(tab)
                    raw[recv] = raw[recv].difference(tab.buffer(DOVETAIL["clear"], join_style=2))
                    joints.append(("arc %.1f" % th, (r_step,), owner, recv, direction))
        if not placed and not any(j[2] in (lo_piece, hi_piece) and j[3] in (lo_piece, hi_piece) for j in joints):
            raise SystemExit("no room for dovetails on seam %d" % k)
        for th, r, owner, recv, pos in placed:
            tab = dovetail_poly(th, r, pos)
            raw[owner] = raw[owner].union(tab)
            raw[recv] = raw[recv].difference(tab.buffer(DOVETAIL["clear"], join_style=2))
            joints.append((th, (r,), owner, recv, pos))
    # straight seam between the mount piece and the ring: tabs from the mount pointing back (-Y)
    raw[MOUNT_NAME] = M
    for x in (-52.0, -30.0, 30.0, 52.0):
        tab = dovetail_at((x, MOUNT_SEAM_Y), (1, 0), (0, -1))
        for name in PIECE_NAMES:
            if raw[name].buffer(-1).contains(tab.difference(M.buffer(1.5))) and all(tab.distance(o) >= 4 for o in objs):
                raw[MOUNT_NAME] = raw[MOUNT_NAME].union(tab)
                raw[name] = raw[name].difference(tab.buffer(DOVETAIL["clear"], join_style=2))
                joints.append(("mount", (x,), MOUNT_NAME, name, None))
                break
    for k, g in raw.items():
        parts = [p for p in getattr(g, "geoms", [g]) if p.area > 500]
        raw[k] = parts[0] if len(parts) == 1 else __import__("shapely").ops.unary_union(parts)
    return raw, joints


def plate_solid(name, outline, P, original):
    cs = cs_from_shapely(outline)
    m = cs.extrude(SLAB_T + DECK_T)                # z 0..8
    if name == MOUNT_NAME:  # carries the copied mount
        yo = 4.25 - D_STUD
        mount = original.translate([0, yo, SLAB_T]) ^ box(-200, 200, -20.6 + yo, 100, -10, 60)
        m = m - box(-72, 72, -20.6 + yo + 0.05, 100, -1, 50)    # keep only the original geometry there
        m = m + mount
    top = SLAB_T + DECK_T
    for p in P:
        x, y = p["xy"]
        if not outline.buffer(-1).contains(Polygon([tuple(p["xy"] + 0.1 * np.array(v)) for v in [(-1, -1), (1, -1), (1, 1), (-1, 1)]])):
            continue
        if p["kind"] in ("bank", "tower"):
            m -= pocket_cut(top, POCKET_DEPTH, 2 * P_IN, POCKET_CHAMFER).rotate([0, 0, p["yaw"]]).translate([x, y, 0])
            # label beside the pocket (clockwise side), readable from the table edge
            t = np.radians(p["th"])
            tang = np.array([np.cos(t), np.sin(t)])
            off = 29.5 if p["kind"] == "bank" else 36.0
            lx, ly = p["xy"] - tang * off
            m -= text_solid(p["label"], LABEL_H, LABEL_DEPTH + 1).rotate([0, 0, 180]).translate([lx, ly, top - LABEL_DEPTH])
        elif p["kind"] == "station":
            for (px, py) in ST_PINS:
                gx, gy = local_to_global(p, px, py)
                m -= cyl(PIN_D, -1, top + 1, gx, gy)
    sp = [p for p in P if p["kind"] == "station"][0]
    sx, sy = local_to_global(sp, ST_X0 + 4.0, 0.0)          # where the Grove plug leaves the station
    ex, ey = -27.0, -76.0                                      # under the M5's red Grove port
    m -= Manifold.batch_hull([box(sx - 3, sx + 3, sy - 3, sy + 3, SLAB_T + 0.5, top + 1),
                              box(ex - 3, ex + 3, ey - 3, ey + 3, SLAB_T + 0.5, top + 1)])   # cable groove
    return m


def cube():
    c, k = CUBE, CUBE_CHAMFER
    parts = [Manifold.cube([c, c - 2 * k, c - 2 * k], True), Manifold.cube([c - 2 * k, c, c - 2 * k], True),
             Manifold.cube([c - 2 * k, c - 2 * k, c], True)]
    return Manifold.batch_hull(parts).translate([0, 0, c / 2])


def fit_test():
    """one pocket, one Technic pin hole and one dovetail slot (pair with dovetail_test_tab.stl)"""
    w = 2 * P_IN + 2 * POCKET_CHAMFER + 8
    T = SLAB_T + DECK_T
    t = box(-w / 2, w / 2 + 14, -w / 2, w / 2, 0, T)
    t -= pocket_cut(T, POCKET_DEPTH, 2 * P_IN, POCKET_CHAMFER)
    t -= pin_hole(w / 2 + 7, 0, 0, T, cb_top=True)
    slot = dovetail_at((0, -w / 2), (1, 0), (0, 1)).buffer(DOVETAIL["clear"], join_style=2)
    t -= cs_from_shapely(slot).extrude(T + 2).translate([0, 0, -1])
    return t


def dovetail_test_tab():
    tab = dovetail_at((0, 0), (1, 0), (0, 1)).union(Polygon([(-15, -12), (15, -12), (15, 0), (-15, 0)]))
    return cs_from_shapely(tab).extrude(SLAB_T + DECK_T)


def bed_orient(m):
    """rotate a plate piece about z so it fits the bed best, centre it at the origin"""
    t = to_trimesh(m)
    best = None
    for a in range(0, 180, 2):
        R = trimesh.transformations.rotation_matrix(np.radians(a), [0, 0, 1])
        v = trimesh.transform_points(t.vertices, R)
        ext = v.max(0) - v.min(0)
        s = max(ext[0], ext[1])
        if best is None or s < best[0]:
            best = (s, a, ext)
    m2 = m.rotate([0, 0, best[1]])
    b = m2.bounding_box()
    return m2.translate([-(b[0] + b[3]) / 2, -(b[1] + b[4]) / 2, 0]), best


if __name__ == "__main__":
    src = sys.argv[1] if len(sys.argv) > 1 else "base.3mf"
    original = from_trimesh(trimesh.load(src, force="mesh"))
    P = positions()
    outlines, joints = build_pieces(P)
    assembly = []
    for name, ol in outlines.items():
        m = plate_solid(name, ol, P, original)
        assembly.append((name, m))
        to_trimesh(m).export("_asm_" + name + ".stl")
        mb, (s, a, ext) = bed_orient(m)
        to_trimesh(mb).export(name + ".stl")
        print("%-13s bed footprint %.0f x %.0f mm (rotated %d deg), watertight=%s"
              % (name, ext[0], ext[1], a, to_trimesh(mb).is_watertight))
    st = station()
    sp = [p for p in P if p["kind"] == "station"][0]
    to_trimesh(st).export("color_station.stl")
    to_trimesh(cube()).export("cube_30mm.stl")
    to_trimesh(fit_test()).export("fit_test.stl")
    to_trimesh(dovetail_test_tab()).export("dovetail_test_tab.stl")
    # assembly in robot coordinates, for previews
    asm = Manifold()
    for _, m in assembly:
        asm += m
    st_placed = st.rotate([0, 0, station_rot(sp)]).translate([*sp["xy"], SLAB_T + DECK_T])
    to_trimesh(asm).export("_asm_plates.stl")
    to_trimesh(st_placed).export("_asm_station.stl")
    # teach table: nominal positions in robot coordinates (table z = 0)
    floor = SLAB_T + DECK_T - POCKET_DEPTH                      # pocket floor above the table
    st_floor = SLAB_T + DECK_T + ST_TOP + HOLD_GAP          # cube bottom when held over the sensor
    table = []
    for p in P:
        f = st_floor if p["kind"] == "station" else floor
        table.append(dict(label=p.get("label", "S"), kind=p["kind"], r_mm=p["r"], theta_deg=round(p["th"], 1),
                          x_mm=round(float(p["xy"][0]), 1), y_mm=round(float(p["xy"][1]), 1),
                          cube_bottom_z_mm=f, grasp_z_mm=f + 22.0,
                          gripper_closing_direction_deg=round(p["yaw"], 1)))
    table = dict(frame="robot axis at x=y=0, table at z=0; +y toward the table edge, +x = your left at the table edge."
                       " Rotated/offset relative to get_coords: teach 2 pockets by hand to find the transform.",
                 grasp_note="grasp_z = cube bottom + 22 mm keeps the fingertips ~3 mm above the plate; tower level k adds 30*k. Station: hold the cube (any rotation) centred over the sensor, bottom 1.5 mm above the block; teach it by hand.",
                 max_tower_height_cubes=4, positions=table)
    json.dump(table, open("positions.json", "w"), indent=1)

