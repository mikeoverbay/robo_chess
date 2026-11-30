#!/usr/bin/env python3
"""
link_shell.py - snap-on outer shells for the arm's three chain-drive links (Radical Fucking Gearbox Designs session,
2026-11-30). Mike: "cover this thing with an external shell. It doesn't have to be thick ... a couple of millimeters
... snap on using the holes at the joints and the rectangular openings for the chain adjustment. Two pieces, one for
each side, rounded off ... kind of a rectangular, tubular shape, but I'd like it clean ... so not only bolts are so
visible."

    python link_shell.py [--no-checks] [--cache FILE]

It READS the links as the studio has them (the gearbox studio's chain_drive_J1c_link_A / J2_link_B / J3_link_C files,
the swivel yoke, the J4 herringbone, its motor and the claw) and changes none of them. Writes robo_chess/link_shell/.

Each link gets two halves split on its centre plane (y 0): a 2 mm side panel 45.5..47.5 out (outside every screw head,
tab, collar and cheek: they reach 45.0), with the top and bottom wrapping round an R8 corner and running in to 0.2 from
the centre line, so the two halves close into a rounded rectangular tube round the link. Inside it the tube is 53.2
above the joint line (the cover tabs reach 52.5) and 13.2 below it (29.3 under the deep floor by the inner joint).
  - outer end (A, B): the side panel goes on round the next joint as a round "knuckle" (R40) over the cheek; a split
    peg on its inside pushes into the cheek's D16 bore = "the hole at the joint". C: an R39 knuckle over the J4 wrist,
    a square hole for the J4 motor (+y; the motor stays in the air: it runs hot), a ring in the wall's D52 hole (-y).
    Round the joints only the panel and a lip down to |y| 43.2 (the links run on through the tube's ends there).
  - the window in each wall (the chain tensioner's access, x 66..120, z 2..38): three hooks per half catch behind its
    top edge (45 deg catch faces, so the half pulls off again); two plain tabs sit on its bottom edge (the chain's lower
    run is only 1.7 behind the wall there, no room for a barb).
  - every edge near a joint is cut back where the neighbouring link, its shell, the base yoke or the claw sweeps
    through over the whole joint range (J1 2.5..147.3, J2/J3 -104..4.6, J4 9..171), with 1.5 mm to spare; the motors on
    top stay out in the air (an opening over them).
  - a half is ~232 long: the print files are turned ~35 deg on the bed so it fits his 200 x 200 safe zone.
"""
import argparse
import math
import os
import pickle
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cadquery as cq  # noqa: E402
from cadquery import Vector as V  # noqa: E402
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakeOffsetShape  # noqa: E402
from OCP.BRepOffset import BRepOffset_Skin  # noqa: E402
from OCP.GeomAbs import GeomAbs_Arc  # noqa: E402
from OCP.TDF import TDF_Label, TDF_LabelSequence  # noqa: E402
from OCP.TopLoc import TopLoc_Location  # noqa: E402
from OCP.TopExp import TopExp_Explorer  # noqa: E402
from OCP.TopAbs import TopAbs_SOLID  # noqa: E402
from OCP.STEPCAFControl import STEPCAFControl_Reader  # noqa: E402
from OCP.TDocStd import TDocStd_Document  # noqa: E402
from OCP.TCollection import TCollection_ExtendedString  # noqa: E402
from OCP.XCAFDoc import XCAFDoc_DocumentTool  # noqa: E402
from OCP.IFSelect import IFSelect_RetDone  # noqa: E402

import regroup_assembly as RA  # noqa: E402

ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, "link_shell")
GB = os.path.join(HERE, "viewer_sessions", "gearbox")

# ---------------------------------------------------------------------------------------------------- the shell
T = 2.0                          # wall
YP_IN, YP = 45.5, 47.5           # side panel's inner / outer face |y| (cheeks, collars, C's walls reach 45.0)
RC = 8.0                         # outer corner radius everywhere (inner 6)
VT, VB = 55.2, -15.2             # tube's outer top / bottom (inner 53.2 / -13.2: the cover tabs reach 52.5 / -12.5)
VD, UD0 = -31.3, 68.0            # outer bottom under the deep floor (inner -29.3; floor -28.8) to x 68, then 45 deg up
SEAM = 0.2                       # each half stops 0.2 short of the centre plane
LIP_Y = 43.2                     # round the joints only the panel and a lip down to here (the next link's cover screw
#                                  heads, |y| 42.2, pass under the lip at J2 / J3: 1.0 clear)
G = 1.5                          # clearance kept to anything that moves
L = 200.0
RK = 40.0                        # A / B knuckle: the R6 inside corner must clear the cheek disc's edge (r 32, |y| 45)
RK4 = 39.0                       # C's knuckle over the J4 wrist ring (r 36.4) + 0.6 + 2
WIN = (66.0, 120.0, 2.0, 38.0)   # the wall's window (u0, u1, v0, v1), wall |y| 33..37
HOOK_U = (80.0, 93.0, 106.0)     # hook centres along the window's top edge (its bottom edge: the chain's lower run
LOC_U = (80.0, 106.0)            # is 1.7 behind the wall there, so only plain locating tabs in the opening)
HOOK_W, HOOK_T = 8.0, 1.6        # hook width (u), beam thickness (v)
PEG = dict(d=15.9, bump=16.4, id=12.4, tip=36.0, slot=1.4)   # into the cheek's D16 bore (|y| 28.4..45)
RING52 = dict(od=51.8, id=48.0, tip=38.6)                    # C -y: into the wall's D52.1 hole (|y| 33..40)
MOTOR_SQ = 21.7                  # C +y: J4 motor end caps are 42.4 square -> 43.4 hole
RANGES = {"J1": (2.5, 147.3), "J2": (-104.0, 4.6), "J3": (-104.0, 4.6), "J4": (9.0, 171.0)}
LINKS = {   # x0: its inner joint in the straight arm; motor_end: the motor's end caps + 1 (the top stays open to there)
    "A": dict(x0=0.0, tag="J1c_link_A", joint="J1", parent="base", motor_end=80.5),
    "B": dict(x0=200.0, tag="J2_link_B", joint="J2", parent="A", motor_end=68.5),
    "C": dict(x0=400.0, tag="J3_link_C", joint="J3", parent="B", motor_end=68.5),
}
SHELL_COLOR = cq.Color(0.86, 0.87, 0.89)


# ---------------------------------------------------------------------------------------------------- helpers
def poly_prism(pts, y0, y1):
    """a polygon in the (u, v) = (x, z) plane, extruded y0..y1"""
    w = cq.Wire.makePolygon([V(u, y0, v) for u, v in pts], close=True)
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(w), V(0, y1 - y0, 0))


def cyl_y(r, y0, y1, u=0.0, v=0.0):
    return cq.Solid.makeCylinder(r, y1 - y0, V(u, y0, v), V(0, 1, 0))


def box(u0, u1, y0, y1, v0, v1):
    return cq.Solid.makeBox(u1 - u0, y1 - y0, v1 - v0, V(u0, y0, v0))


def band(ang, s0, s1, t0, t1, y0, y1, c=(0.0, 0.0)):
    """the rectangle s0..s1 along direction ang (deg), t0..t1 across it (to its left), round point c"""
    a = math.radians(ang)
    d, n = (math.cos(a), math.sin(a)), (-math.sin(a), math.cos(a))
    pts = [(c[0] + s * d[0] + t * n[0], c[1] + s * d[1] + t * n[1]) for s, t in ((s0, t0), (s1, t0), (s1, t1), (s0, t1))]
    return poly_prism(pts, y0, y1)


def sector(a0, a1, r, y0, y1, c=(0.0, 0.0)):
    n = max(2, int(abs(a1 - a0) / 3) + 1)
    pts = [c] + [(c[0] + r * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
                  c[1] + r * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]
    return poly_prism(pts, y0, y1)


def fuse(*ss):
    out = None
    for s in ss:
        if s is None:
            continue
        out = s if out is None else out.fuse(s)
    return out.clean() if out is not None else None


def solid_of(shape):
    sols = [s for s in shape.Solids() if s.Volume() > 1.0]
    if len(sols) != 1:
        raise RuntimeError(f"expected one solid, got {len(sols)} ({[round(s.Volume()) for s in sols]})")
    return sols[0]


def offset(sol, d):
    mk = BRepOffsetAPI_MakeOffsetShape()
    mk.PerformByJoin(sol.wrapped, d, 1e-4, BRepOffset_Skin, False, False, GeomAbs_Arc)
    if not mk.IsDone():
        raise RuntimeError(f"offset {d} failed")
    sh = cq.Shape.cast(mk.Shape())
    sols = sh.Solids()
    if sols:
        return solid_of(cq.Compound.makeCompound(sols))
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid
    from OCP.TopoDS import TopoDS
    return cq.Solid(BRepBuilderAPI_MakeSolid(TopoDS.Shell_s(sh.Shells()[0].wrapped)).Solid())


def mirror_y(s):
    return s.mirror("XZ")


# ---------------------------------------------------------------------------------------------------- read the arm
def read_named(path):
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    r = STEPCAFControl_Reader()
    r.SetNameMode(True)
    assert r.ReadFile(path) == IFSelect_RetDone, path
    r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    out = []

    def walk(lab, loc, nm):
        n = RA.name_of(lab) or nm
        if st.IsReference_s(lab):
            ref = TDF_Label()
            st.GetReferredShape_s(lab, ref)
            walk(ref, loc.Multiplied(st.GetLocation_s(lab)), n)
            return
        if st.IsAssembly_s(lab):
            kids = TDF_LabelSequence()
            st.GetComponents_s(lab, kids, False)
            for i in range(1, kids.Length() + 1):
                walk(kids.Value(i), loc, n)
            return
        e = TopExp_Explorer(st.GetShape_s(lab), TopAbs_SOLID)
        while e.More():
            out.append((n, cq.Solid(e.Current().Moved(loc))))
            e.Next()

    tops = TDF_LabelSequence()
    st.GetFreeShapes(tops)
    for i in range(1, tops.Length() + 1):
        walk(tops.Value(i), TopLoc_Location(), "")
    return out


Z_MID = 30.6     # the studio files sit on the arm's plane (chain_drive_arm.to_studio)


def studio_to_design(s):
    """studio = (-x, -z, -y + 30.6) of the design frame (chain_drive.to_scene + 30.6) -> back"""
    return s.translate(V(0, 0, -Z_MID)).rotate(V(0, 0, 0), V(0, 1, 0), 180).rotate(V(0, 0, 0), V(1, 0, 0), -90)


def design_to_studio(s):
    return s.rotate(V(0, 0, 0), V(1, 0, 0), 90).rotate(V(0, 0, 0), V(0, 1, 0), 180).translate(V(0, 0, Z_MID))


HB_OUT = [5, 6, 7, 8, 9, 14, 15, 16, 17, 18, 19, 20, 21, 22, 29, 30, 31, 36, 37, 38]   # herringbone parts that turn with J4


def sources():
    def link(tag):
        return [(os.path.join(GB, f), (0, 0, 0), None) for f in sorted(os.listdir(GB))
                if f.startswith(f"chain_drive_{tag}") and f.endswith(".step")]
    hb = os.path.join(ROOT, "herringbone", "step", "assembly.step")
    return {
        "A": link("J1c_link_A"), "B": link("J2_link_B"),
        "C": link("J3_link_C") + [(hb, (-600, 0, 0), "fixed"),
                                  (os.path.join(HERE, "viewer_session", "j4_motor_nema17_23.step"), (-600, 0, 0), None)],
        "base": [(os.path.join(ROOT, "complete assembly", "swivel_chain_yoke.step"), (0, 0, 0), None),
                 (os.path.join(GB, "chain_drive_J1c_base.step"), (0, 0, 0), list(range(10)))],
        "wrist": [(hb, (-600, 0, 0), "out"),
                  (os.path.join(ROOT, "gripper", "claw_on_wrist_spread.step"), (-600, 0, 0), None),
                  (os.path.join(ROOT, "park_dock", "claw_flange_on_wrist.step"), (-600, 0, 0), None)],
    }


GROUP_X0 = {"base": 0.0, "A": 0.0, "B": 200.0, "C": 400.0, "wrist": 600.0}


def load_groups(cache=None):
    """{group: [(name, vertices (n,3) in the group's own frame, triangles)]}; own frame = design frame moved so the
    group's joint is at the origin"""
    if cache and os.path.exists(cache):
        return pickle.load(open(cache, "rb"))
    out = {}
    for g, srcs in sources().items():
        lst = []
        for p, off, sel in srcs:
            for i, (n, s) in enumerate(read_named(p)):
                if sel == "fixed" and i in HB_OUT or sel == "out" and i not in HB_OUT:
                    continue
                if isinstance(sel, list) and i not in sel:
                    continue
                d = studio_to_design(s.translate(V(*off))).translate(V(-GROUP_X0[g], 0, 0))
                vs, tr = d.tessellate(0.1, 0.3)
                lst.append((f"{os.path.basename(p)[:-5]}: {n}", np.array([(v.x, v.y, v.z) for v in vs]),
                            np.array(tr, int)))
        out[g] = lst
        print(f"  read {g}: {len(lst)} bodies")
    if cache:
        pickle.dump(out, open(cache, "wb"))
    return out


def surface_points(P, Tr, spacing=0.6):
    import trimesh
    m = trimesh.Trimesh(P, Tr, process=True)
    if m.area < 1e-6:
        return P.copy()
    p, _ = trimesh.sample.sample_surface_even(m, max(50, int(m.area / spacing ** 2 * 1.2)))
    return np.vstack([p, m.vertices])


def shape_points(s, spacing=0.6):
    vs, tr = s.tessellate(0.05, 0.2)
    return surface_points(np.array([(v.x, v.y, v.z) for v in vs]), np.array(tr, int), spacing)


def rot(P, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    Q = P.copy()
    Q[:, 0] = c * P[:, 0] - s * P[:, 2]
    Q[:, 2] = s * P[:, 0] + c * P[:, 2]
    return Q


# ---------------------------------------------------------------------------------------------------- obstacles
def yoke_tower(groups):
    """the base yoke round J1 in the shell's layers: the round top's radius and the column's half width"""
    P = np.vstack([surface_points(p, t, 1.0) for n, p, t in groups["base"]])
    m = np.abs(P[:, 1]) <= YP + G
    up = m & (P[:, 2] >= 0)
    dn = m & (P[:, 2] < 0) & (P[:, 2] > -90)
    return float(np.hypot(P[up, 0], P[up, 2]).max()), float(np.abs(P[dn, 0]).max())


def claw_sector(groups):
    """J4's turning parts in the flange layer (|y| < LIP_Y): the radius they fill all round and the angles (in C's frame,
    from J4) that the rest sweeps over J4's range"""
    P = np.vstack([surface_points(p, t, 1.0) for n, p, t in groups["wrist"]])
    P = P[np.abs(P[:, 1]) < LIP_Y + G]
    r = np.hypot(P[:, 0], P[:, 2])
    r_all = float(r.max()) if len(r) else 0.0
    # the adapter plate fills a full disc; beyond it the claw itself
    disc = 46.0
    far = r > disc + G
    a = np.degrees(np.arctan2(P[far, 2], P[far, 0]))
    pad = np.degrees(G / r[far])
    lo, hi = RANGES["J4"]
    return disc, float((a - pad).min() + lo), float((a + pad).max() + hi), r_all


# ---------------------------------------------------------------------------------------------------- one shell
def wire_offset(w, d):
    """2D offset of a closed planar wire (arcs at the corners); the biggest loop if it splits"""
    ws = w.offset2D(d, "arc")
    return max(ws, key=lambda x: cq.Face.makeFromWires(x).Area())


def profile_wire(k, tower):
    """the side outline (u, v) at y 0: strip + deep part + knuckle, minus the inner joint's sweep; convex corners
    rounded RC, inside corners R2"""
    strip = box(-60.0, L, -1, 1, VB, VT)
    deep = poly_prism([(-60.0, VD), (UD0, VD), (UD0 + (VB + 5 - VD), VB + 5), (-60.0, VB + 5)], -1, 1)
    knuck = cyl_y(RK4 if k == "C" else RK, -1, 1, L, 0.0)
    raw = solid_of(fuse(strip, deep, knuck).cut(inner_cuts(k, tower, 0.0, -2, 2)).clean())
    cap = [f for f in raw.Faces() if abs(f.Center().y - 1.0) < 1e-6 and f.normalAt().y > 0.5]
    w = max(cap, key=lambda f: f.Area()).outerWire().translate(V(0, -1, 0))
    w = wire_offset(wire_offset(w, -RC), RC)
    return wire_offset(wire_offset(w, 2.0), -2.0)


def rounded_prism(w, half_y, r):
    """the outline extruded -half_y..half_y, both outline edge loops filleted r"""
    f = cq.Face.makeFromWires(w.translate(V(0, -half_y, 0)))
    s = cq.Solid.extrudeLinear(f, V(0, 2 * half_y, 0))
    edges = [e for e in s.Edges() if abs(abs(e.Center().y) - half_y) < 1e-4]
    return solid_of(s.fillet(r, edges))


def inner_cuts(k, tower, grow, y0, y1):
    """everything the parent sweeps through at this link's inner joint, grown by `grow`, as prisms y0..y1"""
    if k == "A":
        r_top, half = tower
        lo, hi = RANGES["J1"]                       # A turns lo..hi from the yoke: the yoke turns -hi..-lo in A's frame
        d0, d1 = -90.0 - hi, -90.0 - lo             # the column's direction (down in the yoke) seen from A
        w, s0 = half + G + grow, -(G + grow)
        return fuse(cyl_y(r_top + G + grow, y0, y1), band(d0, s0, 400, -w, w, y0, y1), band(d1, s0, 400, -w, w, y0, y1),
                    sector(d0, d1, 400, y0, y1))
    lo, hi = RANGES[LINKS[k]["joint"]]
    d0, d1 = 180.0 - hi, 180.0 - lo                 # the parent's "behind" direction seen from this link
    # parent's band across its own up (v): VB..VT; in band(), t is to the LEFT of the direction: behind = 180 deg,
    # its left is -v, so t = -v
    t0, t1, s0 = -(VT + G + grow), -(VB - G - grow), -(G + grow)    # s0: the parent's end face reaches the joint line
    return fuse(cyl_y(RK + G + grow, y0, y1), band(d0, s0, 400, t0, t1, y0, y1), band(d1, s0, 400, t0, t1, y0, y1),
                sector(d0, d1, 400, y0, y1))


def hooks():
    """the +y half's snaps in the wall's window: hooks on its top edge, plain locating tabs on its bottom edge"""
    out = []
    u0, u1, v0, v1 = WIN
    for uc in HOOK_U:
        b_out = v1 - 0.3                                  # beam's top face: 0.3 under the window's top edge
        beam = box(uc - HOOK_W / 2, uc + HOOK_W / 2, 30.4, YP_IN + 0.3, b_out - HOOK_T, b_out)
        # barb: ramp from the tip (y 30.4) up to 0.8 over the edge at y 31.9, then a 45 deg catch face down to the beam
        # at y 33.0: it bears on the edge of the wall's inner face (y 33) and lets go when the half is pulled hard
        pts = [(30.4, b_out), (31.9, v1 + 0.8), (33.0, b_out)]
        w = cq.Wire.makePolygon([V(uc - HOOK_W / 2, y, v) for y, v in pts], close=True)
        out.append(beam.fuse(cq.Solid.extrudeLinear(cq.Face.makeFromWires(w), V(HOOK_W, 0, 0))).clean())
    for uc in LOC_U:                                      # into the opening on its bottom edge, short of the wall's
        out.append(box(uc - HOOK_W / 2, uc + HOOK_W / 2, 33.6, YP_IN + 0.3, v0 + 0.3, v0 + 0.3 + HOOK_T))   # inner face
    return fuse(*out)


def end_walls(k, tower):
    """|y| < LIP_Y between the tube's inner top and bottom, near the inner joint: the wall the extrusion leaves across
    the inner end (the link runs on through there)"""
    region = inner_cuts(k, tower, T + 6.0, SEAM - 1, LIP_Y)
    return region.intersect(box(-100, 300, SEAM - 1, LIP_Y, VD + T + 0.01, VT - T - 0.01))



def peg(u=L, v=0.0):
    """split peg into the cheek's D16 bore (+y half)"""
    p = PEG
    body = cyl_y(p["d"] / 2, p["tip"], YP_IN + 0.3, u, v)
    bump = cq.Solid.makeCone(p["d"] / 2, p["bump"] / 2, 0.7, V(u, p["tip"] + 0.3, v), V(0, 1, 0))
    bump = bump.fuse(cyl_y(p["bump"] / 2, p["tip"] + 1.0, p["tip"] + 2.0, u, v))
    bump = bump.fuse(cq.Solid.makeCone(p["bump"] / 2, p["d"] / 2, 0.7, V(u, p["tip"] + 2.0, v), V(0, 1, 0)))
    pg = body.fuse(bump).cut(cyl_y(p["id"] / 2, p["tip"] - 1, YP_IN - 1.0, u, v))
    pg = pg.cut(cq.Solid.makeCone(p["id"] / 2 + 0.6, p["id"] / 2, 0.6, V(u, p["tip"] - 0.01, v), V(0, 1, 0)))
    for a in (0, 90):
        sl = box(-p["slot"] / 2, p["slot"] / 2, p["tip"] - 1, YP_IN - 1.5, -12, 12).rotate(V(0, 0, 0), V(0, 1, 0), a + 45)
        pg = pg.cut(sl.translate(V(u, 0, v)))
    return pg.clean()


def build_half(k, side, tower, claw):
    """one half (side +1 / -1) of link k's shell in its own frame (inner joint at the origin)"""
    w = profile_wire(k, tower)
    outer = rounded_prism(w, YP, RC)
    inner = rounded_prism(wire_offset(w, -T), YP_IN, RC - T)
    hollow = solid_of(outer.cut(inner).clean())
    half = hollow.intersect(box(-100, 300, SEAM, 60, -100, 100))
    # the ends: open where the link goes through (|y| < LIP_Y): the wall the offset left along the inner end, and
    # round the outer joint
    half = half.cut(end_walls(k, tower))
    if k in ("A", "B"):
        half = half.cut(cyl_y(RK + 1.0, SEAM - 1, LIP_Y, L, 0)).cut(box(L - 4.0, 300, SEAM - 1, LIP_Y, -100, 100))
        u_b = L - math.sqrt(RK ** 2 - VB ** 2) - 2.0                                   # bottom: the next link folds under
        half = half.cut(box(u_b, 300, SEAM - 1, LIP_Y, -100, -8.0))
        half = half.cut(box(L - 16.0, 300, SEAM - 1, 23.5, 30.0, 100))                  # the next link's belt and pulleys
    else:
        disc, a0, a1, _ = claw
        half = half.cut(cyl_y(max(RK4 + 1.0, disc + G), SEAM - 1, LIP_Y, L, 0))
        half = half.cut(sector(a0, a1, 400, SEAM - 1, LIP_Y, (L, 0.0)))
        half = half.cut(box(L - 4.0, 300, SEAM - 1, LIP_Y, -100, 100))
    # the motor on top stays in the air
    half = half.cut(box(-100, LINKS[k]["motor_end"], SEAM - 1, 27.5, 48.5, 120))
    # snaps
    half = half.fuse(hooks())
    if k in ("A", "B"):
        half = half.fuse(peg())
    elif side > 0:
        half = half.cut(box(L - MOTOR_SQ, L + MOTOR_SQ, 30, 60, -MOTOR_SQ, MOTOR_SQ))
    else:
        r = RING52
        half = half.fuse(cyl_y(r["od"] / 2, r["tip"], YP_IN + 0.3, L, 0).cut(cyl_y(r["id"] / 2, 0, 60, L, 0)))
    half = solid_of(half.clean())
    return half if side > 0 else mirror_y(half)


# ---------------------------------------------------------------------------------------------------- print files
def bed_angle(s):
    """the turn about z that makes the part's footprint the smallest square (it is ~232 long: square on, it would not
    fit his 200 x 200 safe zone)"""
    vs, _ = s.tessellate(0.3, 0.5)
    P = np.array([(v.x, v.y) for v in vs])
    best = None
    for a in np.arange(0.0, 90.0, 0.5):
        c, sn = math.cos(math.radians(a)), math.sin(math.radians(a))
        Q = P @ np.array([[c, -sn], [sn, c]]).T
        m = max(np.ptp(Q[:, 0]), np.ptp(Q[:, 1]))
        if best is None or m < best[0] - 1e-9:
            best = (m, a)
    return float(best[1])


def write_3mf(s, name, path):
    """one part on its own Cura plate, centred on his bed (herringbone_plate_3mf's mesher and file layout)"""
    import zipfile
    from xml.sax.saxutils import escape
    import herringbone_plate_3mf as P
    bb = s.BoundingBox()
    v, t = P.mesh(s)
    vx = "".join(f'<vertex x="{x:.5f}" y="{y:.5f}" z="{z:.5f}"/>' for x, y, z in v)
    tx = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in t)
    model = ('<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" '
             'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
             f'<metadata name="Title">{escape(name)}</metadata><resources><object id="1" name="{escape(name)}" '
             f'type="model"><mesh><vertices>{vx}</vertices><triangles>{tx}</triangles></mesh></object></resources>'
             f'<build><item objectid="1" transform="1 0 0 0 1 0 0 0 1 {P.BED[0] / 2:.4f} {P.BED[1] / 2:.4f} 0"/></build>'
             '</model>')
    types = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/'
             'content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.'
             'relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.'
             '3dmanufacturing-3dmodel+xml"/></Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/'
            '2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/'
            '3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", types)
        z.writestr("_rels/.rels", rels)
        z.writestr("3D/3dmodel.model", model)
    return bb.xlen, bb.ylen, P.closed(t)


# ---------------------------------------------------------------------------------------------------- checks
def check_static(k, halves, groups, log):
    from scipy.spatial import cKDTree
    names = [n for n, p, t in groups[k]]
    pts = [surface_points(p, t, 0.5) for n, p, t in groups[k]]
    owner = np.concatenate([np.full(len(q), i) for i, q in enumerate(pts)])
    tree = cKDTree(np.vstack(pts))
    for side, h in halves.items():
        q = shape_points(h, 0.6)
        d, idx = tree.query(q, distance_upper_bound=1.0)
        hit = np.isfinite(d)
        worst = {}
        for dd, ii in zip(d[hit], idx[hit]):
            o = owner[ii]
            worst[o] = min(worst.get(o, 9), dd)
        log(f"  link {k} {side} half vs its own link: {len(worst)} parts within 1.0 mm")
        for o, dd in sorted(worst.items(), key=lambda t: t[1])[:12]:
            log(f"      {dd:5.2f}  {names[o][-90:]}")


def check_joint(jname, parent, child, groups, shells, log, step=1.0):
    """the parent's shells against the child's parts + shells, and the child's shells against the parent's parts +
    shells, over the joint's whole range. Frames: child point p -> parent frame R(theta) p + J"""
    from scipy.spatial import cKDTree
    J = np.array([0.0, 0.0, 0.0]) if parent == "base" else np.array([L, 0.0, 0.0])
    lo, hi = RANGES[jname]

    def cloud(g):
        P, nm = [], []
        for n, p, t in groups[g]:
            q = surface_points(p, t, 0.6)
            q = q[np.hypot(q[:, 0] - (J[0] if g == parent else 0), q[:, 2]) < 320]
            P.append(q)
            nm += [n] * len(q)
        for s_, h in shells.get(g, {}).items():
            q = shape_points(h, 0.7)
            P.append(q)
            nm += [f"{g} shell {s_}"] * len(q)
        return np.vstack(P), np.array(nm, dtype=object)

    Pp, Np = cloud(parent)
    Pc, Nc = cloud(child)
    tp, tc = cKDTree(Pp), cKDTree(Pc)
    sp = np.vstack([shape_points(h, 0.7) for h in shells.get(parent, {}).values()]) if parent in shells else np.zeros((0, 3))
    sc = np.vstack([shape_points(h, 0.7) for h in shells.get(child, {}).values()]) if child in shells else np.zeros((0, 3))
    thetas = sorted(set(list(np.arange(lo, hi, step)) + [hi]))
    best = (9.0, None, None, None)
    for th in thetas:
        if len(sc):                                   # child shells -> parent frame
            q = rot(sc, th) + J
            d, i = tp.query(q, distance_upper_bound=4.0)
            j = int(np.argmin(d))
            if d[j] < best[0]:
                best = (float(d[j]), th, f"{child} shell", Np[i[j]])
        if len(sp):                                   # parent shells -> child frame
            q = rot(sp - J, -th)
            d, i = tc.query(q, distance_upper_bound=4.0)
            j = int(np.argmin(d))
            if d[j] < best[0]:
                best = (float(d[j]), th, f"{parent} shell", Nc[i[j]])
    d, th, who, what = best
    if who is None:
        log(f"  {jname} {lo}..{hi}: nothing within 4 mm of a shell")
    else:
        log(f"  {jname} {lo}..{hi}: closest {d:.2f} mm at {th:.1f} deg: {who} to {str(what)[-80:]}")
    return d


NOTES = """
fitting (each half, by hand, no tools)
  1 line the half up: its knuckle (A, B) over the next joint's cheek, the peg at the cheek's centre hole; C: the square
    hole over the J4 motor (+y half) / the ring at the wall's big hole by the wrist (-y half)
  2 press the window end in: the 3 hooks click over the top edge of the chain-adjust window, the 2 tabs sit on its
    bottom edge; then press the knuckle until the peg is home (A, B)
  3 the other half the same way; the top and bottom meet on the centre line (0.4 gap)
  off: pull the half straight out at the window end (the hooks' 45 deg catch faces let go), then the knuckle
hooks: 1.6 thick x 8 wide, 12.6 long from the panel, 0.8 catch: 1.2 % bending strain going on (PLA is fine to ~2.5 %)
peg: D15.9 split in 4, a D16.4 bump: grips the cheek's D16 bore (his printed bores come out small: sand the bump if tight)

print (each half its own plate)
  - panel DOWN (its outer face on the bed), turned ~35 deg on the bed (the 3MFs are already turned): it is ~232 long
  - PLA, 0.2 layers, 3-4 walls (2 mm = 5 lines: the panel prints solid), no supports
  - the R8 edges where the panel meets the bed overhang past 45 deg for their first ~2 mm: turn on Cura's
    "Make Overhang Printable" (Experimental) or accept a slightly soft bottom edge
  - the motors stay outside the shells (they run hot; fans go on them later)
"""


# ---------------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-checks", action="store_true")
    ap.add_argument("--cache", default=None, help="pickle of the meshed arm (made on the first run)")
    ap.add_argument("--only", default="ABC")
    a = ap.parse_args()
    os.makedirs(os.path.join(OUT, "step"), exist_ok=True)
    os.makedirs(os.path.join(OUT, "print"), exist_ok=True)
    os.makedirs(os.path.join(OUT, "studio"), exist_ok=True)
    rep = []

    def log(s=""):
        print(s)
        rep.append(s)

    t0 = time.time()
    groups = load_groups(a.cache)
    tower = yoke_tower(groups)
    claw = claw_sector(groups)
    log(f"base yoke round J1 in the shell's layers: round top r {tower[0]:.1f}, column half width {tower[1]:.1f}")
    log(f"J4's turning parts below |y| {LIP_Y}: a full disc r {claw[0]:.1f}, the claw sweeps {claw[1]:.1f}..{claw[2]:.1f} deg "
        f"(C's frame, from J4), reaching r {claw[3]:.0f}")
    shells = {}
    for k in a.only:
        shells[k] = {}
        for side, nm in ((1, "+y"), (-1, "-y")):
            h = build_half(k, side, tower, claw)
            shells[k][nm] = h
            bb = h.BoundingBox()
            log(f"link {k} shell {nm}: {h.Volume() / 1000:.1f} cm3 ({h.Volume() / 1000 * 1.24:.0f} g PLA), "
                f"u {bb.xmin:.1f}..{bb.xmax:.1f}  v {bb.zmin:.1f}..{bb.zmax:.1f}  |y| {min(abs(bb.ymin), abs(bb.ymax)):.1f}.."
                f"{max(abs(bb.ymin), abs(bb.ymax)):.1f}  ({time.time() - t0:.0f} s)")

    # files: design frame (straight arm), studio frame (rides with each link's joint), print orientation
    for k, d in shells.items():
        x0 = LINKS[k]["x0"]
        parts = [(f"link {k} shell {s} (printed, 2 mm)", h.translate(V(x0, 0, 0)), SHELL_COLOR) for s, h in d.items()]
        RA.write_flat(parts, os.path.join(OUT, "step", f"link_{k}_shell.step"))
        RA.write_flat([(n, design_to_studio(s), c) for n, s, c in parts], os.path.join(OUT, "studio", f"link_{k}_shell.step"))
        for s, h in d.items():
            # panel down: the side panel's outer face on the bed, turned on the bed so it fits the 200 x 200 safe zone
            ph = h.rotate(V(0, 0, 0), V(1, 0, 0), 90 if s == "+y" else -90)
            ang = bed_angle(ph)
            ph = ph.rotate(V(0, 0, 0), V(0, 0, 1), ang)
            bb = ph.BoundingBox()
            ph = ph.translate(V(-bb.center.x, -bb.center.y, -bb.zmin))
            fn = f"link_{k}_shell_{'py' if s == '+y' else 'my'}"
            RA.write_flat([(f"link {k} shell {s} (panel down)", ph, SHELL_COLOR)], os.path.join(OUT, "print", fn + ".step"))
            w, dpt, ok = write_3mf(ph, f"link {k} shell {s} (panel down)", os.path.join(OUT, "print", fn + ".3mf"))
            log(f"  print {fn}: panel down, turned {ang:.1f} deg on the bed: {w:.1f} x {dpt:.1f} x "
                f"{ph.BoundingBox().zlen:.1f} ({'inside' if max(w, dpt) <= 200.0 else 'OUTSIDE'} the 200 x 200 safe zone; "
                f"mesh closed {ok})")

    if not a.no_checks:
        log("")
        log("checks")
        for k in a.only:
            check_static(k, shells[k], groups, log)
        pairs = [("J1", "base", "A"), ("J2", "A", "B"), ("J3", "B", "C"), ("J4", "C", "wrist")]
        for jn, p, c in pairs:
            if p in shells or c in shells:
                check_joint(jn, p, c, groups, shells, log)
    log(NOTES)
    open(os.path.join(OUT, "report.txt"), "w", encoding="utf-8").write("\n".join(rep) + "\n")
    log(f"done in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
