#!/usr/bin/env python3
"""
harmonic_drive.py - 31:1 strain-wave (harmonic) gearbox for the Robo Chess wrist (J4): drops in where the herringbone sits.

Mike, 2026-11-29: "harmonic drive" ... "I want a gear ratio that will be able to 3d print" -> module 0.8 (1.26 mm teeth at
the pitch line = 3 lines of his 0.4 nozzle), the 70.5 wrist body, 31:1 ("70.5 body, 31:1", then "Build it").

Layout: motor (on nuts, 22.2 below the plate) -> dog bone -> wave generator (a printed cam on the input shaft carrying
4 x 624 rollers on M4 x 10 screws, two per lobe at +-25 deg) inside a nylon flexspline cup (62 teeth) -> the cup is pushed
0.72 out on its long axis and meshes the circular spline (64 internal teeth, part of the housing) at two lobes -> the cup's
bottom is screwed to the output hub, which runs in the output 6808 -> output disc (r 15 inserts, face z 59.2). The input
shaft's tip runs in a 6800 in the output hub. Every wave generator turn moves the flexspline back 2 teeth: 62 / 2 = 31:1.

Shared with herringbone_planetary.py (imported, unchanged): motor plate, motor hub + dog bone, gap gauges, M3 nuts,
retainer (0.74 recess), output disc, the grooved 70.5 body, bearing envelopes, cap screws.

    python harmonic_drive.py [--no-checks]

Writes robo_chess/harmonic/:  step/ (assembled, + assembly.step)  print/ (on the bed)  report.txt

z stack (mm, z 0 = the motor plate's underside, same frame as the herringbone):
  -45.2 .. -22.2 motor        0 .. 5.2 plate (+ boss to 7.2)     7.4 .. 11.0 wave generator cam  11.5 .. 16.5 624 rollers
  10.0 .. 18.0 flexspline teeth (centre 14.0)   7.7 .. 18.5 circular spline teeth   18 .. 38 cup wall   37.2 .. 39.2 cup bottom
  33.0 .. 38.0 6800 (input shaft tip)   39.2 .. 49.3 output hub   42.4 .. 49.4 output 6808   49.4 .. 59.2 output disc
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cadquery as cq  # noqa: E402
import herringbone_planetary as H  # noqa: E402

V, cyl, ring, box, cut_all, polar = H.V, H.cyl, H.ring, H.box, H.cut_all, H.polar


def one(shape):
    """the single solid of a part; a part that falls apart is an error (H.one would quietly keep the biggest piece)"""
    s = [q for q in shape.Solids() if q.Volume() > 0.01]
    if len(s) != 1:
        raise RuntimeError(f"part is {len(s)} pieces: " + ", ".join(f"{q.Volume():.2f}" for q in s))
    return s[0]
OUT = os.path.join(os.path.dirname(HERE), "harmonic")

# ---------------------------------------------------------------- teeth (Mike: printable -> module 0.8)
M = 0.8
ZF, ZC = 62, 64                 # flexspline / circular spline: 2 lobes, 2 teeth apart
RATIO = ZF / (ZC - ZF)          # circular spline fixed, flexspline out: 31
# 2026-11-29 mesh sweep (2D, every tooth riding the flexing rim, cup bottom taken as rigid so the open end over-pushes
# +17 % and the inner end under-pushes -17 %): 20 deg interferes everywhere; 25 deg at both ends; 30 deg with the push
# cut to 0.9 m and 0.10 space clearance is the one clean at all three heights (gaps 0.019 / 0.072 / 0.028)
ALPHA = math.radians(30.0)      # pressure angle
HA_F, HF_F = 0.70 * M, 0.90 * M     # flexspline addendum / dedendum
HA_C, HF_C = 0.70 * M, 1.10 * M     # circular spline: deeper roots for the cup's coning at the open end
S_EXTRA = 0.10                  # circular spline spaces wider than the flexspline teeth (on the pitch line): running room;
                                # his printer prints holes (the spaces) small, so the printed backlash comes out less
W0 = 0.9 * M                    # radial push of the flexspline at the long axis (standard one module; 0.9 m from the sweep)
RF, RC = M * ZF / 2, M * ZC / 2
FS_T = 1.2                      # flexspline wall under the teeth (nylon)
R_ROOT_F = RF - HF_F
R_BORE = R_ROOT_F - FS_T        # the rollers run on this bore
RN = (R_ROOT_F + R_BORE) / 2    # neutral line of the flexing rim
E_NYLON = 1700.0                # MPa, printed nylon (estimate)

# ---------------------------------------------------------------- axial stack
Z_FS0, Z_FS1 = 10.0, 18.0       # flexspline teeth (8 face)
Z_FS_MID = (Z_FS0 + Z_FS1) / 2
Z_CS1 = 18.5                    # circular spline teeth from the register recess up to here
Z_WG0 = 7.4                     # cam underside: 0.4 over the motor screw heads (top 7.0), 0.2 over the plate boss
Z_CAM1 = 11.0
NOSE_H = 0.5                    # under each roller's inner ring
B624 = H.B624
Z_ROLL0 = Z_FS_MID - B624["w"] / 2                     # 11.5
SPACER_H = 1.5                  # printed 6.0 x 4.3 spacer between the M4 head and the roller's inner ring
ROLL_SCREW = 10.0               # M4 x 10
ROLL_ANG = 25.0                 # rollers at +-25 deg from each long axis
CAM_R = 21.2                    # cam outline: 0.75 inside the flexspline bore's short axis at the open end
HUB_D = 19.8                    # round the dog bone's socket, 0.5 inside the rollers
Z_SOCK1 = H.Z_SEAT + H.SOCKET_DEPTH                     # 14.2: socket floor, as in the herringbone (same dog bone)
SOCK_ROOF = 2.0                 # solid hub over the socket (the rollers' inner edges are 0.5 outside the hub)
JOURNAL_D, TIP_D = 12.0, 10.0   # input shaft up to the 6800, and in it
B6800 = H.B6800
Z_6800 = 33.0
Z_DIA_TOP = 39.2                # cup bottom's top face, against the output hub's flange
DIA_T, DIA_HUB_T = 1.2, 2.0     # thin flexing ring / bolted centre
DIA_HUB_R = 18.0                # the hub flange clamps inside this radius
DIA_HOLE = 25.0                 # round the hub's boss
FS_SCREW_R, FS_SCREW_ANG = 15.5, tuple(30.0 + 60.0 * k for k in range(6))   # 6 x M3 x 8, heads inside the cup
BOSS_D = 24.0                   # output hub boss down through the cup bottom, holds the 6800
FLANGE_D = 36.0
Z_CONE1 = H.Z_LIP0              # 45 deg step in from the 52 bore to the lip under the output 6808
HOUSING_BORE = 52.0


# ---------------------------------------------------------------- tooth geometry (2D)
def inv(a):
    return math.tan(a) - a


def tooth_points(z, r_tip, r_root, s_pitch, n_flank=16, n_tip=5, n_root=4):
    """one tooth of an external involute gear (module M, ALPHA), centred on +x, from -pi/z to just short of +pi/z.
    s_pitch = arc thickness on the pitch circle. Below the base circle the flank is radial."""
    r = M * z / 2
    rb = r * math.cos(ALPHA)
    psi0 = s_pitch / (2 * r) + inv(ALPHA)

    def psi(rho):
        return psi0 if rho <= rb else psi0 - inv(math.acos(rb / rho))
    if psi(r_tip) <= 0:
        raise ValueError(f"pointed tooth (z {z}, tip r {r_tip:.3f})")
    rhos = [r_root] + ([rb] if r_root < rb < r_tip else [])
    rhos += list(np.linspace(max(r_root, rb), r_tip, n_flank)[1:])
    hp = math.pi / z
    p = [(r_root, a) for a in np.linspace(-hp, -psi(r_root), n_root, endpoint=False)]
    p += [(rho, -psi(rho)) for rho in rhos]
    p += [(r_tip, a) for a in np.linspace(-psi(r_tip), psi(r_tip), n_tip)[1:-1]]
    p += [(rho, psi(rho)) for rho in reversed(rhos)]
    p += [(r_root, a) for a in np.linspace(psi(r_root), hp, n_root, endpoint=False)]
    out = []
    for rho, a in p:
        q = (rho * math.cos(a), rho * math.sin(a))
        if not out or math.hypot(q[0] - out[-1][0], q[1] - out[-1][1]) > 1e-6:
            out.append(q)
    return np.array(out), psi(r_tip) * 2 * r_tip


def geometry():
    """FS tooth (local) and the CS hole outline from the current constants"""
    g = {}
    g["fs_tooth"], g["fs_tip_land"] = tooth_points(ZF, RF + HA_F, R_ROOT_F, math.pi * M / 2)
    # the circular spline's hole = an external 'gear' whose teeth are the spline's spaces
    cs_tooth, g["cs_root_land"] = tooth_points(ZC, RC + HF_C, RC - HA_C, math.pi * M / 2 + S_EXTRA)
    pts = []
    for k in range(ZC):
        a = 2 * math.pi * k / ZC
        c, s = math.cos(a), math.sin(a)
        pts += [(x * c - y * s, x * s + y * c) for x, y in cs_tooth]
    g["cs_hole"] = np.array(pts)
    g["fs_round"] = fs_points(0.0, 0.0, g)
    return g


def fs_points(phi, w0, g, extra=0.0):
    """flexspline outline with the wave generator's long axis at phi (circular spline fixed): every tooth moves as a rigid
    body with the flexing rim (inextensible neutral line: w = w0 cos 2u, v = -w0/2 sin 2u, section turns (v - w')/RN)"""
    pts = []
    for i in range(ZF):
        th = 2 * math.pi * i / ZF - phi * (ZC - ZF) / ZF + extra
        u = th - phi
        w = w0 * math.cos(2 * u)
        v = -w0 / 2 * math.sin(2 * u)
        chi = 1.5 * w0 * math.sin(2 * u) / RN
        b = th + v / RN
        bx, by = (RN + w) * math.cos(b), (RN + w) * math.sin(b)
        c, s = math.cos(th + chi), math.sin(th + chi)
        for x, y in g["fs_tooth"]:
            dx, dy = x - RN, y
            pts.append((bx + dx * c - dy * s, by + dx * s + dy * c))
    return np.array(pts)


def dense(poly, step=0.01):
    """closed polyline resampled every <= step"""
    out = []
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        k = max(1, int(math.ceil(np.hypot(*(b - a)) / step)))
        t = np.arange(k)[:, None] / k
        out.append(a + (b - a) * t)
    return np.vstack(out)


def mesh_state(g, phi, w0, extra=0.0, want_clear=False):
    """interference depth (mm, > 0 = overlap) and the smallest gap between the flexspline and the circular spline"""
    from matplotlib.path import Path
    from scipy.spatial import cKDTree
    fs = fs_points(phi, w0, g, extra)
    cs_d, fs_d = g.setdefault("cs_dense", dense(g["cs_hole"])), dense(fs)
    cs_path = g.setdefault("cs_path", Path(g["cs_hole"]))
    out_fs = ~cs_path.contains_points(fs_d)                 # flexspline material inside spline material
    in_fs = Path(fs).contains_points(cs_d)                  # spline surface inside the flexspline
    tree_cs = g.setdefault("cs_tree", cKDTree(cs_d))
    depth = 0.0
    if out_fs.any():
        depth = max(depth, tree_cs.query(fs_d[out_fs])[0].max())
    if in_fs.any():
        depth = max(depth, cKDTree(fs_d).query(cs_d[in_fs])[0].max())
    clear = None
    if want_clear and not out_fs.all():
        d = tree_cs.query(fs_d[~out_fs])[0]
        clear = d.min()
    return depth, clear


def backlash(g, phi, w0):
    """free turn of the flexspline (at the output) each way before the teeth touch, radians"""
    res = []
    for sgn in (1, -1):
        lo, hi = 0.0, math.radians(2.0)
        if mesh_state(g, phi, w0, sgn * lo)[0] > 1e-4:
            res.append(0.0)
            continue
        for _ in range(16):
            mid = (lo + hi) / 2
            if mesh_state(g, phi, w0, sgn * mid)[0] > 1e-4:
                hi = mid
            else:
                lo = mid
        res.append(lo)
    return res


def coning(z):
    """the cup's push at height z relative to the rollers' (cup bottom taken as rigid: worst case)"""
    return (Z_DIA_TOP - DIA_T - z) / (Z_DIA_TOP - DIA_T - Z_FS_MID)


def mesh_check(g, steps=8, slices=(Z_FS0, Z_FS_MID, Z_FS1)):
    """worst interference and smallest gap over one spline pitch of wave generator travel, at three heights"""
    rows = []
    for zs in slices:
        w0 = W0 * coning(zs)
        worst, gap_min = 0.0, 9.0
        for k in range(steps):
            phi = 2 * math.pi / ZC * k / steps
            d, c = mesh_state(g, phi, w0, want_clear=True)
            worst = max(worst, d)
            if c is not None:
                gap_min = min(gap_min, c)
        rows.append((zs, w0, worst, gap_min))
    return rows


# ---------------------------------------------------------------- wave generator geometry
def roller_centre_r():
    """roller centre radius so a 4-roller ring push gives W0 on the long axis (ring modes n = 2, 4, 6 ...)"""
    b = math.radians(ROLL_ANG)
    amp = [math.cos(n * b) / (n * n - 1) ** 2 for n in (2, 4, 6, 8, 10)]
    w_axis = sum(amp)
    w_roll = sum(a * math.cos(n * b) for a, n in zip(amp, (2, 4, 6, 8, 10)))
    w_at_roller = W0 * w_roll / w_axis
    return R_BORE + w_at_roller - B624["D"] / 2, w_at_roller


def roller_xy():
    rc, _ = roller_centre_r()
    return [polar(rc, a) for a in (ROLL_ANG, -ROLL_ANG, 180 + ROLL_ANG, 180 - ROLL_ANG)]


def deform(pts_xy, phi, w0):
    """move points fixed to the flexspline (given round, long axis at phi) with the flexing rim"""
    out = []
    for x, y in pts_xy:
        rho, th = math.hypot(x, y), math.atan2(y, x)
        u = th - phi
        w = w0 * math.cos(2 * u)
        v = -w0 / 2 * math.sin(2 * u)
        chi = 1.5 * w0 * math.sin(2 * u) / RN
        b = th + v / RN
        bx, by = (RN + w) * math.cos(b), (RN + w) * math.sin(b)
        c, s = math.cos(th + chi), math.sin(th + chi)
        out.append((bx + (rho - RN) * c, by + (rho - RN) * s))
    return np.array(out)


def circle_pts(r, n=360):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.column_stack([r * np.cos(a), r * np.sin(a)])


# ---------------------------------------------------------------- 3D parts
def prism(pts, z0, h):
    return one(cq.Workplane("XY").workplane(offset=z0).polyline([tuple(p) for p in pts]).close().extrude(h).val())


def revolve_tri(pts_rz):
    return one(cq.Workplane("XZ").polyline(pts_rz).close().revolve(360, (0, 0, 0), (0, 1, 0)).val())


def solid_geometry():
    """coarser outlines for the solids (flank segments ~0.1 mm)"""
    g = {}
    g["fs_tooth"], _ = tooth_points(ZF, RF + HA_F, R_ROOT_F, math.pi * M / 2, n_flank=10, n_tip=4, n_root=3)
    cs_tooth, _ = tooth_points(ZC, RC + HF_C, RC - HA_C, math.pi * M / 2 + S_EXTRA, n_flank=10, n_tip=4, n_root=3)
    pts = []
    for k in range(ZC):
        a = 2 * math.pi * k / ZC
        c, s = math.cos(a), math.sin(a)
        pts += [(x * c - y * s, x * s + y * c) for x, y in cs_tooth]
    g["cs_hole"] = np.array(pts)
    g["fs_round"] = fs_points(0.0, 0.0, g)
    return g


def housing(g):
    """one piece: register recess, circular spline (64 internal teeth), bore for the cup, lip and the output 6808 pocket"""
    z0, z1 = H.PLATE_T, H.Z_OUT_BRG1
    b = H.fluted(z0, z1 - z0)
    z_cs0 = H.PLATE_T + H.REG_RECESS - 0.01
    lip_r, bore_r = H.B6808["outer_id"] / 2, HOUSING_BORE / 2
    z_cone0 = Z_CONE1 - (bore_r - lip_r)                       # 45 deg: prints without support
    cuts = [cyl(H.REG_HOLE, H.REG_RECESS, z0 - 0.01),           # register on the plate boss
            prism(g["cs_hole"], z_cs0, Z_CS1 - z_cs0),          # the circular spline: from the recess, so the flexspline
            cyl(HOUSING_BORE, z_cone0 - Z_CS1 + 0.02, Z_CS1 - 0.01),   # slides in from the motor end through its spaces
            cq.Solid.makeCone(bore_r, lip_r, bore_r - lip_r, V(0, 0, z_cone0)),
            cyl(2 * lip_r, H.Z_OUT_BRG0 - H.POCKET_EXTRA - Z_CONE1 + 0.02, Z_CONE1 - 0.01),
            cyl(H.POCKET_6808, z1 - H.Z_OUT_BRG0 + H.POCKET_EXTRA + 0.01, H.Z_OUT_BRG0 - H.POCKET_EXTRA)]
    cuts += H.bolt_holes(H.FIT_HOLE, z0, z1 - z0)
    rp, pl = H.ARM_PILOT / 2, H.ARM_LEAD
    for a in H.ARM_ANGLES:                       # link C's wood screws, up through the plate into the housing (to z 16)
        x, y = polar(H.ARM_R, a)
        cuts += [cyl(H.ARM_PILOT, H.ARM_PILOT_TOP - z0 + 0.01, z0 - 0.01, x, y),
                 H.cone_at(rp + pl + 0.5, rp, pl + 0.5, z0 - 0.5, x, y)]
    return one(cut_all(b, cuts))


def flexspline(g, phi=None, w0=None):
    """nylon cup: 62 teeth at the open (motor) end, 1.2 wall, flexing bottom ring, bolted centre with the hub's boss through
    it. phi/w0 given: the teeth and the wall bent the way the wave generator holds them (for the assembly picture)"""
    z_in = Z_DIA_TOP - DIA_T                                   # 38.0: inside face of the cup bottom
    if phi is None:
        teeth = prism(g["fs_round"], Z_FS0, Z_FS1 - Z_FS0)
        wall = cyl(2 * R_ROOT_F, Z_DIA_TOP - Z_FS1 + 0.01, Z_FS1 - 0.01)
        body = teeth.fuse(wall).cut(cyl(2 * R_BORE, z_in - Z_FS0 + 0.01, Z_FS0 - 0.01))
    else:
        body = prism(fs_points(phi, w0, g), Z_FS0, Z_FS1 - Z_FS0).cut(
            prism(deform(circle_pts(R_BORE), phi, w0), Z_FS0 - 0.01, Z_FS1 - Z_FS0 + 0.02))
        n = 5                                                   # the wall in 5 steps, straightening toward the bottom
        for k in range(n):
            za, zb = Z_FS1 + (z_in - Z_FS1) * k / n, Z_FS1 + (z_in - Z_FS1) * (k + 1) / n
            wk = w0 * coning((za + zb) / 2)
            seg = prism(deform(circle_pts(R_ROOT_F), phi, wk), za - 0.01, zb - za + 0.02).cut(
                prism(deform(circle_pts(R_BORE), phi, wk), za - 0.02, zb - za + 0.04))
            body = body.fuse(seg)
        body = body.fuse(cyl(2 * R_ROOT_F, DIA_T, z_in))
    body = body.fuse(ring(2 * DIA_HUB_R, DIA_HOLE, DIA_HUB_T - DIA_T + 0.01, Z_DIA_TOP - DIA_HUB_T))
    body = body.fuse(revolve_tri([(R_BORE + 0.01, z_in - 1.5), (R_BORE + 0.01, z_in + 0.01), (R_BORE - 1.5, z_in + 0.01)]))
    cuts = [cyl(DIA_HOLE, DIA_HUB_T + 2, Z_DIA_TOP - DIA_HUB_T - 1)]
    cuts += [cyl(H.M3["clear"], DIA_HUB_T + 2, Z_DIA_TOP - DIA_HUB_T - 1, *polar(FS_SCREW_R, a)) for a in FS_SCREW_ANG]
    if phi is None:                                             # 0.5 lead-in at the mouth: the rollers push in from here
        cuts.append(cq.Solid.makeCone(R_BORE + 0.5, R_BORE - 0.01, 0.51, V(0, 0, Z_FS0 - 0.01)))
    return one(cut_all(body.clean(), cuts))


def output_hub():
    """the flexspline's cup bottom screws to it; runs in the output 6808 like the herringbone's spider; the input shaft's
    tip runs in a 6800 in its boss"""
    boss = cyl(BOSS_D, Z_DIA_TOP - Z_6800 + 0.01, Z_6800)
    flange = cyl(FLANGE_D, H.Z_SHOULDER0 - Z_DIA_TOP + 0.01, Z_DIA_TOP)
    shoulder = cyl(42.0, H.Z_OUT_BRG0 - H.Z_SHOULDER0, H.Z_SHOULDER0)
    collar = cyl(H.SEAT_6808_IN, H.BRG_W - 0.1, H.Z_OUT_BRG0)
    body = boss.fuse(flange).fuse(shoulder).fuse(collar).clean()
    w = B6800["w"] + H.POCKET_EXTRA
    cuts = [cyl(H.POCKET_6800, w + 0.01, Z_6800 - 0.01), cyl(14.5, 0.4, Z_6800 + w)]
    for a in FS_SCREW_ANG:
        x, y = polar(FS_SCREW_R, a)
        cuts += [cyl(H.M3["tap"], 6.3, Z_DIA_TOP - 0.01, x, y),
                 H.cone_at(H.M3["tap"] / 2 + 0.3, H.M3["tap"] / 2, 0.3, Z_DIA_TOP - 0.001, x, y)]
    for a in (60.0, 180.0, 300.0):                              # the output disc's 3 x M3 x 10 (H.output_disc)
        x, y = polar(10.0, a)
        cuts.append(cyl(H.M3["tap"], 8.0, H.Z_OUT_BRG0 + H.BRG_W - 0.1 - 8.0, x, y))
    return one(cut_all(body, cuts))


def wave_generator():
    """printed: cam plate + socket hub for the dog bone + shaft up to the 6800; 4 x 624 rollers on M4 x 10 into the cam"""
    cam = cyl(2 * CAM_R, Z_CAM1 - Z_WG0, Z_WG0)
    hub = cyl(HUB_D, Z_SOCK1 + SOCK_ROOF - Z_WG0, Z_WG0)      # 2.0 roof over the socket carries the shaft
    shaft = cyl(JOURNAL_D, Z_6800 - Z_SOCK1 - SOCK_ROOF + 0.01, Z_SOCK1 + SOCK_ROOF - 0.01)
    tip = cyl(TIP_D, B6800["w"] - 0.3 + 0.01, Z_6800 - 0.01)
    body = cam.fuse(hub).fuse(shaft).fuse(tip)
    for x, y in roller_xy():
        body = body.fuse(cyl(H.SPACER_OD, NOSE_H + 0.01, Z_CAM1 - 0.01, x, y))
    body = body.clean()
    cuts = [H.hex_prism(H.HEX_AF + H.HEX_CLEAR, Z_SOCK1 - Z_WG0 + 0.01, Z_WG0 - 0.01)]
    tap0 = Z_WG0 + 0.5                                          # 0.5 floor: the M4 tips stay inside
    for x, y in roller_xy():
        cuts += [cyl(H.M4["tap"], Z_ROLL0 - tap0 + 0.01, tap0, x, y),
                 H.cone_at(H.M4["tap"] / 2 + 0.3, H.M4["tap"] / 2, 0.3, Z_ROLL0 - 0.3, x, y)]
    return one(cut_all(body, cuts))


def m_screw(d_head, h_head, d_major, length, x, y, z_under):
    """cap screw, head above z_under, shank down"""
    return cyl(d_head, h_head, z_under, x, y).fuse(cyl(d_major, length, z_under - length, x, y))


def fs_stress():
    t_eff = FS_T + 0.4
    rim = 1.5 * E_NYLON * t_eff * W0 / RN ** 2                  # n = 2 bending of the toothed rim
    L = Z_DIA_TOP - DIA_T - Z_FS_MID
    wall = 1.5 * E_NYLON * FS_T * W0 / L ** 2                    # cup wall bent like a cantilever toward its bottom
    return rim, wall, L


def push_force():
    """force to hold the rim oval (thin ring, 2 opposite loads; teeth zone only, so a low bound)"""
    i_rim = (Z_FS1 - Z_FS0) * (FS_T + 0.4) ** 3 / 12
    return W0 * E_NYLON * i_rim / (0.1488 * RN ** 3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-checks", action="store_true")
    ap.add_argument("--mesh-only", action="store_true")
    a = ap.parse_args()

    rep = []
    P = rep.append
    g2 = geometry()
    rc, w_roll = roller_centre_r()
    P("harmonic drive (strain wave) for the wrist, 31:1 - tools/harmonic_drive.py (Mike, 2026-11-29)")
    P(f"module {M}, pressure angle {math.degrees(ALPHA):.0f} deg; flexspline {ZF} teeth (pitch d {2 * RF:.2f}), circular "
      f"spline {ZC} (pitch d {2 * RC:.2f}): {RATIO:.0f}:1, circular spline fixed, flexspline out (output turns against "
      f"the input)")
    P(f"  teeth {math.pi * M / 2:.2f} thick on the pitch line, {HA_F + HF_F:.2f} tall (flexspline); circular spline "
      f"{HA_C + HF_C:.2f} deep; flexspline tip land {g2['fs_tip_land']:.2f}; spline spaces {S_EXTRA} wider than the teeth")
    P(f"  flexspline: root d {2 * R_ROOT_F:.2f}, wall {FS_T} under the teeth, bore d {2 * R_BORE:.2f}; pushed {W0:.2f} out on "
      f"the long axis by 4 x 624 at +-{ROLL_ANG:.0f} deg (centres r {rc:.3f}, {w_roll:.3f} at the rollers)")
    if not a.no_checks:
        print("mesh check ...", flush=True)
        rows = mesh_check(g2)
        bl = backlash(g2, 0.0, W0)
        P("mesh (2D, every tooth moving with the flexing rim, 8 wave generator positions over one spline pitch):")
        for zs, w0, d, c in rows:
            P(f"  z {zs:4.1f} (push {w0:.3f}): interference {d:.4f} mm, smallest gap {c:.4f} mm")
        P(f"  (the cup bottom taken as rigid, so the open end pushes {W0 * coning(Z_FS0):.3f} and the inner end "
          f"{W0 * coning(Z_FS1):.3f}: the worst case)")
        P(f"  backlash at the output (mid-face): +{math.degrees(bl[0]) * 60:.1f} / -{math.degrees(bl[1]) * 60:.1f} arcmin")
        fs = fs_points(0.0, W0, g2)
        n_t = len(g2["fs_tooth"])
        from scipy.spatial import cKDTree
        tree = cKDTree(dense(g2["cs_hole"]))
        gaps = [tree.query(dense(fs[i * n_t:(i + 1) * n_t]))[0].min() for i in range(ZF)]
        near = sum(1 for d in gaps if d < min(gaps) + 0.05)
        P(f"  teeth within 0.05 mm of touching once the backlash is taken up: {near} of {ZF} (they share the load)")
    if a.mesh_only:
        print("\n".join(rep))
        return
    rim, wall, L = fs_stress()
    P(f"flexspline (nylon, E {E_NYLON:.0f}): rim bending {rim:.1f} MPa, cup wall {wall:.1f} MPa (cup {L:.0f} long from the "
      f"teeth to its bottom); nylon fatigue ~20 MPa. Holding it oval takes ~{push_force():.0f} N per lobe")
    P("")

    os.makedirs(os.path.join(OUT, "step"), exist_ok=True)
    os.makedirs(os.path.join(OUT, "print"), exist_ok=True)
    print("building ...", flush=True)
    g = solid_geometry()
    parts = {"motor_plate": H.motor_plate(), "housing": housing(g), "flexspline": flexspline(g, 0.0, W0),
             "output_hub": output_hub(), "wave_generator": wave_generator(), "output_disc": H.output_disc(),
             "retainer": H.retainer(), "motor_hub": H.motor_hub(), "dog_bone": H.dog_bone()}
    fs_print = flexspline(g)
    print("parts done", flush=True)

    bought = {"motor_17HE08": H.nema17().translate(V(0, 0, H.Z_MOTOR)),
              "bearing_6808_output": H.ball_bearing(H.B6808, H.Z_OUT_BRG0),
              "bearing_6800_input_tip": H.ball_bearing(B6800, Z_6800)}
    z_head = Z_ROLL0 + B624["w"] + SPACER_H
    for k, (x, y) in enumerate(roller_xy()):
        bought[f"bearing_624_roller_{k + 1}"] = H.ball_bearing(B624, Z_ROLL0).translate(V(x, y, 0))
        bought[f"screw_M4x10_roller_{k + 1}"] = m_screw(H.M4["head_d"], H.M4["head_h"], H.M4["major"], ROLL_SCREW,
                                                        x, y, z_head)
        bought[f"spacer_head_{k + 1}"] = ring(H.SPACER_OD, H.SPACER_ID, SPACER_H, Z_ROLL0 + B624["w"], x, y)  # printed
    for k, ang in enumerate(FS_SCREW_ANG):
        x, y = polar(FS_SCREW_R, ang)
        bought[f"screw_M3x8_flexspline_{k + 1}"] = H.cap_screw(8.0, x, y, Z_DIA_TOP - DIA_HUB_T, up=True)
    for i, ang in enumerate(H.BOLT_ANGLES):
        x, y = polar(H.BOLT_R, ang)
        bought[f"bolt_M3x55_{i + 1}"] = H.cap_screw(55.0, x, y, H.Z_OUT_BRG1 + H.RET_T, up=False)
        bought[f"insert_M3x4x5_plate_{i + 1}"] = ring(4.9, 3.0, 4.0, 0.0, x, y)
    for i, ang in enumerate((60.0, 180.0, 300.0)):
        x, y = polar(10.0, ang)
        bought[f"screw_M3x10_disc_{i + 1}"] = H.cap_screw(10.0, x, y, H.Z_OUT_BRG1 + 2.8, up=False)
    for i, ang in enumerate((0.0, 120.0, 240.0)):
        x, y = polar(15.0, ang)
        bought[f"insert_M3x4x5_disc_{i + 1}"] = ring(4.9, 3.0, 4.0, H.Z_OUT_BRG1 + H.OUTD_T - 4.0, x, y)
    k = 0
    for sx in (-1, 1):
        for sy in (-1, 1):
            k += 1
            x, y = sx * H.NEMA["screw"] / 2, sy * H.NEMA["screw"] / 2
            bought[f"screw_M3x30_motor_{k}"] = H.cap_screw(float(H.MOTOR_SCREW), x, y, H.Z_SEAT - 3.2, up=False)
            bought[f"nut_M3_plate_{k}"] = H.nut_m3(H.STANDOFF_POCKET - H.NUT_M3["h"], x, y)
            bought[f"nut_M3_motor_face_{k}"] = H.nut_m3(H.Z_MOTOR, x, y)
    x_flat, ro = H.HUB_BORE / 2 - H.FLAT_DEPTH, H.MHUB_D / 2
    bought["grub_M3x6_hub"] = H.xcyl(H.M3["major"], x_flat, x_flat + 6.0, H.GRUB_Z)
    bought["insert_M3x4x5_hub"] = H.xcyl(4.9, ro - 4.0, ro, H.GRUB_Z).cut(H.xcyl(3.0, ro - 5.0, ro + 1.0, H.GRUB_Z))

    if not a.no_checks:
        P("checks")
        P("  part volumes (cm3): " + ", ".join(f"{n} {s.Volume() / 1e3:.2f}" for n, s in parts.items()) +
          f"; flexspline as printed {fs_print.Volume() / 1e3:.2f}")
        allp = dict(parts)
        allp.update(bought)
        names = list(allp)
        bbs = {n: allp[n].BoundingBox() for n in names}
        hits = []
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                b1, b2 = bbs[names[i]], bbs[names[j]]
                if b1.xmax < b2.xmin or b2.xmax < b1.xmin or b1.ymax < b2.ymin or b2.ymax < b1.ymin or \
                        b1.zmax < b2.zmin or b2.zmax < b1.zmin:
                    continue
                v = allp[names[i]].intersect(allp[names[j]]).Volume()
                if v > 0.01:
                    hits.append((v, names[i], names[j]))
        P(f"  part overlaps > 0.01 mm3: {len(hits)} (screw threads in their tap holes and inserts are meant; the rollers "
          f"press the flexspline's bore)")
        for v, n1, n2 in sorted(hits, reverse=True):
            P(f"    {n1} x {n2}: {v:.3f} mm3")
        P("")

    t_n = 1000.0 / RF / 6                                       # 6 teeth sharing (harmonic drives carry on ~30 %)
    sb = t_n / ((Z_FS1 - Z_FS0) * M * 0.45)
    P("loads (calculated)")
    P(f"  per N.m at the output: {1000.0 / RF:.0f} N at the teeth in all; ~{t_n:.1f} N per tooth if 6 carry -> bending "
      f"{sb:.1f} MPa (8 face, Lewis 0.45); safe ~{15 / sb:.0f} N.m at 15 MPa in nylon")
    for nm, t in (("17HE08 pancake (0.115 N.m pull-out)", 0.115), ("17HS19 (0.40 N.m pull-out)", 0.40)):
        P(f"  {nm}: {t * RATIO * 0.5:.1f} .. {t * RATIO * 0.7:.1f} N.m out at 50 .. 70 % (printed strain-wave drives)")
    P(f"  speed: {RATIO:.0f}:1 -> at 250 rpm the wrist turns {250 / RATIO * 6:.0f} deg/s (herringbone 286); 600 rpm "
      f"{600 / RATIO * 6:.0f} deg/s")
    P("  NOT calculable here: the torque where the flexspline starts jumping teeth (ratcheting) - measure it on the bench")
    P("")
    P("hardware")
    P("  1 x 6808 (40x52x7, output), 1 x 6800 (10x19x5, input shaft tip), 4 x 624 (4x13x5, wave generator rollers)")
    P(f"  4 x M4 x {ROLL_SCREW:.0f} cap screws (roller axles, cut their own thread in the cam), 4 printed head spacers "
      f"({H.SPACER_ID} x {H.SPACER_OD} x {SPACER_H})")
    P("  6 x M3 x 8 cap screws (flexspline to the output hub, heads inside the cup)")
    P("  3 x M3 x 55 clamp bolts (retainer -> plate inserts), 3 x M3 x 10 (output disc), 4 x M3 x 30 (motor) + 8 x M3 nuts,")
    P("  1 x M3 x 6 grub, 7 x M3 x 4 x 5 heat-set inserts (plate 3, output disc 3, motor hub 1)")
    P("")
    P("assembly")
    P("  1 inserts: 3 into the plate's underside, 3 into the output disc, 1 into the motor hub")
    P("  2 the 6800 into the output hub's boss from below")
    P("  3 flexspline onto the output hub (the boss through the cup bottom); 6 x M3 x 8 from inside the cup into the flange")
    P("  4 wave generator: a 624 on each nose, a head spacer, an M4 x 10 down into the cam (snug); push it into the cup -")
    P("    the rollers push the cup oval - with its tip into the 6800")
    P("  5 that unit into the housing from the motor end, hub first; turn it until the two oval lobes' teeth slide into")
    P("    the circular spline; output 6808 onto the hub's collar from the top; output disc on (3 x M3 x 10); retainer on")
    P("  6 motor and plate as the herringbone: screws through the plate, nut up in each pocket, gap gauges, motor, nut on")
    P("    the motor face, gauges out; hub on the shaft (grub on the flat); dog bone in; plate on, turning the input until")
    P("    the bone drops into the wave generator's socket; the 3 long bolts")
    P("")
    P("print")
    P("  housing: motor end down (support only in the register recess). flexspline: NYLON, cup bottom down (teeth on top).")
    P("  output hub: collar end down. wave generator: cam down (socket on the bed, noses up). head spacers: 4, flat.")
    P("  plate, retainer, output disc, motor hub, dog bone, gauges: as the herringbone's prints")
    text = "\n".join(rep)
    print(text)

    from cadquery import exporters
    for n, s in parts.items():
        exporters.export(cq.Workplane().add(s), os.path.join(OUT, "step", f"{n}.step"))
    assy = cq.Assembly(name="harmonic_drive")
    colors = dict(motor_plate=(0.55, 0.55, 0.58), housing=(0.27, 0.51, 0.71), flexspline=(0.95, 0.95, 0.9),
                  output_hub=(0.2, 0.65, 0.3), wave_generator=(1.0, 0.55, 0.0), output_disc=(0.85, 0.7, 0.2),
                  retainer=(0.55, 0.55, 0.58), motor_hub=(0.25, 0.45, 0.9), dog_bone=(0.85, 0.25, 0.6))
    for n, s in parts.items():
        assy.add(s, name=n, color=cq.Color(*colors[n]))
    for n, s in bought.items():
        assy.add(s, name=n, color=cq.Color(*((0.1, 0.1, 0.1) if "motor_17" in n else (0.75, 0.75, 0.78))))
    assy.save(os.path.join(OUT, "step", "assembly.step"))

    def to_bed(s, flip=False):
        if flip:
            s = s.rotate(V(0, 0, 0), V(1, 0, 0), 180)
        return s.translate(V(0, 0, -s.BoundingBox().zmin))
    printed = dict(parts)
    printed["flexspline"] = fs_print
    printed.update(standoff=H.standoff(), spacer_head=ring(H.SPACER_OD, H.SPACER_ID, SPACER_H))
    for n, s in printed.items():
        exporters.export(cq.Workplane().add(to_bed(s, n in ("flexspline", "output_hub", "output_disc", "retainer"))),
                         os.path.join(OUT, "print", f"{n}.step"))
    with open(os.path.join(OUT, "report.txt"), "w", encoding="utf-8") as f:
        f.write(text + "\n")
    print("written to", OUT)


if __name__ == "__main__":
    main()
