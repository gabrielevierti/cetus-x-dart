"""Cetus X DART - 3D printed "fastest drone" style body for the BetaFPV Cetus X.

Units mm. z = thrust axis (props / camera at +z, tail at -z).
x = Betaflight "front" (between motors), y = left.
z = 0 is the joint between body and nose, and the top of the nacelles.

The geometry around the FC is the stock Cetus X: 95 mm wheelbase, FC with
its corners pointing at the motors, FC flat under the props. Only the shell
changes, so Betaflight needs no reconfiguration and the 32 mm motor leads
still reach.
"""
from __future__ import annotations
import math
from dataclasses import dataclass
import numpy as np
from manifold3d import Manifold as M, CrossSection as CS

SEG = 96


@dataclass
class P:
    # stock hardware
    wheelbase: float = 95.0
    prop_d: float = 50.3
    prop_z0: float = 10.5          # prop bottom above motor base
    prop_z1: float = 15.0
    motor_d: float = 14.2
    motor_h: float = 10.5
    motor_hole_c: float = 8.5      # M1.6 on 8.5 circle
    motor_hole_d: float = 1.9
    motor_holes: int = 4
    fc_board: float = 32.0
    fc_spacing: float = 26.0
    fc_pilot_d: float = 1.2        # M1.4 self tapping
    cam_w: float = 14.0
    cam_depth: float = 12.0
    cam_lens_d: float = 9.4
    cam_tilt: float = 25.0         # camera canted toward front (deg). 0 = on the axis
    cell: tuple = (62.0, 15.5, 6.7)  # BT2.0 450 mAh
    bt_plug: tuple = (9.6, 5.6)    # female BT2.0 pocket in the dock
    # airframe
    fus_r: float = 19.5            # max fuselage radius (props clear it at 2.5 mm+)
    tail_r: float = 14.0           # radius at tail joint
    z_tail_joint: float = -80.0
    z_tip: float = -96.0           # tail cone tip
    nac_tip: float = -44.0         # nacelle tail cone tip
    fin_r: float = 37.0            # tail fins = landing legs
    fin_z: float = -106.0
    fc_bay_r: float = 16.9
    fc_floor: float = -5.6         # bottom of FC board
    bay_r: float = 10.6            # battery tube
    lip_r: float = 8.6
    nac_r: float = 8.5
    nac_bore: float = 6.65
    chan_w: float = 6.6
    chan_z: tuple = (-5.2, -1.2)
    pyl_w_root: float = 12.0
    pyl_w_tip: float = 9.0
    fit: float = 0.15
    wall: float = 0.8              # fuselage shell
    wall_thin: float = 0.8        # pylons, nacelles (2 perimeters)
    z_fc_bay: float = -7.5         # bottom of the FC bay
    z_rib_top: float = -17.5       # dock stop (dock top touches the funnel rim)
    dock_h: float = 4.0              # radial clearance on sliding joints

    @property
    def arm(self):
        return self.wheelbase / 2


p = P()


# ------------------------------------------------------------------ helpers
def cyl(r, z0, z1, r1=None, seg=SEG):
    return M.cylinder(z1 - z0, r, r if r1 is None else r1, seg).translate([0, 0, z0])


def box(x0, x1, y0, y1, z0, z1):
    return M.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def _ccw(pts):
    a = sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]))
    return pts if a > 0 else pts[::-1]


def revolve(pts, seg=SEG, deg=360.0):
    return M.revolve(CS([_ccw(list(pts))]), seg, deg)


def polar(m, deg):
    return m.rotate([0, 0, deg])


def _u(ms):
    out = ms[0]
    for m in ms[1:]:
        out = out + m
    return out


MOTOR_ANGLES = [45, 135, 225, 315]


def motor_xy(a):
    return p.arm * math.cos(math.radians(a)), p.arm * math.sin(math.radians(a))


# ------------------------------------------------------------------ profiles
def body_r(z):
    """outer radius of the main body, z in [z_tail_joint, 0]"""
    if z >= -10:
        return p.fus_r
    s = (-10 - z) / (-10 - p.z_tail_joint)
    return p.tail_r + (p.fus_r - p.tail_r) * (0.5 + 0.5 * math.cos(math.pi * s))


def body_outer():
    zs = np.linspace(0, p.z_tail_joint, 40)
    pts = [(0, 0)] + [(body_r(z), z) for z in zs] + [(0, p.z_tail_joint)]
    return revolve(pts)


# ------------------------------------------------------------------ pylon
def pylon(off=0.0, r_tip=None):
    """one pylon along +x (root inside the fuselage, tip at nacelle axis).
    off > 0 gives the inner cavity (walls of thickness off)."""
    r0, r1 = 14.0, p.fus_r
    rt = p.arm if r_tip is None else r_tip
    ch = 1.8
    zr = -14.0
    slope = 1.05                    # trailing edge sweeps back ~46 deg (cavity prints without support)

    def zte(r):
        return zr - (r - r1) * slope + off * 1.5

    def w(r):
        t = (r - r0) / (p.arm - r0)
        return (p.pyl_w_root + (p.pyl_w_tip - p.pyl_w_root) * t) / 2 - off

    def ring(r, z, le):
        if le:
            c = ch * (w(r) / (p.pyl_w_root / 2))
            return [(r, s * (w(r) - c), z) for s in (1, -1)] + [(r, s * w(r), z - c) for s in (1, -1)]
        return [(r, s * w(r), z) for s in (1, -1)]
    zl = -off
    a = M.hull_points(ring(r0, zl, 1) + ring(r1 + 0.5, zl, 1) + ring(r1 + 0.5, zr + off * 1.5 - 0.55, 0) + ring(r0, zr + off * 1.5, 0))
    b = M.hull_points(ring(r1, zl, 1) + ring(rt, zl, 1) + ring(rt, zte(rt), 0) + ring(r1, zte(r1), 0))
    return a + b


def nac_r(z):
    """nacelle radius: motor cowling at the top, short tail cone (like the reference)"""
    if z >= -7.0:
        return p.nac_r
    if z >= -20.0:
        return p.nac_r + (5.6 - p.nac_r) * (-7.0 - z) / 13.0
    return 5.6 + (0.8 - 5.6) * (-20.0 - z) / (-20.0 - p.nac_tip)


def nacelle(hollow=False):
    zs = [0.0, -7.0, -20.0, p.nac_tip]
    if not hollow:
        return revolve([(0, 0.0)] + [(nac_r(z), z) for z in zs] + [(0, p.nac_tip)])
    w = p.wall_thin
    ri = p.nac_r - w
    pts = [(0, -5.9), (p.nac_bore, -5.9), (ri, -5.9 - (ri - p.nac_bore))]
    for z in [-8.0, -20.0, p.nac_tip + 7.0]:
        pts.append((max(nac_r(z) - w, 0.3), z))
    pts.append((0, p.nac_tip + 7.0))
    return revolve(pts)


# ------------------------------------------------------------------ body
def funnel_z(r):
    """underside of the 45 deg funnel under the FC bay"""
    return p.z_fc_bay - (p.fc_bay_r - r) - 0.8 * math.sqrt(2)


def battery_ribs():
    """45 deg funnel under the FC bay (dock stops against it, wires pass
    through its 8 mm hole) and 4 fins that keep the dock and the two cells on
    the axis. Cells: 15.5 wide along x, stacked along y (2 x 6.7)."""
    zb, rf = p.z_fc_bay, p.fc_bay_r
    d = 0.8 * math.sqrt(2)
    r_hole = 8.0
    funnel = revolve([(r_hole, zb - (rf - r_hole)), (19.0, zb + (19 - rf)), (19.0, zb + (19 - rf) - d), (r_hole, zb - (rf - r_hole) - d)]).translate([0, 0, 0.12])
    c = p.cell
    gx, gy = c[1] / 2 + 0.3, c[2] + 0.3
    out = []
    for a, g in ((0, gx), (180, gx), (90, gy), (270, gy)):
        out.append(polar(box(g, 19.0, -0.4, 0.4, p.z_tail_joint + 1.5, zb), a))
    below = revolve([(0, -200), (60, -200), (60, funnel_z(60) + 0.3), (0, funnel_z(0) + 0.3)])
    fins = _u(out) ^ below
    # open the middle: fins only at the dock / cell tops and at the cell bottoms.
    # the lower window end slopes at 45 deg so the flipped print has no flat ceiling
    z_hi, z_lo, rw = p.z_rib_top - p.dock_h - 10.0, p.z_tail_joint + 26.0, 30.0
    win = revolve([(0, z_hi), (rw, z_hi), (rw, z_lo), (0, z_lo - rw)])
    funnel = funnel ^ box(-30, 30, -30, 30, -100, zb + 0.3)
    return ((fins - win) + funnel) ^ body_outer()


def body():
    b = body_outer()
    # spigot for the tail cap + bayonet lugs
    sp = cyl(p.bay_r + 1.0, p.z_tail_joint - 5, p.z_tail_joint + 0.01)
    lug_prof = [(p.bay_r + 0.9, -82.0), (p.bay_r + 1.9, -83.0), (p.bay_r + 1.9, -84.6), (p.bay_r + 0.9, -84.6)]
    lug = revolve(lug_prof, SEG, 20).rotate([0, 0, -10])
    sp = sp + lug + lug.rotate([0, 0, 180])
    b = b + sp
    for a in MOTOR_ANGLES:
        x, y = motor_xy(a)
        b = b + polar(pylon(), a) + nacelle().translate([x, y, 0])

    cut = []
    # FC bay, then a hollow shell (wall p.wall) down to the tail, then the spigot bore
    zb = p.z_fc_bay
    cut.append(cyl(p.fc_bay_r, zb - 0.1, 0.5))
    zA = p.z_tail_joint + 4.0
    zs = np.linspace(zb - 1.4, zA, 30)
    inner = [(0, zb - 0.05), (p.fc_bay_r - 0.05, zb - 0.05)] + [(min(body_r(z) - p.wall, p.fc_bay_r + (zb - z)), z) for z in zs] + [(0, zs[-1])]
    cut.append(revolve(inner))
    cut.append(cyl(p.bay_r, p.z_tail_joint - 5.5, p.z_tail_joint + 1.5))
    cut.append(revolve([(0, zA), (body_r(zA) - p.wall, zA),
                        (p.bay_r - 0.1, zA - (body_r(zA) - p.wall - p.bay_r + 0.1)), (0, zA - 12)]))
    # counterbore for the nose coupler ring
    cut.append(cyl(18.2, -2.5, 0.5))
    # FC pocket: whole board + 0.5, corners go into the pylon roots, open at the top
    hb = p.fc_board / 2 + 0.5
    cut.append(box(-hb, hb, -hb, hb, p.fc_floor, 0.5))
    for a in MOTOR_ANGLES:
        x, y = motor_xy(a)
        cut.append(polar(pylon(p.wall_thin, r_tip=p.arm - p.nac_r + p.wall_thin + 0.4), a))
        cut.append(nacelle(hollow=True).translate([x, y, 0]))
        # lead channel
        ch = box(15.0, p.arm, -p.chan_w / 2, p.chan_w / 2, p.chan_z[0], p.chan_z[1])
        cut.append(polar(ch, a))
        # nacelle bore for the motor cup + T slots
        cut.append(cyl(p.nac_bore, -6.0, 0.5).translate([x, y, 0]))
        slot = revolve([(p.nac_bore - 0.3, -5.2), (7.6, -5.2), (7.6, 0.5), (p.nac_bore - 0.3, 0.5)], SEG, 28).rotate([0, 0, -14])
        leg = revolve([(p.nac_bore - 0.3, -5.2), (7.6, -5.2), (7.6, -3.3), (p.nac_bore - 0.3, -3.3)], SEG, 84).rotate([0, 0, -42])
        for k in (0, 180):
            cut.append((slot + leg).rotate([0, 0, a + 90 + k]).translate([x, y, 0]))
        # FC screw pilot
        hx = p.fc_spacing / 2 * math.copysign(1, x)
        hy = p.fc_spacing / 2 * math.copysign(1, y)
        cut.append(cyl(p.fc_pilot_d / 2, p.fc_floor - 4.0, p.fc_floor + 0.1, seg=16).translate([hx, hy, 0]))
    # cooling vents under the FC, between the pylons (diamonds print without support)
    for a in (0, 90, 180, 270):
        v = M.hull_points([(10, 0, -4.6), (10, 0, -9.6), (10, -1.8, -7.1), (10, 1.8, -7.1),
                           (25, 0, -4.6), (25, 0, -9.6), (25, -1.8, -7.1), (25, 1.8, -7.1)])
        cut.append(polar(v, a))
    b = b - _u(cut)
    # FC seats: a 2.4 mm floor bridging the pylon root under each FC corner
    seats = []
    for a in MOTOR_ANGLES:
        x, y = motor_xy(a)
        sx, sy = math.copysign(1, x), math.copysign(1, y)
        seat = polar(box(15.2, 23.0, -6.5, 6.5, p.fc_floor - 2.4, p.fc_floor) ^ pylon(), a)
        seat = seat - cyl(p.fc_pilot_d / 2, p.fc_floor - 5, p.fc_floor + 1, seg=16).translate([13 * sx, 13 * sy, 0])
        seats.append(seat)
    b = b + _u(seats)
    return b + (battery_ribs() - cyl(p.bay_r, p.z_tail_joint - 6, p.z_tail_joint + 1.5))


# ------------------------------------------------------------------ nose
def cam_frame():
    t = math.radians(p.cam_tilt)
    d = np.array([math.sin(t), 0, math.cos(t)])
    e1 = np.array([math.cos(t), 0, -math.sin(t)])
    L = np.array([4.0 * math.sin(t) / math.sin(math.radians(25)) if p.cam_tilt else 0.0, 0, 37.0])
    return L, d, e1


def disc_pts(c, n, r, k=48):
    n = n / np.linalg.norm(n)
    a = np.cross(n, [0, 1, 0]) if abs(n[1]) < 0.9 else np.cross(n, [1, 0, 0])
    a /= np.linalg.norm(a)
    b = np.cross(n, a)
    th = np.linspace(0, 2 * math.pi, k, endpoint=False)
    return [tuple(c + r * (math.cos(u) * a + math.sin(u) * b)) for u in th]


def nose_hull(off, z_base=0.0, r_base=None):
    L, d, _ = cam_frame()
    pts = []
    rb = p.fus_r - off if r_base is None else r_base
    pts += disc_pts(np.array([0, 0, z_base]), np.array([0, 0, 1.0]), rb)
    prof = [(8, 19.4), (13, 19.1), (18, 18.3), (24, 16.4), (30, 13.6)]
    for z, r in prof:
        u = z / L[2]
        pts += disc_pts(np.array([L[0] * u * u, 0, z]), np.array([0, 0, 1.0]), r - off)
    front_r = 10.5
    pts += disc_pts(L - d * off, d, front_r - off * 0.6)
    return M.hull_points(pts)


def nose():
    L, d, e1 = cam_frame()
    outer = nose_hull(0)
    inner = nose_hull(0.8, z_base=-0.5, r_base=18.2)
    n = outer - inner
    # lobes that cover the FC corner slots and fair into the pylons
    for a in MOTOR_ANGLES:
        lob_pts = [(15, 6.0, 0), (24.8, 4.6, 0), (24.0, 4.4, 1.2), (15, 6.0, 1.2), (16, 4.0, 8.0), (18.6, 3.5, 7.0)]
        lob = M.hull_points([(r, s * w, z) for r, w, z in lob_pts for s in (1, -1)])
        # hollow shell, open at the bottom (it only has to cover the FC corner slot)
        lob_in = M.hull_points([(r - (0.8 if r > 20 else -2), s * (w - 0.8), z - 0.8) for r, w, z in lob_pts for s in (1, -1)])
        lob = lob - lob_in - inner
        n = n + polar(lob, a)
    # camera sleeve, cut at 45 deg so it prints from the inner wall
    w_out = p.cam_w + 0.3 + 2 * 0.8
    sleeve = M.cube([w_out, w_out, 40], center=True).translate([0, 0, -20])
    tilt = p.cam_tilt
    sleeve = sleeve.rotate([0, tilt, 0]).translate(list(L))
    half = M.cube([200, 200, 200]).translate([-100, -100, 0])
    # keep z - x >= c  (plane rising at 45 deg toward +x)
    c = _sleeve_cut_c(L, d, e1, w_out)
    plane = half.rotate([0, -45, 0]).translate([0, 0, c])
    sleeve = (sleeve ^ plane) ^ nose_hull(0.3)
    n = n + sleeve
    # camera pocket and lens hole
    pocket = M.cube([p.cam_w + 0.3, p.cam_w + 0.3, 60], center=True).translate([0, 0, -30 - 6.0])
    lens = M.cylinder(20, p.cam_lens_d / 2, p.cam_lens_d / 2, 48).translate([0, 0, -10])
    n = n - (pocket + lens).rotate([0, tilt, 0]).translate(list(L))
    # small intake holes
    for a in (0, 90, 180, 270):
        v = M.hull_points([(0, 0, 21), (0, 0, 25), (0, -1.5, 23), (0, 1.5, 23), (30, 0, 21), (30, 0, 25), (30, -1.5, 23), (30, 1.5, 23)])
        n = n - polar(v, a)
    return n


def _sleeve_cut_c(L, d, e1, w):
    # lowest z-x on the -x wall of the sleeve that is still inside the nose
    best = None
    inner = lambda z: np.interp(z, [0, 8, 13, 18, 24, 30, 37], [18.2, 18.4, 18.1, 17.3, 15.4, 12.6, 9.0])
    for s in np.linspace(0, 40, 400):
        q = L - d * s - e1 * (w / 2)
        if np.hypot(q[0], q[1]) >= inner(q[2]):
            best = q[2] - q[0]
            break
    return best if best is not None else 0.0


# ------------------------------------------------------------------ small parts
def ring():
    r_in, r_out = 17.0, 18.2 - p.fit
    rg = cyl(r_out, 0, 5.0) - cyl(r_in, -1, 6)
    # notches in the lower half clear the motor leads at the FC corners
    for a in MOTOR_ANGLES:
        rg = rg - polar(box(14, 22, -5.0, 5.0, -1, 2.5), a)
    return rg  # printed as is: notches up? -> flipped at export (full half on the bed)


def tail_cap():
    z0 = p.z_tail_joint
    prof = [(0, z0), (p.tail_r, z0), (p.tail_r - 0.1, -84.0), (1.6, p.z_tip), (0, p.z_tip)]
    c = revolve(prof)
    bore = cyl(p.bay_r + 1.0 + p.fit, z0 - 5.2, z0 + 0.1)
    cav = revolve([(0, -84.0), (p.bay_r + 1.0 + p.fit, -84.0), (p.bay_r, -85.5), (0, -85.5 - p.bay_r * 1.25)])
    c = c - bore - cav
    # 4 fins between the motors: landing legs + weathervane. Leading edge at
    # 45 deg so they print with the cap (bore down) without supports.
    t = 1.2
    prof = [(p.tail_r - 1.0, z0 - 1.0), (p.fin_r, z0 - 1.0 - (p.fin_r - p.tail_r + 1.0)), (p.fin_r, p.fin_z),
            (p.fin_r - 3.0, p.fin_z), (6.0, p.z_tip + 2.0), (p.tail_r - 1.0, -86.0)]
    fin = M.hull_points([(r, s * t / 2, z) for r, z in prof for s in (1, -1)])
    fin = fin - cyl(p.bay_r + 1.0 + p.fit, z0 - 5.2, z0 + 0.1) - cav
    for a in (0, 90, 180, 270):
        c = c + polar(fin, a)
    # T slots for the lugs (enter, turn either way 25 deg)
    rr = p.bay_r + 1.0 + p.fit - 0.2
    ro = p.bay_r + 2.15
    entry = revolve([(rr, -85.0), (ro, -85.0), (ro, z0 + 0.1), (rr, z0 + 0.1)], SEG, 24).rotate([0, 0, -12])
    leg = revolve([(rr, -84.9), (ro, -84.9), (ro, -82.0), (rr, -82.0)], SEG, 74).rotate([0, 0, -37])
    for k in (0, 180):
        c = c - (entry + leg).rotate([0, 0, k])
    return c


def motor_cup():
    """motor screws to this first, then it drops into the nacelle and twists"""
    pl = cyl(p.nac_r, 0, 2.0)
    plug = cyl(p.nac_bore - p.fit, -5.0, 0.01) - cyl(5.9, -6, 0.5)
    lug_prof = [(p.nac_bore - p.fit - 0.2, -3.6), (7.4, -3.6), (7.4, -4.4), (p.nac_bore - p.fit - 0.2, -5.0)]
    lug = revolve(lug_prof, SEG, 22).rotate([0, 0, -11])
    cup = pl + plug + lug.rotate([0, 0, 90]) + lug.rotate([0, 0, 270])
    for i in range(p.motor_holes):
        a = math.radians(45 + i * 360 / p.motor_holes)
        cup = cup - cyl(p.motor_hole_d / 2, -1, 3, seg=16).translate([p.motor_hole_c / 2 * math.cos(a), p.motor_hole_c / 2 * math.sin(a), 0])
    cup = cup - cyl(2.75, -1, 3)
    # lead notch on the inboard side (-x in cup coords = toward the fuselage)
    cup = cup - box(-9, -4.6, -2.2, 2.2, -1, 3)
    return cup


def dock():
    """holds the two female BT2.0 plugs; slides up between the fins from the tail"""
    c = p.cell
    d = box(-c[1] / 2 + p.fit, c[1] / 2 - p.fit, -c[2] + p.fit, c[2] - p.fit, 0, p.dock_h)
    w, h = p.bt_plug
    for s in (1, -1):
        d = d - box(-w / 2, w / 2, s * c[2] / 2 - h / 2, s * c[2] / 2 + h / 2, -1, p.dock_h + 1)
    return d


# ------------------------------------------------------------------ hardware stand-ins (for checks / renders)
def hw():
    out = {}
    hb = p.fc_board / 2
    out['fc'] = box(-hb, hb, -hb, hb, p.fc_floor, p.fc_floor + 1.6) + box(-11, 11, -11, 11, p.fc_floor + 1.6, p.fc_floor + 4.0)
    mot, props = [], []
    for a in MOTOR_ANGLES:
        x, y = motor_xy(a)
        mot.append(cyl(p.motor_d / 2, 2.0, 2.0 + p.motor_h).translate([x, y, 0]))
        props.append(cyl(p.prop_d / 2, 2.0 + p.prop_z0, 2.0 + p.prop_z1).translate([x, y, 0]))
    out['motors'] = _u(mot)
    out['props'] = props
    L, d, e1 = cam_frame()
    cam = M.cube([p.cam_w, p.cam_w, p.cam_depth], center=True).translate([0, 0, -6 - p.cam_depth / 2]) + \
        M.cylinder(6.0, 4.4, 4.4, 32).translate([0, 0, -6])
    out['camera'] = cam.rotate([0, p.cam_tilt, 0]).translate(list(L))
    lc, wc, tc = p.cell
    z_top = p.z_rib_top - p.dock_h - 0.5
    out['cells'] = box(-wc / 2, wc / 2, -tc, tc, z_top - lc, z_top)
    out['z_cells'] = (z_top - lc, z_top)
    return out


def parts():
    return {
        'body': body(),
        'nose': nose(),
        'tail_cap': tail_cap(),
        'ring': ring(),
        'motor_cup': motor_cup(),
        'dock': dock(),
    }
