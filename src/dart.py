"""Cetus X DART v0.3 - slim 3D printed body for the BetaFPV Cetus X.

Units mm. z = thrust axis (props and camera at +z, tail at -z).
x = Betaflight front (between two motors, where the camera looks), y = left.

Same layout as the stock Cetus X: props on top, FC flat under them with its
corners toward the motors, 95 mm wheelbase. Betaflight needs no changes and
the 32 mm motor leads reach. The FC corners sit in pockets inside the pylon
roots; the nose has four smooth root fairings that close the pockets.

z = 0 is the body / nose joint and the top of the nacelles.

Parts and print orientation (no supports anywhere)
  body       upright, nacelle tips and the bottom ring on the bed (z = -24)
  nose       upright, base on the bed
  tail       upright, standing on its tip and the 4 fin feet (brim)
  motor_cup  motor face down (x4)
  dock       upside down
"""
from __future__ import annotations
import math
from dataclasses import dataclass
import numpy as np
from scipy.interpolate import PchipInterpolator
from manifold3d import Manifold as M, CrossSection as CS, Mesh

SEG = 192


@dataclass
class P:
    # stock Cetus X hardware
    wheelbase: float = 95.0
    prop_d: float = 50.3           # Gemfan 2020
    prop_z0: float = 10.5          # prop bottom above the motor base
    prop_z1: float = 15.0
    motor_d: float = 14.2          # 1103
    motor_h: float = 10.5
    motor_hole_c: float = 8.5      # M1.6 on 8.5
    motor_hole_d: float = 1.9
    motor_holes: int = 4
    fc_board: float = 32.0
    fc_spacing: float = 26.0
    fc_pilot_d: float = 1.2        # M1.4 self tapping (1.7 for M2)
    fc_z: float = -5.6             # underside of the FC board
    cam_w: float = 14.0            # C04 nano
    cam_depth: float = 12.0
    cam_lens_d: float = 9.4
    cam_tilt: float = 25.0
    cell: tuple = (62.0, 15.5, 6.7)  # BT2.0 450 mAh, two stacked
    bt_plug: tuple = (9.6, 5.6)
    # shape
    R_fus: float = 19.5            # fuselage radius at the FC
    nose_len: float = 40.0
    z_bed: float = -16.0           # bottom of the body = nacelle tips = tail joint
    z_tip: float = -88.0           # tail tip = fin feet
    bump: float = 4.6              # root fairing height (radial) at 45 deg
    wall: float = 0.8              # nose and tail skins (2 x 0.4)
    wall_body: float = 1.0         # head, pylons, nacelles (2 x 0.5): it takes the loads
    fin_t: float = 1.2             # flat printed fins
    nac_r: float = 8.5
    nac_bore: float = 6.65
    spigot: float = 3.0
    tail_sleeve: float = 2.5
    chan: tuple = (6.6, -2.3, -6.5)  # lead channel width, z top, z bottom
    fit: float = 0.15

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
    return M.revolve(CS([_ccw([(float(a), float(b)) for a, b in pts])]), seg, deg)


def polar(m, deg):
    return m.rotate([0, 0, deg])


def U(ms):
    out = ms[0]
    for m in ms[1:]:
        out = out + m
    return out


MOTOR_ANGLES = [45, 135, 225, 315]


def motor_xy(a):
    return p.arm * math.cos(math.radians(a)), p.arm * math.sin(math.radians(a))


def smooth(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * (3 - 2 * t)


def loft(sections):
    """watertight mesh through closed loops with the same point count"""
    import trimesh
    n = len(sections[0])
    V = np.array([pt for sec in sections for pt in sec], dtype=np.float64)
    F = []
    for i in range(len(sections) - 1):
        a0, b0 = i * n, (i + 1) * n
        for j in range(n):
            k = (j + 1) % n
            F.append((a0 + j, b0 + j, b0 + k)); F.append((a0 + j, b0 + k, a0 + k))
    for i in (0, len(sections) - 1):
        c = np.mean(V[i * n:(i + 1) * n], axis=0)
        ci = len(V)
        V = np.vstack([V, c[None]])
        for j in range(n):
            F.append((ci, i * n + j, i * n + (j + 1) % n))
    t = trimesh.Trimesh(V, np.array(F), process=False)
    t.merge_vertices()
    trimesh.repair.fix_winding(t)
    trimesh.repair.fix_normals(t)
    return M(Mesh(vert_properties=np.asarray(t.vertices, dtype=np.float32), tri_verts=np.asarray(t.faces, dtype=np.uint32)))


def shell_interior(rfun, z0, z1, w, clip=None, n=400):
    """true normal offset (by w) of the body of revolution r = rfun(z)"""
    from shapely.geometry import Polygon, box as sbox
    zs = np.linspace(z0, z1, n)
    right = [(rfun(z), z) for z in zs]
    sec = Polygon(right + [(-r, z) for r, z in right[::-1]]).buffer(-w, quad_segs=24)
    half = sec.intersection(sbox(0, -500, 500, 500))
    if clip:
        half = half.intersection(sbox(0, clip[0], 500, clip[1]))
    geoms = [half] if half.geom_type == 'Polygon' else list(half.geoms)
    out = [revolve([(max(x, 0.0), y) for x, y in list(g.exterior.coords)[:-1]]) for g in geoms if g.area > 1e-3]
    return U(out)


# ------------------------------------------------------------------ outer shape
_ZP = [-88, -86, -82, -78, -75, -66, -56, -45, -34, -24, -16, -8, 0]
_RP = [0.0, 2.0, 6.0, 9.8, 11.6, 12.0, 12.9, 14.6, 16.6, 18.3, 19.15, 19.5, 19.5]
_low = PchipInterpolator(_ZP, _RP)


def R(z):
    """axisymmetric part of the shape: nose ellipse + body + tail"""
    if z >= 0:
        s = min(z / p.nose_len, 1.0)
        return p.R_fus * math.sqrt(max(1 - s * s, 0.0))
    if z <= p.z_tip:
        return 0.0
    return float(_low(z))


def bump_h(z):
    """height of the 45 deg root fairings: they run down the pylon root and
    fade into the nose before the props"""
    if z >= 0:
        return p.bump * (1 - smooth(z / 10.0))
    return p.bump * smooth((z + 17.0) / 11.0)


def G(theta):
    g = 0.0
    for a in MOTOR_ANGLES:
        c = math.cos(theta - math.radians(a))
        if c > 0:
            g = max(g, c ** 28)
    return g


NTH = 256
_TH = np.linspace(0, 2 * math.pi, NTH, endpoint=False)
_G = np.array([G(t) for t in _TH])


def ring(z, off=0.0):
    rho = R(z) + bump_h(z) * _G - off
    rho = np.maximum(rho, 0.05)
    return [(r * math.cos(t), r * math.sin(t), z) for r, t in zip(rho, _TH)]


def outer_loft(z0, z1, n):
    zs = np.linspace(z0, z1, n)
    return loft([ring(z) for z in zs])


# ------------------------------------------------------------------ nacelle
def nac_r(z):
    """cowling around the motor cup, then a teardrop tail down to the bed"""
    zc = -6.5
    if z >= zc:
        return p.nac_r
    u = min((zc - z) / (zc - p.z_bed), 1.0)
    return p.nac_r * max(1 - u ** 1.5, 0.0) ** 0.95


def nacelle(hollow=False):
    zs = np.linspace(-6.5, p.z_bed, 70)
    if not hollow:
        return revolve([(0, 0), (p.nac_r, 0)] + [(nac_r(z), z) for z in zs[:-1]] + [(0.5, p.z_bed), (0, p.z_bed)])
    inner = shell_interior(lambda z: nac_r(z) if z <= 0 else p.nac_r, p.z_bed, 3, p.wall_body, clip=(p.z_bed + 4.0, -6.0))
    # bore for the cup, 45 deg into the hollow
    ri = p.nac_r - p.wall_body
    return inner + revolve([(0, -6.0 - (ri - p.nac_bore) - 0.2), (ri, -6.0 - (ri - p.nac_bore) - 0.2),
                            (ri, -6.0 - (ri - p.nac_bore)), (p.nac_bore, -6.0), (p.nac_bore, 0.5), (0, 0.5)])


# ------------------------------------------------------------------ pylon
# planform (r, leading edge z, trailing edge z, thickness). Leading edge on
# top, rounded. Trailing edge sweeps back toward the nacelle at 60 deg so the
# blunt base is either on the bed or steeper than 55 deg (upright print).
PYL = [(16.0, 0.0, -13.0, 11.5), (21.0, 0.0, -13.0, 11.5), (23.0, -0.15, -16.0, 11.3),
       (30.0, -0.8, -16.0, 11.0), (36.0, -1.3, -16.0, 10.8), (41.0, -1.7, -16.0, 10.8), (47.5, -2.0, -16.0, 10.8)]


def pylon_section(r, z_le, z_te, t, off, n=96):
    e = min(5.0, 0.5 * t)
    tb = 0.35 * t
    half = []
    for z in np.linspace(z_le, z_te, 200):
        if z >= z_le - e:
            h = (t / 2) * math.sqrt(max(1 - ((z - (z_le - e)) / e) ** 2, 0))
        else:
            h = tb / 2 + (t / 2 - tb / 2) * ((z - z_te) / (z_le - e - z_te))
        zz = z
        if off:
            h = h - off
            if h <= 0.0 or z > z_le - off:
                continue
            zz = max(z, z_te + off * 1.25)
        half.append((max(h, 0.0), zz))
    pts = np.array([(h, z) for h, z in half] + [(-h, z) for h, z in half[::-1]])
    keep = [0] + [i for i in range(1, len(pts)) if np.hypot(*(pts[i] - pts[i - 1])) > 1e-6]
    pts = pts[keep]
    closed = np.vstack([pts, pts[:1]])
    seg = np.r_[0, np.cumsum(np.hypot(*np.diff(closed, axis=0).T))]
    u = np.linspace(0, seg[-1], n, endpoint=False)
    y = np.interp(u, seg, closed[:, 0]); z = np.interp(u, seg, closed[:, 1])
    return [(r, yy, zz) for yy, zz in zip(y, z)]


def pylon(off=0.0):
    rr = np.linspace(PYL[0][0], PYL[-1][0] - (6.0 if off else 0.0), 36)
    cols = list(zip(*PYL))
    zl = np.interp(rr, cols[0], cols[1]); zt = np.interp(rr, cols[0], cols[2]); tt = np.interp(rr, cols[0], cols[3])
    return loft([pylon_section(r, a, b, t, off) for r, a, b, t in zip(rr, zl, zt, tt)])


# ------------------------------------------------------------------ body
def tail_sleeve_r():
    out = R(p.z_bed) - p.wall_body - 1.35
    return out - 1.0, out


def body():
    zb, w = p.z_bed, p.wall_body
    fc_r = 16.9                                   # FC bay (board edges at 16)
    sp_in, sp_out = 17.2, 18.0                    # nose spigot (in 4 arcs between the FC slots)
    s_in, s_out = tail_sleeve_r()
    ring_in = s_out + p.fit
    b = outer_loft(zb, 0.0, 90)
    # nose spigot + snap bead
    sp = revolve([(sp_in, -0.1), (sp_out, -0.1), (sp_out, p.spigot - 0.4), (sp_out - 0.4, p.spigot), (sp_in, p.spigot)])
    sp = sp + revolve([(sp_out - 0.1, 1.0), (sp_out + 0.25, 1.35), (sp_out + 0.25, 1.8), (sp_out - 0.1, 2.15)])
    b = b + sp
    for a in MOTOR_ANGLES:
        x, y = motor_xy(a)
        b = b + polar(pylon(), a) + nacelle().translate([x, y, 0])

    cut = []
    # interior: tail ring bore at the bottom, skin, 45 deg up into the FC bay
    zs = np.linspace(zb, 0.0, 120)
    inner = [(0, zb - 1), (ring_in, zb - 1), (ring_in, zb + p.tail_sleeve + 0.1)]
    for z in zs:
        if z > zb + p.tail_sleeve + 0.1:
            r = min(R(z) - w, ring_in + (z - zb - p.tail_sleeve - 0.1))   # 45 deg out of the tail ring
            r = min(r, sp_in + (0.0 - z))                                  # 45 deg into the nose spigot
            inner.append((r, z))
    inner += [(sp_in, 0.0), (sp_in, p.spigot + 1), (0, p.spigot + 1)]
    cut.append(revolve(inner))
    # hollow the root fairings (skin 0.8), flat 0.8 roof under the joint
    cut.append(loft([ring(z, off=w + 0.3) for z in np.linspace(-17.5, -0.8, 40)]) ^ cyl(40, -15.0, -0.8))
    # FC pocket: board + 0.5, corners into the pylon roots, open at the top
    hb = p.fc_board / 2 + 0.5
    cut.append(box(-hb, hb, -hb, hb, p.fc_z, p.spigot + 1))
    for a in MOTOR_ANGLES:
        x, y = motor_xy(a)
        cut.append(polar(pylon(off=w), a))
        cut.append(nacelle(hollow=True).translate([x, y, 0]))
        cw, c0, c1 = p.chan
        cut.append(polar(box(18.0, p.arm, -cw / 2, cw / 2, c1, c0), a))
        # T slots for the motor cup (enter from the top, turn either way)
        rr, ro = p.nac_bore - 0.3, 7.6
        entry = revolve([(rr, -5.2), (ro, -5.2), (ro, 0.5), (rr, 0.5)], SEG, 28).rotate([0, 0, -14])
        leg = revolve([(rr, -5.2), (ro, -5.2), (ro, -3.1), (rr, -3.1)], SEG, 84).rotate([0, 0, -42])
        for k in (0, 180):
            cut.append((entry + leg).rotate([0, 0, a + 90 + k]).translate([x, y, 0]))
    # T slots for the tail sleeve lugs at 0 / 180 deg
    rr, ro = ring_in - 0.2, ring_in + 1.05
    entry = revolve([(rr, zb - 1), (ro, zb - 1), (ro, zb + p.tail_sleeve + 0.25), (rr, zb + p.tail_sleeve + 0.25)], SEG, 20).rotate([0, 0, -10])
    leg = revolve([(rr, zb + 0.4), (ro, zb + 0.4), (ro, zb + p.tail_sleeve + 0.2), (rr, zb + p.tail_sleeve + 0.2)], SEG, 44).rotate([0, 0, -22])
    cut += [entry + leg, (entry + leg).rotate([0, 0, 180])]
    b = b - U(cut)

    # FC seats: a 2 mm floor across each pylon root under the board corner,
    # 45 deg underside toward the axis. Their inner ends also stop the dock.
    seats = []
    r0 = 14.8
    for a in MOTOR_ANGLES:
        x, y = motor_xy(a)
        sx, sy = math.copysign(1, x), math.copysign(1, y)
        web = M.hull_points([(r, s * 1.6, z) for s in (1, -1) for r, z in
                             ((r0, p.fc_z), (22.5, p.fc_z), (22.5, -12.5), (r0 + 4.9, -12.5), (r0, p.fc_z - 2.0))])
        pad = M.hull_points([(r, s * 2.6, z) for s in (1, -1) for r, z in
                             ((r0, p.fc_z), (22.5, p.fc_z), (22.5, p.fc_z - 1.0), (r0, p.fc_z - 1.0), (r0 + 1.0, p.fc_z - 2.0), (22.5, p.fc_z - 2.0))])
        seat = polar(web + pad, a) ^ (polar(pylon(), a) + outer_loft(p.z_bed, 0.0, 30))
        seat = seat - cyl(p.fc_pilot_d / 2, p.fc_z - 4, p.fc_z + 1, seg=24).translate([13 * sx, 13 * sy, 0])
        seats.append(seat)
    return b + U(seats)


# ------------------------------------------------------------------ nose
def cam_frame():
    t = math.radians(p.cam_tilt)
    d = np.array([math.sin(t), 0, math.cos(t)])
    e1 = np.array([math.cos(t), 0, -math.sin(t)])
    A = np.array([0.0, 0, 16.0])
    s = 0.0
    for s in np.linspace(0, 60, 12001):
        q = A + d * s
        if math.hypot(q[0], q[1]) >= R(q[2]) or q[2] >= p.nose_len:
            break
    return A + d * s, d, e1


def nose():
    w = p.wall
    zt = p.nose_len
    zs = list(np.linspace(0, 12, 40)) + list(np.linspace(12.3, zt - 0.05, 90))
    outer = loft([ring(z) for z in zs])
    bore = 18.0 + p.fit
    inner = shell_interior(lambda z: R(max(z, 0.0)), -6, zt, w, clip=(p.spigot + 0.1, zt))
    inner = inner + cyl(bore, -1, p.spigot + 0.11) + cyl(bore, p.spigot + 0.1, p.spigot + 0.5, bore - 0.4)
    n = outer - inner
    n = n - revolve([(bore - 0.1, 0.9), (bore + 0.3, 0.9), (bore + 0.3, 1.7), (bore - 0.1, 2.1)])   # snap groove
    # hollow the root fairings (keep a 0.8 skin)
    fair = loft([ring(z, off=w + 0.3) for z in np.linspace(-1, 9.5, 32)])
    n = n - ((fair ^ cyl(40, -1.0, 8.5)) - cyl(bore + 0.8, -2, 12))
    # camera sleeve, cut by a 45 deg plane that crosses the lowest wall inside the skin
    L, d, e1 = cam_frame()
    tilt = p.cam_tilt
    w_out = p.cam_w + 0.3 + 2 * w
    sleeve = M.cube([w_out, w_out, 22], center=True).translate([0, 0, -11 - 1.0]).rotate([0, tilt, 0]).translate(list(L))
    k, c = _sleeve_cut(L, d, e1, w_out)
    keep = M.cube([300, 300, 300]).translate([-150, -150, 0]).rotate([0, 45 * k, 0]).translate([0, 0, c])
    n = n + (sleeve ^ keep ^ outer)
    pocket = M.cube([p.cam_w + 0.3, p.cam_w + 0.3, 40], center=True).translate([0, 0, -20 - 6.0])
    lens = M.cylinder(30, p.cam_lens_d / 2, p.cam_lens_d / 2, 96).translate([0, 0, -15])
    return n - (pocket + lens).rotate([0, tilt, 0]).translate(list(L))


def _sleeve_cut(L, d, e1, w):
    """45 deg cut plane for the camera sleeve: the sleeve's lowest edge must
    sit inside the skin, so nothing starts in mid air. Returns (k, c) for the
    half-space z + k*x >= c."""
    for k, side in ((-1, -1), (1, 1)):
        prev_out = None
        for s in np.linspace(0, 30, 6001):
            q = L - d * s + side * e1 * (w / 2)
            inside = abs(q[0]) < R(q[2]) - p.wall + 0.45
            if side == -1 and not inside:
                return k, q[2] + k * q[0]
            if side == 1 and prev_out is True and inside:
                return k, q[2] + k * q[0]
            prev_out = not inside
    return -1, 0.0


# ------------------------------------------------------------------ tail
def hw_cells_z():
    top = p.fc_z - 2.4 - 4.0 - 0.4           # dock (4 mm) stops under the seat webs
    return top - p.cell[0], top


def tail():
    w, zt, zj = p.wall, p.z_tip, p.z_bed
    s_in, s_out = tail_sleeve_r()
    t = revolve([(0, zt)] + [(R(z), z) for z in np.linspace(zt, zj, 200)][1:] + [(0, zj)])
    t = t + revolve([(s_in - 0.3, zj - 2.0), (R(zj - 2.0) - w, zj - 2.0), (s_out, zj - 2.0 + (R(zj - 2.0) - w - s_out)),
                     (s_out, zj + p.tail_sleeve), (s_in - 0.3, zj + p.tail_sleeve)])
    lug = revolve([(s_out - 0.2, zj + 0.5), (s_out + 0.9, zj + 1.6), (s_out + 0.9, zj + p.tail_sleeve - 0.1),
                   (s_out - 0.2, zj + p.tail_sleeve - 0.1)], SEG, 16).rotate([0, 0, -8])
    t = t + lug + lug.rotate([0, 0, 180])
    c = p.cell
    z_floor = hw_cells_z()[0] - 0.4
    cav = shell_interior(R, zt, zj + 6, w, clip=(z_floor, zj - 1.9))
    cone = revolve([(0, zj - 1.9), (s_in + 0.1, zj - 1.9), (s_in + 0.1 + 80, zj - 1.9 - 80), (0, zj - 1.9 - 80)])
    cav = (cav ^ cone) + cyl(s_in, zj - 2.05, zj + p.tail_sleeve + 1)
    hx, hy = c[1] / 2 + 0.3, c[2] + 0.3
    pyr = M.hull_points([(sx * hx, sy * hy, z_floor + 0.01) for sx in (1, -1) for sy in (1, -1)] +
                        [(sx * 0.3, sy * 0.3, z_floor - max(hx, hy) + 0.3) for sx in (1, -1) for sy in (1, -1)])
    t = t - cav - pyr
    # flat tip pad (prints standing on it, and it is the landing point)
    t = t + cyl(4.0, zt, zt + 1.0, 2.6, seg=96)
    # slits for the 4 flat printed fins; their tabs also keep the cells square
    for a in (0, 90, 180, 270):
        t = t - polar(box(5.0, 30.0, -(p.fin_t + 0.25) / 2, (p.fin_t + 0.25) / 2, FIN_TAB[1] - 0.15, FIN_TAB[0] + 0.15), a)
    return t


FIN_TAB = (-59.5, -72.0)          # z range of the fin tab that goes through the skin


def fin():
    """one tail fin = landing leg, printed flat (layers in the fin plane, so
    it does not split along layer lines). Coordinates: x = radius, y = z of
    the drone, thickness along z. The tab goes through a slit in the tail skin
    and its inner edge guides the cells; a drop of CA glue holds it."""
    from shapely.geometry import Polygon
    zt = p.z_tip
    c = p.cell
    g = c[1] / 2 + 0.3                     # tab reaches the cells (worst case of the two widths)
    z_top, z_te = -58.0, -79.0
    root = [(R(z) + 0.1, z) for z in np.linspace(z_top, z_te, 40)]
    outline = root + [(R(z_te) + 2.0, z_te - 1.0), (24.0, zt), (26.8, zt), (28.2, zt + 1.6), (27.2, -80.0)]
    poly = Polygon(outline).buffer(0.6, quad_segs=8).buffer(-0.6, quad_segs=8)     # round the corners
    tab = Polygon([(R(z) + 0.5, z) for z in np.linspace(FIN_TAB[0], FIN_TAB[1], 20)] + [(g, FIN_TAB[1]), (g, FIN_TAB[0])])
    shape = poly.union(tab).buffer(0)
    pts = list(shape.exterior.coords)[:-1]
    return M.extrude(CS([_ccw([(float(x), float(y)) for x, y in pts])]), p.fin_t).translate([0, 0, -p.fin_t / 2])


def fin_in_place(a):
    """fin placed on the drone at angle a"""
    return fin().rotate([90, 0, 0]).rotate([0, 0, a])


# ------------------------------------------------------------------ small parts
def motor_cup():
    """the motor screws to the plate; the plug drops into the nacelle and
    twists a quarter turn (T slots, lock either way)"""
    pl = revolve([(0, 0), (p.nac_r, 0), (p.nac_r, 1.3), (p.nac_r - 0.7, 2.0), (0, 2.0)])
    plug = cyl(p.nac_bore - p.fit, -5.0, 0.01) - cyl(5.9, -6, 0.5)
    lug = revolve([(p.nac_bore - p.fit - 0.2, -3.4), (7.4, -3.4), (7.4, -4.3), (p.nac_bore - p.fit - 0.2, -5.0)], SEG, 22).rotate([0, 0, -11])
    cup = pl + plug + lug.rotate([0, 0, 90]) + lug.rotate([0, 0, 270])
    for i in range(p.motor_holes):
        a = math.radians(45 + i * 360 / p.motor_holes)
        cup = cup - cyl(p.motor_hole_d / 2, -1, 3, seg=24).translate([p.motor_hole_c / 2 * math.cos(a), p.motor_hole_c / 2 * math.sin(a), 0])
    cup = cup - cyl(2.75, -1, 3)
    cup = cup - box(-9, -4.6, -2.2, 2.2, -1, 3)          # lead notch, inboard (-x)
    return cup


def dock():
    """holds the two female BT2.0 plugs on top of the cells; its arms stop
    against the FC seats"""
    c = p.cell
    d = box(-c[1] / 2 + p.fit, c[1] / 2 - p.fit, -c[2] + p.fit, c[2] - p.fit, 0, 4.0)
    for a in MOTOR_ANGLES:
        d = d + polar(box(0, 14.9, -1.3, 1.3, 2.4, 4.0), a)
    w, h = p.bt_plug
    for s in (1, -1):
        y0 = s * c[2] / 2
        d = d - box(-w / 2, w / 2, y0 - h / 2, y0 + h / 2, -1, 3.2)
        d = d - box(-w / 2 + 1.2, w / 2 - 1.2, y0 - h / 2 + 0.9, y0 + h / 2 - 0.9, 3.0, 5)
    return d


# ------------------------------------------------------------------ stand-ins
def hw():
    out = {}
    hb = p.fc_board / 2
    out['fc'] = box(-hb, hb, -hb, hb, p.fc_z, p.fc_z + 1.6) + box(-11, 11, -11, 11, p.fc_z + 1.6, p.fc_z + 4.0) + \
        box(-10, 10, -10, 10, p.fc_z - 1.2, p.fc_z)
    zm = 2.0
    out['motors'] = [cyl(p.motor_d / 2, zm, zm + p.motor_h).translate([*motor_xy(a), 0]) for a in MOTOR_ANGLES]
    out['props'] = [cyl(p.prop_d / 2, zm + p.prop_z0, zm + p.prop_z1).translate([*motor_xy(a), 0]) for a in MOTOR_ANGLES]
    L, d, e1 = cam_frame()
    cam = M.cube([p.cam_w, p.cam_w, p.cam_depth], center=True).translate([0, 0, -6 - p.cam_depth / 2]) + \
        M.cylinder(6.0, 4.4, 4.4, 48).translate([0, 0, -6])
    out['camera'] = cam.rotate([0, p.cam_tilt, 0]).translate(list(L))
    c = p.cell
    z0, z1 = hw_cells_z()
    out['cells'] = box(-c[1] / 2, c[1] / 2, -c[2], c[2], z0, z1)
    out['dock_z'] = z1 + 0.4 + 4.0
    return out


def _clean(m):
    """drop zero-volume slivers and collapse sub-micron edges left by booleans"""
    comps = [c for c in m.decompose() if c.volume() > 1.0]
    m = U(comps) if comps else m
    return m.simplify(0.002)


def parts():
    return {k: _clean(f()) for k, f in (('body', body), ('nose', nose), ('tail', tail), ('fin', fin), ('motor_cup', motor_cup), ('dock', dock))}


FLIP = {'dock': True, 'motor_cup': True}


def print_orient(parts_):
    out = {}
    for k, m in parts_.items():
        if FLIP.get(k):
            m = m.rotate([180, 0, 0])
        bb = m.bounding_box()
        out[k] = m.translate([-(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2, -bb[2]])
    return out
