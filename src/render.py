"""Renders for the docs: a small z-buffer rasterizer (numba) with smooth
normals, a shadow map and a ground plane. Writes ../docs/img/*.png"""
import os, math, sys
import numpy as np
from numba import njit
from PIL import Image
from dart import *

IMG = os.path.join(os.path.dirname(__file__), '..', 'docs', 'img')
os.makedirs(IMG, exist_ok=True)

PLA = (0.30, 0.31, 0.33)       # graphite PLA
ACC = (0.85, 0.45, 0.12)
MOTOR = (0.62, 0.46, 0.26)
PROP = (0.80, 0.82, 0.85)


def mesh(m):
    k = m.num_prop()
    m = m.calculate_normals(k, 35)
    t = m.to_mesh()
    vp = np.asarray(t.vert_properties, dtype=np.float64)
    return vp[:, :3].copy(), vp[:, k:k + 3].copy(), np.asarray(t.tri_verts, dtype=np.int64)


def look_at(eye, target, up=(0, 0, 1)):
    f = np.array(target, float) - eye; f /= np.linalg.norm(f)
    r = np.cross(f, up); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return np.stack([r, u, -f])


@njit(cache=True)
def raster(V, N, C, F, W, H, zbuf, nbuf, cbuf, pbuf, persp, focal, cx, cy):
    """V: camera-space verts (x right, y up, z toward viewer), project, z-test"""
    for t in range(F.shape[0]):
        i0, i1, i2 = F[t, 0], F[t, 1], F[t, 2]
        p = np.empty((3, 3))
        ok = True
        for k, i in enumerate((i0, i1, i2)):
            x, y, z = V[i, 0], V[i, 1], V[i, 2]
            if persp:
                if z > -1.0:
                    ok = False
                    break
                sx = cx + focal * x / (-z)
                sy = cy - focal * y / (-z)
            else:
                sx = cx + focal * x
                sy = cy - focal * y
            p[k, 0] = sx; p[k, 1] = sy; p[k, 2] = z
        if not ok:
            continue
        xmin = max(int(math.floor(min(p[0, 0], p[1, 0], p[2, 0]))), 0)
        xmax = min(int(math.ceil(max(p[0, 0], p[1, 0], p[2, 0]))), W - 1)
        ymin = max(int(math.floor(min(p[0, 1], p[1, 1], p[2, 1]))), 0)
        ymax = min(int(math.ceil(max(p[0, 1], p[1, 1], p[2, 1]))), H - 1)
        if xmin > xmax or ymin > ymax:
            continue
        den = (p[1, 1] - p[2, 1]) * (p[0, 0] - p[2, 0]) + (p[2, 0] - p[1, 0]) * (p[0, 1] - p[2, 1])
        if abs(den) < 1e-12:
            continue
        for yy in range(ymin, ymax + 1):
            for xx in range(xmin, xmax + 1):
                px, py = xx + 0.5, yy + 0.5
                a = ((p[1, 1] - p[2, 1]) * (px - p[2, 0]) + (p[2, 0] - p[1, 0]) * (py - p[2, 1])) / den
                b = ((p[2, 1] - p[0, 1]) * (px - p[2, 0]) + (p[0, 0] - p[2, 0]) * (py - p[2, 1])) / den
                c = 1 - a - b
                if a < -1e-6 or b < -1e-6 or c < -1e-6:
                    continue
                if persp:
                    iz = a / p[0, 2] + b / p[1, 2] + c / p[2, 2]
                    z = 1.0 / iz
                    wa, wb, wc = a / p[0, 2] * z, b / p[1, 2] * z, c / p[2, 2] * z
                else:
                    z = a * p[0, 2] + b * p[1, 2] + c * p[2, 2]
                    wa, wb, wc = a, b, c
                if z > zbuf[yy, xx]:
                    zbuf[yy, xx] = z
                    for k in range(3):
                        nbuf[yy, xx, k] = wa * N[i0, k] + wb * N[i1, k] + wc * N[i2, k]
                        cbuf[yy, xx, k] = C[t, k]
                        pbuf[yy, xx, k] = wa * V[i0, k] + wb * V[i1, k] + wc * V[i2, k]


def render(items, eye, target, fname, W=1500, H=1500, ss=2, fov=26.0, ground=None, light=(0.45, -0.35, 0.82), bg=(0.965, 0.965, 0.97)):
    W2, H2 = W * ss, H * ss
    Rm = look_at(np.array(eye, float), target)
    Vs, Ns, Cs, Fs = [], [], [], []
    off = 0
    for m, col in items:
        v, n, f = mesh(m)
        Vs.append(v); Ns.append(n); Fs.append(f + off); Cs.append(np.tile(np.array(col, float), (len(f), 1)))
        off += len(v)
    V = np.concatenate(Vs); N = np.concatenate(Ns); F = np.concatenate(Fs); C = np.concatenate(Cs)
    if ground is not None:
        g = 400.0
        gv = np.array([[-g, -g, ground], [g, -g, ground], [g, g, ground], [-g, g, ground]], float)
        V = np.concatenate([V, gv]); N = np.concatenate([N, np.tile([0, 0, 1.0], (4, 1))])
        F = np.concatenate([F, np.array([[off, off + 1, off + 2], [off, off + 2, off + 3]])])
        C = np.concatenate([C, np.array([[-1, -1, -1], [-1, -1, -1]], float)])
    # camera pass
    Vc = (V - np.array(eye, float)) @ Rm.T
    Nc = N @ Rm.T
    focal = (H2 / 2) / math.tan(math.radians(fov / 2))
    zb = np.full((H2, W2), -1e9); nb = np.zeros((H2, W2, 3)); cb = np.zeros((H2, W2, 3)); pb = np.zeros((H2, W2, 3))
    raster(Vc, Nc, C, F, W2, H2, zb, nb, cb, pb, True, focal, W2 / 2, H2 / 2)
    # shadow map (orthographic from the key light)
    L = np.array(light, float); L /= np.linalg.norm(L)
    Rl = look_at(L * 500, (0, 0, 0))
    Vl = V @ Rl.T
    SM = 3000
    ext = 160.0
    sfocal = SM / (2 * ext)
    zs = np.full((SM, SM), -1e9); dn = np.zeros((SM, SM, 3))
    Fs_ = F[(C[:, 0] >= 0)] if ground is not None else F
    raster(Vl, N, C, Fs_, SM, SM, zs, dn, dn.copy(), dn.copy(), False, sfocal, SM / 2, SM / 2)
    # shade
    mask = zb > -1e8
    P = pb[mask] @ Rm + np.array(eye, float)          # world positions
    Nw = nb[mask] @ Rm
    Nw /= np.linalg.norm(Nw, axis=1)[:, None] + 1e-12
    col = cb[mask]
    isg = col[:, 0] < 0
    view = np.array(eye, float) - P; view /= np.linalg.norm(view, axis=1)[:, None]
    Nw = np.where((np.sum(Nw * view, 1) < 0)[:, None] & ~isg[:, None], -Nw, Nw)
    pl = P @ Rl.T
    sx = (SM / 2 + sfocal * pl[:, 0]); sy = (SM / 2 - sfocal * pl[:, 1])
    lit = np.ones(len(P))
    acc = np.zeros(len(P)); cnt = 0
    for dx in (-1.5, 0, 1.5):
        for dy in (-1.5, 0, 1.5):
            ix = np.clip((sx + dx).astype(int), 0, SM - 1); iy = np.clip((sy + dy).astype(int), 0, SM - 1)
            acc += (zs[iy, ix] > pl[:, 2] + 0.35).astype(float); cnt += 1
    lit = 1 - acc / cnt
    ndl = np.clip(Nw @ L, 0, 1)
    fill = np.clip(Nw @ np.array([-0.5, 0.6, 0.3]) / np.linalg.norm([-0.5, 0.6, 0.3]), 0, 1)
    sky = 0.5 + 0.5 * Nw[:, 2]
    h = (L[None, :] + view); h /= np.linalg.norm(h, axis=1)[:, None]
    spec = np.clip(np.sum(Nw * h, 1), 0, 1) ** 40
    rim = (1 - np.clip(np.sum(Nw * view, 1), 0, 1)) ** 3
    base = np.where(isg[:, None], np.array([[0.93, 0.93, 0.935]]), col)
    shade = base * (0.22 + 0.18 * sky[:, None] + 0.62 * (ndl * lit)[:, None] + 0.14 * fill[:, None]) + \
        (0.35 * spec * lit)[:, None] * (~isg)[:, None] + (0.10 * rim)[:, None] * (~isg)[:, None]
    gshade = np.array(bg)[None, :] * (0.72 + 0.28 * lit)[:, None]
    shade = np.where(isg[:, None], gshade, shade)
    img = np.ones((H2, W2, 3)) * np.array(bg)
    img[mask] = np.clip(shade, 0, 1)
    im = Image.fromarray((img * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
    # crop to content
    a = np.asarray(im).astype(int)
    diff = np.abs(a - (np.array(bg) * 255).astype(int)).sum(2) > 6
    ys, xs = np.where(diff)
    if len(xs):
        pad = 40
        im = im.crop((max(xs.min() - pad, 0), max(ys.min() - pad, 0), min(xs.max() + pad, W), min(ys.max() + pad, H)))
    im.save(os.path.join(IMG, fname))
    return im


def prop_at(a, z):
    x, y = motor_xy(a)
    pr = cyl(2.3, z - 2.0, z + 2.0, seg=48)
    for k in range(4):
        bl = M.hull_points([(r, s * w, z + dz) for r, w in ((2.0, 1.4), (12, 3.6), (22, 3.2), (25.0, 1.6)) for s in (1, -1) for dz in (-0.45, 0.45)])
        pr = pr + bl.rotate([0, 0, 0]).rotate([0, 0, k * 90 + 20])
    return pr.translate([x, y, 0])


def scene(ex=0.0, props=True, section=False, printed=PLA):
    P_ = parts(); H = hw(); it = []
    cutter = box(-200, 200, 0, 200, -300, 300) if section else None

    def add(m, c):
        if section:
            m = m - cutter
        it.append((m, c))
    add(P_['body'], printed)
    add(P_['nose'].translate([0, 0, 1.2 * ex]), printed)
    add(P_['tail'].translate([0, 0, -1.0 * ex]), printed)
    for a in (0, 90, 180, 270):
        add(fin_in_place(a).translate([0, 0, -1.0 * ex]).translate([*(np.array([math.cos(math.radians(a)), math.sin(math.radians(a)), 0]) * 0.5 * ex)]), printed)
    add(P_['dock'].translate([0, 0, H['dock_z'] - 4.0 - 0.3 * ex]), ACC)
    add(H['cells'].translate([0, 0, -0.75 * ex]), (0.20, 0.42, 0.72))
    add(H['fc'].translate([0, 0, 0.4 * ex]), (0.16, 0.45, 0.26))
    add(H['camera'].translate([0, 0, 1.2 * ex]), (0.75, 0.18, 0.16))
    for a in MOTOR_ANGLES:
        x, y = motor_xy(a)
        add(P_['motor_cup'].rotate([0, 0, a]).translate([x, y, 0.6 * ex]), ACC)
        add(cyl(p.motor_d / 2, 2.0, 2.0 + p.motor_h, seg=64).translate([x, y, 0.6 * ex]), MOTOR)
        if props:
            add(prop_at(a, 2.0 + 12.8 + 0.6 * ex), PROP)
    return it


if __name__ == '__main__':
    which = sys.argv[1:] or ['hero', 'side', 'top', 'exploded', 'section', 'print']
    zc = -20
    if 'hero' in which:
        render(scene(), (200, -250, 110), (0, 0, -22), 'hero.png', ground=p.z_tip, fov=30)
    if 'side' in which:
        render(scene(), (0, -400, -24), (0, 0, -24), 'side.png', ground=None, fov=22, light=(0.3, -0.6, 0.75))
    if 'top' in which:
        render(scene(), (0.01, -0.01, 420), (0, 0, 0), 'front.png', ground=None, fov=18, light=(0.35, -0.45, 0.82))
    if 'exploded' in which:
        render(scene(ex=26, props=False), (230, -300, 60), (0, 0, -20), 'exploded.png', ground=p.z_tip - 26, fov=32)
    if 'section' in which:
        render(scene(props=False, section=True), (60, 380, -10), (0, 0, -18), 'section.png', ground=None, fov=26,
               light=(0.3, 0.7, 0.6), printed=(0.55, 0.56, 0.58)) if False else \
            render(scene(props=False, section=True, printed=(0.58, 0.59, 0.61)), (60, 380, -10), (0, 0, -18), 'section.png', ground=None, fov=26, light=(0.3, 0.7, 0.6))
    if 'print' in which:
        po = print_orient(parts())
        items, x = [], -110
        lay = [('body', 0, 0), ('nose', 95, 0), ('tail', -95, 0), ('dock', 95, -70)]
        for k, dx, dy in lay:
            items.append((po[k].translate([dx, dy, 0]), (0.75, 0.76, 0.78)))
        for i in range(4):
            items.append((po['motor_cup'].translate([-30 + 20 * i, -75, 0]), (0.75, 0.76, 0.78)))
        render(items, (60, -330, 260), (0, 0, 15), 'print_layout.png', ground=0.0, fov=34)
    print('ok')
