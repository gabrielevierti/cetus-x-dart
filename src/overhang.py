import sys, numpy as np
sys.path.insert(0, '../tools')
from dart import *
from floating import check as floating


def overhang(m, ang=50):
    t = m.to_mesh(); v = np.asarray(t.vert_properties)[:, :3]; f = np.asarray(t.tri_verts); tri = v[f]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); a = np.linalg.norm(n, axis=1) / 2; n /= (2 * a[:, None] + 1e-12)
    bad = (n[:, 2] < -np.cos(np.radians(90 - ang))) & (tri[:, :, 2].min(1) > 0.25)
    c = tri[bad].mean(1)
    import collections
    d = collections.defaultdict(float)
    for ci, ai in zip(c, a[bad]):
        d[(round(math.hypot(ci[0], ci[1]) / 3) * 3, round(ci[2], 0))] += ai
    return a[bad].sum(), sorted(d.items(), key=lambda x: -x[1])[:8]


if __name__ == '__main__':
    po = print_orient(parts())
    for k, m in po.items():
        bb = m.bounding_box()
        tot, top = overhang(m)
        fl = floating(m)
        print(f'{k:10s} {bb[3]-bb[0]:.0f}x{bb[4]-bb[1]:.0f}x{bb[5]:.0f} mm  overhang>50deg {tot:.0f} mm2  floating islands {len(fl)}')
        for (r, h), ar in top[:5]:
            if ar > 3: print(f'      r~{r} h={h}: {ar:.0f} mm2')
        for x in fl[:6]:
            print('      FLOAT h=%.2f at (%.1f, %.1f) %.2f mm2' % x)
