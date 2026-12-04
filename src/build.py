"""write STL / 3MF ready for the P1P into ../print"""
import os, sys, numpy as np, trimesh
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools'))
from dart import *
from dart import _clean
from floating import check as floating

OUT = os.path.join(os.path.dirname(__file__), '..', 'print')
os.makedirs(os.path.join(OUT, 'stl'), exist_ok=True)
for f in os.listdir(os.path.join(OUT, 'stl')):
    os.remove(os.path.join(OUT, 'stl', f))
for f in os.listdir(OUT):
    if f.endswith('.3mf'):
        os.remove(os.path.join(OUT, f))


def tm(m):
    t = m.to_mesh()
    out = trimesh.Trimesh(np.asarray(t.vert_properties)[:, :3].astype(np.float64), np.asarray(t.tri_verts), process=False)
    out.merge_vertices(digits_vertex=3)
    out.update_faces(out.nondegenerate_faces()); out.update_faces(out.unique_faces()); out.remove_unreferenced_vertices()
    return out


P_ = parts()
po = print_orient(P_)
count = {'body': 1, 'nose': 1, 'tail': 1, 'fin': 4, 'motor_cup': 4, 'dock': 1}

# fit test pieces (in print orientation, bed at z = 0)
zb = p.z_bed
fit = {
    'fit_body_top': _clean((P_['body'] ^ box(-80, 80, -80, 80, -8.0, 5)).translate([0, 0, 8.0])),
    'fit_body_bottom': _clean((P_['body'] ^ box(-80, 80, -80, 80, zb - 1, zb + 5.0)).translate([0, 0, -zb])),
    'fit_tail_top': _clean((P_['tail'] ^ box(-80, 80, -80, 80, zb - 5.0, zb + 5)).translate([0, 0, -(zb - 5.0)])),
    'fit_nose_base': _clean(P_['nose'] ^ box(-80, 80, -80, 80, 0, 6.0)),
}
p.motor_holes = 3
cup3 = _clean(motor_cup())
p.motor_holes = 4

problems = 0
for k, m in list(po.items()) + list(fit.items()) + [('motor_cup_3hole', cup3)]:
    fl = floating(m)
    problems += len(fl)
    n = count.get(k, 4 if k == 'motor_cup_3hole' else 1)
    tm(m).export(os.path.join(OUT, 'stl', f'{k}_x{n}.stl'))
    print(f'{k:18s} floating islands: {len(fl)}')


def plate(items, name):
    sc = trimesh.Scene()
    for i, (m, x, y) in enumerate(items):
        bb = m.bounding_box()
        mm = m.translate([x - (bb[0] + bb[3]) / 2, y - (bb[1] + bb[4]) / 2, -bb[2]])
        sc.add_geometry(tm(mm), node_name=f'{name}_{i}')
    sc.export(os.path.join(OUT, name + '.3mf'))


c = po['motor_cup']
plate([(fit['fit_body_top'], 75, 75), (fit['fit_body_bottom'], 75, 185), (fit['fit_tail_top'], 190, 70), (fit['fit_nose_base'], 190, 150),
       (c, 180, 225), (po['dock'], 225, 225), (po['fin'], 140, 225)], 'plate0_fit_test')
plate([(po['body'], 110, 128), (c, 210, 40), (c, 230, 40), (c, 210, 60), (c, 230, 60), (po['dock'], 220, 200)], 'plate1_body_cups_dock')
f = po['fin']
plate([(po['nose'], 60, 70), (po['tail'], 60, 185), (f, 160, 40), (f, 160, 100), (f, 160, 160), (f, 160, 220)], 'plate2_nose_tail_fins')
print('problems:', problems)
print(sorted(os.listdir(OUT)))
