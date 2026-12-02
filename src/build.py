"""write STL / 3MF for printing into ../print"""
import os, numpy as np, trimesh
from dart import *
from overhang import print_orient

OUT = os.path.join(os.path.dirname(__file__), '..', 'print')
os.makedirs(os.path.join(OUT, 'stl'), exist_ok=True)

def tm(m):
    t = m.to_mesh()
    return trimesh.Trimesh(np.asarray(t.vert_properties)[:, :3], np.asarray(t.tri_verts), process=False)

def fit_test():
    b = body().rotate([180, 0, 0])
    bb = b.bounding_box()
    sl = b ^ box(-60, 60, -60, 60, 0, 8.0)      # first 8 mm: FC seats, lead channels, motor bayonets
    return sl

counts = {'body': 1, 'nose': 1, 'tail_cap': 1, 'ring': 1, 'motor_cup': 4, 'dock': 1}
po = print_orient()
for k, m in po.items():
    tm(m).export(os.path.join(OUT, 'stl', f'{k}_x{counts[k]}.stl'))
ft = fit_test(); tm(ft).export(os.path.join(OUT, 'stl', 'fit_test_body_top_x1.stl'))

def plate(items, name):
    sc = trimesh.Scene()
    for i, (m, x, y) in enumerate(items):
        bb = m.bounding_box()
        mm = m.translate([x - (bb[0] + bb[3]) / 2, y - (bb[1] + bb[4]) / 2, -bb[2]])
        sc.add_geometry(tm(mm), node_name=f'{name}_{i}')
    sc.export(os.path.join(OUT, name + '.3mf'))

c = po['motor_cup']
plate([(ft, 128, 128), (c, 128, 128), (po['dock'], 200, 60)], 'plate0_fit_test')
plate([(po['body'], 128, 128)], 'plate1_body')
plate([(po['nose'], 70, 70), (po['tail_cap'], 170, 170), (po['ring'], 70, 180), (po['dock'], 130, 70),
       (c, 200, 40), (c, 225, 40), (c, 200, 65), (c, 225, 65)], 'plate2_nose_tail_small_parts')
print(sorted(os.listdir(OUT)), sorted(os.listdir(os.path.join(OUT, 'stl'))))

# 3-hole motor variant (in case your 1103s have 3 holes - check with the fit test)
p.motor_holes = 3
tm(motor_cup().rotate([180, 0, 0])).export(os.path.join(OUT, 'stl', 'motor_cup_3hole_x4.stl'))
p.motor_holes = 4
