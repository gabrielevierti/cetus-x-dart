import math, time, numpy as np
from dart import *
t = time.time()
P_ = parts(); H = hw()
print('build %.1fs' % (time.time() - t))
for k, v in P_.items():
    bb = np.round(v.bounding_box(), 1)
    print(f'{k:10s} vol {v.volume()/1000:6.2f} cm3  genus {v.genus():3d}  z {bb[2]}..{bb[5]}  {v.status()}')
body, nose, tail = P_['body'], P_['nose'], P_['tail']
air = body + nose + tail + U([fin_in_place(a) for a in (0, 90, 180, 270)])
for i, pr in enumerate(H['props']):
    print('prop', i, 'gap airframe %.2f' % air.min_gap(pr, 10), ' next prop %.2f' % pr.min_gap(H['props'][(i + 1) % 4], 30))
for nm, hwm, prt in [('camera', H['camera'], nose), ('fc', H['fc'], air), ('cells', H['cells'], air)]:
    print(f'{nm} ∩ airframe {(hwm ^ prt).volume():.3f}')
print('motors ∩ air %.3f' % (U(H['motors']) ^ air).volume())
dk = P_['dock'].translate([0, 0, H['dock_z'] - 4.0])
print('dock ∩ air %.3f   dock +0.6 ∩ body (stop) %.2f' % ((dk ^ air).volume(), (dk.translate([0, 0, 0.6]) ^ body).volume()))
print('cells+dock: dock top %.1f, cells %s' % (H['dock_z'], hw_cells_z()))

def est_mass(m):
    V = m.volume(); A = m.surface_area(); sh = min(V, A * 0.8 / 2 * 2 / 2 + A * 0.4)
    return 1.24 * (sh + 0.15 * (V - sh)) / 1000
tot = 0
for k, v in P_.items():
    n = {'motor_cup': 4, 'fin': 4}.get(k, 1); g = est_mass(v) * n; tot += g
    print(f'  {k:10s} x{n}  ~{g:.1f} g')
print('printed total ~%.1f g  (stock frame+canopy 24.2 g)' % tot)
items = []
for k, v in P_.items():
    n = {'motor_cup': 4, 'fin': 4}.get(k, 1)
    zc = np.mean(np.asarray(v.to_mesh().vert_properties)[:, 2])
    items.append((est_mass(v) * n, zc if k not in ('motor_cup', 'dock', 'fin') else {'motor_cup': 0, 'dock': -10, 'fin': -75}[k]))
items += [(4 * 3.3, 7), (4 * 0.93, 15), (6.0, -4), (4.0, 22), (25.4, np.mean(hw_cells_z()))]
G = sum(g for g, _ in items); zc = sum(g * z for g, z in items) / G
print('AUW ~%.1f g   CG z = %.1f   (feet at %.0f)' % (G, zc, p.z_tip))
print('body∩nose %.3f  body∩tail %.3f  nose∩tail %.3f' % ((body ^ nose).volume(), (body ^ tail).volume(), (nose ^ tail).volume()))
for a in MOTOR_ANGLES:
    x, y = motor_xy(a)
    cup = P_['motor_cup'].rotate([0, 0, a]).translate([x, y, 0])
    print('cup %d ∩ body %.3f' % (a, (cup ^ body).volume()), end='; ')
print()
# lead path FC corner -> nacelle: a 6.0 x 3.6 bar must be free
for a in MOTOR_ANGLES:
    bar = polar(box(17.5, p.arm - 4, -3.0, 3.0, -5.4, -2.5), a)
    print('lead path %d blocked %.3f' % (a, (bar ^ body).volume()), end='; ')
print()
# snap engagement: nose pulled up 0.5 must collide (bead in groove)
print('nose snap holds: %.3f' % ((nose.translate([0, 0, 0.5]) ^ body).volume()))
print('tail bayonet: twist 14 ok %.3f, pull after twist blocked %.3f' % (
    (tail.rotate([0, 0, 14]) ^ body).volume(), (tail.rotate([0, 0, 14]).translate([0, 0, -1.0]) ^ body).volume()))
