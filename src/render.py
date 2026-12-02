"""renders to ../docs/img"""
import os, sys, math, numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from dart import *

IMG = os.path.join(os.path.dirname(__file__), '..', 'docs', 'img'); os.makedirs(IMG, exist_ok=True)
FRAME = '#5d636b'; DARK = '#2f3338'

def mesh(m):
    t = m.to_mesh(); return np.asarray(t.vert_properties)[:, :3], np.asarray(t.tri_verts)

def draw(ax, items, elev, azim, lim=(60, 60, (-110, 45))):
    L = np.array([0.35, -0.55, 0.75]); L /= np.linalg.norm(L)
    tris, cols = [], []
    for m, col in items:
        v, f = mesh(m); tri = v[f]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
        sh = 0.30 + 0.70 * np.clip(n @ L, 0, 1) + 0.12 * np.clip(n[:, 2], 0, 1)
        c = np.array(matplotlib.colors.to_rgb(col))
        tris.append(tri); cols.append(np.clip(c[None] * sh[:, None], 0, 1))
    pc = Poly3DCollection(np.concatenate(tris), facecolors=np.concatenate(cols), edgecolors='none', linewidths=0)
    ax.add_collection3d(pc)
    ax.set_xlim(-lim[0], lim[0]); ax.set_ylim(-lim[1], lim[1]); ax.set_zlim(*lim[2])
    ax.set_box_aspect((2 * lim[0], 2 * lim[1], lim[2][1] - lim[2][0])); ax.view_init(elev, azim); ax.axis('off')

def prop_at(a, dz=0):
    x, y = motor_xy(a)
    pr = cyl(2.25, 12.5, 17)
    for k in range(4):
        bl = M.hull_points([(2, -1.2, 14.8), (2, 1.2, 14.8), (24.5, -3.2, 14.2), (24.5, 3.2, 14.2), (2, -1.2, 13.8), (2, 1.2, 13.8), (24.5, -3.2, 13.6), (24.5, 3.2, 13.6)])
        pr = pr + bl.rotate([0, 0, k * 90 + 20])
    return pr.translate([x, y, dz])

def scene(ex=0.0, props=True, section=False):
    P_ = parts(); H = hw(); it = []
    cutter = box(-200, 200, 0, 200, -200, 200) if section else None
    def add(m, c):
        if section: m = m - cutter
        it.append((m, c))
    add(P_['body'], FRAME)
    add(P_['nose'].translate([0, 0, 1.3 * ex]), FRAME)
    add(P_['ring'].translate([0, 0, -2.5 + 0.65 * ex]), '#d88a2c')
    add(P_['tail_cap'].translate([0, 0, -0.9 * ex]), FRAME)
    add(P_['dock'].translate([0, 0, p.z_rib_top - p.dock_h - 0.6 * ex]), '#d88a2c')
    add(H['cells'].translate([0, 0, -0.6 * ex]), '#2f6fb3')
    add(H['fc'].translate([0, 0, 0.3 * ex]), '#2d7d46')
    add(H['camera'].translate([0, 0, 1.3 * ex]), '#b8312f')
    for a in MOTOR_ANGLES:
        x, y = motor_xy(a)
        add(P_['motor_cup'].rotate([0, 0, a]).translate([x, y, 0.5 * ex]), '#d88a2c')
        add(cyl(p.motor_d / 2, 2, 2 + p.motor_h).translate([x, y, 0.5 * ex]), '#a87a3c')
        if props: add(prop_at(a, 0.5 * ex), '#c9ccd0')
    return it

def save(fig, name):
    fig.savefig(os.path.join(IMG, name), facecolor='white', bbox_inches='tight', pad_inches=0.05); plt.close(fig)

if __name__ == '__main__':
    fig = plt.figure(figsize=(9, 10), dpi=110); ax = fig.add_subplot(projection='3d')
    draw(ax, scene(), 12, -58); save(fig, 'hero.png')
    fig = plt.figure(figsize=(16, 7), dpi=100)
    for i, (e, a, t) in enumerate([(0, -90, 'fianco'), (90, -90, 'dall\'alto (vista camera)'), (-35, -45, 'da sotto')]):
        ax = fig.add_subplot(1, 3, i + 1, projection='3d'); draw(ax, scene(), e, a); ax.set_title(t, y=0.93)
    save(fig, 'views.png')
    fig = plt.figure(figsize=(9, 12), dpi=100); ax = fig.add_subplot(projection='3d')
    draw(ax, scene(ex=22, props=False), 10, -50, lim=(60, 60, (-135, 75))); save(fig, 'exploded.png')
    fig = plt.figure(figsize=(9, 11), dpi=100); ax = fig.add_subplot(projection='3d')
    draw(ax, scene(props=False, section=True), 4, 90); save(fig, 'section.png')
    print('ok')
