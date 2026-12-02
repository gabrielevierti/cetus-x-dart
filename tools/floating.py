"""Layer-island check, like the slicer's "floating regions" warning.
Works on a manifold3d Manifold already in print orientation (bed at z=0):
slices every `lh` mm and reports islands that touch nothing in the layer below."""
import numpy as np
from manifold3d import Manifold, Mesh, CrossSection


def check(m, lh=0.2, tol=0.05):
    bb = m.bounding_box()
    z0, z1 = bb[2], bb[5]
    prev = None
    found = []
    z = z0 + lh / 2
    while z < z1:
        cur = m.slice(z)
        if prev is not None:
            grown = prev.offset(0.15, join_type=__import__('manifold3d').JoinType.Round) if prev.area() > 0 else prev
            for isl in cur.decompose():
                a = isl.area()
                if a < 1e-3:
                    continue
                if (isl ^ grown).area() < tol * min(1.0, a):
                    b = isl.bounds()
                    found.append((round(z - z0, 2), round((b[0] + b[2]) / 2, 1), round((b[1] + b[3]) / 2, 1), round(a, 2)))
        prev = cur
        z += lh
    return found


def from_stl(path):
    import trimesh
    t = trimesh.load(path, process=False)
    t.merge_vertices()
    return Manifold(Mesh(vert_properties=np.asarray(t.vertices, dtype=np.float32), tri_verts=np.asarray(t.faces, dtype=np.uint32)))


if __name__ == '__main__':
    import sys
    for f in sys.argv[1:]:
        fl = check(from_stl(f))
        print(f.split('/')[-1], 'floating islands:', len(fl))
        for x in fl[:12]:
            print('   h=%.2f at (%.1f, %.1f) area %.2f mm2' % x)
