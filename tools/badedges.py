import sys, trimesh, numpy as np
for f in sys.argv[1:]:
    m = trimesh.load(f, process=False, force="mesh"); m.merge_vertices(digits_vertex=5)
    eu, c = np.unique(m.edges_sorted, axis=0, return_counts=True)
    bad = eu[c != 2]
    pts = m.vertices[bad.ravel()]
    r = np.hypot(pts[:, 0], pts[:, 1])
    print(f.split('/')[-1], len(bad))
    for z in np.unique(np.round(pts[:, 2], 1))[:12]:
        sel = np.round(pts[:, 2], 1) == z
        print('   z=%.1f  r %.1f..%.1f  n=%d  e.g. %s' % (z, r[sel].min(), r[sel].max(), sel.sum(), np.round(pts[sel][0], 1)))
