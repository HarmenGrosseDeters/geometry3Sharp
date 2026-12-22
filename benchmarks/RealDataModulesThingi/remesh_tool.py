# MEASUREMENT BRANCH ONLY: runs an installed remesher (CGAL or MMG, Python packages, black boxes) on an OFF file: remesh_tool.py <tool> <in.off> <out.off> <edge length> <iterations>
# prints "ms <time of the remeshing call alone>"
import sys, time
import numpy as np

tool, src, dst, t, its = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4]), int(sys.argv[5])
L = open(src).read().split('\n')
nv, nf, _ = map(int, L[1].split())
V = np.array([list(map(float, x.split())) for x in L[2:2 + nv]])
F = np.array([list(map(int, x.split()))[1:] for x in L[2 + nv:2 + nv + nf]])


def features(deg):
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-300)[:, None]
    e = {}
    for k, (a, b, c) in enumerate(F.tolist()):
        for u, v in ((a, b), (b, c), (c, a)):
            e.setdefault((min(u, v), max(u, v)), []).append(k)
    return {q for q, s in e.items() if len(s) == 2 and n[s[0]] @ n[s[1]] < np.cos(np.radians(deg))}


if tool == 'cgal':
    from CGAL.CGAL_Polyhedron_3 import Polyhedron_3
    from CGAL import CGAL_Polygon_mesh_processing as P
    p = Polyhedron_3(src)
    sharp = features(30)
    for k, v in enumerate(p.vertices()):
        v.set_id(k)
    hs = []
    for h in p.halfedges():
        a, b = h.vertex().id(), h.opposite().vertex().id()
        if a < b and (a, b) in sharp:
            hs.append(h)
    fl = [f for f in p.facets()]
    s = time.perf_counter()
    P.isotropic_remeshing(fl, t, p, its, hs, False)
    d = time.perf_counter() - s
    p.write_to_file(dst + '.raw', 17)
    q = open(dst + '.raw').read().split()
    a, b = int(q[1]), int(q[2])
    z = q[4:]
    U = [z[3 * k:3 * k + 3] for k in range(a)]
    z = z[3 * a:]
    G = [z[4 * k + 1:4 * k + 4] for k in range(b)]
else:
    from mmgpy import MmgMeshS
    m = MmgMeshS(V, F.astype(np.int32))
    s = time.perf_counter()
    if tool == 'mmgf':
        m.remesh(hmax=1.2 * t, hmin=0.2 * t, hausd=0.05 * t, hgrad=1.3, ar=30.0, verbose=-1)
    else:
        m.remesh(hsiz=t, hausd=0.25 * t, ar=30.0, verbose=-1)
    d = time.perf_counter() - s
    U = [[repr(float(c)) for c in x] for x in m.get_vertices()]
    G = [[str(int(c)) for c in x] for x in m.get_triangles()]
with open(dst, 'w') as f:
    f.write(f'OFF\n{len(U)} {len(G)} 0\n' + ''.join(' '.join(x) + '\n' for x in U) + ''.join('3 ' + ' '.join(x) + '\n' for x in G))
print('ms', round(d * 1000))
