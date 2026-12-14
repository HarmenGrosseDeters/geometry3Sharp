#!/usr/bin/env python3
"""Writes an ASCII STL of a procedural shape with a known answer: make_shapes.py <wedge|tetra|lprism|sliver> <out.stl>
wedge: prism with a 3 degree apex (min dihedral 3, convex only); tetra: regular tetrahedron (min dihedral acos(1/3) = 70.5288);
lprism: L-shaped prism (min dihedral 90, max dihedral 270: the reflex branch); sliver: a flat tetrahedron (apex 1e-3 above the base: dihedrals near 0 and near 180, min about 0.19)."""
import sys, math

def prism(c):
    n = len(c)
    lo = [(x, y, 0.0) for x, y in c]; hi = [(x, y, 1.0) for x, y in c]
    tris = []
    # fan triangulation of the (star-shaped from vertex 0) cross-section, counter-clockwise
    for i in range(1, n - 1):
        tris.append((lo[0], lo[i + 1], lo[i]))
        tris.append((hi[0], hi[i], hi[i + 1]))
    for i in range(n):
        j = (i + 1) % n
        tris += [(lo[i], lo[j], hi[j]), (lo[i], hi[j], hi[i])]
    return tris

def tet(p):
    a, b, c, d = p   # a, b, c counter-clockwise seen from d (d above): outward faces
    return [(a, c, b), (a, b, d), (b, c, d), (c, a, d)]

kind, out = sys.argv[1], sys.argv[2]
if kind == "wedge":
    a = math.radians(3.0)
    tris = prism([(0.0, 0.0), (1.0, 0.0), (math.cos(a), math.sin(a))])
elif kind == "lprism":
    tris = prism([(0.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0), (1.0, 2.0), (0.0, 2.0)])
elif kind == "tetra":
    tris = tet([(1.0, 1.0, 1.0), (1.0, -1.0, -1.0), (-1.0, 1.0, -1.0), (-1.0, -1.0, 1.0)])
elif kind == "sliver":
    tris = tet([(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.5, 0.9, 0.0), (0.5, 0.3, 1e-3)])
else:
    raise SystemExit("unknown kind")
with open(out, "w") as f:
    f.write("solid s\n")
    for t in tris:
        f.write("facet normal 0 0 0\nouter loop\n" + "".join("vertex %.9g %.9g %.9g\n" % v for v in t) + "endloop\nendfacet\n")
    f.write("endsolid s\n")
