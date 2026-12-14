#!/usr/bin/env python3
"""Writes an ASCII STL of a closed prism whose cross-section has a 3 degree apex (known dihedral 3, known caps/needles): make_wedge.py <out.stl>"""
import sys, math
a = math.radians(3.0)
c = [(0.0, 0.0), (1.0, 0.0), (math.cos(a), math.sin(a))]
lo = [(x, y, 0.0) for x, y in c]; hi = [(x, y, 1.0) for x, y in c]
tris = [(lo[0], lo[2], lo[1]), (hi[0], hi[1], hi[2])]
for i in range(3):
    j = (i + 1) % 3
    tris += [(lo[i], lo[j], hi[j]), (lo[i], hi[j], hi[i])]
with open(sys.argv[1], "w") as f:
    f.write("solid w\n")
    for t in tris:
        f.write("facet normal 0 0 0\nouter loop\n" + "".join("vertex %.9g %.9g %.9g\n" % v for v in t) + "endloop\nendfacet\n")
    f.write("endsolid w\n")
