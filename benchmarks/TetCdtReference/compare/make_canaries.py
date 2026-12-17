#!/usr/bin/env python3
"""Procedural canary STL files of the step 1 run (binary STL, no mesh data of any real model):
cube.stl (8 vertices, 12 triangles: expected OK), sphere.stl (an icosphere with float coordinates, 42 vertices: expected OK),
cross.stl (two triangles that cross: expected NOT_PLC, the negative control). Usage: make_canaries.py <dir>"""
import math, os, struct, sys

def write(path, tris):
    with open(path, "wb") as f:
        f.write(b"\0" * 80)
        f.write(struct.pack("<I", len(tris)))
        for t in tris:
            f.write(struct.pack("<12fH", 0, 0, 0, *[c for v in t for c in v], 0))

def cube():
    v = [(x, y, z) for x in (0, 1) for y in (0, 1) for z in (0, 1)]
    q = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    out = []
    for a, b, c, d in q:
        out += [(v[a], v[b], v[c]), (v[a], v[c], v[d])]
    return out

def sphere():
    t = (1 + 5 ** 0.5) / 2
    iv = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t), (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    iv = [tuple(c / math.sqrt(sum(d * d for d in v)) for c in v) for v in iv]
    cache = {}
    def mid(a, b):
        k = (min(a, b), max(a, b))
        if k not in cache:
            m = [(iv[a][i] + iv[b][i]) / 2 for i in range(3)]
            n = math.sqrt(sum(c * c for c in m))
            iv.append(tuple(c / n for c in m))
            cache[k] = len(iv) - 1
        return cache[k]
    g = []
    for a, b, c in f:
        ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
        g += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
    return [tuple(iv[i] for i in tr) for tr in g]

def cross():
    return [((0, 0, 0), (4, 0, 0), (0, 4, 0)), ((1, 1, -1), (1, 1, 1), (3, 3, 0))]

if __name__ == "__main__":
    d = sys.argv[1]
    os.makedirs(d, exist_ok=True)
    write(os.path.join(d, "cube.stl"), cube())
    write(os.path.join(d, "sphere.stl"), sphere())
    write(os.path.join(d, "cross.stl"), cross())
