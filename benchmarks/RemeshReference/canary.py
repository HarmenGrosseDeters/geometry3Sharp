"""Known-answer canary of the pmp reference tool (#2229): remesh a generated unit sphere (no mesh file is committed) with the built tool and check the answer that is known.
usage: canary.py <pmp_remesh executable> <work dir>. Exit 0 if the result is a closed manifold mesh near the sphere with the triangle count the edge length implies."""
import math, subprocess, sys, os

def icosphere(levels):
    t = (1 + 5 ** 0.5) / 2
    v = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t), (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9),
         (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    norm = lambda p: tuple(c / math.sqrt(sum(x * x for x in p)) for c in p)
    v = [norm(p) for p in v]
    for _ in range(levels):
        cache = {}
        def mid(a, b):
            k = (min(a, b), max(a, b))
            if k not in cache:
                cache[k] = len(v); v.append(norm(tuple((v[a][i] + v[b][i]) / 2 for i in range(3))))
            return cache[k]
        f = [q for (a, b, c) in f for q in ((a, mid(a, b), mid(c, a)), (b, mid(b, c), mid(a, b)), (c, mid(c, a), mid(b, c)), (mid(a, b), mid(b, c), mid(c, a)))]
    return v, f

def read_obj(path):
    v, f = [], []
    for l in open(path):
        p = l.split()
        if p and p[0] == "v": v.append(tuple(float(x) for x in p[1:4]))
        elif p and p[0] == "f": f.append(tuple(int(x.split("/")[0]) - 1 for x in p[1:4]))
    return v, f

def main():
    tool, work = sys.argv[1], sys.argv[2]
    os.makedirs(work, exist_ok=True)
    v, f = icosphere(3)
    src, dst = os.path.join(work, "sphere.obj"), os.path.join(work, "sphere_out.obj")
    with open(src, "w") as w:
        for p in v: w.write("v %r %r %r\n" % p)
        for t in f: w.write("f %d %d %d\n" % tuple(i + 1 for i in t))
    edge = 0.25
    r = subprocess.run([tool, src, dst, str(edge), "10", "30"], capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, "tool failed: " + r.stderr[-200:]
    assert "pmp_ms " in r.stdout, "no pmp_ms line"
    ov, of = read_obj(dst)
    assert len(of) > 0, "empty result"
    edges = {}
    for t in of:
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            edges[(a, b)] = edges.get((a, b), 0) + 1
    assert all(c == 1 for c in edges.values()), "an edge is used twice in one direction"
    assert all((b, a) in edges for (a, b) in edges), "the mesh is not closed and oriented"
    expected = 4 * math.pi / (math.sqrt(3) / 4 * edge * edge)       # triangles of equilateral triangles of the edge length on the unit sphere
    assert 0.6 * expected <= len(of) <= 1.6 * expected, "triangle count %d, expected about %d" % (len(of), expected)
    worst = max(abs(math.sqrt(sum(c * c for c in p)) - 1) for p in ov)
    assert worst < 0.02, "vertices %.3f off the sphere" % worst
    print("canary ok: %d triangles (expected about %d), worst radial error %.4f" % (len(of), expected, worst))

main()
