"""Known-answer canary of the meshoptimizer reference tool (#2229): simplify a generated unit sphere (no mesh file is committed) to a quarter of its triangles and check the answer
that is known. usage: canary_meshopt.py <meshopt_simplify executable> <work dir>. Exit 0 if the result keeps about the asked count, uses valid indices and its vertices stay on the sphere."""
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

def main():
    tool, work = sys.argv[1], sys.argv[2]
    os.makedirs(work, exist_ok=True)
    v, f = icosphere(4)          # 5120 triangles
    src, dst = os.path.join(work, "sphere.obj"), os.path.join(work, "faces.txt")
    with open(src, "w") as w:
        for p in v: w.write("v %r %r %r\n" % p)
        for t in f: w.write("f %d %d %d\n" % tuple(i + 1 for i in t))
    target = len(f) // 4
    r = subprocess.run([tool, src, dst, str(target), "0.2"], capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, "tool failed: " + r.stderr[-200:]
    assert "mo_ms " in r.stdout and "mo_error " in r.stdout, "no timing or error line"
    out = [tuple(int(x) for x in l.split()) for l in open(dst) if l.strip()]
    assert out, "empty result"
    assert all(0 <= i < len(v) for t in out for i in t), "index out of range"
    assert all(len(set(t)) == 3 for t in out), "a triangle repeats a vertex"
    assert 0.5 * target <= len(out) <= 1.3 * target, "triangle count %d, asked %d" % (len(out), target)
    assert len(out) < len(f), "nothing was removed"
    used = {i for t in out for i in t}
    worst = max(abs(math.sqrt(sum(c * c for c in v[i])) - 1) for i in used)
    assert worst < 1e-6, "kept vertices are not input vertices on the sphere: %.2e" % worst
    print("canary ok: %d of %d triangles kept (asked %d), worst radial deviation %.1e" % (len(out), len(f), target, worst))

main()
