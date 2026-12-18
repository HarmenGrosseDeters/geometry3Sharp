#!/usr/bin/env python3
"""Independent re-check of hz3_random.py hits with exact_check.py (separate orient and SAT intersection code).
Usage: hz3_verify.py hits.jsonl [more.jsonl ...]  (checks lines with "strict": true)"""
import itertools, json, sys
from exact_check import orient, tri_intersect_closed, collinear

def check(h):
    N = h['N']; c2 = h['cell2']
    P1, P2 = tuple(h['P1']), tuple(h['P2'])
    A = [tuple(a) for a in h['A']]; Wl = tuple(tuple(w) for w in h['W'])
    def tris(q1, q2): return (q1, A[0], A[1]), (q2, A[2], A[3])
    T1, T2 = tris(P1, P2)
    # validity: no exact intersection between the three triangles (they share no corner), not collinear
    if collinear(T1) or collinear(T2) or any(tri_intersect_closed(x, y) for x, y in ((T1, T2), (T1, Wl), (T2, Wl))):
        return 'invalid'
    def signs(q1, q2):
        t1, t2 = tris(q1, q2); out = []
        for (t, u) in ((t1, t2), (t1, Wl), (t2, Wl)):
            pts = list(t) + list(u)
            for q in itertools.combinations(range(6), 4):
                if 0 in q or (q[0] if False else False):
                    pass
                out.append((q, orient(*[pts[i] for i in q])))
        return out
    ex = signs(P1, P2)
    if any(v == 0 for _, v in ex):
        return 'exact zero'
    def S(q1, q2):
        n = 0
        for (q, e0), (_, e) in zip(ex, signs(q1, q2)):
            if 0 not in q and 3 not in q:
                continue  # no movable vertex in this quadruple (index 0 = P of the first triangle; 3 = P of the second)
            if e == 0 or (e > 0) != (e0 > 0):
                n += 1
        return n
    g = lambda c, d: tuple((c[i] + d[i]) * N for i in range(3))
    s0 = S(g((0, 0, 0), (0, 0, 0)), g(c2, (0, 0, 0)))
    box = [d for d in itertools.product((-1, 0, 1), repeat=3) if d != (0, 0, 0)]
    m1 = min(S(g((0, 0, 0), d), g(c2, (0, 0, 0))) for d in box)
    m2 = min(S(g((0, 0, 0), (0, 0, 0)), g(c2, d)) for d in box)
    j1, j2 = h['joint']
    sj = S(g((0, 0, 0), j1), g(c2, j2))
    t1, t2 = tris(g((0, 0, 0), j1), g(c2, j2))
    joint_clean = not any(tri_intersect_closed(x, y) for x, y in ((t1, t2), (t1, Wl), (t2, Wl)))
    return {'s0': s0, 'min_single_move': min(m1, m2), 'joint_S': sj, 'joint_no_intersection': joint_clean,
            'confirmed': s0 > 0 and min(m1, m2) > s0 and sj == 0 and joint_clean}

if __name__ == '__main__':
    n = ok = 0
    for fn in sys.argv[1:]:
        for line in open(fn):
            h = json.loads(line)
            if not h.get('strict'):
                continue
            r = check(h); n += 1
            ok += isinstance(r, dict) and r['confirmed']
            print(json.dumps(r))
    print(json.dumps({'strict_hits_checked': n, 'confirmed': ok}))
