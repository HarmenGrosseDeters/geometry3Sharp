#!/usr/bin/env python3
"""E1 / H-Z3: two movable vertices. Exists a valid exact configuration where a joint rounding within k = 1 keeps every
non-zero relevant sign (S = 0), but the nearest rounding q0 has S > 0 and no single-vertex move inside the box lowers S?
S = number of relevant quadruples (containing a movable vertex) whose rounded sign differs from the exact sign
(a rounded zero counts). Family F2: T1 = (P1, A0, A1), T2 = (P2, A2, A3), one fixed wall W; relevant pairs T1-T2, T1-W,
T2-W. P1 in cell (0,1/2)^3 (rounds to 0), P2 in the cell given by --cell2 (rounds to that grid point)."""
import itertools, sys, json, time
from z3 import *
sys.path.insert(0, '.')
from z3_f1 import N, R, W, bv, sub, det3, orient, seg_crosses_tri_gp

def build(k=1, cell2=(1, 0, 0), strict=True, seed=None):
    s = Solver()
    if seed is not None:
        s.set('random_seed', seed)
    def fixed_point(name):
        p = [BitVec(f'{name}_{i}', W) for i in range(3)]
        for x in p:
            s.add(x >= -R, x <= R)
        return p, [x * N for x in p]
    P1 = [BitVec(f'P1_{i}', W) for i in range(3)]
    P2 = [BitVec(f'P2_{i}', W) for i in range(3)]
    for x in P1:
        s.add(x >= 1, x <= N // 2 - 1)
    for x, c in zip(P2, cell2):
        # rounds to grid point c: exact coordinate in (c - 1/2, c + 1/2), excluding the grid point itself is not needed
        s.add(x >= c * N - N // 2 + 1, x <= c * N + N // 2 - 1)
    Ar, A = [], []
    for i in range(4):
        r, sc = fixed_point(f'A{i}'); Ar.append(r); A.append(sc)
    Wr, Ws = [], []
    for c in range(3):
        r, sc = fixed_point(f'W{c}'); Wr.append(r); Ws.append(sc)
    T1 = [P1, A[0], A[1]]; T2 = [P2, A[2], A[3]]
    pairs = [(T1, T2), (T1, Ws), (T2, Ws)]
    quads = []  # (pts with movable markers, exact pos BoolRef)
    for (t, u) in pairs:
        pts = list(t) + list(u)
        for q in itertools.combinations(range(6), 4):
            e = orient(*[pts[i] for i in q])
            s.add(e != 0)
            sel = [pts[i] for i in q]
            if any(x is P1 or x is P2 for x in sel):
                quads.append((sel, e > 0))
        cross = []
        for (a, b) in ((t, u), (u, t)):
            for (i, j) in ((0, 1), (1, 2), (2, 0)):
                cross.append(seg_crosses_tri_gp((a[i], a[j]), b[0], b[1], b[2], lambda e: e > 0))
        s.add(Not(Or(cross)))
    def S_of(q1, q2):
        terms = []
        for (sel, pos) in quads:
            pts = [q1 if x is P1 else (q2 if x is P2 else x) for x in sel]
            e = orient(*pts)
            terms.append(If(Or(e == 0, (e > 0) != pos), bv(1), bv(0)))
        return sum(terms[1:], terms[0])
    g0 = [bv(0)] * 3
    g2 = [bv(c * N) for c in cell2]
    S0 = S_of(g0, g2)
    s.add(S0 > 0)
    rng = range(-k, k + 1)
    box1 = [[bv(c * N) for c in d] for d in itertools.product(rng, rng, rng)]
    box2 = [[bv((cell2[i] + d[i]) * N) for i in range(3)] for d in itertools.product(rng, rng, rng)]
    for q in box1:
        s.add(S_of(q, g2) >= S0 if not strict else S_of(q, g2) >= S0)
    for q in box2:
        s.add(S_of(g0, q) >= S0)
    # a joint rounding with S = 0 exists (choice variables)
    j1 = [BitVec(f'j1_{i}', W) for i in range(3)]; j2 = [BitVec(f'j2_{i}', W) for i in range(3)]
    for i in range(3):
        s.add(j1[i] >= -k, j1[i] <= k, j2[i] >= cell2[i] - k, j2[i] <= cell2[i] + k)
    s.add(S_of([x * N for x in j1], [x * N for x in j2]) == 0)
    return s, P1, P2, Ar, Wr

def val(m, x):
    return m.eval(x, model_completion=True).as_signed_long()

if __name__ == '__main__':
    cell2 = tuple(json.loads(sys.argv[1])) if len(sys.argv) > 1 else (1, 0, 0)
    t0 = time.time()
    s, P1, P2, A, Wr = build(1, cell2)
    r = s.check()
    out = {'cell2': cell2, 'result': str(r), 'seconds': round(time.time() - t0, 1)}
    if r == sat:
        m = s.model()
        out['P1_over_N'] = [val(m, x) for x in P1]; out['P2_over_N'] = [val(m, x) for x in P2]
        out['A'] = [[val(m, x) for x in a] for a in A]; out['W'] = [[val(m, x) for x in c] for c in Wr]
    print(json.dumps(out), flush=True)
