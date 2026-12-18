#!/usr/bin/env python3
"""E1 of the #1047 P1 pre-registration: Z3 search over small configurations.

Grid = Z^3 (one binade of doubles, unit = one ulp). Exact coordinates of movable vertices are rationals
with denominator N inside the open cell (0, 1/2)^3, so their correctly rounded position is the origin.
Fixed vertices are grid points in [-R, R]^3. Everything is scaled by N and encoded as bit-vectors, so
the arithmetic is exact.

Family F1: one movable vertex P, one fan triangle T = (P, A1, A2), two fixed walls W1, W2 (all corners fixed).
Query: exists (fixed points, P) such that the exact configuration is valid (all 15 orient signs of each
relevant pair non-zero, no crossing, walls disjoint), and for every grid point q with |q|_inf <= k some
non-zero exact sign of a relevant quadruple containing P is not kept (NZ_k infeasible).
Optional side conditions: no two parallel walls, no axis-parallel wall.
"""
import itertools, sys, time, json
from z3 import *

N = 16
R = 3
W = 30  # bit width: |coord| <= N*max(R,k) ; orient <= 6*(2*N*R)^3 ~ 5e6 << 2^29


def bv(v):
    return BitVecVal(v, W)


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def det3(u, v, w):
    return (u[0] * (v[1] * w[2] - v[2] * w[1])
            - u[1] * (v[0] * w[2] - v[2] * w[0])
            + u[2] * (v[0] * w[1] - v[1] * w[0]))


def orient(a, b, c, d):
    return det3(sub(b, a), sub(c, a), sub(d, a))


def sgn_pos(e):
    return e > 0  # signed BV comparison in z3 python API


def seg_crosses_tri_gp(s, a, b, c, sign):
    """General position: segment s=(d,e) crosses triangle abc iff d,e on opposite sides of abc and
    the three orients (d,e,a,b), (d,e,b,c), (d,e,c,a) have the same sign. sign(x) returns +1/-1 BoolRef pair."""
    d, e = s
    o1 = sign(orient(a, b, c, d)); o2 = sign(orient(a, b, c, e))
    p1 = sign(orient(d, e, a, b)); p2 = sign(orient(d, e, b, c)); p3 = sign(orient(d, e, c, a))
    return And(o1 != o2, p1 == p2, p2 == p3)


def tri_pair_quads(t, u):
    pts = list(t) + list(u)
    return list(itertools.combinations(range(6), 4)), pts


def build(k, no_parallel=False, no_axis=False, walls=2, fan=1, seed=None):
    s = Solver()
    if seed is not None:
        s.set('random_seed', seed)
    def fixed_point(name):
        p = [BitVec(f'{name}_{i}', W) for i in range(3)]
        for x in p:
            s.add(x >= -R, x <= R)
        return p, [x * N for x in p]
    P = [BitVec(f'P_{i}', W) for i in range(3)]
    for x in P:
        s.add(x >= 1, x <= N // 2 - 1)  # open cell (0, 1/2), denominators N
    A_raw, A = [], []
    for i in range(fan + 1):
        r, sc = fixed_point(f'A{i}'); A_raw.append(r); A.append(sc)
    Wr, Ws = [], []
    for j in range(walls):
        tri_r, tri_s = [], []
        for c in range(3):
            r, sc = fixed_point(f'W{j}{c}'); tri_r.append(r); tri_s.append(sc)
        Wr.append(tri_r); Ws.append(tri_s)
    fans = [[P, A[i], A[i + 1]] for i in range(fan)]
    # exact signs as booleans: pos[q] <-> orient > 0; general position: orient != 0
    def sign_exact(e):
        s.add(e != 0)
        return e > 0
    pairs = [(f, w) for f in fans for w in Ws] + [(Ws[i], Ws[j]) for i in range(walls) for j in range(i + 1, walls)]
    if fan > 1:
        pass  # fan-fan pairs share P: only their non-shared corner signs matter (not used in F1)
    exact_quads = []  # (pts tuple, BoolRef pos) for quads containing P
    for (t, u) in pairs:
        pts = list(t) + list(u)
        sig = {}
        for q in itertools.combinations(range(6), 4):
            e = orient(*[pts[i] for i in q])
            sig[q] = sign_exact(e)
        # no crossing (general position, closed form)
        cross = []
        for (seg_tri, other) in ((t, u), (u, t)):
            for (i, j) in ((0, 1), (1, 2), (2, 0)):
                cross.append(seg_crosses_tri_gp((seg_tri[i], seg_tri[j]), other[0], other[1], other[2], lambda e: e > 0))
        s.add(Not(Or(cross)))
        if any(x is P for x in t):
            for q in itertools.combinations(range(6), 4):
                if 0 in q:  # index 0 of t is P
                    exact_quads.append((tuple(pts[i] for i in q), q, sig[q], u))
    if no_parallel:
        for i in range(walls):
            for j in range(i + 1, walls):
                ni = cross3(sub(Wr[i][1], Wr[i][0]), sub(Wr[i][2], Wr[i][0]))
                nj = cross3(sub(Wr[j][1], Wr[j][0]), sub(Wr[j][2], Wr[j][0]))
                c = cross3(ni, nj)
                s.add(Or([x != 0 for x in c]))
    if no_axis:
        for i in range(walls):
            n = cross3(sub(Wr[i][1], Wr[i][0]), sub(Wr[i][2], Wr[i][0]))
            # not parallel to a coordinate plane: at least two non-zero normal components
            nz = [If(x != 0, bv(1), bv(0)) for x in n]
            s.add(nz[0] + nz[1] + nz[2] >= 2)
    # for every grid q in the box: some exact sign with P is not kept
    rng = range(-k, k + 1)
    for qi in itertools.product(rng, rng, rng):
        q = [bv(c * N) for c in qi]
        viol = []
        for (pts, idx, pos, u) in exact_quads:
            pts_q = [q if x is P else x for x in pts]
            e = orient(*pts_q)
            viol.append(Or(e == 0, (e > 0) != pos))
        s.add(Or(viol))
    return s, P, A_raw, Wr


def cross3(u, v):
    return [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]


def val(m, x):
    v = m.eval(x, model_completion=True).as_signed_long()
    return v


def run(k, **kw):
    t0 = time.time()
    s, P, A, Wr = build(k, **kw)
    r = s.check()
    dt = time.time() - t0
    out = {'k': k, 'opts': kw, 'result': str(r), 'seconds': round(dt, 1)}
    if r == sat:
        m = s.model()
        out['P_over_N'] = [val(m, x) for x in P]
        out['A'] = [[val(m, x) for x in a] for a in A]
        out['W'] = [[[val(m, x) for x in c] for c in w] for w in Wr]
    return out


if __name__ == '__main__':
    ks = [int(x) for x in sys.argv[1].split(',')] if len(sys.argv) > 1 else [1]
    opts = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
    for k in ks:
        print(json.dumps(run(k, **opts)), flush=True)
