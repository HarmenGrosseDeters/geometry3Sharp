#!/usr/bin/env python3
"""Exact checks for E1 (integer arithmetic, coordinates scaled by N): NC and NZ of a one-vertex configuration,
and the H-Z2 fix (one Steiner vertex per pinning wall, moved one grid step away from P)."""
import itertools
from fractions import Fraction as Fr


def sub(a, b): return tuple(a[i] - b[i] for i in range(3))
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(u, v): return (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
def orient(a, b, c, d): return dot(sub(b, a), cross(sub(c, a), sub(d, a)))
def sgn(x): return (x > 0) - (x < 0)


def collinear(t):
    return cross(sub(t[1], t[0]), sub(t[2], t[0])) == (0, 0, 0)


def tri_intersect_closed(t, u):
    """Separating-axis test for two closed non-degenerate triangles, exact. True if they share a point."""
    n1 = cross(sub(t[1], t[0]), sub(t[2], t[0]))
    n2 = cross(sub(u[1], u[0]), sub(u[2], u[0]))
    e1 = [sub(t[(i + 1) % 3], t[i]) for i in range(3)]
    e2 = [sub(u[(i + 1) % 3], u[i]) for i in range(3)]
    axes = [n1, n2] + [cross(a, b) for a in e1 for b in e2] + [cross(n1, a) for a in e1] + [cross(n2, b) for b in e2]
    for ax in axes:
        if ax == (0, 0, 0):
            continue
        p = [dot(ax, x) for x in t]; q = [dot(ax, x) for x in u]
        if max(p) < min(q) or max(q) < min(p):
            return False
    return True


def quads_with(vertex_index, pts):
    return [q for q in itertools.combinations(range(len(pts)), 4) if vertex_index in q]


def nz_ok(T, walls, Texact):
    """T, Texact: fan triangle with vertex 0 movable (rounded / exact). True if every non-zero exact sign of a
    quadruple containing vertex 0 is kept for every pair (T, wall)."""
    for w in walls:
        pts_e = list(Texact) + list(w); pts_r = list(T) + list(w)
        for q in quads_with(0, pts_e):
            se = sgn(orient(*[pts_e[i] for i in q]))
            if se != 0 and sgn(orient(*[pts_r[i] for i in q])) != se:
                return False
    return True


def nc_ok(T, walls, fixed):
    if collinear(T) or T[0] in fixed:
        return False
    for w in walls:
        if tri_intersect_closed(T, w):
            return False
    return True


def box(k, N):
    r = range(-k, k + 1)
    return [(a * N, b * N, c * N) for a in r for b in r for c in r]


def analyse(P, A, Ws, N, ks=(1, 2, 4)):
    """P: exact (scaled by N, integer = rational with denominator N); A: fan corners (scaled); Ws: walls (scaled)."""
    fixed = set(A) | {c for w in Ws for c in w}
    Te = (P, A[0], A[1])
    res = {}
    for k in ks:
        nz = [q for q in box(k, N) if nz_ok((q, A[0], A[1]), Ws, Te)]
        nc = [q for q in box(k, N) if nc_ok((q, A[0], A[1]), Ws, fixed)]
        res[k] = {'nz_feasible': len(nz), 'nc_feasible': len(nc), 'nz_and_nc': len(set(nz) & set(nc))}
    return res


def project_to_plane(h, w):
    """exact rational projection of point h onto the plane of w (Fractions)."""
    n = cross(sub(w[1], w[0]), sub(w[2], w[0]))
    t = Fr(dot(n, sub(w[0], h)), dot(n, n))
    return tuple(Fr(h[i]) + t * n[i] for i in range(3))


def bary_inside(p, w):
    n = cross(sub(w[1], w[0]), sub(w[2], w[0]))
    for i in range(3):
        a, b = w[i], w[(i + 1) % 3]
        if dot(n, cross(sub(b, a), sub(p, a))) < 0:
            return False
    return True


def steiner_fix(P, A, Ws, N, k=1):
    """H-Z2: for each wall, insert the exact projection s of the hot grid point h = round(P) = origin onto the wall
    (if it lies inside the wall), split the wall into three triangles at s, and let s round to any grid point within one
    step of its rounding on the far side of the wall from P. Then search P within k and all s choices: is there a
    configuration with all non-zero exact signs kept (pairs fan x sub-walls, and sub-walls x other sub-walls of other walls)
    and no crossing / degenerate triangle?"""
    h = (0, 0, 0)
    Te = (P, A[0], A[1])
    subwalls_e, choices = [], []
    for w in Ws:
        s = project_to_plane(h, w)
        if not bary_inside(s, w):
            return {'applicable': False}
        # scale: coordinates are integers scaled by N; s is rational. Candidate grid points (multiples of N) near s.
        n = cross(sub(w[1], w[0]), sub(w[2], w[0]))
        sideP = sgn(orient(w[0], w[1], w[2], P))
        base = tuple(round(float(x) / N) * N for x in s)
        cand = []
        for d in itertools.product((-1, 0, 1), repeat=3):
            g = tuple(base[i] + d[i] * N for i in range(3))
            if sgn(orient(w[0], w[1], w[2], g)) == -sideP:   # strictly on the far side
                cand.append(g)
        subwalls_e.append((s, w))
        choices.append(cand)
    def subtris(s, w):
        return [(s, w[0], w[1]), (s, w[1], w[2]), (s, w[2], w[0])]
    def orient_f(a, b, c, d):
        return dot(sub(b, a), cross(sub(c, a), sub(d, a)))
    for combo in itertools.product(*choices):
        rounded_sub = [subtris(g, w) for g, (s, w) in zip(combo, subwalls_e)]
        exact_sub = [subtris(s, w) for (s, w) in subwalls_e]
        fixed = set(A) | {c for w in Ws for c in w} | set(combo)
        if any(collinear(t) for ts in rounded_sub for t in ts):
            continue
        for q in box(k, N):
            T = (q, A[0], A[1])
            if collinear(T) or q in fixed:
                continue
            ok = True
            # pairs: fan x every sub-wall; sub-walls of different walls
            pairs = [(T, Te, rs, es) for ts_r, ts_e in zip(rounded_sub, exact_sub) for rs, es in zip(ts_r, ts_e)]
            for i in range(len(rounded_sub)):
                for j in range(i + 1, len(rounded_sub)):
                    for a_r, a_e in zip(rounded_sub[i], exact_sub[i]):
                        for b_r, b_e in zip(rounded_sub[j], exact_sub[j]):
                            pairs.append((a_r, a_e, b_r, b_e))
            for (tr, te, ur, ue) in pairs:
                pe = list(te) + list(ue); pr = list(tr) + list(ur)
                for qd in itertools.combinations(range(6), 4):
                    se = sgn(orient_f(*[pe[i] for i in qd]))
                    if se != 0 and sgn(orient_f(*[pr[i] for i in qd])) != se:
                        ok = False; break
                if not ok:
                    break
                if tri_intersect_closed(tr, ur):
                    ok = False; break
            if ok:
                return {'applicable': True, 'fixed': True, 'q': q, 'steiner': combo}
    return {'applicable': True, 'fixed': False}
