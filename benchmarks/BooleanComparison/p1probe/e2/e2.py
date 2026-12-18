#!/usr/bin/env python3
"""E2 of the #1047 P1 pre-registration: analysis of probe dumps (P1Dump.cs). Local only: inputs and dumps hold geometry.

Usage: e2.py <dump-dir> <case-dir-root> [--k 1,2,4] [--max-movable 24] [--node-limit 2000000]
Per dump (case, run): remaining defects on the final mesh (exact, own count, compared to the library's), stuck groups,
S-term split by exact zero (E2a), degenerate triangles split into exact slivers and rounding-made (E2b), and per group the
NZ_k / NC_k search with the environment held at its current doubles (E2c), plus pinned vertices (fixed walls)."""
import json, math, os, sys, itertools, collections, time
from fractions import Fraction as Fr

# ---------- exact arithmetic on doubles and homogeneous exact points ----------

def f2q(x):
    """double -> (num, den) exact, den a power of two."""
    return Fr(x)

def orient_h(a, b, c, d):
    """a..d homogeneous integer 4-tuples (X,Y,Z,W) with W>0; returns sign of orient3d of the affine points.
    orient(a,b,c,d) = det[b-a; c-a; d-a] ; with homogeneous coords: det of 4x4 [[X,Y,Z,W]...] up to sign and W products."""
    m = [a, b, c, d]
    # 4x4 determinant by cofactor expansion on W column
    def det3(r0, r1, r2):
        return (r0[0] * (r1[1] * r2[2] - r1[2] * r2[1]) - r0[1] * (r1[0] * r2[2] - r1[2] * r2[0]) + r0[2] * (r1[0] * r2[1] - r1[1] * r2[0]))
    D = (-a[3] * det3(b, c, d) + b[3] * det3(a, c, d) - c[3] * det3(a, b, d) + d[3] * det3(a, b, c))
    # det[[x_a,1],[x_b,1],...] expanded with W=1 equals -orient? calibrate: use sign convention constant
    return (D > 0) - (D < 0)

# calibrate the sign convention against the direct affine formula on a unit tetrahedron
def _orient_affine(a, b, c, d):
    u = [b[i] - a[i] for i in range(3)]; v = [c[i] - a[i] for i in range(3)]; w = [d[i] - a[i] for i in range(3)]
    D = u[0] * (v[1] * w[2] - v[2] * w[1]) - u[1] * (v[0] * w[2] - v[2] * w[0]) + u[2] * (v[0] * w[1] - v[1] * w[0])
    return (D > 0) - (D < 0)
_CONV = orient_h((0, 0, 0, 1), (1, 0, 0, 1), (0, 1, 0, 1), (0, 0, 1, 1)) * _orient_affine((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1))

def orient_s(a, b, c, d):
    return _CONV * orient_h(a, b, c, d)

def hom_of_double3(p):
    """exact homogeneous integer coords of a double triple (common power-of-two denominator)."""
    q = [Fr(x) for x in p]
    den = 1
    for x in q:
        den = max(den, x.denominator)
    return (int(q[0] * den), int(q[1] * den), int(q[2] * den), den)

# ---------- mesh loading ----------

def load_off(path):
    with open(path) as f:
        toks = [t for line in f for t in line.split('#')[0].split()]
    assert toks[0].upper().endswith('OFF')
    i = 1
    nv, nf = int(toks[i]), int(toks[i + 1]); i += 3
    vs = []
    for _ in range(nv):
        vs.append((float(toks[i]), float(toks[i + 1]), float(toks[i + 2]))); i += 3
    return vs

def load_dump(path):
    with open(path) as f:
        d = json.load(f)
    V = []
    for v in d['vertices']:
        if v is None:
            V.append(None); continue
        p = tuple(float(x) for x in v['p'])
        e = tuple(int(x) for x in v['e']) if 'e' in v else None
        V.append({'p': p, 'e': e})
    d['V'] = V
    d['T'] = [tuple(t) for t in d['triangles']]
    return d

# ---------- geometry on doubles (exact) ----------

def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def cross(u, v): return (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

class Ex:
    """exact dyadic representation of double triples as (X, Y, Z, s) with (x, y, z) = (X, Y, Z) / 2^s, cached."""
    cache = {}
    qcache = {}
    @staticmethod
    def d(p):
        r = Ex.cache.get(p)
        if r is None:
            n0, d0 = p[0].as_integer_ratio()
            n1, d1 = p[1].as_integer_ratio()
            n2, d2 = p[2].as_integer_ratio()
            s0, s1, s2 = d0.bit_length() - 1, d1.bit_length() - 1, d2.bit_length() - 1
            s = s0 if s0 >= s1 else s1
            if s2 > s:
                s = s2
            r = (n0 << (s - s0), n1 << (s - s1), n2 << (s - s2), s)
            Ex.cache[p] = r
        return r

    @staticmethod
    def q(p):
        r = Ex.qcache.get(p)
        if r is None:
            r = (Fr(p[0]), Fr(p[1]), Fr(p[2])); Ex.qcache[p] = r
        return r

def orient_d(a, b, c, d):
    da, db, dc, dd = Ex.d(a), Ex.d(b), Ex.d(c), Ex.d(d)
    s = max(da[3], db[3], dc[3], dd[3])
    pa = (da[0] << (s - da[3]), da[1] << (s - da[3]), da[2] << (s - da[3]))
    pb = (db[0] << (s - db[3]), db[1] << (s - db[3]), db[2] << (s - db[3]))
    pc = (dc[0] << (s - dc[3]), dc[1] << (s - dc[3]), dc[2] << (s - dc[3]))
    pd = (dd[0] << (s - dd[3]), dd[1] << (s - dd[3]), dd[2] << (s - dd[3]))
    return _orient_affine(pa, pb, pc, pd)

def tri_intersect_closed_q(t, u):
    n1 = cross(sub(t[1], t[0]), sub(t[2], t[0])); n2 = cross(sub(u[1], u[0]), sub(u[2], u[0]))
    e1 = [sub(t[(i + 1) % 3], t[i]) for i in range(3)]; e2 = [sub(u[(i + 1) % 3], u[i]) for i in range(3)]
    axes = [n1, n2] + [cross(a, b) for a in e1 for b in e2] + [cross(n1, a) for a in e1] + [cross(n2, b) for b in e2]
    for ax in axes:
        if ax == (0, 0, 0):
            continue
        p = [dot(ax, x) for x in t]; q = [dot(ax, x) for x in u]
        if max(p) < min(q) or max(q) < min(p):
            return False
    return True

def seg_tri_closed_q(s, t):
    """closed segment vs closed triangle via SAT on the degenerate 'triangle' (s0, s1, s1)."""
    a, b = s
    n2 = cross(sub(t[1], t[0]), sub(t[2], t[0]))
    d = sub(b, a)
    e2 = [sub(t[(i + 1) % 3], t[i]) for i in range(3)]
    axes = [n2] + [cross(d, e) for e in e2] + [cross(n2, e) for e in e2]
    # also axes perpendicular to d within planes: cross(d, cross(d, n2)) covers coplanar segment cases
    axes.append(cross(d, n2))
    for ax in axes:
        if ax == (0, 0, 0):
            continue
        p = [dot(ax, a), dot(ax, b)]; q = [dot(ax, x) for x in t]
        if max(p) < min(q) or max(q) < min(p):
            return False
    # a degenerate segment-vs-triangle where all axes vanish (collinear setups) is reported as intersecting
    return True

def pair_defect(tq, uq, tid, uid):
    """tq, uq: triangles as tuples of aligned integer points (or exact Fraction points); tid, uid: position keys of corners.
    True if the pair intersects other than in their shared corners."""
    if len(set(tid)) < 3 or len(set(uid)) < 3:
        return False  # a collapsed triangle is counted as degenerate, not as a pair defect
    shared = set(tid) & set(uid)
    if not shared:
        return tri_intersect_closed_q(tq, uq)
    if len(shared) == 1:
        s = next(iter(shared))
        ot = [tq[i] for i in range(3) if tid[i] != s]; ou = [uq[i] for i in range(3) if uid[i] != s]
        return seg_tri_closed_q(ot, uq) or seg_tri_closed_q(ou, tq)
    if len(shared) == 2:
        a = [tq[i] for i in range(3) if tid[i] in shared]
        c = [tq[i] for i in range(3) if tid[i] not in shared][0]
        d = [uq[i] for i in range(3) if uid[i] not in shared][0]
        if _orient_affine(a[0], a[1], c, d) != 0:
            return False
        n = cross(sub(a[1], a[0]), sub(c, a[0]))
        sc = dot(n, cross(sub(a[1], a[0]), sub(c, a[0]))); sd = dot(n, cross(sub(a[1], a[0]), sub(d, a[0])))
        return (sc > 0) == (sd > 0)
    return True  # same three positions: a duplicate

def pair_defect_d(td, ud, tid, uid):
    """exact pair_defect on dyadic 4-tuples td, ud."""
    if len(set(tid)) < 3 or len(set(uid)) < 3:
        return False
    s = max(td[0][3], td[1][3], td[2][3], ud[0][3], ud[1][3], ud[2][3])
    tq = tuple((p[0] << (s - p[3]), p[1] << (s - p[3]), p[2] << (s - p[3])) for p in td)
    uq = tuple((p[0] << (s - p[3]), p[1] << (s - p[3]), p[2] << (s - p[3])) for p in ud)
    return pair_defect(tq, uq, tid, uid)

def area2_q(t):
    n = cross(sub(t[1], t[0]), sub(t[2], t[0]))
    return dot(n, n)  # (2*area)^2

def tri_degen_d(td, lim_num4, lim_den2):
    """exact check area2(t) < 4 * area_lim^2 on dyadic 4-tuples td, where area_lim = num / den."""
    s = max(td[0][3], td[1][3], td[2][3])
    tq = ((td[0][0] << (s - td[0][3]), td[0][1] << (s - td[0][3]), td[0][2] << (s - td[0][3])),
          (td[1][0] << (s - td[1][3]), td[1][1] << (s - td[1][3]), td[1][2] << (s - td[1][3])),
          (td[2][0] << (s - td[2][3]), td[2][1] << (s - td[2][3]), td[2][2] << (s - td[2][3])))
    return area2_q(tq) * lim_den2 < (lim_num4 << (4 * s))

# ---------- neighbourhoods ----------

def boxes(pts_list):
    return [(tuple(min(p[i] for p in t) for i in range(3)), tuple(max(p[i] for p in t) for i in range(3))) for t in pts_list]

def overlapping_pairs(bx, idx=None):
    """sweep along x; returns pairs (i, j), i < j, whose closed boxes overlap."""
    order = sorted(range(len(bx)) if idx is None else idx, key=lambda i: bx[i][0][0])
    active = []
    out = []
    for i in order:
        lo, hi = bx[i]
        active = [j for j in active if bx[j][1][0] >= lo[0]]
        for j in active:
            l2, h2 = bx[j]
            if l2[1] <= hi[1] and lo[1] <= h2[1] and l2[2] <= hi[2] and lo[2] <= h2[2]:
                out.append((min(i, j), max(i, j)))
        active.append(i)
    return out

# ---------- analysis ----------

def analyse_dump(d, inputs_vertices):
    V, T = d['V'], d['T']
    inp = set(inputs_vertices)
    pos = [v['p'] if v else None for v in V]
    tri_pts = [tuple(pos[i] for i in t) for t in T]
    td = [tuple(Ex.d(p) for p in t) for t in tri_pts]
    bx = boxes(tri_pts)
    allp = [p for p in pos if p]
    diag = math.dist(tuple(min(p[i] for p in allp) for i in range(3)), tuple(max(p[i] for p in allp) for i in range(3)))
    area_lim = Fr(1e-12) * Fr(diag) * Fr(diag)  # library: area < 1e-12 * D^2 (D: diagonal of the whole mesh)
    lim_num4 = 4 * area_lim.numerator * area_lim.numerator
    lim_den2 = area_lim.denominator * area_lim.denominator
    # position keys: equal positions count as shared corners (contacts are adjacency by position)
    cand = overlapping_pairs(bx)
    inter = []
    for (i, j) in cand:
        if pair_defect_d(td[i], td[j], tri_pts[i], tri_pts[j]):
            inter.append((i, j))
    degen = [i for i in range(len(T)) if tri_degen_d(td[i], lim_num4, lim_den2)]
    return {'diag': diag, 'area_lim': area_lim, 'lim_num4': lim_num4, 'lim_den2': lim_den2,
            'pairs': cand, 'inter': inter, 'degen': degen, 'td': td, 'bx': bx,
            'pos': pos, 'inp': inp}

def groups_of(T, tris):
    """triangles of `tris` connected through shared vertex ids."""
    parent = {t: t for t in tris}
    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]; x = parent[x]
        return x
    by_v = collections.defaultdict(list)
    for t in tris:
        for v in T[t]:
            by_v[v].append(t)
    for ts in by_v.values():
        for a in ts[1:]:
            ra, rb = find(a), find(ts[0])
            if ra != rb:
                parent[ra] = rb
    g = collections.defaultdict(list)
    for t in tris:
        g[find(t)].append(t)
    return list(g.values())

def s_terms(d, a, tri_subset=None):
    """E2a: the spike's S terms: for every pair of box-overlapping triangles (t, u), each corner of t not shared with u
    against the exact plane of u: exact sign (exact points) vs sign on the doubles. Returns counts split by exact zero."""
    V, T = d['V'], d['T']
    pos = a['pos']
    zero_flip = nz_flip = zero_kept = nz_kept = skipped = 0
    for (i, j) in a['pairs']:
        if tri_subset is not None and i not in tri_subset and j not in tri_subset:
            continue
        for (t, u) in ((T[i], T[j]), (T[j], T[i])):
            eu = [V[x]['e'] for x in u]
            if any(e is None for e in eu):
                skipped += 1; continue
            for v in t:
                if v in u:
                    continue
                ev = V[v]['e']
                if ev is None:
                    skipped += 1; continue
                s0 = orient_s(eu[0], eu[1], eu[2], ev)
                sd = orient_d(pos[u[0]], pos[u[1]], pos[u[2]], pos[v])
                if s0 == 0:
                    if sd == 0: zero_kept += 1
                    else: zero_flip += 1
                else:
                    if sd == s0: nz_kept += 1
                    else: nz_flip += 1
    return {'zero_flip': zero_flip, 'nonzero_flip': nz_flip, 'zero_kept': zero_kept, 'nonzero_kept': nz_kept, 'skipped': skipped}

def exact_point_q(e):
    return (Fr(e[0], e[3]), Fr(e[1], e[3]), Fr(e[2], e[3]))

def classify_degenerate(d, a, tri):
    """E2b: exact sliver (exact area below the limit, or exactly collinear) vs made by rounding/repair."""
    V, T = d['V'], d['T']
    es = [V[v]['e'] for v in T[tri]]
    if any(e is None for e in es):
        return 'no_exact'
    q = [exact_point_q(e) for e in es]
    a2 = area2_q(q)
    if a2 == 0:
        return 'exact_collinear'
    if a2 < 4 * a['area_lim'] * a['area_lim']:
        return 'exact_sliver'
    return 'rounding_made'

def ulp_steps(x, n):
    if n == 0:
        return x
    return math.nextafter(x, math.inf if n > 0 else -math.inf, steps=abs(n))

def search_group(d, a, group, k, max_movable=24, node_limit=2_000_000):
    """E2c: NZ_k and NC_k for one group with the environment held at its current doubles."""
    V, T = d['V'], d['T']
    pos, inp = a['pos'], a['inp']
    gset = set(group)
    # environment: triangles whose boxes overlap a group triangle
    env = set()
    for (i, j) in a['pairs']:
        if i in gset: env.add(j)
        if j in gset: env.add(i)
    env -= gset
    movable = sorted({v for t in group for v in T[t] if V[v]['e'] is not None and pos[v] not in inp})
    info = {'triangles': len(group), 'env': len(env), 'movable': len(movable),
            'no_exact_vertices': len({v for t in group for v in T[t] if V[v]['e'] is None})}
    if len(movable) > max_movable:
        info['result'] = 'too_large'; return info
    mset = set(movable)
    # relevant pairs: group x (group u env), each unordered once
    rel = set()
    for (i, j) in a['pairs']:
        if (i in gset and (j in gset or j in env)) or (j in gset and i in env):
            rel.add((i, j))
    # constraints: quadruples of distinct vertex ids from a relevant pair with a non-zero exact sign and >= 1 movable
    cons = {}
    missing = 0
    for (i, j) in rel:
        ids = list(dict.fromkeys(T[i] + T[j]))
        if len(ids) < 4:
            continue
        for q in itertools.combinations(ids, 4):
            if not (set(q) & mset):
                continue
            if q in cons:
                continue
            es = [V[v]['e'] for v in q]
            if any(e is None for e in es):
                missing += 1; continue
            s0 = orient_s(*es)
            if s0 != 0:
                cons[q] = s0
    info['constraints'] = len(cons); info['constraints_missing_exact'] = missing
    # domains: rounded exact point + per-coordinate offsets
    def rounded(v):
        e = V[v]['e']
        return tuple(float(Fr(e[c], e[3])) for c in range(3))
    offsets = sorted(itertools.product(range(-k, k + 1), repeat=3),
                     key=lambda o: (max(abs(o[0]), abs(o[1]), abs(o[2])), abs(o[0]) + abs(o[1]) + abs(o[2]), o))
    dom = {}
    for v in movable:
        r = rounded(v)
        dom[v] = [tuple(ulp_steps(r[c], o[c]) for c in range(3)) for o in offsets]
    cur = {}
    def p_of(v):
        return cur[v] if v in cur else pos[v]
    by_mov = collections.defaultdict(list)
    for q, s0 in cons.items():
        mv = tuple(v for v in q if v in mset)
        by_mov[mv].append((q, s0))
    # unary pruning (constraints with exactly one movable vertex; the others at their current doubles)
    pinned = []
    for v in movable:
        keep = []
        for cand in dom[v]:
            cur[v] = cand
            ok = all(orient_d(*[p_of(x) for x in q]) == s0 for (q, s0) in by_mov.get((v,), []))
            if ok:
                keep.append(cand)
        cur.pop(v, None)
        # pinned by fixed walls only: unary constraints whose other three vertices are input points
        fixed_only = [(q, s0) for (q, s0) in by_mov.get((v,), []) if all(pos[x] in inp for x in q if x != v)]
        any_ok = False
        for cand in dom[v]:
            cur[v] = cand
            if all(orient_d(*[p_of(x) for x in q]) == s0 for (q, s0) in fixed_only):
                any_ok = True; break
        cur.pop(v, None)
        if not any_ok:
            pinned.append(v)
        dom[v] = keep
    info['pinned_by_fixed'] = len(pinned)
    info['empty_unary_domain'] = sum(1 for v in movable if not dom[v])
    if any(not dom[v] for v in movable):
        info['nz'] = 'infeasible'; info['nz_reason'] = 'unary'
    else:
        # backtracking with checks of constraints whose movable vertices are all assigned
        order = sorted(movable, key=lambda v: len(dom[v]))
        pos_in_order = {v: i for i, v in enumerate(order)}
        checks_at = collections.defaultdict(list)
        for mv, lst in by_mov.items():
            if len(mv) >= 2:
                last = max(mv, key=lambda v: pos_in_order[v])
                checks_at[last].extend(lst)
        nodes = [0]
        sol = [None]
        def tri_collinear(t):
            td = tuple(Ex.d(p_of(v)) for v in T[t])
            s = max(td[0][3], td[1][3], td[2][3])
            tq = tuple((p[0] << (s - p[3]), p[1] << (s - p[3]), p[2] << (s - p[3])) for p in td)
            return area2_q(tq) == 0
        def bt(i):
            if i == len(order):
                if any(tri_collinear(t) for t in group):
                    return False
                for (ti_idx, tj_idx) in rel:
                    pi = tuple(p_of(v) for v in T[ti_idx]); pj = tuple(p_of(v) for v in T[tj_idx])
                    if pair_defect_d(tuple(Ex.d(p) for p in pi), tuple(Ex.d(p) for p in pj), pi, pj):
                        return False
                sol[0] = dict(cur); return True
            v = order[i]
            for cand in dom[v]:
                nodes[0] += 1
                if nodes[0] > node_limit:
                    return False
                cur[v] = cand
                if all(orient_d(*[p_of(x) for x in q]) == s0 for (q, s0) in checks_at[v]):
                    if bt(i + 1):
                        return True
            cur.pop(v, None)
            return False
        found = bt(0)
        info['nodes'] = nodes[0]
        if found:
            info['nz'] = 'feasible'
        elif nodes[0] > node_limit:
            info['nz'] = 'undecided'
        else:
            info['nz'] = 'infeasible'; info['nz_reason'] = 'search'
        if found:
            # NC of the found NZ solution on the relevant pairs (degenerate triangles below area_lim)
            cur.clear(); cur.update(sol[0])
            info['nz_solution_crossings'] = 0
            info['nz_solution_degenerate'] = sum(1 for t in group if tri_degen_d(tuple(Ex.d(p_of(v)) for v in T[t]), a['lim_num4'], a['lim_den2']))
            cur.clear()
    # ---- NC_k (group + static rel) and NC*_k (full moved 1-ring star(movable) + dynamic swept AABBs) ----
    base_full = {v: [tuple(ulp_steps(rounded(v)[c], o[c]) for c in range(3)) for o in offsets]
                 for v in movable}
    lim_num4, lim_den2 = a['lim_num4'], a['lim_den2']
    lim4_fr = 4 * a['area_lim'] * a['area_lim']
    def violated(kind, payload):
        if kind == 'pair':
            i, j = payload
            pi = tuple(p_of(v) for v in T[i]); pj = tuple(p_of(v) for v in T[j])
            return pair_defect_d(tuple(Ex.d(p) for p in pi), tuple(Ex.d(p) for p in pj), pi, pj)
        return tri_degen_d(tuple(Ex.d(p_of(v)) for v in T[payload]), lim_num4, lim_den2)
    def solve_nc(tris_chk, pairs_chk):
        cur.clear()
        full = {v: list(base_full[v]) for v in movable}
        ncons = [(frozenset(v for v in T[i] + T[j] if v in mset), 'pair', (i, j)) for (i, j) in pairs_chk]
        ncons += [(frozenset(v for v in T[t] if v in mset), 'tri', t) for t in tris_chk]
        if any(not ms and violated(kind, pl) for (ms, kind, pl) in ncons):
            return 'infeasible', 'fixed', 0
        for v in movable:
            un = [(kind, pl) for (ms, kind, pl) in ncons if ms == frozenset([v])]
            keep = []
            for cand in full[v]:
                cur[v] = cand
                if not any(violated(kind, pl) for (kind, pl) in un):
                    keep.append(cand)
            cur.pop(v, None)
            full[v] = keep
        if any(not full[v] for v in movable):
            return 'infeasible', 'unary', 0
        v_cr = {}
        def cr_of(v):
            r = v_cr.get(v)
            if r is None:
                pts = full[v] if v in mset else [pos[v]]
                cs, rs = [], []
                for a_ in range(3):
                    vals = [Fr(p[a_]) for p in pts]
                    lo, hi = min(vals), max(vals)
                    cs.append((lo + hi) / 2); rs.append((hi - lo) / 2)
                r = (tuple(cs), tuple(rs)); v_cr[v] = r
            return r
        def cross_bound(cr0, cr1, cr2):
            (c0, r0), (c1, r1), (c2, r2) = cr0, cr1, cr2
            u0 = (c1[0] - c0[0], c1[1] - c0[1], c1[2] - c0[2])
            w0 = (c2[0] - c0[0], c2[1] - c0[1], c2[2] - c0[2])
            A = (r1[0] + r0[0], r1[1] + r0[1], r1[2] + r0[2])
            B = (r2[0] + r0[0], r2[1] + r0[1], r2[2] + r0[2])
            n0 = cross(u0, w0)
            dm = (abs(u0[1]) * B[2] + abs(u0[2]) * B[1] + A[1] * abs(w0[2]) + A[2] * abs(w0[1]) + A[1] * B[2] + A[2] * B[1],
                  abs(u0[2]) * B[0] + abs(u0[0]) * B[2] + A[2] * abs(w0[0]) + A[0] * abs(w0[2]) + A[2] * B[0] + A[0] * B[2],
                  abs(u0[0]) * B[1] + abs(u0[1]) * B[0] + A[0] * abs(w0[1]) + A[1] * abs(w0[0]) + A[0] * B[1] + A[1] * B[0])
            return n0, dm
        def orient_const_sign(cr0, cr1, cr2, cr3):
            n0, dm = cross_bound(cr0, cr1, cr2)
            (c0, r0), (c3, r3) = cr0, cr3
            z0 = (c3[0] - c0[0], c3[1] - c0[1], c3[2] - c0[2])
            C = (r3[0] + r0[0], r3[1] + r0[1], r3[2] + r0[2])
            e0 = dot(n0, z0)
            de = sum(abs(n0[a_]) * C[a_] + dm[a_] * abs(z0[a_]) + dm[a_] * C[a_] for a_ in range(3))
            return (1 if e0 > 0 else -1) if abs(e0) > de else 0
        def boxes_disjoint(cra, crb):
            (ca, ra), (cb, rb) = cra, crb
            return any(ca[a_] + ra[a_] < cb[a_] - rb[a_] or cb[a_] + rb[a_] < ca[a_] - ra[a_] for a_ in range(3))
        def sep_boxes(bxs1, bxs2, axes):
            for ax in axes:
                if ax == (0, 0, 0):
                    continue
                a0, a1, a2 = abs(ax[0]), abs(ax[1]), abs(ax[2])
                if max(dot(ax, c) + a0 * r[0] + a1 * r[1] + a2 * r[2] for (c, r) in bxs1) < min(dot(ax, c) - a0 * r[0] - a1 * r[1] - a2 * r[2] for (c, r) in bxs2):
                    return True
                if max(dot(ax, c) + a0 * r[0] + a1 * r[1] + a2 * r[2] for (c, r) in bxs2) < min(dot(ax, c) - a0 * r[0] - a1 * r[1] - a2 * r[2] for (c, r) in bxs1):
                    return True
            return False
        def pair_always_clean(i, j):
            ti, tj = T[i], T[j]
            ci, cj = [cr_of(v) for v in ti], [cr_of(v) for v in tj]
            sh = set(ti) & set(tj)
            if len(sh) == 2:
                a_ids = [v for v in ti if v in sh]
                c_id = [v for v in ti if v not in sh][0]; d_id = [v for v in tj if v not in sh][0]
                return orient_const_sign(cr_of(a_ids[0]), cr_of(a_ids[1]), cr_of(c_id), cr_of(d_id)) != 0
            c1, c2 = [x[0] for x in ci], [x[0] for x in cj]
            n1, n2 = cross(sub(c1[1], c1[0]), sub(c1[2], c1[0])), cross(sub(c2[1], c2[0]), sub(c2[2], c2[0]))
            e1 = [sub(c1[(m + 1) % 3], c1[m]) for m in range(3)]; e2 = [sub(c2[(m + 1) % 3], c2[m]) for m in range(3)]
            axes = [(1, 0, 0), (0, 1, 0), (0, 0, 1), n1, n2] + [cross(x, y) for x in e1 for y in e2] + [cross(n1, x) for x in e1] + [cross(n2, y) for y in e2]
            if len(sh) == 0:
                return sep_boxes(ci, cj, axes)
            if len(sh) == 1:
                s_id = next(iter(sh))
                oi = [cr_of(v) for v in ti if v != s_id]; oj = [cr_of(v) for v in tj if v != s_id]
                if not all(boxes_disjoint(cr_of(s_id), x) for x in oi + oj):
                    return False
                return sep_boxes(oi, cj, axes + [cross(sub(oi[1][0], oi[0][0]), n2)]) and sep_boxes(oj, ci, axes + [cross(sub(oj[1][0], oj[0][0]), n1)])
            return False
        for t in tris_chk:
            crs = [cr_of(v) for v in T[t]]
            n0, dm = cross_bound(crs[0], crs[1], crs[2])
            if sum((abs(n0[a_]) + dm[a_]) ** 2 for a_ in range(3)) < lim4_fr:
                return 'infeasible', 'sliver_bound', 0
        for (i, j) in pairs_chk:
            ci, cj = [cr_of(v) for v in T[i]], [cr_of(v) for v in T[j]]
            for ta, tb in ((ci, cj), (cj, ci)):
                if not (boxes_disjoint(ta[0], ta[1]) and boxes_disjoint(ta[1], ta[2]) and boxes_disjoint(ta[0], ta[2])):
                    continue
                for e0_, e1_ in ((0, 1), (1, 2), (2, 0)):
                    sa = orient_const_sign(tb[0], tb[1], tb[2], ta[e0_])
                    if sa == 0 or orient_const_sign(tb[0], tb[1], tb[2], ta[e1_]) != -sa:
                        continue
                    o0 = orient_const_sign(ta[e0_], ta[e1_], tb[0], tb[1])
                    if o0 != 0 and orient_const_sign(ta[e0_], ta[e1_], tb[1], tb[2]) == o0 and orient_const_sign(ta[e0_], ta[e1_], tb[2], tb[0]) == o0:
                        return 'infeasible', 'crossing_bound', 0
        all_multi = [(ms, kind, pl) for (ms, kind, pl) in ncons if len(ms) >= 2]
        multi = [(ms, kind, pl) for (ms, kind, pl) in all_multi if not (kind == 'pair' and pair_always_clean(*pl))]
        order, placed, rem = [], set(), set(movable)
        while rem:
            v = min(rem, key=lambda x: (
                0 if len(full[x]) == 1 else 1,
                0 if placed and any((x in ms) and (ms & placed) for (ms, _, _) in multi) else 1,
                -sum(1 for (ms, _, _) in multi if x in ms and ms <= (placed | {x})),
                len(full[x]), -sum(1 for (ms, _, _) in multi if x in ms), x,
            ))
            order.append(v); placed.add(v); rem.remove(v)
        pio = {v: i for i, v in enumerate(order)}
        at = collections.defaultdict(list)
        for (ms, kind, pl) in multi:
            at[max(ms, key=lambda v: pio[v])].append((kind, pl))
        nodes = [0]
        def bt2(i):
            if i == len(order):
                return not any(violated(kind, pl) for (_, kind, pl) in all_multi)
            v = order[i]
            for cand in full[v]:
                nodes[0] += 1
                if nodes[0] > node_limit:
                    return False
                cur[v] = cand
                if not any(violated(kind, pl) for (kind, pl) in at[v]):
                    if bt2(i + 1):
                        return True
            cur.pop(v, None)
            return False
        found = bt2(0)
        cur.clear()
        if found:
            return 'feasible', None, nodes[0]
        if nodes[0] > node_limit:
            return 'undecided', None, nodes[0]
        return 'infeasible', 'search', nodes[0]

    nc_st, nc_rs, nc_nd = solve_nc(group, rel)
    info['nc'] = nc_st
    if nc_rs:
        info['nc_reason'] = nc_rs
    if nc_nd:
        info['nc_nodes'] = nc_nd
    # Full moved 1-ring check: all triangles incident to `movable` plus dynamically swept box-overlapping neighbours
    if nc_st == 'infeasible':
        info['nc_star'] = 'infeasible'; info['nc_star_reason'] = 'group_nc'
    elif movable:
        star = [t for t in range(len(T)) if any(v in mset for v in T[t])]
        star_set = set(star)
        vlo = {v: tuple(min(p[c] for p in base_full[v]) for c in range(3)) for v in movable}
        vhi = {v: tuple(max(p[c] for p in base_full[v]) for c in range(3)) for v in movable}
        s_bx = {t: (tuple(min((vlo[v][c] if v in mset else pos[v][c]) for v in T[t]) for c in range(3)),
                    tuple(max((vhi[v][c] if v in mset else pos[v][c]) for v in T[t]) for c in range(3))) for t in star}
        glo = tuple(min(s_bx[t][0][c] for t in star) for c in range(3))
        ghi = tuple(max(s_bx[t][1][c] for t in star) for c in range(3))
        bx_all = a['bx']
        near_u = [u for u in range(len(T)) if u not in star_set
                  and bx_all[u][0][0] <= ghi[0] and glo[0] <= bx_all[u][1][0]
                  and bx_all[u][0][1] <= ghi[1] and glo[1] <= bx_all[u][1][1]
                  and bx_all[u][0][2] <= ghi[2] and glo[2] <= bx_all[u][1][2]]
        def ov(b1, b2):
            return b1[0][0] <= b2[1][0] and b2[0][0] <= b1[1][0] and b1[0][1] <= b2[1][1] and b2[0][1] <= b1[1][1] and b1[0][2] <= b2[1][2] and b2[0][2] <= b1[1][2]
        star_rel = set()
        for idx_a, t1 in enumerate(star):
            b1 = s_bx[t1]
            for t2 in star[idx_a + 1:]:
                if ov(b1, s_bx[t2]):
                    star_rel.add((min(t1, t2), max(t1, t2)))
            for u in near_u:
                if ov(b1, bx_all[u]):
                    star_rel.add((min(t1, u), max(t1, u)))
        st2, rs2, nd2 = solve_nc(star, star_rel)
        info['nc_star'] = st2; info['star_triangles'] = len(star)
        if rs2:
            info['nc_star_reason'] = rs2
        if nd2:
            info['nc_star_nodes'] = nd2
    return info

_MP_CTX = None

def _run_group_mp(g):
    d, a, ks, max_mov, nlim = _MP_CTX
    gi = {'size': len(g)}
    nc_ok = star_ok = False
    for k in sorted(ks):
        r = search_group(d, a, g, k, max_mov, nlim)
        if r.get('nc') == 'feasible':
            nc_ok = True
        elif nc_ok and r.get('nc') == 'undecided':
            r['nc'] = 'feasible'; r['nc_reason'] = 'smaller_k'
        if r.get('nc_star') == 'feasible':
            star_ok = True
        elif star_ok and r.get('nc_star') == 'undecided':
            r['nc_star'] = 'feasible'; r['nc_star_reason'] = 'smaller_k'
        gi[f'k{k}'] = r
    return gi

def main():
    global _MP_CTX
    import argparse, concurrent.futures
    ap = argparse.ArgumentParser()
    ap.add_argument('dumps'); ap.add_argument('cases')
    ap.add_argument('--k', default='1,2,4'); ap.add_argument('--max-movable', type=int, default=24)
    ap.add_argument('--node-limit', type=int, default=2_000_000)
    ap.add_argument('--workers', type=int, default=1)
    ap.add_argument('--only', default=None)
    args = ap.parse_args()
    ks = [int(x) for x in args.k.split(',') if x.strip()]
    for fn in sorted(os.listdir(args.dumps)):
        if not fn.endswith('.json') or (args.only and args.only not in fn):
            continue
        t0 = time.time()
        d = load_dump(os.path.join(args.dumps, fn))
        cdir = os.path.join(args.cases, d['case'])
        inputs = load_off(os.path.join(cdir, 'A.off')) + load_off(os.path.join(cdir, 'B.off'))
        a = analyse_dump(d, inputs)
        out = {'dump': fn, 'tris': len(d['T']), 'lib_remaining_intersections': d.get('remaining_intersections'),
               'lib_remaining_degenerate': d.get('remaining_degenerate'), 'own_intersections': len(a['inter']),
               'own_degenerate': len(a['degen'])}
        out['S_terms_all'] = s_terms(d, a)
        out['degenerate_classes'] = collections.Counter(classify_degenerate(d, a, t) for t in a['degen'])
        stuck = sorted({t for p in a['inter'] for t in p} | set(a['degen']))
        gs = groups_of(d['T'], stuck)
        out['groups'] = len(gs)
        out['S_terms_stuck'] = s_terms(d, a, set(stuck)) if stuck else None
        _MP_CTX = (d, a, ks, args.max_movable, args.node_limit)
        if args.workers > 1 and ks and gs:
            with concurrent.futures.ProcessPoolExecutor(max_workers=args.workers) as ex:
                res = list(ex.map(_run_group_mp, gs))
        else:
            res = [_run_group_mp(g) for g in gs] if ks else [{'size': len(g)} for g in gs]
        out['group_results'] = res
        out['seconds'] = round(time.time() - t0, 1)
        print(json.dumps(out, default=str), flush=True)

if __name__ == '__main__':
    main()
