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

def _box_union(b1, b2):
    return ((min(b1[0][0], b2[0][0]), min(b1[0][1], b2[0][1]), min(b1[0][2], b2[0][2])),
            (max(b1[1][0], b2[1][0]), max(b1[1][1], b2[1][1]), max(b1[1][2], b2[1][2])))

def _box_ov(b1, b2):
    return (b1[0][0] <= b2[1][0] and b2[0][0] <= b1[1][0]
            and b1[0][1] <= b2[1][1] and b2[0][1] <= b1[1][1]
            and b1[0][2] <= b2[1][2] and b2[0][2] <= b1[1][2])

def _pts_box(pts):
    return (tuple(min(p[c] for p in pts) for c in range(3)),
            tuple(max(p[c] for p in pts) for c in range(3)))

def _swept_star_pairs(T, bx_all, star, v_boxes):
    """Exact sound superset of all pairs (t1, t2) with t1 in star whose triangle AABBs can overlap under v_boxes."""
    star_set = set(star)
    t_boxes = {}
    all_star_bxs = []
    for t in star:
        a, b, c = T[t]
        bxs = []
        for ba in v_boxes[a]:
            bab = _box_union(ba, ba)
            for bb in v_boxes[b]:
                b2 = _box_union(ba, bb)
                for bc in v_boxes[c]:
                    b3 = _box_union(b2, bc)
                    bxs.append(b3)
        t_boxes[t] = bxs
        all_star_bxs.extend(bxs)
    if not all_star_bxs:
        return set()
    # Global union per-compact-box check: prefilter external triangles against overall union of compact boxes,
    # then refine against each triangle's compact box list (avoids inflating across empty drift gaps).
    glo = tuple(min(b[0][c] for b in all_star_bxs) for c in range(3))
    ghi = tuple(max(b[1][c] for b in all_star_bxs) for c in range(3))
    # Build merged cluster envelopes (up to 16) or check against all_star_bxs via sweep along x.
    # Sweep along x over star compact boxes + external triangles for exact O((N+M) log N) overlap detection.
    events = []
    for idx_t, t in enumerate(star):
        for bx in t_boxes[t]:
            events.append((bx[0][0], 0, t, bx))
    for u in range(len(T)):
        if u in star_set:
            continue
        bx = bx_all[u]
        if bx[0][0] <= ghi[0] and glo[0] <= bx[1][0] and bx[0][1] <= ghi[1] and glo[1] <= bx[1][1] and bx[0][2] <= ghi[2] and glo[2] <= bx[1][2]:
            events.append((bx[0][0], 1, u, bx))
    events.sort(key=lambda e: (e[0], e[1]))
    active_star = []
    active_ext = []
    rel = set()
    for (xlo, kind, tid, bx) in events:
        active_star = [e for e in active_star if e[1][1][0] >= xlo]
        active_ext = [e for e in active_ext if e[1][1][0] >= xlo]
        if kind == 0:
            for (t2, bx2) in active_star:
                if t2 != tid and _box_ov(bx, bx2):
                    rel.add((tid, t2) if tid < t2 else (t2, tid))
            for (u2, bx2) in active_ext:
                if _box_ov(bx, bx2):
                    rel.add((tid, u2) if tid < u2 else (u2, tid))
            active_star.append((tid, bx))
        else:
            for (t2, bx2) in active_star:
                if _box_ov(bx, bx2):
                    rel.add((t2, tid) if t2 < tid else (tid, t2))
            active_ext.append((tid, bx))
    return rel

def _solve_nc_exact(T, pos, lim_num4, lim_den2, lim4_fr, movable, m0set, base_dom, tris_chk, pairs_chk, node_limit):
    """Exact NC solver with exact interval pre-filtering, unary pruning, iterative singleton propagation,
    post-pruning interval bounds, CSP connected-component decomposition, and independent witness verification."""
    mset = set(movable)
    cur = {}
    def p_of(v):
        return cur[v] if v in cur else pos[v]
    def violated(kind, payload):
        if kind == 'pair':
            i, j = payload
            pi = tuple(p_of(v) for v in T[i]); pj = tuple(p_of(v) for v in T[j])
            return pair_defect_d(tuple(Ex.d(p) for p in pi), tuple(Ex.d(p) for p in pj), pi, pj)
        return tri_degen_d(tuple(Ex.d(p_of(v)) for v in T[payload]), lim_num4, lim_den2)

    full = {v: list(base_dom[v]) for v in movable}

    def make_interval_tools():
        """100% exact dyadic-integer interval arithmetic (zero Fraction/gcd overhead) with lazy SAT axes."""
        # Represent each vertex bounding box as (cx, cy, cz, rx, ry, rz, shift) representing
        # center = (cx, cy, cz) / 2^shift, radius = (rx, ry, rz) / 2^shift (exact integers, shift >= 1).
        v_cr = {}
        def cr_of(v):
            r = v_cr.get(v)
            if r is None:
                pts = full[v] if v in mset else [pos[v]]
                ds = [Ex.d(p) for p in pts]
                s = max(d[3] for d in ds)
                # Shift by +1 so midpoint (lo + hi) / 2 and half-width (hi - lo) / 2 are EXACT integers at shift s+1
                s1 = s + 1
                if len(ds) == 1:
                    d0 = ds[0]
                    r = (d0[0] << 1, d0[1] << 1, d0[2] << 1, 0, 0, 0, s1)
                else:
                    xs = [d[0] << (s - d[3]) for d in ds]
                    ys = [d[1] << (s - d[3]) for d in ds]
                    zs = [d[2] << (s - d[3]) for d in ds]
                    x0, x1 = min(xs), max(xs)
                    y0, y1 = min(ys), max(ys)
                    z0, z1 = min(zs), max(zs)
                    r = (x0 + x1, y0 + y1, z0 + z1, x1 - x0, y1 - y0, z1 - z0, s1)
                v_cr[v] = r
            return r

        def align_crs(crs):
            s = max(c[6] for c in crs)
            out = []
            for (cx, cy, cz, rx, ry, rz, cs) in crs:
                sh = s - cs
                if sh:
                    out.append(((cx << sh, cy << sh, cz << sh), (rx << sh, ry << sh, rz << sh)))
                else:
                    out.append(((cx, cy, cz), (rx, ry, rz)))
            return out, s

        def cross_bound_aligned(cr0, cr1, cr2):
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

        def orient_const_sign_aligned(cr0, cr1, cr2, cr3):
            n0, dm = cross_bound_aligned(cr0, cr1, cr2)
            (c0, r0), (c3, r3) = cr0, cr3
            z0 = (c3[0] - c0[0], c3[1] - c0[1], c3[2] - c0[2])
            C = (r3[0] + r0[0], r3[1] + r0[1], r3[2] + r0[2])
            e0 = dot(n0, z0)
            de = (abs(n0[0]) * C[0] + dm[0] * abs(z0[0]) + dm[0] * C[0]
                  + abs(n0[1]) * C[1] + dm[1] * abs(z0[1]) + dm[1] * C[1]
                  + abs(n0[2]) * C[2] + dm[2] * abs(z0[2]) + dm[2] * C[2])
            return (1 if e0 > 0 else -1) if abs(e0) > de else 0

        def boxes_disjoint_aligned(cra, crb):
            (ca, ra), (cb, rb) = cra, crb
            return (ca[0] + ra[0] < cb[0] - rb[0] or cb[0] + rb[0] < ca[0] - ra[0]
                    or ca[1] + ra[1] < cb[1] - rb[1] or cb[1] + rb[1] < ca[1] - ra[1]
                    or ca[2] + ra[2] < cb[2] - rb[2] or cb[2] + rb[2] < ca[2] - ra[2])

        def sep_one_axis(bxs1, bxs2, ax):
            ax0, ax1, ax2 = ax
            if ax0 == 0 and ax1 == 0 and ax2 == 0:
                return False
            a0, a1, a2 = abs(ax0), abs(ax1), abs(ax2)
            max1 = None; min1 = None
            for (c, r) in bxs1:
                v = ax0 * c[0] + ax1 * c[1] + ax2 * c[2]
                rad = a0 * r[0] + a1 * r[1] + a2 * r[2]
                hi = v + rad; lo = v - rad
                if max1 is None or hi > max1: max1 = hi
                if min1 is None or lo < min1: min1 = lo
            max2 = None; min2 = None
            for (c, r) in bxs2:
                v = ax0 * c[0] + ax1 * c[1] + ax2 * c[2]
                rad = a0 * r[0] + a1 * r[1] + a2 * r[2]
                hi = v + rad; lo = v - rad
                if max2 is None or hi > max2: max2 = hi
                if min2 is None or lo < min2: min2 = lo
            return max1 < min2 or max2 < min1

        def sep_boxes_lazy(bxs1, bxs2, c1, c2, extra_axes=None):
            # 1. Coordinate axes first (O(1) integer comparisons)
            for a_ in range(3):
                if (max(c[a_] + r[a_] for (c, r) in bxs1) < min(c[a_] - r[a_] for (c, r) in bxs2)
                        or max(c[a_] + r[a_] for (c, r) in bxs2) < min(c[a_] - r[a_] for (c, r) in bxs1)):
                    return True
            # 2. Face normals n1, n2
            e10 = sub(c1[1], c1[0]); e12 = sub(c1[2], c1[0])
            n1 = cross(e10, e12)
            if sep_one_axis(bxs1, bxs2, n1): return True
            e20 = sub(c2[1], c2[0]); e22 = sub(c2[2], c2[0])
            n2 = cross(e20, e22)
            if sep_one_axis(bxs1, bxs2, n2): return True
            # 3. Extra axes (e.g. shared-vertex opposite edge x normal)
            if extra_axes:
                for ax in extra_axes(n1, n2):
                    if sep_one_axis(bxs1, bxs2, ax): return True
            # 4. Edge-edge cross products
            e1 = (e10, sub(c1[2], c1[1]), sub(c1[0], c1[2]))
            e2 = (e20, sub(c2[2], c2[1]), sub(c2[0], c2[2]))
            for x in e1:
                for y in e2:
                    if sep_one_axis(bxs1, bxs2, cross(x, y)): return True
            # 5. Edge-normal axes
            for x in e1:
                if sep_one_axis(bxs1, bxs2, cross(n1, x)): return True
            for y in e2:
                if sep_one_axis(bxs1, bxs2, cross(n2, y)): return True
            return False

        def pair_always_clean(i, j):
            ti, tj = T[i], T[j]
            sh = set(ti) & set(tj)
            if len(sh) == 2:
                a_ids = [v for v in ti if v in sh]
                c_id = [v for v in ti if v not in sh][0]; d_id = [v for v in tj if v not in sh][0]
                al, _ = align_crs([cr_of(a_ids[0]), cr_of(a_ids[1]), cr_of(c_id), cr_of(d_id)])
                return orient_const_sign_aligned(al[0], al[1], al[2], al[3]) != 0
            if len(sh) == 3:
                return False
            al, _ = align_crs([cr_of(v) for v in ti] + [cr_of(v) for v in tj])
            ci, cj = al[:3], al[3:]
            c1 = [x[0] for x in ci]; c2 = [x[0] for x in cj]
            if len(sh) == 0:
                return sep_boxes_lazy(ci, cj, c1, c2)
            # len(sh) == 1
            s_id = next(iter(sh))
            si = ti.index(s_id); sj = tj.index(s_id)
            s_cr = ci[si]
            oi = [ci[idx_] for idx_ in range(3) if idx_ != si]
            oj = [cj[idx_] for idx_ in range(3) if idx_ != sj]
            if not all(boxes_disjoint_aligned(s_cr, x) for x in oi + oj):
                return False
            d_oi = sub(oi[1][0], oi[0][0])
            d_oj = sub(oj[1][0], oj[0][0])
            return (sep_boxes_lazy(oi, cj, c1, c2, lambda n1, n2: (cross(d_oi, n2),))
                    and sep_boxes_lazy(oj, ci, c1, c2, lambda n1, n2: (cross(d_oj, n1),)))

        def tri_check(t):
            al, s = align_crs([cr_of(v) for v in T[t]])
            n0, dm = cross_bound_aligned(al[0], al[1], al[2])
            # (2*area)^2 = |n|^2 / 2^(4*s); compare |n|^2 * lim_den2 against lim_num4 << (4*s)
            rhs = lim_num4 << (4 * s)
            hi2 = ((abs(n0[0]) + dm[0]) ** 2 + (abs(n0[1]) + dm[1]) ** 2 + (abs(n0[2]) + dm[2]) ** 2) * lim_den2
            if hi2 < rhs:
                return -1  # provably always sliver
            lo0 = max(0, abs(n0[0]) - dm[0]); lo1 = max(0, abs(n0[1]) - dm[1]); lo2 = max(0, abs(n0[2]) - dm[2])
            if (lo0 * lo0 + lo1 * lo1 + lo2 * lo2) * lim_den2 >= rhs:
                return 1   # provably never sliver
            return 0

        def pair_always_crosses(i, j):
            al, _ = align_crs([cr_of(v) for v in T[i]] + [cr_of(v) for v in T[j]])
            ci, cj = al[:3], al[3:]
            for ta, tb in ((ci, cj), (cj, ci)):
                if not (boxes_disjoint_aligned(ta[0], ta[1]) and boxes_disjoint_aligned(ta[1], ta[2]) and boxes_disjoint_aligned(ta[0], ta[2])):
                    continue
                for e0_, e1_ in ((0, 1), (1, 2), (2, 0)):
                    sa = orient_const_sign_aligned(tb[0], tb[1], tb[2], ta[e0_])
                    if sa == 0 or orient_const_sign_aligned(tb[0], tb[1], tb[2], ta[e1_]) != -sa:
                        continue
                    o0 = orient_const_sign_aligned(ta[e0_], ta[e1_], tb[0], tb[1])
                    if (o0 != 0 and orient_const_sign_aligned(ta[e0_], ta[e1_], tb[1], tb[2]) == o0
                            and orient_const_sign_aligned(ta[e0_], ta[e1_], tb[2], tb[0]) == o0):
                        return True
            return False

        return pair_always_clean, tri_check, pair_always_crosses

    # Exact pre-check over base_dom: detect provable slivers FIRST (O(|tris|)), then prune provably-clean pairs
    pair_always_clean0, tri_check0, _ = make_interval_tools()
    active_tris = []
    for t in tris_chk:
        tc = tri_check0(t)
        if tc == -1:
            return 'infeasible', 'sliver_bound', 0, None, {}
        if tc == 0:
            active_tris.append(t)
    active_pairs = []
    for (i, j) in pairs_chk:
        if not pair_always_clean0(i, j):
            active_pairs.append((i, j))

    ncons = [(frozenset(v for v in T[i] + T[j] if v in mset), 'pair', (i, j)) for (i, j) in active_pairs]
    ncons += [(frozenset(v for v in T[t] if v in mset), 'tri', t) for t in active_tris]
    if any(not ms and violated(kind, pl) for (ms, kind, pl) in ncons):
        return 'infeasible', 'fixed', 0, None, {}

    # Unary pruning (group vertices m0 first, early-exit on first empty domain)
    un_by_v = collections.defaultdict(list)
    for (ms, kind, pl) in ncons:
        if len(ms) == 1:
            un_by_v[next(iter(ms))].append((kind, pl))
    ordered_mov = [v for v in movable if v in m0set] + [v for v in movable if v not in m0set]
    for v in ordered_mov:
        un = un_by_v.get(v)
        if un:
            keep = []
            for cand in full[v]:
                cur[v] = cand
                if not any(violated(kind, pl) for (kind, pl) in un):
                    keep.append(cand)
            cur.pop(v, None)
            full[v] = keep
        if not full[v]:
            return 'infeasible', 'unary', 0, None, {
                'empty_unary_m0': 1 if v in m0set else 0,
                'empty_unary_r1': 0 if v in m0set else 1,
            }

    # Exact iterative singleton propagation (if |full[w]| == 1, fix w and prune remaining 1-var constraints)
    fixed_vars = set()
    cons_by_var = collections.defaultdict(list)
    for idx_c, (ms, kind, pl) in enumerate(ncons):
        for v in ms:
            cons_by_var[v].append(idx_c)
    queue = collections.deque([v for v in movable if len(full[v]) == 1])
    while queue:
        w = queue.popleft()
        if w in fixed_vars or not full[w]:
            continue
        fixed_vars.add(w)
        cur[w] = full[w][0]
        for idx_c in cons_by_var[w]:
            ms, kind, pl = ncons[idx_c]
            rem = [x for x in ms if x not in fixed_vars]
            if not rem:
                if violated(kind, pl):
                    cur.clear()
                    return 'infeasible', 'unary_prop', 0, None, {'prop_fixed': len(fixed_vars)}
            elif len(rem) == 1:
                u = rem[0]
                if len(full[u]) > 1:
                    keep = []
                    for cand in full[u]:
                        cur[u] = cand
                        if not violated(kind, pl):
                            keep.append(cand)
                    cur.pop(u, None)
                    full[u] = keep
                    if not full[u]:
                        cur.clear()
                        return 'infeasible', 'unary_prop', 0, None, {
                            'prop_fixed': len(fixed_vars),
                            'empty_prop_m0': 1 if u in m0set else 0,
                            'empty_prop_r1': 0 if u in m0set else 1,
                        }
                    if len(full[u]) == 1:
                        queue.append(u)

    # Tighter exact dyadic-integer interval bounds over surviving domains after unary pruning & singleton propagation
    pair_always_clean, tri_check, pair_always_crosses = make_interval_tools()
    for t in active_tris:
        if tri_check(t) == -1:
            cur.clear()
            return 'infeasible', 'sliver_bound', 0, None, {'prop_fixed': len(fixed_vars)}
    for (i, j) in active_pairs:
        if pair_always_crosses(i, j):
            cur.clear()
            return 'infeasible', 'crossing_bound', 0, None, {'prop_fixed': len(fixed_vars)}

    # Active multi-variable constraints after singleton fixing and interval filtering
    active_multi = []
    for (ms, kind, pl) in ncons:
        ms_act = frozenset(v for v in ms if v not in fixed_vars)
        if not ms_act:
            if violated(kind, pl):
                cur.clear()
                return 'infeasible', 'unary_prop', 0, None, {'prop_fixed': len(fixed_vars)}
            continue
        if kind == 'pair' and pair_always_clean(*pl):
            continue
        if kind == 'tri' and tri_check(pl) == 1:
            continue
        active_multi.append((ms_act, kind, pl))

    # Connected components of active variables linked by active_multi
    active_vars = [v for v in movable if v not in fixed_vars]
    adj = {v: set() for v in active_vars}
    for (ms_act, _, _) in active_multi:
        ml = list(ms_act)
        for idx_a in range(len(ml)):
            for idx_b in range(idx_a + 1, len(ml)):
                adj[ml[idx_a]].add(ml[idx_b])
                adj[ml[idx_b]].add(ml[idx_a])
    seen = set()
    comps = []
    for v in active_vars:
        if v in seen:
            continue
        comp = []
        dq = collections.deque([v]); seen.add(v)
        while dq:
            u = dq.popleft(); comp.append(u)
            for nb in adj[u]:
                if nb not in seen:
                    seen.add(nb); dq.append(nb)
        comps.append(sorted(comp))

    # Map each active_multi constraint to its component
    var_to_ci = {v: ci for ci, comp in enumerate(comps) for v in comp}
    comp_cons = [[] for _ in comps]
    for item in active_multi:
        ms_act = item[0]
        ci = var_to_ci[next(iter(ms_act))]
        comp_cons[ci].append(item)

    # Order components: smallest first so quick infeasibilities exit before burning nodes
    comp_order = sorted(range(len(comps)), key=lambda ci: (len(comps[ci]), len(comp_cons[ci]), comps[ci][0]))
    sol_all = {v: full[v][0] for v in fixed_vars}
    total_nodes = 0
    any_undecided = False
    max_comp = max((len(c) for c in comps if comp_cons[var_to_ci[c[0]]]), default=0)

    for ci in comp_order:
        comp = comps[ci]
        ccons = comp_cons[ci]
        if not ccons:
            for v in comp:
                sol_all[v] = full[v][0]
            continue
        order, placed, rem = [], set(), set(comp)
        while rem:
            v = min(rem, key=lambda x: (
                0 if len(full[x]) == 1 else 1,
                0 if placed and any((x in ms) and (ms & placed) for (ms, _, _) in ccons) else 1,
                -sum(1 for (ms, _, _) in ccons if x in ms and ms <= (placed | {x})),
                len(full[x]), -sum(1 for (ms, _, _) in ccons if x in ms), x,
            ))
            order.append(v); placed.add(v); rem.remove(v)
        pio = {v: i for i, v in enumerate(order)}
        at = collections.defaultdict(list)
        for (ms, kind, pl) in ccons:
            at[max(ms, key=lambda v: pio[v])].append((ms, kind, pl))
        nodes = [0]
        comp_sol = [None]
        def bt_comp(i):
            if i == len(order):
                comp_sol[0] = {v: cur[v] for v in order}
                return True, None
            v = order[i]
            conf = set()
            for cand in full[v]:
                nodes[0] += 1
                if nodes[0] > node_limit:
                    return False, None
                cur[v] = cand
                hit = None
                for (ms, kind, pl) in at[v]:
                    if violated(kind, pl):
                        hit = ms
                        break
                if hit is not None:
                    conf.update(hit)
                    continue
                ok, sub_conf = bt_comp(i + 1)
                if ok:
                    return True, None
                if sub_conf is None:
                    cur.pop(v, None)
                    return False, None
                if v not in sub_conf:
                    cur.pop(v, None)
                    return False, sub_conf
                conf.update(sub_conf)
            cur.pop(v, None)
            conf.discard(v)
            return False, conf
        found, _ = bt_comp(0)
        for v in order:
            cur.pop(v, None)
        total_nodes += nodes[0]
        if found:
            sol_all.update(comp_sol[0])
        elif nodes[0] > node_limit:
            any_undecided = True
        else:
            cur.clear()
            return 'infeasible', 'search', total_nodes, None, {
                'prop_fixed': len(fixed_vars), 'active_vars': len(active_vars), 'max_comp': max_comp
            }

    cur.clear()
    if any_undecided:
        return 'undecided', None, total_nodes, None, {
            'prop_fixed': len(fixed_vars), 'active_vars': len(active_vars), 'max_comp': max_comp
        }

    # Independent exact verification of the complete witness over ALL triangles in tris_chk and pairs in pairs_chk
    cur.update(sol_all)
    for t in tris_chk:
        if violated('tri', t):
            cur.clear()
            raise AssertionError(f'witness failed exact degenerate check on tri {t}')
    for pr in pairs_chk:
        if violated('pair', pr):
            cur.clear()
            raise AssertionError(f'witness failed exact pair check on pair {pr}')
    cur.clear()
    return 'feasible', None, total_nodes, sol_all, {
        'prop_fixed': len(fixed_vars), 'active_vars': len(active_vars), 'max_comp': max_comp
    }

def _solve_nz_exact(V, T, pos, movable, m0set, base_dom, tris_chk, pairs_chk, node_limit):
    """Exact NZ_k solver (all non-zero relevant orient3d signs preserved, no crossing, no collinear tri)
    with incremental unary-first pruning (early exit), singleton propagation, and CSP component decomposition."""
    mset = set(movable)
    full = {v: list(base_dom[v]) for v in movable}
    cur = {}
    def p_of(v):
        return cur[v] if v in cur else pos[v]

    # Collect quadruples split into unary (1 movable) vs multi (>=2 movable), pruning unary incrementally for fast early exit
    seen_q = set()
    multi_q = []
    unary_seen = collections.defaultdict(list)
    for (i, j) in pairs_chk:
        ids = list(dict.fromkeys(T[i] + T[j]))
        if len(ids) < 4:
            continue
        for q in itertools.combinations(ids, 4):
            mv = [v for v in q if v in mset]
            if not mv or q in seen_q:
                continue
            seen_q.add(q)
            es = [V[v]['e'] for v in q]
            if any(e is None for e in es):
                continue
            s0 = orient_s(*es)
            if s0 == 0:
                continue
            if len(mv) == 1:
                v = mv[0]
                keep = []
                for cand in full[v]:
                    cur[v] = cand
                    if orient_d(*[p_of(x) for x in q]) == s0:
                        keep.append(cand)
                cur.pop(v, None)
                full[v] = keep
                if not full[v]:
                    return 'infeasible', 'unary', 0, {
                        'empty_unary_m0': 1 if v in m0set else 0,
                        'empty_unary_r1': 0 if v in m0set else 1,
                    }
            else:
                multi_q.append((frozenset(mv), q, s0))

    qlist = multi_q
    fixed_vars = set()
    by_var = collections.defaultdict(list)
    for idx_c, (ms, q, s0) in enumerate(qlist):
        for v in ms:
            by_var[v].append(idx_c)
    dq = collections.deque([v for v in movable if len(full[v]) == 1])
    while dq:
        w = dq.popleft()
        if w in fixed_vars or not full[w]:
            continue
        fixed_vars.add(w)
        cur[w] = full[w][0]
        for idx_c in by_var[w]:
            ms, q, s0 = qlist[idx_c]
            rem = [x for x in ms if x not in fixed_vars]
            if not rem:
                if orient_d(*[p_of(x) for x in q]) != s0:
                    cur.clear()
                    return 'infeasible', 'unary_prop', 0, {'prop_fixed': len(fixed_vars)}
            elif len(rem) == 1:
                u = rem[0]
                if len(full[u]) > 1:
                    keep = []
                    for cand in full[u]:
                        cur[u] = cand
                        if orient_d(*[p_of(x) for x in q]) == s0:
                            keep.append(cand)
                    cur.pop(u, None)
                    full[u] = keep
                    if not full[u]:
                        cur.clear()
                        return 'infeasible', 'unary_prop', 0, {'prop_fixed': len(fixed_vars)}
                    if len(full[u]) == 1:
                        dq.append(u)

    def tri_collinear(t):
        td = tuple(Ex.d(p_of(v)) for v in T[t])
        s = max(td[0][3], td[1][3], td[2][3])
        tq = tuple((p[0] << (s - p[3]), p[1] << (s - p[3]), p[2] << (s - p[3])) for p in td)
        return area2_q(tq) == 0
    def pair_bad(i, j):
        pi = tuple(p_of(v) for v in T[i]); pj = tuple(p_of(v) for v in T[j])
        return pair_defect_d(tuple(Ex.d(p) for p in pi), tuple(Ex.d(p) for p in pj), pi, pj)

    # Combine orient constraints, non-collinearity, and pair-defect checks into active multi constraints
    all_c = []
    for (ms, q, s0) in qlist:
        ms_act = frozenset(v for v in ms if v not in fixed_vars)
        if not ms_act:
            if orient_d(*[p_of(x) for x in q]) != s0:
                cur.clear(); return 'infeasible', 'unary_prop', 0, {'prop_fixed': len(fixed_vars)}
        else:
            all_c.append((ms_act, 'ord', (q, s0)))
    for t in tris_chk:
        ms_act = frozenset(v for v in T[t] if v in mset and v not in fixed_vars)
        if not ms_act:
            if tri_collinear(t):
                cur.clear(); return 'infeasible', 'collinear_fixed', 0, {'prop_fixed': len(fixed_vars)}
        else:
            all_c.append((ms_act, 'col', t))
    for (i, j) in pairs_chk:
        ms_act = frozenset(v for v in T[i] + T[j] if v in mset and v not in fixed_vars)
        if not ms_act:
            if pair_bad(i, j):
                cur.clear(); return 'infeasible', 'pair_fixed', 0, {'prop_fixed': len(fixed_vars)}
        else:
            all_c.append((ms_act, 'pair', (i, j)))

    def c_viol(kind, pl):
        if kind == 'ord':
            q, s0 = pl
            return orient_d(*[p_of(x) for x in q]) != s0
        if kind == 'col':
            return tri_collinear(pl)
        return pair_bad(*pl)

    active_vars = [v for v in movable if v not in fixed_vars]
    adj = {v: set() for v in active_vars}
    for (ms_act, _, _) in all_c:
        ml = list(ms_act)
        for ia in range(len(ml)):
            for ib in range(ia + 1, len(ml)):
                adj[ml[ia]].add(ml[ib]); adj[ml[ib]].add(ml[ia])
    seen, comps = set(), []
    for v in active_vars:
        if v in seen: continue
        comp, qd = [], collections.deque([v]); seen.add(v)
        while qd:
            u = qd.popleft(); comp.append(u)
            for nb in adj[u]:
                if nb not in seen: seen.add(nb); qd.append(nb)
        comps.append(sorted(comp))
    v2c = {v: ci for ci, comp in enumerate(comps) for v in comp}
    ccons_map = [[] for _ in comps]
    for item in all_c:
        ccons_map[v2c[next(iter(item[0]))]].append(item)
    comp_order = sorted(range(len(comps)), key=lambda ci: (len(comps[ci]), len(ccons_map[ci]), comps[ci][0]))
    total_nodes = 0
    any_undecided = False
    for ci in comp_order:
        comp = comps[ci]; cc = ccons_map[ci]
        if not cc:
            continue
        order = sorted(comp, key=lambda v: (len(full[v]), -sum(1 for (ms, _, _) in cc if v in ms), v))
        pio = {v: i for i, v in enumerate(order)}
        at = collections.defaultdict(list)
        for (ms, kind, pl) in cc:
            at[max(ms, key=lambda v: pio[v])].append((kind, pl))
        nodes = [0]
        def bt_nz(i):
            if i == len(order):
                return True
            v = order[i]
            for cand in full[v]:
                nodes[0] += 1
                if nodes[0] > node_limit:
                    return False
                cur[v] = cand
                if not any(c_viol(kind, pl) for (kind, pl) in at[v]):
                    if bt_nz(i + 1):
                        return True
            cur.pop(v, None)
            return False
        found = bt_nz(0)
        for v in order:
            cur.pop(v, None)
        total_nodes += nodes[0]
        if not found:
            if nodes[0] > node_limit:
                any_undecided = True
            else:
                cur.clear()
                return 'infeasible', 'search', total_nodes, {'prop_fixed': len(fixed_vars)}
    cur.clear()
    if any_undecided:
        return 'undecided', None, total_nodes, {'prop_fixed': len(fixed_vars)}
    return 'feasible', None, total_nodes, {'prop_fixed': len(fixed_vars)}

def search_group_1ring(d, a, group, k, max_movable=24, max_movable_1ring=200, node_limit=50_000, mode='clean', return_witness=False):
    """Joint solve over movable = group u 1-ring (or matched group-only 'm0') on P1's k grid,
    enforcing exact moved validity with _solve_nc_exact.

    Modes:
      - 'm0' (matched group-only NC*_k baseline using identical _solve_nc_exact solver & per-component budget):
        R_1 = empty, M_1 = M_0, star_1 = star(M_0), single pass over box_k(round(v)) with no strict_witness rescue.
      - 'clean' (post-hoc monotonic superset of P1 NC*_k, zero excluded defects):
        excludes from R_1 any vertex whose star(w) \\ star(M_0) already contains a pre-existing
        defect belonging to another stuck group; checks 100% of star(M_0 u R_1_clean) and its
        dynamically swept pairs with ZERO exclusions.
      - 'dnh' (post-hoc monotonic upper bound over full R_1, do-no-harm on 2-ring):
        keeps all R_1 movable; checks 100% of star(M_0) and pairs touching star(M_0), plus all
        previously-clean triangles and pairs in star(M_1) \\ star(M_0) (excluding only pre-existing
        degenerates outside star(M_0) and pre-existing intersecting pairs disjoint from star(M_0)).
      - 'joint' (literal pre-registered star(M_1) with zero exclusions; non-monotonic when another
        stuck group touches R_1):
        keeps all R_1 movable and checks 100% of star(M_1) and its swept pairs with zero exclusions,
        requiring any neighbouring stuck group sharing an R_1 vertex to be cleared simultaneously.
    """
    if mode not in ('m0', 'clean', 'dnh', 'joint'):
        raise ValueError(f'unknown 1-ring mode: {mode}')
    V, T = d['V'], d['T']
    pos, inp, bx_all = a['pos'], a['inp'], a['bx']
    m0 = sorted({v for t in group for v in T[t] if V[v]['e'] is not None and pos[v] not in inp})
    if len(m0) > max_movable:
        res = {'result': 'too_large', 'movable_group': len(m0)}
        return (res, None) if return_witness else res
    m0set = set(m0)
    star0 = [t for t in range(len(T)) if any(v in m0set for v in T[t])]
    star0_set = set(star0)
    r1_all = sorted({v for t in star0 for v in T[t] if V[v]['e'] is not None and pos[v] not in inp} - m0set)
    pre_degen_ext = {t for t in a['degen'] if t not in star0_set}
    pre_inter_ext = {(min(i, j), max(i, j)) for (i, j) in a['inter'] if i not in star0_set and j not in star0_set}
    ext_defect_verts = set()
    for t in pre_degen_ext:
        ext_defect_verts.update(T[t])
    for (i, j) in pre_inter_ext:
        ext_defect_verts.update(T[i])
        ext_defect_verts.update(T[j])
    r1_dirty = [v for v in r1_all if v in ext_defect_verts]
    if mode == 'm0':
        r1 = []
    elif mode == 'clean':
        r1 = [v for v in r1_all if v not in ext_defect_verts]
    else:
        r1 = r1_all
    m1 = sorted(m0set | set(r1))
    m1set = set(m1)
    def rounded(v):
        e = V[v]['e']
        return tuple(float(Fr(e[c], e[3])) for c in range(3))
    offsets = sorted(itertools.product(range(-k, k + 1), repeat=3),
                     key=lambda o: (max(abs(o[0]), abs(o[1]), abs(o[2])), abs(o[0]) + abs(o[1]) + abs(o[2]), o))
    strict_dom = {}
    relax_dom = {}
    r1_drifted = r1_outside_box = 0
    for v in m1:
        r = rounded(v)
        pts = [tuple(ulp_steps(r[c], o[c]) for c in range(3)) for o in offsets]
        strict_dom[v] = pts
        if v in m0set:
            relax_dom[v] = pts
        else:
            if pos[v] != r:
                r1_drifted += 1
            if pos[v] in pts:
                # Put current pos[v] first so non-interfering 1-ring vertices stay put without burning nodes
                relax_dom[v] = [pos[v]] + [p for p in pts if p != pos[v]]
            else:
                r1_outside_box += 1
                relax_dom[v] = [pos[v]] + pts
    info = {
        'mode': mode,
        'movable_group': len(m0),
        'movable_1ring_all': len(r1_all),
        'movable_1ring_dirty': len(r1_dirty),
        'movable_1ring': len(r1),
        'movable_total': len(m1),
        'r1_drifted': r1_drifted,
        'r1_outside_box': r1_outside_box,
    }
    if not m1:
        info['nc_star_1ring'] = 'infeasible'; info['nc_star_1ring_reason'] = 'no_movable'
        info['nc_star_1ring_strict'] = 'infeasible'; info['nc_star_1ring_strict_reason'] = 'no_movable'
        info['nz_1ring'] = 'infeasible'; info['nz_1ring_reason'] = 'no_movable'
        return (info, None) if return_witness else info
    if len(m1) > max_movable_1ring:
        info['result'] = 'too_large_1ring'
        return (info, None) if return_witness else info

    star1 = [t for t in range(len(T)) if any(v in m1set for v in T[t])]
    tris_chk = [t for t in star1 if t not in pre_degen_ext] if mode == 'dnh' else star1
    info['star1_triangles'] = len(star1)
    if mode == 'dnh':
        info['dnh_excluded_tris'] = len(star1) - len(tris_chk)
    lim_num4, lim_den2 = a['lim_num4'], a['lim_den2']
    lim4_fr = 4 * a['area_lim'] * a['area_lim']

    # Strict compact boxes (box_k(round(v)) for all v in m1)
    v_boxes_strict = {v: [(pos[v], pos[v])] for v in range(len(V)) if pos[v] is not None}
    v_boxes_relax = dict(v_boxes_strict)
    for v in m1:
        b_round = _pts_box(strict_dom[v])
        v_boxes_strict[v] = [b_round]
        if v in m0set or pos[v] in strict_dom[v]:
            v_boxes_relax[v] = [b_round]
        else:
            v_boxes_relax[v] = [b_round, (pos[v], pos[v])]

    star1_rel_relax = _swept_star_pairs(T, bx_all, star1, v_boxes_relax)
    if mode == 'dnh' and pre_inter_ext:
        pairs_relax = [p for p in star1_rel_relax if p not in pre_inter_ext]
        info['dnh_excluded_pairs_relax'] = len(star1_rel_relax) - len(pairs_relax)
    else:
        pairs_relax = star1_rel_relax
    info['star1_pairs_relax'] = len(pairs_relax)
    st_r, rs_r, nd_r, sol_r, dg_r = _solve_nc_exact(
        T, pos, lim_num4, lim_den2, lim4_fr, m1, m0set, relax_dom, tris_chk, pairs_relax, node_limit)
    info['nc_star_1ring'] = st_r
    if rs_r: info['nc_star_1ring_reason'] = rs_r
    if nd_r: info['nc_star_1ring_nodes'] = nd_r
    if dg_r: info['nc_star_1ring_diag'] = dg_r
    chosen_sol = sol_r
    if sol_r is not None:
        info['nc_star_1ring_moved_r1'] = sum(1 for v in r1 if sol_r[v] != pos[v])
        info['nc_star_1ring_snapped_r1'] = sum(1 for v in r1 if sol_r[v] != pos[v] and sol_r[v] in strict_dom[v])
        if mode == 'dnh' and r1_dirty:
            info['nc_star_1ring_moved_dirty_r1'] = sum(1 for v in r1_dirty if sol_r[v] != pos[v])

    if mode == 'm0':
        # relax_dom == strict_dom on M_0 alone: no second search pass
        info['star1_pairs_strict'] = len(pairs_relax)
        info['nc_star_1ring_strict'] = st_r
        if rs_r: info['nc_star_1ring_strict_reason'] = rs_r
        if nd_r: info['nc_star_1ring_strict_nodes'] = nd_r
        if dg_r: info['nc_star_1ring_strict_diag'] = dg_r
        pairs_strict = pairs_relax
    else:
        star1_rel_strict = _swept_star_pairs(T, bx_all, star1, v_boxes_strict)
        if mode == 'dnh' and pre_inter_ext:
            pairs_strict = [p for p in star1_rel_strict if p not in pre_inter_ext]
        else:
            pairs_strict = star1_rel_strict
        info['star1_pairs_strict'] = len(pairs_strict)
        st_s, rs_s, nd_s, sol_s, dg_s = _solve_nc_exact(
            T, pos, lim_num4, lim_den2, lim4_fr, m1, m0set, strict_dom, tris_chk, pairs_strict, node_limit)
        info['nc_star_1ring_strict'] = st_s
        if rs_s: info['nc_star_1ring_strict_reason'] = rs_s
        if nd_s: info['nc_star_1ring_strict_nodes'] = nd_s
        if dg_s: info['nc_star_1ring_strict_diag'] = dg_s
        if st_r == 'undecided' and st_s == 'feasible' and sol_s is not None:
            # strict_dom[v] subset relax_dom[v] for all v in m1; verify sol_s against full pairs_relax as well
            for v in m1:
                assert sol_s[v] in relax_dom[v]
            for (i, j) in pairs_relax:
                pi = tuple(sol_s[v] if v in sol_s else pos[v] for v in T[i])
                pj = tuple(sol_s[v] if v in sol_s else pos[v] for v in T[j])
                if pair_defect_d(tuple(Ex.d(p) for p in pi), tuple(Ex.d(p) for p in pj), pi, pj):
                    raise AssertionError(f'strict witness failed exact pair check on pair {(i, j)}')
            info['nc_star_1ring'] = 'feasible'
            info['nc_star_1ring_reason'] = 'strict_witness'
            info['nc_star_1ring_moved_r1'] = sum(1 for v in r1 if sol_s[v] != pos[v])
            info['nc_star_1ring_snapped_r1'] = sum(1 for v in r1 if sol_s[v] != pos[v] and sol_s[v] in strict_dom[v])
            if mode == 'dnh' and r1_dirty:
                info['nc_star_1ring_moved_dirty_r1'] = sum(1 for v in r1_dirty if sol_s[v] != pos[v])
            chosen_sol = sol_s

    st_z, rs_z, nd_z, dg_z = _solve_nz_exact(
        V, T, pos, m1, m0set, strict_dom, tris_chk, pairs_strict, node_limit)
    info['nz_1ring'] = st_z
    if rs_z: info['nz_1ring_reason'] = rs_z
    if nd_z: info['nz_1ring_nodes'] = nd_z
    if dg_z: info['nz_1ring_diag'] = dg_z
    return (info, chosen_sol) if return_witness else info

def compose_witnesses(d, a, gs, group_witnesses):
    """Apply all feasible group witnesses simultaneously to one copy of the mesh and run a full
    global defect check (overlapping_pairs + pair_defect_d + tri_degen_d over ALL mesh triangles),
    plus checks for shared moved vertices, topological and spatial star overlaps, new coincident
    position-key collisions, exact defect-count drop, and collateral star touches on unapplied groups."""
    T, pos, bx_old = d['T'], a['pos'], a['bx']
    applied = sorted(group_witnesses.keys())
    moved_by_g = {gi: {v: p for v, p in group_witnesses[gi].items() if p != pos[v]} for gi in applied}
    dom_by_g = {gi: set(group_witnesses[gi].keys()) for gi in applied}

    # 1. Shared moved vertices & assignment conflicts
    v_owners = collections.defaultdict(list)
    for gi in applied:
        for v, p in moved_by_g[gi].items():
            v_owners[v].append((gi, p))
    shared_moved_same = []
    shared_moved_conflict = []
    for v, owners in sorted(v_owners.items()):
        if len(owners) > 1:
            pts = {p for (_, p) in owners}
            if len(pts) == 1:
                shared_moved_same.append((v, [gi for (gi, _) in owners]))
            else:
                shared_moved_conflict.append((v, [gi for (gi, _) in owners]))

    # 2. Apply all witnesses simultaneously (abort if conflicting assignments)
    pos_new = list(pos)
    if not shared_moved_conflict:
        for gi in applied:
            for v, p in moved_by_g[gi].items():
                pos_new[v] = p

    # 3. Position-key collisions (new coincidences u != v with pos_new[u] == pos_new[v] not present before)
    old_by_p = collections.defaultdict(set)
    new_by_p = collections.defaultdict(set)
    for v, p in enumerate(pos):
        if p is not None:
            old_by_p[p].add(v)
    for v, p in enumerate(pos_new):
        if p is not None:
            new_by_p[p].add(v)
    new_pos_collisions = []
    for p, vs in new_by_p.items():
        if len(vs) > 1:
            for u, w in itertools.combinations(sorted(vs), 2):
                if pos[u] != pos[w]:
                    new_pos_collisions.append((u, w))

    # 4. Topological star overlaps AND spatial AABB star overlaps (before & after move)
    tri_pts_new = [tuple(pos_new[v] for v in t) for t in T]
    bx_new = boxes(tri_pts_new)
    star_dom = {gi: {t for t in range(len(T)) if any(v in dom_by_g[gi] for v in T[t])} for gi in applied}
    star_moved = {gi: {t for t in range(len(T)) if any(v in moved_by_g[gi] for v in T[t])} for gi in applied}
    topo_star_overlaps = []
    spatial_star_overlaps_disjoint = []
    spatial_moved_overlaps_disjoint = []
    for ia, ga in enumerate(applied):
        sa = star_dom[ga]; ma = star_moved[ga]
        ga_bx_old = _pts_box([p for t in sa for p in bx_old[t]]) if sa else None
        ga_bx_new = _pts_box([p for t in sa for p in bx_new[t]]) if sa else None
        for gb in applied[ia + 1:]:
            sb = star_dom[gb]; mb = star_moved[gb]
            sh_t = sa & sb
            if sh_t:
                topo_star_overlaps.append((ga, gb, len(sh_t)))
            else:
                gb_bx_old = _pts_box([p for t in sb for p in bx_old[t]]) if sb else None
                gb_bx_new = _pts_box([p for t in sb for p in bx_new[t]]) if sb else None
                if ga_bx_old and gb_bx_old and (_box_ov(ga_bx_old, gb_bx_old) or _box_ov(ga_bx_new, gb_bx_new)):
                    pair_ov = sum(1 for t1 in sa for t2 in sb if _box_ov(bx_old[t1], bx_old[t2]) or _box_ov(bx_new[t1], bx_new[t2]))
                    if pair_ov:
                        spatial_star_overlaps_disjoint.append((ga, gb, pair_ov))
                    mov_ov = sum(1 for t1 in ma for t2 in mb if _box_ov(bx_old[t1], bx_old[t2]) or _box_ov(bx_new[t1], bx_new[t2]))
                    if mov_ov:
                        spatial_moved_overlaps_disjoint.append((ga, gb, mov_ov))

    # 5. Full global defect verification over ALL triangles of the mesh (identical to analyse_dump)
    td_new = [tuple(Ex.d(p) for p in t) for t in tri_pts_new]
    cand_new = overlapping_pairs(bx_new)
    inter_new = [pr for pr in cand_new if pair_defect_d(td_new[pr[0]], td_new[pr[1]], tri_pts_new[pr[0]], tri_pts_new[pr[1]])]
    degen_new = [i for i in range(len(T)) if tri_degen_d(td_new[i], a['lim_num4'], a['lim_den2'])]

    inter_old_set = {(min(i, j), max(i, j)) for (i, j) in a['inter']}
    inter_new_set = {(min(i, j), max(i, j)) for (i, j) in inter_new}
    degen_old_set = set(a['degen'])
    degen_new_set = set(degen_new)
    applied_group_tris = {t for gi in applied for t in gs[gi]}
    expected_cleared_inter = {(i, j) for (i, j) in inter_old_set if i in applied_group_tris or j in applied_group_tris}
    expected_cleared_degen = {t for t in degen_old_set if t in applied_group_tris}

    stuck_after = sorted({t for p in inter_new for t in p} | degen_new_set)
    groups_after = groups_of(T, stuck_after)

    # 6. Collateral interaction with unapplied stuck groups
    all_moved_verts = set(v_owners.keys())
    all_moved_tris = {t for s in star_moved.values() for t in s}
    unapplied_touched_star0 = []
    unapplied_spatial_touch = []
    for gj, g in enumerate(gs):
        if gj in group_witnesses:
            continue
        g_verts = {v for t in g for v in T[t]}
        s0_j = {t for t in range(len(T)) if any(v in g_verts for v in T[t])}
        touched_v = sorted(v for t in s0_j for v in T[t] if v in all_moved_verts)
        if touched_v:
            unapplied_touched_star0.append((gj, len(set(touched_v))))
        # Check if any moved triangle overlaps a triangle of gj spatially
        if any(_box_ov(bx_new[tm], bx_new[tg]) or _box_ov(bx_old[tm], bx_old[tg]) for tg in g for tm in all_moved_tris):
            unapplied_spatial_touch.append(gj)

    return {
        'applied_groups': applied,
        'applied_count': len(applied),
        'total_moved_vertices': len(all_moved_verts),
        'shared_moved_same': shared_moved_same,
        'shared_moved_conflict': shared_moved_conflict,
        'new_pos_collisions': new_pos_collisions,
        'topo_star_overlaps': topo_star_overlaps,
        'spatial_star_overlaps_disjoint': spatial_star_overlaps_disjoint,
        'spatial_moved_overlaps_disjoint': spatial_moved_overlaps_disjoint,
        'inter_before': len(inter_old_set),
        'inter_after': len(inter_new_set),
        'new_inter_count': len(inter_new_set - inter_old_set),
        'cleared_inter_count': len(inter_old_set - inter_new_set),
        'expected_cleared_inter_count': len(expected_cleared_inter),
        'bonus_cleared_inter_count': len((inter_old_set - inter_new_set) - expected_cleared_inter),
        'missed_expected_inter_count': len(expected_cleared_inter - (inter_old_set - inter_new_set)),
        'degen_before': len(degen_old_set),
        'degen_after': len(degen_new_set),
        'new_degen_count': len(degen_new_set - degen_old_set),
        'cleared_degen_count': len(degen_old_set - degen_new_set),
        'expected_cleared_degen_count': len(expected_cleared_degen),
        'groups_before': len(gs),
        'groups_after': len(groups_after),
        'unapplied_touched_star0_count': len(unapplied_touched_star0),
        'unapplied_touched_star0': unapplied_touched_star0,
        'unapplied_spatial_touch_count': len(unapplied_spatial_touch),
        'unapplied_spatial_touch': unapplied_spatial_touch,
    }

_MP_CTX = None

def _run_group_mp(g):
    d, a, ks, max_mov, nlim, with_1ring, max_mov_1ring, ring1_mode = _MP_CTX
    gi = {'size': len(g)}
    nc_ok = star_ok = r1_ok = r1s_ok = False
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
        if with_1ring:
            r1 = search_group_1ring(d, a, g, k, max_mov, max_mov_1ring, nlim, mode=ring1_mode)
            if r1.get('nc_star_1ring') == 'feasible':
                r1_ok = True
            elif r1_ok and r1.get('nc_star_1ring') == 'undecided':
                r1['nc_star_1ring'] = 'feasible'; r1['nc_star_1ring_reason'] = 'smaller_k'
            if r1.get('nc_star_1ring_strict') == 'feasible':
                r1s_ok = True
            elif r1s_ok and r1.get('nc_star_1ring_strict') == 'undecided':
                r1['nc_star_1ring_strict'] = 'feasible'; r1['nc_star_1ring_strict_reason'] = 'smaller_k'
            r['ring1'] = r1
        gi[f'k{k}'] = r
    return gi

def main():
    global _MP_CTX
    import argparse, concurrent.futures
    ap = argparse.ArgumentParser()
    ap.add_argument('dumps'); ap.add_argument('cases')
    ap.add_argument('--k', default='1,2,4'); ap.add_argument('--max-movable', type=int, default=24)
    ap.add_argument('--max-movable-1ring', type=int, default=200)
    ap.add_argument('--node-limit', type=int, default=2_000_000)
    ap.add_argument('--workers', type=int, default=1)
    ap.add_argument('--only', default=None)
    ap.add_argument('--with-1ring', action='store_true')
    ap.add_argument('--1ring-mode', dest='ring1_mode', choices=('m0', 'clean', 'dnh', 'joint'), default='clean')
    ap.add_argument('--compose-k', type=int, default=None,
                    help='If set, solve all groups at k=compose-k under --1ring-mode and run global compose_witnesses')
    ap.add_argument('--skip-s-terms', action='store_true')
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
        if not args.skip_s_terms:
            out['S_terms_all'] = s_terms(d, a)
        out['degenerate_classes'] = collections.Counter(classify_degenerate(d, a, t) for t in a['degen'])
        stuck = sorted({t for p in a['inter'] for t in p} | set(a['degen']))
        gs = groups_of(d['T'], stuck)
        out['groups'] = len(gs)
        if not args.skip_s_terms:
            out['S_terms_stuck'] = s_terms(d, a, set(stuck)) if stuck else None
        if args.compose_k is not None:
            witnesses = {}
            grs = []
            for gi, g in enumerate(gs):
                info, sol = search_group_1ring(
                    d, a, g, args.compose_k, args.max_movable, args.max_movable_1ring,
                    args.node_limit, mode=args.ring1_mode, return_witness=True)
                grs.append(info)
                if info.get('nc_star_1ring') == 'feasible' and sol is not None:
                    witnesses[gi] = sol
            out['compose_k'] = args.compose_k
            out['compose_mode'] = args.ring1_mode
            out['group_results'] = grs
            out['global_composition'] = compose_witnesses(d, a, gs, witnesses)
        else:
            _MP_CTX = (d, a, ks, args.max_movable, args.node_limit, args.with_1ring, args.max_movable_1ring, args.ring1_mode)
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
