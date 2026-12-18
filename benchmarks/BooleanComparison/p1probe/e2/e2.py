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
    """exact affine coordinates of doubles as Fractions, cached."""
    cache = {}
    @staticmethod
    def q(p):
        r = Ex.cache.get(p)
        if r is None:
            r = (Fr(p[0]), Fr(p[1]), Fr(p[2])); Ex.cache[p] = r
        return r

def orient_d(a, b, c, d):
    a, b, c, d = Ex.q(a), Ex.q(b), Ex.q(c), Ex.q(d)
    return _orient_affine(a, b, c, d)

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
    """tq, uq: triangles as tuples of exact Fraction points; tid, uid: position keys of corners (shared = same key).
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

def area2_q(t):
    n = cross(sub(t[1], t[0]), sub(t[2], t[0]))
    return dot(n, n)  # (2*area)^2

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
    tq = [tuple(Ex.q(p) for p in t) for t in tri_pts]
    bx = boxes(tri_pts)
    allp = [p for p in pos if p]
    diag = math.dist(tuple(min(p[i] for p in allp) for i in range(3)), tuple(max(p[i] for p in allp) for i in range(3)))
    area_lim = Fr(1e-12) * Fr(diag) * Fr(diag)  # library: area < 1e-12 * D^2 (D: diagonal of the whole mesh)
    # position keys: equal positions count as shared corners (contacts are adjacency by position)
    key = lambda vid: pos[vid]
    cand = overlapping_pairs(bx)
    inter = []
    for (i, j) in cand:
        if pair_defect(tq[i], tq[j], tuple(key(v) for v in T[i]), tuple(key(v) for v in T[j])):
            inter.append((i, j))
    degen = [i for i in range(len(T)) if area2_q(tq[i]) < 4 * area_lim * area_lim]
    return {'diag': diag, 'area_lim': area_lim, 'pairs': cand, 'inter': inter, 'degen': degen, 'tq': tq, 'bx': bx,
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
    dom = {}
    for v in movable:
        r = rounded(v)
        dom[v] = [tuple(ulp_steps(r[c], o[c]) for c in range(3)) for o in itertools.product(range(-k, k + 1), repeat=3)]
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
        def bt(i):
            if i == len(order):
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
            # NC of the found NZ solution on the relevant pairs (crossings from zero terms, degenerate triangles)
            cur.clear(); cur.update(sol[0])
            bad = 0
            for (i, j) in rel:
                ti = tuple(Ex.q(p_of(v)) for v in T[i]); tj = tuple(Ex.q(p_of(v)) for v in T[j])
                if pair_defect(ti, tj, tuple(p_of(v) for v in T[i]), tuple(p_of(v) for v in T[j])):
                    bad += 1
            deg = sum(1 for t in group if area2_q(tuple(Ex.q(p_of(v)) for v in T[t])) < 4 * a['area_lim'] * a['area_lim'])
            info['nz_solution_crossings'] = bad; info['nz_solution_degenerate'] = deg
            cur.clear()
    # ---- NC_k: same domains before NZ pruning; constraint = no pair defect on relevant pairs, no degenerate group
    # triangle. A constraint is checked once all movable vertices it touches are assigned.
    cur.clear()
    full = {v: [tuple(ulp_steps(rounded(v)[c], o[c]) for c in range(3)) for o in itertools.product(range(-k, k + 1), repeat=3)]
            for v in movable}
    lim4 = 4 * a['area_lim'] * a['area_lim']
    ncons = []  # (movable set, kind, payload)
    for (i, j) in rel:
        ncons.append((frozenset(v for v in T[i] + T[j] if v in mset), 'pair', (i, j)))
    for t in group:
        ncons.append((frozenset(v for v in T[t] if v in mset), 'tri', t))
    def violated(kind, payload):
        if kind == 'pair':
            i, j = payload
            ti = tuple(Ex.q(p_of(v)) for v in T[i]); tj = tuple(Ex.q(p_of(v)) for v in T[j])
            return pair_defect(ti, tj, tuple(p_of(v) for v in T[i]), tuple(p_of(v) for v in T[j]))
        return area2_q(tuple(Ex.q(p_of(v)) for v in T[payload])) < lim4
    if any(not ms and violated(kind, pl) for (ms, kind, pl) in ncons):
        info['nc'] = 'infeasible'; info['nc_reason'] = 'fixed'
        return info
    for v in movable:  # unary pruning
        un = [(kind, pl) for (ms, kind, pl) in ncons if ms == frozenset([v])]
        keep = []
        for cand in full[v]:
            cur[v] = cand
            if not any(violated(kind, pl) for (kind, pl) in un):
                keep.append(cand)
        cur.pop(v, None)
        full[v] = keep
    if any(not full[v] for v in movable):
        info['nc'] = 'infeasible'; info['nc_reason'] = 'unary'
        return info
    order = sorted(movable, key=lambda v: len(full[v]))
    pio = {v: i for i, v in enumerate(order)}
    at = collections.defaultdict(list)
    for (ms, kind, pl) in ncons:
        if len(ms) >= 2:
            at[max(ms, key=lambda v: pio[v])].append((kind, pl))
    nodes = [0]
    def bt2(i):
        if i == len(order):
            return True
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
    info['nc_nodes'] = nodes[0]
    info['nc'] = 'feasible' if found else ('undecided' if nodes[0] > node_limit else 'infeasible')
    if not found and nodes[0] <= node_limit:
        info['nc_reason'] = 'search'
    cur.clear()
    return info

def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('dumps'); ap.add_argument('cases')
    ap.add_argument('--k', default='1,2,4'); ap.add_argument('--max-movable', type=int, default=24)
    ap.add_argument('--node-limit', type=int, default=2_000_000)
    ap.add_argument('--only', default=None)
    args = ap.parse_args()
    ks = [int(x) for x in args.k.split(',')]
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
        res = []
        for g in gs:
            gi = {'size': len(g)}
            for k in ks:
                gi[f'k{k}'] = search_group(d, a, g, k, args.max_movable, args.node_limit)
            res.append(gi)
        out['group_results'] = res
        out['seconds'] = round(time.time() - t0, 1)
        print(json.dumps(out, default=str), flush=True)

if __name__ == '__main__':
    main()
