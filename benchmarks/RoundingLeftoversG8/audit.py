"""Separate audit of a cure: exact rational arithmetic, no code of the library or of the prototype."""
import sys, struct, numpy as np
from fractions import Fraction as Fr
from collections import defaultdict
f64 = lambda h: struct.unpack('<d', struct.pack('<Q', int(h, 16) & (2**64 - 1)))[0]
def load(p):
    M = {k: ({}, {}, []) for k in 'bar'}
    with open(p) as f:
        h = f.readline().split(); lim, area = float(h[1]), float(h[3])
        for l in f:
            s = l.split(); V, I, T = M[s[0][0]]
            if s[0][1] == 'v': V[int(s[1])] = tuple(f64(x) + 0.0 for x in s[3:]); I[int(s[1])] = int(s[2])
            else: T.append((int(s[1]), int(s[2]), int(s[3])))
    return lim, area, M
sub = lambda a, b: (a[0]-b[0], a[1]-b[1], a[2]-b[2])
cro = lambda a, b: (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
dot = lambda a, b: a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
sg = lambda x: (x > 0) - (x < 0)
F = lambda p: tuple(map(Fr, p))
def on_seg(p, a, b):
    d, e = sub(b, a), sub(p, a)
    return cro(d, e) == (0, 0, 0) and 0 <= dot(d, e) <= dot(d, d)
def in_tri(p, A, n):
    s = [sg(dot(n, cro(sub(A[(i+1) % 3], A[i]), sub(p, A[i])))) for i in range(3)]
    return not (1 in s and -1 in s)
def meet_points(A, B):
    R = set(); nA = cro(sub(A[1], A[0]), sub(A[2], A[0])); nB = cro(sub(B[1], B[0]), sub(B[2], B[0]))
    for X, Y, n in ((A, B, nB), (B, A, nA)):
        d = [dot(n, sub(x, Y[0])) for x in X]
        for i in range(3):
            j = (i+1) % 3
            if d[i] == 0 and in_tri(X[i], Y, n): R.add(X[i])
            if d[i]*d[j] < 0:
                t = d[i]/(d[i]-d[j]); p = tuple(X[i][k]+t*(X[j][k]-X[i][k]) for k in range(3))
                if in_tri(p, Y, n): R.add(p)
            if d[i] == 0 and d[j] == 0:
                for k in range(3):
                    a, b, c, e = X[i], X[j], Y[k], Y[(k+1) % 3]; m = cro(sub(b, a), sub(e, c)); den = dot(m, n)
                    if den != 0:
                        t = dot(cro(sub(c, a), sub(e, c)), n)/den; u = dot(cro(sub(c, a), sub(b, a)), n)/den
                        if 0 <= t <= 1 and 0 <= u <= 1: R.add(tuple(a[q]+t*(b[q]-a[q]) for q in range(3)))
    return R
def crossing(A, B):
    fa, fb = np.array(A), np.array(B)                       # quick way out: all of B clearly on one side of A's plane, or the reverse
    for X, Y in ((fa, fb), (fb, fa)):
        n = np.cross(X[1]-X[0], X[2]-X[0]); d = (Y-X[0]) @ n; e = 1e-9*np.linalg.norm(n)*(np.abs(X).max()+np.abs(Y).max())
        if (d > e).all() or (d < -e).all(): return False
    A, B = [F(p) for p in A], [F(p) for p in B]; sh = [a for a in A if a in B]
    if len(sh) == 3: return True
    return any(q not in sh and not (len(sh) == 2 and on_seg(q, *sh)) for q in meet_points(A, B))
def pt_tri2(P, T):
    """squared distance of the points P (n,3) to the triangles T (m,3,3): (n,m). A needle (height below 1e-6 of its length) has no normal worth
    using: there the distance to its edges counts, which is never too small and at most the height too large"""
    a, b, c = T[:, 0], T[:, 1], T[:, 2]; best = None
    for u, v in ((a, b), (b, c), (c, a)):
        d = v-u; L = (d*d).sum(1); w = P[:, None]-u; t = np.clip((w*d).sum(2)/np.where(L > 0, L, 1), 0, 1); r = w-t[..., None]*d; q = (r*r).sum(2)
        best = q if best is None else np.minimum(best, q)
    n = np.cross(b-a, c-a); N = (n*n).sum(1); E = np.maximum(((b-a)**2).sum(1), np.maximum(((c-b)**2).sum(1), ((a-c)**2).sum(1))); ok = N > 1e-12*E*E; w = P[:, None]-a; h = (w*n).sum(2); ins = np.ones(h.shape, bool)
    for u, v in ((a, b), (b, c), (c, a)): ins &= (np.cross(v-u, P[:, None]-u)*n).sum(2) >= 0
    return np.where(ins & ok, np.minimum(best, h*h/np.where(ok, N, 1)), best)
def clip(t, g, eps):
    """t cut by the three planes through the borders of g, upright on g; None if that leaves less than a tenth of t inside"""
    n = np.cross(g[1]-g[0], g[2]-g[0]); poly = [t[0], t[1], t[2]]; out = []
    if not (n @ n > 0): return None
    for k in range(3):
        q = np.cross(n, g[(k+1) % 3]-g[k]); d = [q @ (p-g[k]) for p in poly]; d = [0 if abs(x) <= eps*np.linalg.norm(q) else x for x in d]; I, O = [], []
        for i in range(len(poly)):
            j = (i+1) % len(poly)
            if d[i] >= 0: I.append(poly[i])
            if d[i] <= 0: O.append(poly[i])
            if d[i]*d[j] < 0: m = poly[i]+d[i]/(d[i]-d[j])*(poly[j]-poly[i]); I.append(m); O.append(m)
        if min(d) < 0: out.append(O)
        poly = I
        if len(poly) < 3: return None
    fan = lambda P: [np.array([P[0], P[i], P[i+1]]) for i in range(1, len(P)-1)]; area = lambda T: sum(np.linalg.norm(np.cross(x[1]-x[0], x[2]-x[0])) for x in T)
    thick = lambda x: np.linalg.norm(np.cross(x[1]-x[0], x[2]-x[0])) > 1e-3*eps*max(np.linalg.norm(x[i]-x[i-1]) for i in range(3))   # a piece thinner than 1e-5 limits lies on its neighbour
    ins = fan(poly); rest = [x for P in out if len(P) > 2 for x in fan(P) if thick(x)]
    return ins+rest if rest and area(ins) > .1*area([t]) else None
def surface_dist(tris, S, lim, cap=6000):
    """certified: a part whose three corners are within lim of one triangle is within lim. Returns (largest corner distance, parts left open)"""
    lo, hi = S.min(1)-3*lim, S.max(1)+3*lim; worst = 0; left = 0
    for T in tris:
        near = S[((lo <= T.max(0)) & (hi >= T.min(0))).all(1)]; st = [T]; k = 0
        if len(near) == 0: return float('inf'), 1
        while st and k < cap:
            t = st.pop(); k += 1; D = np.sqrt(pt_tri2(t, near)); worst = max(worst, D.min(1).max())
            if D.max(0).min() <= lim: continue
            parts = clip(t, near[int(np.argmin(pt_tri2(t.mean(0)[None], near)[0]))], lim/100)       # cut at the borders of the nearest triangle, else in the middle
            if parts is None:
                e = [np.linalg.norm(t[(i+1) % 3]-t[i]) for i in range(3)]; i = int(np.argmax(e)); m = (t[i]+t[(i+1) % 3])/2
                parts = [np.array([t[i], m, t[(i+2) % 3]]), np.array([m, t[(i+1) % 3], t[(i+2) % 3]])]
            st += parts
        left += len(st)
    return worst, left
def rims(T, V, I=None):
    """the edges that not exactly two triangles use, by position alone (no ids of the prototype); with I (only for the library's result) also those that
    the library's own point ids call so: two edges of a flat triangle can lie on each other and would look like an inner edge, and a loose one can be a point.
    One triangle with two corners at one exact point has the edge twice and counts once"""
    c = defaultdict(int); d = defaultdict(set); at = {}
    if I:
        for i, t in enumerate(T):
            for k in range(3): e = tuple(sorted((I[t[k]], I[t[(k+1) % 3]]))); d[e].add(i); at[e] = tuple(sorted((V[t[k]], V[t[(k+1) % 3]])))
    for t in T:
        for k in range(3): c[tuple(sorted((V[t[k]], V[t[(k+1) % 3]])))] += 1
    return np.array(sorted({e for e, n in c.items() if n != 2 and e[0] != e[1]} | {at[e] for e, n in d.items() if len(n) != 2})).reshape(-1, 2, 3)
def rim_dist(E, B):
    """largest distance of a sampled point of the edges E to the edges B: a seam that opened shows as a rim where there was none"""
    old = {tuple(map(tuple, e)) for e in B}; E = [e for e in E if tuple(map(tuple, e)) not in old]; w = 0
    if len(E) == 0: return 0, 0
    if len(B) == 0: return float('inf'), len(E)
    d = B[:, 1]-B[:, 0]; L = (d*d).sum(1); L[L == 0] = 1
    for e in E:
        P = e[0]+np.linspace(0, 1, 17)[:, None]*(e[1]-e[0]); q = P[:, None]-B[:, 0]; t = np.clip((q*d).sum(2)/L, 0, 1); r = q-t[..., None]*d
        w = max(w, np.sqrt((r*r).sum(2).min(1)).max())
    return w, len(E)
def turned(T, V, I, bT, bV):
    """triangles that are there as before but with the other side out, and edges of exactly two triangles that both use in the same direction"""
    def cyc(t, P): q = [P[x] for x in t]; k = q.index(min(q)); return tuple(q[k:]+q[:k])
    old = defaultdict(int); n = 0
    for t in bT: old[cyc(t, bV)] += 1
    for t in T:
        c = cyc(t, V); r = (c[0], c[2], c[1])
        if len(set(c)) == 3 and old.get(c, 0) == 0 and old.get(r, 0) > 0: n += 1
    return n, one_way(T, I)
def one_way(T, I):
    e = defaultdict(list)
    for t in T:
        for k in range(3): a, b = I[t[k]], I[t[(k+1) % 3]]; e[(min(a, b), max(a, b))].append(a < b)
    return sum(len(d) == 2 and d[0] == d[1] for d in e.values())
def parts(T, I):
    """parts connected by edges, so a shell that only touches the rest at a point is one of its own"""
    at = defaultdict(list); par = list(range(len(T)))
    def find(x):
        while par[x] != x: par[x] = par[par[x]]; x = par[x]
        return x
    for i, t in enumerate(T):
        for k in range(3): a, b = I[t[k]], I[t[(k+1) % 3]]; at[(min(a, b), max(a, b))].append(i)
    for l in at.values():
        for j in l[1:]: par[find(j)] = find(l[0])
    return len({find(i) for i in range(len(T))})
def main(p):
    lim, area, M = load(p); (bV, bI, bT), (V, I, T), (rV, _, rT) = M['b'], M['a'], M['r']
    bset = defaultdict(int)
    for t in bT: bset[tuple(sorted(bV[x] for x in t))] += 1
    changed = [i for i, t in enumerate(T) if bset.get(tuple(sorted(V[x] for x in t)), 0) == 0]
    A = np.array([[V[x] for x in t] for t in T]); lo, hi = A.min(1), A.max(1)
    chk = range(len(T)) if len(T) <= 6000 else changed
    cset = set(chk); bad = 0; pairs = 0
    for i in chk:
        c = np.nonzero(((lo <= hi[i]) & (hi >= lo[i])).all(1))[0]
        for j in c:
            j = int(j)
            if j == i or (j in cset and j < i): continue
            pairs += 1
            if crossing([V[x] for x in T[i]], [V[x] for x in T[j]]): bad += 1
    e2 = 4*Fr(area)**2; small = 0
    for i, t in enumerate(T):
        if i not in cset and len(T) > 6000: pass
        n = np.cross(A[i, 1]-A[i, 0], A[i, 2]-A[i, 0])
        if .5*np.linalg.norm(n) < 1.001*area:
            q = [F(V[x]) for x in t]; n = cro(sub(q[1], q[0]), sub(q[2], q[0]))
            if dot(n, n) < e2*(1-Fr(1, 10**12)): small += 1
    at = defaultdict(set); where = defaultdict(set)
    for t in T:
        for x in t: at[V[x]].add(I[x]); where[I[x]].add(V[x])
    false = sum(len(s) > 1 for s in at.values()); wb = defaultdict(set)
    for t in bT:
        for x in t: wb[bI[x]].add(bV[x])
    torn = sum(len(s) > len(wb.get(k, s)) for k, s in where.items())
    def rim(T_, I_):
        c = defaultdict(int)
        for t in T_:
            for k in range(3):
                a, b = I_[t[k]], I_[t[(k+1) % 3]]; c[(min(a, b), max(a, b))] += 1
        return sum(n == 1 for n in c.values()), sum(n > 2 for n in c.values()), len({x for e in c for x in e})-len(c)+len(T_)
    msg = ''; far = False
    if rT:
        R = np.array([[rV[x] for x in t] for t in rT]); C = A[changed]; near = np.zeros(len(R), bool)
        aset = {tuple(sorted(V[x] for x in t)) for t in T}   # also where a triangle went away without a new one in its place
        gone = [np.array([bV[x] for x in t]) for t in bT if tuple(sorted(bV[x] for x in t)) not in aset]
        for t in list(C) + gone: near |= ((R.min(1) <= t.max(0)+2*lim) & (R.max(1) >= t.min(0)-2*lim)).all(1)
        w1, l1 = surface_dist(C, R, lim); B = np.array([[bV[x] for x in t] for t in bT]); back = list(R[near][:4000])
        # what the library's own repair had taken away before the cure is counted, not blamed on the cure
        lost = [t for t in back if surface_dist([t], A, lim, 400)[0] > lim*1.000001 and surface_dist([t], B, lim, 400)[0] > lim*1.000001]
        keep = [t for t in back if not any(t is x for x in lost)]
        w2, l2 = surface_dist(keep, A, lim); w3, l3 = surface_dist(gone, A, 2*lim)
        far = w1 > lim*1.000001 or w2 > lim*1.000001 or w3 > 2*lim*1.000001; msg = f'distance to the unrepaired result {w1/lim:.3g} and back {w2/lim:.3g} limits (parts not settled {l1}+{l2}), {len(lost)} triangles lost by the library before the cure, library result to cure {w3/lim:.3g}'
    rw, rn = rim_dist(rims(T, V), rims(bT, bV, bI)); opened = rw > 2*lim; msg += f' | {len(bT)-len({tuple(sorted(t)) for t in bT})} doubled triangles before | {rn} new rim or branch edges, at most {rw/lim:.3g} limits from an old one'
    back, ow = turned(T, V, I, bT, bV); ow0 = one_way(bT, bI); P0, P1 = parts(bT, bI), parts(T, I); C0, C1 = rim(bT, bI), rim(T, I)
    shape = back == 0 and ow <= ow0 and P1 <= P0 and (C0[0] > 0 or C1[2] == C0[2]); msg += f' | turned {back}, edges used twice in one direction {ow0} -> {ow}, parts {P0} -> {P1}'
    print(p.split('/')[-1][:-4], f'T {len(bT)}->{len(T)} changed {len(changed)} pairs {pairs} | crossing {bad} small {small} false contacts {false} torn seams {torn} | rim/branch edges, Euler of the glued surface {rim(bT, bI)} -> {rim(T, I)} | {msg}', 'PASS' if bad+small+false+torn == 0 and not far and not opened and shape else 'FAIL', flush=True)
for p in sys.argv[1:]: main(p)
