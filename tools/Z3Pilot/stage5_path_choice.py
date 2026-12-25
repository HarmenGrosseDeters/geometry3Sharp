"""Which pair path a coplanar plane should take: the Stage 5 proxy path or the legacy join (B2 lever 1, #2293).

A cost model per plane, not a proof about the code: the result does not depend on the path (docs/internal/design/
COPLANAR_REGION_CLIPPING.md 10.2-10.3, every plane that is not certified takes the exact legacy path for all its
triangles). Z3 compares the decision rules against the model: where they disagree, where a rule picks a path that the
model says costs more than a factor of the other, and that the hub gate never does so beyond its margin while the
model's constants stay in their measured band.

Model (one thread, constants from the procedural probes in docs/internal/design/COPLANAR_REGION_CLIPPING.md, "Choosing the pair
path"): a plane of N triangles (of all meshes on it) with S = sum over its triangles of the degrees of their three
corners = sum over its vertices of deg(v)^2.
  legacy  = alpha * S        (box pairs of the self-join: about 18 per triangle on a grid, d^2 around a hub of degree d)
  proxy   = beta * N         (flat-edge scan, E1 certification, region index and walks, per triangle)
with alpha in [0.08, 0.2] us and beta in [8, 15] us. Two meshes on a plane add the coplanar pairs of their overlap, kA and
kB triangles in the common box, to the legacy side: gamma * min(kA, kB) with gamma in [20, 50] us (each overlapping
triangle meets O(1) of the other mesh on a fine tessellation, and the legacy path clips these coplanar pairs in the later
phases, which the certified path does not; measured on overlapping fine boxes and offset plates).

Rules:
  gate(D)  certify iff S >= 3 D N (the mean degree of the plane's corners is D or more); D = 33 (K = S / N = 100).
  gate2    certify iff S + 300 min(kA, kB) >= 100 N: the gate with the overlap term (gamma / alpha ~ 300), for planes of
           two or more meshes; on a plane of one mesh it is the gate.
  r2282    #2282 (master 66a9f14f): one mesh: skip iff N >= 64 and 4 maxDeg < N; two meshes: skip iff max(NA, NB) >= 64,
           both are non-fan (N < 64 or 4 maxDeg < N), the overlap is localized (4 kA < NA or 4 kB < NB) and
           kA kB <= 2 (NA + NB); otherwise certify.
"""
import json
import sys

import z3

ALPHA = (z3.RealVal('0.08'), z3.RealVal('0.2'))
BETA = (z3.RealVal(8), z3.RealVal(15))
GAMMA = (z3.RealVal(20), z3.RealVal(50))
GATE_D = 33
FACTOR = 2


def _band(s, v, lo_hi):
    s.add(v >= lo_hi[0], v <= lo_hi[1])


def single_plane(s):
    """One mesh on the plane: N triangles, a hub of degree d (the largest), S = d^2 + 18 (N - d) + 3 d (the hub's fan
    triangles carry the hub once and two rim corners of degree about 3; the rest is grid-like, 6 per corner)."""
    n, d = z3.Ints('N maxDeg')
    s.add(n >= 4, n <= 10_000_000, d >= 3, d <= n)
    S = d * d + 18 * (n - d) + 6 * d
    return n, d, S


def r2282_single_certifies(n, d):
    return z3.Not(z3.And(n >= 64, 4 * d < n))


def gate_certifies(S, n, D=GATE_D):
    return S >= 3 * D * n


def costs(s, S, n, extra_legacy=0):
    a, b = z3.Reals('alpha beta')
    _band(s, a, ALPHA)
    _band(s, b, BETA)
    return a * z3.ToReal(S) + extra_legacy, b * z3.ToReal(n)


def query(name, build, expect):
    s = z3.Solver()
    s.set('timeout', 20000)
    goal = build(s)
    s.add(goal)
    r = s.check()
    got = 'sat' if r == z3.sat else 'unsat' if r == z3.unsat else 'unknown'
    row = {'name': name, 'expect': expect, 'got': got}
    if r == z3.sat:
        m = s.model()
        row['witness'] = {str(k): str(m[k]) for k in m.decls()}
    return row


def q_single_2282_skips_costly(s):
    # #2282 keeps a plane on the legacy path that the certified path does at least FACTOR times cheaper
    n, d, S = single_plane(s)
    legacy, proxy = costs(s, S, n)
    return z3.And(z3.Not(r2282_single_certifies(n, d)), legacy >= FACTOR * proxy)


def q_single_2282_certifies_costly(s):
    n, d, S = single_plane(s)
    legacy, proxy = costs(s, S, n)
    return z3.And(r2282_single_certifies(n, d), proxy >= FACTOR * legacy)


def q_single_gate_costly(s):
    # the gate picks a path that costs more than 3.1 times the other anywhere in the band (it cannot: at its threshold the
    # ratio is K alpha / beta in [100 * 0.08 / 15, 100 * 0.2 / 8] = [0.53, 2.5], and it falls on the right side away from it)
    n, d, S = single_plane(s)
    legacy, proxy = costs(s, S, n)
    g = gate_certifies(S, n)
    return z3.Or(z3.And(g, proxy >= z3.RealVal('3.1') * legacy), z3.And(z3.Not(g), legacy >= z3.RealVal('3.1') * proxy))


def q_single_disagree(s):
    n, d, S = single_plane(s)
    return gate_certifies(S, n) != r2282_single_certifies(n, d)


def two_planes(s):
    na, nb, ka, kb, da, db = z3.Ints('NA NB kA kB maxDegA maxDegB')
    s.add(na >= 4, nb >= 4, na <= 10_000_000, nb <= 10_000_000, ka >= 0, kb >= 0, ka <= na, kb <= nb,
          da >= 3, db >= 3, da <= na, db <= nb)
    S = da * da + 18 * (na - da) + 6 * da + db * db + 18 * (nb - db) + 6 * db
    return na, nb, ka, kb, da, db, S


def r2282_two_certifies(na, nb, ka, kb, da, db):
    nonfan_a = z3.Or(na < 64, 4 * da < na)
    nonfan_b = z3.Or(nb < 64, 4 * db < nb)
    localized = z3.Or(4 * ka < na, 4 * kb < nb)
    skip = z3.And(z3.Or(na >= 64, nb >= 64), nonfan_a, nonfan_b, localized, ka * kb <= 2 * (na + nb))
    return z3.Not(skip)


def q_two_2282_certifies_costly(s):
    # e.g. two fully overlapping fine boxes: not localized, so certified, though legacy is cheaper
    na, nb, ka, kb, da, db, S = two_planes(s)
    g = z3.Real('gamma')
    _band(s, g, GAMMA)
    legacy, proxy = costs(s, S, na + nb, g * z3.ToReal(z3.If(ka < kb, ka, kb)))
    return z3.And(r2282_two_certifies(na, nb, ka, kb, da, db), proxy >= FACTOR * legacy)


def q_two_gate_skips_costly(s):
    # the gate ignores the coplanar overlap: does it keep a plane on legacy whose coplanar pairs make legacy costlier?
    na, nb, ka, kb, da, db, S = two_planes(s)
    g = z3.Real('gamma')
    _band(s, g, GAMMA)
    legacy, proxy = costs(s, S, na + nb, g * z3.ToReal(z3.If(ka < kb, ka, kb)))
    return z3.And(z3.Not(gate_certifies(S, na + nb)), legacy >= FACTOR * proxy)


def gate2_certifies(S, n, kmin):
    return S + 300 * kmin >= 100 * n


def corners_unsat(name, factor, rule, single=False):
    """For every corner of the (alpha, beta, gamma) band (the costs are linear in each constant, so the largest ratio of
    the two costs is at a corner): is there a plane (free S >= 0, N >= 4, 0 <= kmin <= N) where the rule picks a path
    more than factor times costlier? Linear at a fixed corner (QF_LIA)."""
    import itertools
    worst = []
    for a, b, g in itertools.product(ALPHA, BETA, GAMMA):
        s = z3.Solver()
        s.set('timeout', 20000)
        S, n, k = z3.Ints('S N kmin')
        s.add(S >= 0, n >= 4, k >= 0, k <= n)
        if single:
            s.add(k == 0)
        legacy = a * z3.ToReal(S) + g * z3.ToReal(k)
        proxy = b * z3.ToReal(n)
        c = rule(S, n, k)
        f = z3.RealVal(factor)
        s.add(z3.Or(z3.And(c, proxy >= f * legacy), z3.And(z3.Not(c), legacy >= f * proxy)))
        r = s.check()
        if r != z3.unsat:
            worst.append({'alpha': str(a), 'beta': str(b), 'gamma': str(g), 'got': str(r)})
    return {'name': name, 'expect': 'unsat', 'got': 'unsat' if not worst else 'sat', 'witness': worst}


QUERIES = [
    ('single: #2282 skips a plane the proxy path does >= 2x cheaper', q_single_2282_skips_costly, 'sat'),
    ('single: #2282 certifies a plane legacy does >= 2x cheaper', q_single_2282_certifies_costly, 'sat'),
    ('single: the gate (D = 33) picks a path > 3.1x costlier', q_single_gate_costly, 'unsat'),
    ('single: gate and #2282 disagree', q_single_disagree, 'sat'),
    ('two meshes: #2282 certifies a plane legacy does >= 2x cheaper', q_two_2282_certifies_costly, 'sat'),
    ('two meshes: the gate without the overlap term skips a plane the proxy path does >= 2x cheaper', q_two_gate_skips_costly, 'sat'),
]

CORNER_QUERIES = [
    ('any plane: gate2 (S + 300 kmin >= 100 N) picks a path > 4x costlier at a band corner', '4',
     lambda S, n, k: S + 300 * k >= 100 * n),
    ('one mesh (kmin = 0 on the legacy side too): the gate picks a path > 3.1x costlier at a band corner', '3.1',
     lambda S, n, k: S >= 99 * n, True),
]


def run():
    rows = [query(name, build, expect) for name, build, expect in QUERIES]
    rows.extend(corners_unsat(*q) for q in CORNER_QUERIES)
    return rows


if __name__ == '__main__':
    rows = run()
    print(json.dumps(rows, indent=1))
    sys.exit(0 if all(r['got'] == r['expect'] for r in rows) else 1)
