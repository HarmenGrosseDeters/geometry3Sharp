#!/usr/bin/env python3
"""E1 / H-Z3, randomized exact search (replaces the Z3 query, which did not finish within its 3000 s timeout).
Family F2 as in z3_f2.py: T1 = (P1, A0, A1), T2 = (P2, A2, A3), fixed wall W; relevant pairs T1-T2, T1-W, T2-W.
Fixed vertices are grid points (multiples of N), P1 in the open cell around grid point 0, P2 in the cell of `cell2`.
S(q1, q2) = number of relevant quadruples containing P1 or P2 whose sign at (q1, q2) differs from the exact sign
(a zero counts as differing). Looks for: valid exact configuration (no zero quadruple sign, no crossing), S(q0) > 0,
q0 a local minimum under single-vertex moves in the k-box (every such move has S >= S(q0); 'strict' if > ),
and a joint choice in the k-box with S = 0. One hit is a counterexample to "greedy single-vertex descent suffices".
Usage: hz3_random.py seed samples [k]"""
import itertools, json, random, sys, time

N, R = 16, 3

def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def orient(a, b, c, d):
    u, v, w = sub(b, a), sub(c, a), sub(d, a)
    return u[0] * (v[1] * w[2] - v[2] * w[1]) - u[1] * (v[0] * w[2] - v[2] * w[0]) + u[2] * (v[0] * w[1] - v[1] * w[0])

def main():
    seed, samples = int(sys.argv[1]), int(sys.argv[2])
    k = int(sys.argv[3]) if len(sys.argv) > 3 else 1
    rng = random.Random(seed)
    box = list(itertools.product(range(-k, k + 1), repeat=3))
    stats = {'samples': 0, 'valid': 0, 's0_pos': 0, 'local_min': 0, 'strict_local_min': 0, 'hits': 0, 'strict_hits': 0}
    t0 = time.time()
    for _ in range(samples):
        stats['samples'] += 1
        cell2 = rng.choice([(1, 0, 0), (0, 0, 0), (1, 1, 0), (0, 1, 0)])
        gp = lambda: tuple(rng.randint(-R, R) * N for _ in range(3))
        A = [gp() for _ in range(4)]
        Wl = [gp() for _ in range(3)]
        P1 = tuple(rng.randint(1, N // 2 - 1) for _ in range(3))
        P2 = tuple(c * N + rng.randint(-N // 2 + 1, N // 2 - 1) for c in cell2)
        # symbolic triangles: 'P1', 'P2' or fixed points
        T1, T2 = ['P1', A[0], A[1]], ['P2', A[2], A[3]]
        quads, ok = [], True
        for (t, u) in ((T1, T2), (T1, Wl), (T2, Wl)):
            pts = t + u
            for q in itertools.combinations(range(6), 4):
                sel = [pts[i] for i in q]
                ex = [P1 if x == 'P1' else (P2 if x == 'P2' else x) for x in sel]
                e = orient(*ex)
                if e == 0:
                    ok = False; break
                if 'P1' in sel or 'P2' in sel:
                    quads.append((sel, e > 0))
            if not ok:
                break
            # no crossing in the exact configuration: an edge of one crosses the other iff signs say so
            exs = [[P1 if x == 'P1' else (P2 if x == 'P2' else x) for x in tri] for tri in (t, u)]
            for (a, b) in ((exs[0], exs[1]), (exs[1], exs[0])):
                for (i, j) in ((0, 1), (1, 2), (2, 0)):
                    p, q_ = a[i], a[j]
                    s1, s2 = orient(b[0], b[1], b[2], p), orient(b[0], b[1], b[2], q_)
                    if (s1 > 0) != (s2 > 0):
                        o = [orient(p, q_, b[0], b[1]) > 0, orient(p, q_, b[1], b[2]) > 0, orient(p, q_, b[2], b[0]) > 0]
                        if o[0] == o[1] == o[2]:
                            ok = False
            if not ok:
                break
        if not ok:
            continue
        stats['valid'] += 1
        def S(q1, q2):
            n = 0
            for (sel, pos) in quads:
                e = orient(*[q1 if x == 'P1' else (q2 if x == 'P2' else x) for x in sel])
                if e == 0 or (e > 0) != pos:
                    n += 1
            return n
        g0 = (0, 0, 0); g2 = tuple(c * N for c in cell2)
        s0 = S(g0, g2)
        if s0 == 0:
            continue
        stats['s0_pos'] += 1
        moves = [S(tuple(d[i] * N for i in range(3)), g2) for d in box if d != (0, 0, 0)]
        moves += [S(g0, tuple((cell2[i] + d[i]) * N for i in range(3))) for d in box if d != (0, 0, 0)]
        if min(moves) < s0:
            continue
        strict = min(moves) > s0
        stats['local_min'] += 1; stats['strict_local_min'] += strict
        joint = None
        for d1 in box:
            q1 = tuple(d1[i] * N for i in range(3))
            for d2 in box:
                q2 = tuple((cell2[i] + d2[i]) * N for i in range(3))
                if S(q1, q2) == 0:
                    joint = (d1, d2); break
            if joint:
                break
        if joint:
            stats['hits'] += 1; stats['strict_hits'] += strict
            print(json.dumps({'hit': True, 'strict': strict, 's0': s0, 'cell2': cell2, 'P1': P1, 'P2': P2, 'A': A,
                              'W': Wl, 'joint': joint, 'N': N}), flush=True)
    stats['seconds'] = round(time.time() - t0, 1); stats['seed'] = seed; stats['k'] = k
    print(json.dumps(stats), flush=True)

if __name__ == '__main__':
    main()
