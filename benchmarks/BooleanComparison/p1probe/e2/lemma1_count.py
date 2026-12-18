#!/usr/bin/env python3
"""Lemma 1 on real dumps: per stuck group, movable vertices whose zero relevant quadruples with three fixed (input)
corners span three independent planes, so SP forces r(v) = v (impossible for a non-double v).
Also counts vertices with rank 1 or 2 (on one input plane / line), where SP still forces a lattice plane / line.
Usage: lemma1_count.py <dump-dir> <case-dir-root> --only <substring>"""
import sys, os, json, itertools, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import e2
from fractions import Fraction as Fr

def rank(vectors):
    rows = [list(v) for v in vectors if any(v)]
    r = 0
    for c in range(3):
        piv = next((i for i in range(r, len(rows)) if rows[i][c] != 0), None)
        if piv is None:
            continue
        rows[r], rows[piv] = rows[piv], rows[r]
        for i in range(len(rows)):
            if i != r and rows[i][c] != 0:
                f = Fr(rows[i][c], 1) / rows[r][c]
                rows[i] = [rows[i][j] - f * rows[r][j] for j in range(3)]
        r += 1
    return r

def main():
    dd, cr = sys.argv[1], sys.argv[2]
    only = sys.argv[sys.argv.index('--only') + 1] if '--only' in sys.argv else None
    for fn in sorted(os.listdir(dd)):
        if not fn.endswith('.json') or (only and only not in fn):
            continue
        d = e2.load_dump(os.path.join(dd, fn))
        cdir = os.path.join(cr, d['case'])
        inputs = e2.load_off(os.path.join(cdir, 'A.off')) + e2.load_off(os.path.join(cdir, 'B.off'))
        a = e2.analyse_dump(d, inputs)
        V, T, pos, inp = d['V'], d['T'], a['pos'], a['inp']
        stuck = sorted({t for p in a['inter'] for t in p} | set(a['degen']))
        gs = e2.groups_of(T, stuck)
        out = collections.Counter()
        for g in gs:
            gset = set(g)
            rel = [(i, j) for (i, j) in a['pairs'] if i in gset or j in gset]
            movable = {v for t in g for v in T[t] if V[v]['e'] is not None and pos[v] not in inp}
            normals = collections.defaultdict(list)
            nondouble = {}
            for v in movable:
                e = V[v]['e']
                nondouble[v] = any(Fr(e[c], e[3]) != Fr(float(Fr(e[c], e[3]))) for c in range(3))
            for (i, j) in rel:
                ids = list(dict.fromkeys(T[i] + T[j]))
                for v in movable & set(ids):
                    others = [x for x in ids if x != v and pos[x] in inp]
                    for tri in itertools.combinations(others, 3):
                        es = [V[x]['e'] for x in tri]
                        if any(x is None for x in es):
                            continue
                        if e2.orient_s(*es, V[v]['e']) == 0:
                            p = [e2.exact_point_q(x) for x in es]
                            n = e2.cross(e2.sub(p[1], p[0]), e2.sub(p[2], p[0]))
                            normals[v].append(n)
            ranks = [rank(normals[v]) if normals[v] else 0 for v in movable if nondouble[v]]
            best = max(ranks) if ranks else -1
            out[f'group_max_rank_{best}'] += 1
            out['nondouble_movable'] += len(ranks)
            for r in ranks:
                out[f'vertex_rank_{r}'] += 1
        print(json.dumps({'dump': fn, 'groups': len(gs), **out}), flush=True)

if __name__ == '__main__':
    main()
