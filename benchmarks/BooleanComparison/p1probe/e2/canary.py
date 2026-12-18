#!/usr/bin/env python3
"""Canary 3 of the P1 pre-registration: procedural cases with known answers, run through the same E2 search code.
(a) sandwich: a movable exact vertex strictly between two fixed parallel walls one ulp apart (axis-aligned), known answer:
    NZ_k infeasible for every k (pinned by fixed walls).
(b) two exact points inside one grid cell with free room around them, known answer: NZ_1 feasible."""
import sys, os, json
from fractions import Fraction as Fr
sys.path.insert(0, os.path.dirname(__file__))
import e2

U = Fr(1, 2 ** 52)      # ulp in [1, 2)
BASE = Fr(3, 2)

def dpt(i, j, k):
    """grid point base + (i, j, k) ulps (a double triple)."""
    return tuple(float(BASE + c * U) for c in (i, j, k))

def ept(x, y, z):
    """exact point base + (x, y, z) ulps, rational offsets -> homogeneous integer tuple."""
    q = [BASE + Fr(c) * U for c in (x, y, z)]
    den = 1
    for v in q:
        den = den * v.denominator // __import__('math').gcd(den, v.denominator)
    return tuple(int(v * den) for v in q) + (den,)

def make(points, tris, fixed_idx):
    V = []
    for (kind, val) in points:
        if kind == 'grid':
            p = dpt(*val); e = e2.hom_of_double3(p)
        else:
            e = ept(*val); p = tuple(float(Fr(e[c], e[3])) for c in range(3))
        V.append({'p': p, 'e': e})
    d = {'V': V, 'T': [tuple(t) for t in tris]}
    inputs = [V[i]['p'] for i in fixed_idx]
    return d, inputs

def run_case(name, points, tris, fixed_idx, group, ks=(1, 2, 4)):
    d, inputs = make(points, tris, fixed_idx)
    a = e2.analyse_dump(d, inputs)
    out = {'case': name, 'exact_intersections_of_rounded': len(a['inter'])}
    for k in ks:
        out[f'k{k}'] = e2.search_group(d, a, group, k)
    return out

if __name__ == '__main__':
    # (a) sandwich (coordinates in ulps): W1 in z = 0, W2 in z = 1, P = (1/4, 1/4, 1/4), fan (P, A1, A2)
    pts = [('exact', (Fr(1, 4), Fr(1, 4), Fr(1, 4))),          # 0 P
           ('grid', (3, 3, 0)), ('grid', (-3, -3, 1)),            # 1 A1, 2 A2
           ('grid', (-3, -3, 0)), ('grid', (3, 0, 0)), ('grid', (-3, 3, 0)),   # 3-5 W1
           ('grid', (3, -3, 1)), ('grid', (-3, 0, 1)), ('grid', (3, 3, 1))]    # 6-8 W2
    tris = [(0, 1, 2), (3, 4, 5), (6, 7, 8)]
    print(json.dumps(run_case('sandwich', pts, tris, fixed_idx=range(1, 9), group=[0]), default=str))
    # (b) two exact points in one cell, room around: triangles (P1, A, B) and (P2, C, D) far apart otherwise
    pts = [('exact', (Fr(1, 8), Fr(1, 8), Fr(1, 8))), ('exact', (Fr(3, 8), Fr(1, 8), Fr(1, 8))),   # 0 P1, 1 P2 (both round to 0)
           ('grid', (-6, 5, 0)), ('grid', (-6, -5, 0)),       # 2, 3: A, B (P1 fan goes to -x)
           ('grid', (7, 0, 5)), ('grid', (7, 0, -5))]         # 4, 5: C, D (P2 fan goes to +x)
    tris = [(0, 2, 3), (1, 4, 5)]
    print(json.dumps(run_case('two_in_one_cell', pts, tris, fixed_idx=range(2, 6), group=[0, 1]), default=str))
