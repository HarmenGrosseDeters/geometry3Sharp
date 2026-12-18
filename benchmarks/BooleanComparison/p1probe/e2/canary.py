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

def run_case(name, points, tris, fixed_idx, group, ks=(1, 2, 4), with_1ring=False):
    d, inputs = make(points, tris, fixed_idx)
    a = e2.analyse_dump(d, inputs)
    out = {'case': name, 'exact_intersections_of_rounded': len(a['inter'])}
    for k in ks:
        r = e2.search_group(d, a, group, k)
        if with_1ring:
            r['ring1'] = e2.search_group_1ring(d, a, group, k)
        out[f'k{k}'] = r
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
    # (c) known-gain procedural sandwich requiring a joint 1-ring move:
    #   Group triangle T0 = (P, A1, A2) initially crosses fixed wall W1 (z = -1, y in [-5, -2]) because P rounds to (0, 0, 0)
    #   and A1, A2 lie at z = -2, y = -6; in box_1(round(P)), T0 clears W1 iff z_P' = -1 (NC_1 = feasible).
    #   1-ring triangle T1 = (P, R, B) (clean initially because T1 n {z=0} = {(0,0,0)} outside W2) and 2-ring triangle T2 = (R, B, C)
    #   have movable 1-ring vertex R (round(R) = (0, 8, 1)) and fixed B = (2, 6, 2), C = (4, 10, 2).
    #   Fixed wall W2 lies in z = 0 over y in [3, 6]: when z_P' = -1 and R stays fixed at (0, 8, 1), segment P'-R crosses z = 0
    #   at y = (y_P' + 8)/2 in [3.5, 4.5] inside W2 for all x_P', y_P' in {-1, 0, 1} -> NC*_1(group alone) = infeasible.
    #   Moving P -> (0, -1, -1) and R -> (0, 7, 2) jointly in box_1 shifts T1 n {z=0} to y <= 5/3 < 3 while T2 stays in z = 2 ->
    #   NC*_1_1ring = feasible and NC*_1_1ring_strict = feasible.
    pts = [
        ('exact', (Fr(1, 4), Fr(1, 4), Fr(1, 4))),                # 0 P -> round (0, 0, 0)
        ('grid', (-4, -6, -2)), ('grid', (4, -6, -2)),            # 1 A1, 2 A2 (fixed)
        ('grid', (-6, -5, -1)), ('grid', (6, -5, -1)), ('grid', (0, -2, -1)),   # 3-5 W1 (fixed, z=-1, y in [-5,-2])
        ('exact', (Fr(1, 4), 8 + Fr(1, 4), 1 + Fr(1, 4))),        # 6 R -> round (0, 8, 1) (1-ring movable)
        ('grid', (2, 6, 2)), ('grid', (4, 10, 2)),                # 7 B, 8 C (fixed)
        ('grid', (-5, 3, 0)), ('grid', (5, 3, 0)), ('grid', (0, 6, 0)),         # 9-11 W2 (fixed, z=0, y in [3,6])
    ]
    tris = [(0, 1, 2), (3, 4, 5), (0, 6, 7), (6, 7, 8), (9, 10, 11)]
    fixed_c = [1, 2, 3, 4, 5, 7, 8, 9, 10, 11]
    res_c = run_case('sandwich_1ring_required', pts, tris, fixed_idx=fixed_c, group=[0], ks=(1, 2, 4), with_1ring=True)
    print(json.dumps(res_c, default=str))
    assert res_c['exact_intersections_of_rounded'] == 1, 'only (T0, W1) may intersect initially'
    assert res_c['k1']['nc'] == 'feasible', 'group alone must pass NC_1'
    assert res_c['k1']['nc_star'] == 'infeasible', 'group alone must fail NC*_1 against fixed R'
    assert res_c['k1']['ring1']['nc_star_1ring'] == 'feasible', 'group u 1-ring must pass NC*_1_1ring'
    assert res_c['k1']['ring1']['nc_star_1ring_strict'] == 'feasible', 'group u 1-ring must pass strict NC*_1_1ring'
    assert res_c['k1']['ring1']['nc_star_1ring_moved_r1'] == 1, 'witness must move 1-ring vertex R'
