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
    # (d) multi-group overlapping-1-ring case: extends (c) with a second stuck group G1 far in +x whose
    #   vertex W is linked to P by a clean 1-ring bridge triangle T_bridge = (P, W, D), so W in R_1(G0)
    #   touches an external pre-existing crossing (T_g1, W3) that cannot be cleared within k = 1.
    #   Exercises m0 (infeasible), joint (infeasible due to external G1 defect via W), clean (feasible,
    #   freezes W, moves R), dnh (feasible), and global compose_witnesses (0 new defects, exact drop).
    pts_d = list(pts) + [
        ('exact', (20 + Fr(1, 4), Fr(1, 4), Fr(1, 4))),                  # 12 W -> round (20, 0, 0), movable in G1 & R_1(G0)
        ('grid', (10, -2, 6)),                                           # 13 D (fixed bridge corner)
        ('grid', (20, 4, -4)), ('grid', (20, -4, -4)),                   # 14 E1, 15 E2 (fixed, z=-4 -> T_g1 crosses W3 at z=-2)
        ('grid', (16, -6, -2)), ('grid', (24, -6, -2)), ('grid', (20, 6, -2)),  # 16-18 W3 (fixed, z=-2)
    ]
    tris_d = list(tris) + [(0, 12, 13), (12, 14, 15), (16, 17, 18)]
    fixed_d = list(fixed_c) + [13, 14, 15, 16, 17, 18]
    dd, inp_d = make(pts_d, tris_d, fixed_d)
    ad = e2.analyse_dump(dd, inp_d)
    stuck_d = sorted({t for p in ad['inter'] for t in p} | set(ad['degen']))
    gs_d = e2.groups_of(dd['T'], stuck_d)
    assert len(ad['inter']) == 2 and len(gs_d) == 4, f'expected 2 crossings (4 vertex-connected groups), got inter={len(ad["inter"])} gs={len(gs_d)}'
    g0_idx = next(i for i, g in enumerate(gs_d) if 0 in g)
    r_m0 = e2.search_group_1ring(dd, ad, gs_d[g0_idx], 1, mode='m0')
    r_joint = e2.search_group_1ring(dd, ad, gs_d[g0_idx], 1, mode='joint')
    r_clean, sol_clean = e2.search_group_1ring(dd, ad, gs_d[g0_idx], 1, mode='clean', return_witness=True)
    r_dnh, sol_dnh = e2.search_group_1ring(dd, ad, gs_d[g0_idx], 1, mode='dnh', return_witness=True)
    comp_d = e2.compose_witnesses(dd, ad, gs_d, {g0_idx: sol_clean})
    out_d = {
        'case': 'two_groups_shared_1ring',
        'groups': len(gs_d),
        'm0': r_m0['nc_star_1ring'],
        'joint': r_joint['nc_star_1ring'],
        'clean': r_clean['nc_star_1ring'],
        'clean_dirty': r_clean['movable_1ring_dirty'],
        'dnh': r_dnh['nc_star_1ring'],
        'compose': comp_d,
    }
    print(json.dumps(out_d, default=str))
    assert r_m0['nc_star_1ring'] == 'infeasible', 'G0 must fail matched m0'
    assert r_joint['nc_star_1ring'] == 'infeasible', 'G0 must fail joint due to external G1 defect via W'
    assert r_clean['nc_star_1ring'] == 'feasible' and r_clean['movable_1ring_dirty'] == 1, 'G0 must pass clean with 1 frozen dirty R_1 vertex'
    assert r_dnh['nc_star_1ring'] == 'feasible', 'G0 must pass dnh'
    assert comp_d['new_inter_count'] == 0 and comp_d['new_degen_count'] == 0, 'global compose must introduce 0 defects'
    assert comp_d['cleared_inter_count'] == comp_d['expected_cleared_inter_count'] == 1, 'global compose must clear exactly G0'
    assert comp_d['groups_before'] == 4 and comp_d['groups_after'] == 2, 'G1 crossing pair must remain intact'
