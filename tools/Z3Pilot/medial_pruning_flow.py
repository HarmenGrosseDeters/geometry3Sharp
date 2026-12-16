"""Pre-registration Z3 probes for carried-volume medial axis / skeleton pruning.

Exact real-arithmetic (QF_NRA / QF_LRA) obligations for G4 Research Track 3
(pre-implementation design phase; no C# library code or source contracts yet).

Models local geometric configurations in exact real arithmetic (no binary64 rounding):
1. Classical non-flow rule counterexamples (SAT): branch length, lambda-MA,
   theta-SMA, multiplicative Scale Axis Transform (SAT), unnormalized volume,
   and unweighted tessellation vertex counts.
2. Counterexamples to the naive 2026-12-12 desk-note rule (SAT): raw FT-inverse
   Voronoi volume on a thick slab keeps bumps of height <= delta; threshold
   d <= delta prunes 3*delta 2D ribs with end caps and ALWAYS prunes 3*delta
   3D cylindrical/square tubes of any length.
3. 2D exclusive carried-depth separation proofs at calibrated threshold delta/2
   (UNSAT + non-vacuity + SAT __control_* mutants): triangular bumps (any apex
   offset), rectangular ribs (t >= 3*delta, L >= delta), corner/fillet wedges.
4. 3D exclusive carried-depth & dimensionality bounds (UNSAT + non-vacuity + SAT
   __control_* mutants): 3D ridge bumps, 3D tubes (t >= 3*delta, L >= 2*delta vs
   short L <= delta transition), and proof that naive threshold delta ALWAYS
   prunes every 3*delta 3D tube.
5. Flow invariants (UNSAT + non-vacuity + SAT __control_* mutants): 2^k scaling
   invariance, bottom-up Kirchhoff flow conservation & parent dominance, face
   subdivision invariance, and simple-leaf cycle guard preserving beta_1 = 1.
6. Symmetric exact-tie witness (SAT): concrete rational 3D tube hitting
   d_excl == delta/2 identically (relevant to frame-dependent float ties).
"""
import argparse
from pathlib import Path
import sys

import z3

from check_pilot_obligations import check_expr, collect


def obligations():
    out = []

    # ---- Family 1: Classical non-flow rule counterexamples (SAT) ----
    # 1a. Branch length keeps h <= delta needle noise spike, drops t >= 3*delta short thick stub.
    # 2D stub [0, t] x [0, L] with t >= 2*L has corner bisector length L*sqrt(2);
    # spike of base w, height h has spine length h and exclusive area (w*h)/2 over 2*sqrt((w/2)^2 + h^2).
    # Exact polynomial form without sqrt: w^2*h^2 < delta^2*(w^2 + 4*h^2) <=> V_spike/(2*s1) < delta/2.
    delta, w, h, t, L, tau_len = z3.Reals('f1a_delta f1a_w f1a_h f1a_t f1a_L f1a_tau_len')
    out.append((
        'cex_length_keeps_noise_spike_drops_thick_stub',
        [
            delta > 0, w > 0, h > 0, h <= delta,
            t >= 3 * delta, L > 0, t >= 2 * L, tau_len > 0,
        ],
        z3.And(
            h > tau_len,
            2 * L * L < tau_len * tau_len,
            t * L > (delta / 2) * (2 * L + t),
            w * w * h * h < delta * delta * (w * w + 4 * h * h),
        ),
        'sat',
    ))

    # 1b. lambda-MA (smallest enclosing ball of contacts >= lam) drops long thin rib (t >= 3*delta, L >= 10*delta),
    # while keeping noise bump root on a thicker slab (half-thickness R, root circumradius^2 > R^2/2).
    delta, w, h, t, L, R, lam = z3.Reals('f1b_delta f1b_w f1b_h f1b_t f1b_L f1b_R f1b_lam')
    out.append((
        'cex_lambda_ma_drops_long_thin_rib',
        [
            delta > 0, w > 0, h > 0, h <= delta,
            t >= 3 * delta, L >= 10 * delta, R > t, lam > 0,
        ],
        z3.And(
            t / 2 < lam,
            2 * lam * lam < R * R,
            t * L > (delta / 2) * (2 * L + t),
            w * w * h * h < delta * delta * (w * w + 4 * h * h),
        ),
        'sat',
    ))

    # 1c. theta-SMA (Foskey 2003 separation angle > theta_0; c0 = cos(theta_0/2) <= 1/2 means theta_0 >= 120 deg)
    # keeps sharp needle spike (cos^2(theta_spike/2) < c0^2) while dropping 5*delta 90-deg fillet wedge
    # (cos^2(45 deg) = 1/2 > c0^2; conservative exclusive area V >= (1/5)*s^2 over footprint 2*s).
    delta, w, h, s_fil, c0 = z3.Reals('f1c_delta f1c_w f1c_h f1c_s_fil f1c_c0')
    out.append((
        'cex_theta_sma_keeps_needle_noise_spike',
        [
            delta > 0, w > 0, h > 0, h <= delta,
            s_fil >= 5 * delta, c0 > 0, 2 * c0 <= 1,
        ],
        z3.And(
            w * w < c0 * c0 * (w * w + 4 * h * h),
            w * w * h * h < delta * delta * (w * w + 4 * h * h),
            2 * c0 * c0 < 1,
            2 * (s_fil * s_fil / 5) > delta * (2 * s_fil),
        ),
        'sat',
    ))

    # 1d. Multiplicative Scale Axis Transform (1 < scale_s <= 1.5) swallows a 3*delta 3D fin near a thick body ball R.
    delta, scale_s, R, t, L = z3.Reals('f1d_delta f1d_s f1d_R f1d_t f1d_L')
    out.append((
        'cex_sat_swallows_thin_fin_near_thick_body',
        [delta > 0, scale_s > 1, scale_s <= z3.Q(3, 2), R > 0, t >= 3 * delta, L >= 2 * delta],
        z3.And(
            scale_s * R >= R + L + scale_s * (t / 2),
            t * L > (delta / 2) * (4 * L + t),
        ),
        'sat',
    ))

    # 1e. Unnormalized raw volume rule V <= V0 flips under 2^1 uniform scaling; d_excl <= alpha*delta does not.
    delta, V, A, V0, alpha = z3.Reals('f1e_delta f1e_V f1e_A f1e_V0 f1e_alpha')
    out.append((
        'cex_unnormalized_volume_fails_2k_scaling',
        [delta > 0, V > 0, A > 0, V0 > 0, alpha > 0],
        z3.And(
            V <= V0,
            8 * V > V0,
            V <= alpha * delta * A,
            8 * V <= alpha * (2 * delta) * (4 * A),
        ),
        'sat',
    ))

    # 1f. Unweighted tessellation vertex count reverses true carried-depth branch order under mesh refinement.
    V1, A1, V2, A2, rho1, rho2 = z3.Reals('f1f_V1 f1f_A1 f1f_V2 f1f_A2 f1f_rho1 f1f_rho2')
    out.append((
        'cex_tessellation_vertex_count_bias',
        [V1 > 0, A1 > 0, V2 > 0, A2 > 0, rho1 > 0, rho2 > rho1],
        z3.And(
            V1 * A2 > V2 * A1,
            rho2 * A2 > rho1 * A1,
        ),
        'sat',
    ))

    # ---- Family 2: Counterexamples refuting 2026-12-12 desk-note naive rule (SAT) ----
    # 2a. Raw FT-inverse Voronoi volume on a thick slab of thickness T claims depth Theta(T) > delta
    # for a shallow mesa bump of height h <= delta (and width w > 2*(T+h) so center band hits bump top first).
    delta, w, h, T = z3.Reals('f2a_delta f2a_w f2a_h f2a_T')
    V_vor_lb = w * (T + h) / 4
    A_bump = w + 2 * h
    out.append((
        'cex_voronoi_volume_keeps_shallow_bump_on_thick_slab',
        [delta > 0, h > 0, h <= delta, T > 0, w > 2 * (T + h)],
        z3.And(
            V_vor_lb > delta * A_bump,
            w * h <= delta * A_bump,
        ),
        'sat',
    ))

    # 2b. Desk-note threshold d <= delta prunes a 2D square rib of width t = 3*delta, L = 3*delta when end cap counts.
    delta, t, L = z3.Reals('f2b_delta f2b_t f2b_L')
    out.append((
        'cex_desk_note_2d_threshold_delta_prunes_3delta_square_rib',
        [delta > 0, t == 3 * delta, L >= 3 * delta],
        t * L <= delta * (2 * L + t),
        'sat',
    ))

    # 2c. Desk-note threshold d <= delta prunes a long 3D tube of diameter/width t = 3*delta, L >= 10*delta.
    delta, t, L = z3.Reals('f2c_delta f2c_t f2c_L')
    out.append((
        'cex_desk_note_3d_tube_pruned_at_delta',
        [delta > 0, t == 3 * delta, L >= 10 * delta],
        t * L < delta * (4 * L + t),
        'sat',
    ))

    # ---- Family 3: 2D exclusive carried-depth separation proofs at delta/2 (UNSAT + mutants) ----
    # 3a. 2D triangular bump (arbitrary apex offset a in R): V = (w*h)/2, A = s1 + s2 => d_excl < delta/2.
    delta, w, h, a, s1, s2 = z3.Reals('f3a_delta f3a_w f3a_h f3a_a f3a_s1 f3a_s2')
    tri2_prem = [
        delta > 0, w > 0, h > 0, h <= delta,
        s1 > 0, s2 > 0,
        s1 * s1 == a * a + h * h,
        s2 * s2 == (w - a) * (w - a) + h * h,
    ]
    out.append((
        'f3a_2d_triangular_bump_premises_sat',
        [],
        z3.And(*tri2_prem, a < 0),
        'sat',
    ))
    out.append((
        'unsat_2d_triangular_bump_below_half_delta',
        tri2_prem,
        (w * h / 2) >= (delta / 2) * (s1 + s2),
        'unsat',
    ))
    out.append((
        '__control_2d_triangular_bump_tight_049',
        tri2_prem,
        (w * h / 2) >= (z3.Q(49, 100) * delta) * (s1 + s2),
        'sat',
    ))

    # 3b. 2D rectangular rib (t >= 3*delta, L >= delta): d_excl = t*L / (2*L + t) > delta/2.
    delta, t, L = z3.Reals('f3b_delta f3b_t f3b_L')
    rib2_prem = [delta > 0, t >= 3 * delta, L >= delta]
    out.append((
        'f3b_2d_rectangular_rib_premises_sat',
        [],
        z3.And(*rib2_prem),
        'sat',
    ))
    out.append((
        'unsat_2d_rectangular_rib_kept_above_half_delta',
        rib2_prem,
        t * L <= (delta / 2) * (2 * L + t),
        'unsat',
    ))
    out.append((
        '__control_2d_rectangular_rib_short_stub',
        [delta > 0, t >= 3 * delta, L > 0],
        t * L <= (delta / 2) * (2 * L + t),
        'sat',
    ))

    # 3c. 2D 90-degree corner/fillet wedge of leg s: exclusive area (1 - pi/4)*s^2, footprint 2*s.
    delta, s_cor, pi_r = z3.Reals('f3c_delta f3c_s f3c_pi')
    cor_prem = [delta > 0, s_cor > 0, pi_r > z3.Q(314, 100), pi_r < z3.Q(315, 100)]
    V_cor = s_cor * s_cor * (1 - pi_r / 4)
    A_cor = 2 * s_cor
    out.append((
        'f3c_2d_corner_fillet_premises_sat',
        [],
        z3.And(*cor_prem, s_cor <= delta),
        'sat',
    ))
    out.append((
        'f3c_2d_corner_fillet_large_premises_sat',
        [],
        z3.And(*cor_prem, s_cor >= 5 * delta),
        'sat',
    ))
    out.append((
        'unsat_2d_corner_fillet_small_pruned',
        cor_prem + [s_cor <= delta],
        V_cor >= (delta / 2) * A_cor,
        'unsat',
    ))
    out.append((
        'unsat_2d_corner_fillet_large_kept',
        cor_prem + [s_cor >= 5 * delta],
        V_cor <= (delta / 2) * A_cor,
        'unsat',
    ))
    out.append((
        '__control_2d_corner_fillet_mid_band',
        cor_prem + [s_cor > delta, s_cor < 5 * delta],
        V_cor >= (delta / 2) * A_cor,
        'sat',
    ))

    # ---- Family 4: 3D exclusive carried-depth & dimensionality bounds (UNSAT + mutants) ----
    # 4a. 3D prismatic ridge bump (height h <= delta, any apex offset a in R, non-negative end caps A_end >= 0).
    delta, w, L, h, a, s1, s2, A_end = z3.Reals(
        'f4a_delta f4a_w f4a_L f4a_h f4a_a f4a_s1 f4a_s2 f4a_A_end'
    )
    ridge3_prem = [
        delta > 0, w > 0, L > 0, h > 0, h <= delta, A_end >= 0,
        s1 > 0, s2 > 0,
        s1 * s1 == a * a + h * h,
        s2 * s2 == (w - a) * (w - a) + h * h,
    ]
    out.append((
        'f4a_3d_ridge_bump_premises_sat',
        [],
        z3.And(*ridge3_prem),
        'sat',
    ))
    out.append((
        'unsat_3d_ridge_bump_below_half_delta',
        ridge3_prem,
        (w * h * L / 2) >= (delta / 2) * ((s1 + s2) * L + A_end),
        'unsat',
    ))
    out.append((
        '__control_3d_ridge_bump_tight_049',
        ridge3_prem,
        (w * h * L / 2) >= (z3.Q(49, 100) * delta) * ((s1 + s2) * L + A_end),
        'sat',
    ))

    # 4b. 3D square/circular tube (pi/4 factor cancels cleanly in both volume and footprint):
    # width/diameter t >= 3*delta, L >= 2*delta => d_excl = t*L / (4*L + t) > delta/2.
    delta, t, L = z3.Reals('f4b_delta f4b_t f4b_L')
    tube3_prem = [delta > 0, t >= 3 * delta, L >= 2 * delta]
    out.append((
        'f4b_3d_tube_premises_sat',
        [],
        z3.And(*tube3_prem),
        'sat',
    ))
    out.append((
        'unsat_3d_tube_3delta_len_2delta_above_half_delta',
        tube3_prem,
        t * L <= (delta / 2) * (4 * L + t),
        'unsat',
    ))
    out.append((
        '__control_3d_tube_short_stub_1delta',
        [delta > 0, t >= 3 * delta, L > 0, L <= delta],
        t * L <= (delta / 2) * (4 * L + t),
        'sat',
    ))

    # 4c. Universal desk-note defect proof: threshold d <= delta ALWAYS prunes EVERY 3*delta 3D tube.
    delta, t, L = z3.Reals('f4c_delta f4c_t f4c_L')
    desk3_prem = [delta > 0, t == 3 * delta, L > 0]
    out.append((
        'f4c_desk_note_defect_premises_sat',
        [],
        z3.And(*desk3_prem),
        'sat',
    ))
    out.append((
        'unsat_desk_note_always_prunes_3delta_3d_tube',
        desk3_prem,
        t * L >= delta * (4 * L + t),
        'unsat',
    ))
    out.append((
        '__control_desk_note_3d_tube_above_4delta',
        [delta > 0, t >= 5 * delta, L > 0],
        t * L >= delta * (4 * L + t),
        'sat',
    ))

    # ---- Family 5: Kirchhoff flow, 2^k scaling, subdivision invariance & cycle guard (UNSAT + mutants) ----
    # 5a. Uniform scale s > 0 preserves carried-depth predicate (V <= alpha*delta*A).
    V, A, delta, alpha, scale_s = z3.Reals('f5a_V f5a_A f5a_delta f5a_alpha f5a_s')
    scale_prem = [V > 0, A > 0, delta > 0, alpha > 0, scale_s > 0]
    Vp = (scale_s ** 3) * V
    Ap = (scale_s ** 2) * A
    deltap = scale_s * delta
    out.append((
        'f5a_2k_scaling_premises_sat',
        [],
        z3.And(*scale_prem, V <= alpha * delta * A),
        'sat',
    ))
    out.append((
        'unsat_2k_scaling_invariance_carried_depth',
        scale_prem,
        z3.Xor(V <= alpha * delta * A, Vp <= alpha * deltap * Ap),
        'unsat',
    ))
    out.append((
        '__control_unscaled_threshold_2k_mutant',
        scale_prem,
        z3.Xor(V <= alpha * delta * A, Vp <= alpha * delta * Ap),
        'sat',
    ))

    # 5b. Bottom-up Kirchhoff flow conservation on a junction tree with non-negative exclusive volumes.
    v1, v2, vp, vr, leak = z3.Reals('f5b_v1 f5b_v2 f5b_vp f5b_vr f5b_leak')
    kirch_prem = [v1 >= 0, v2 >= 0, vp >= 0, vr >= 0, leak == 0]
    Q1 = v1
    Q2 = v2
    Qp = vp + Q1 + Q2 - leak
    Qr = vr + Qp
    out.append((
        'f5b_kirchhoff_premises_sat',
        [],
        z3.And(*kirch_prem, v1 > 0, v2 > 0),
        'sat',
    ))
    out.append((
        'unsat_kirchhoff_monotone_accumulation',
        kirch_prem,
        z3.Or(Qp < Q1, Qp < Q2, Qr != vr + vp + v1 + v2),
        'unsat',
    ))
    out.append((
        '__control_kirchhoff_leak_mutant',
        [v1 >= 0, v2 >= 0, vp >= 0, vr >= 0, leak > 0],
        Qp < Q1,
        'sat',
    ))

    # 5c. Subdivision invariance of footprint-weighted carried depth vs unweighted segment mean failure.
    V1, A1, V2, A2, V_tot, A_tot, tau = z3.Reals('f5c_V1 f5c_A1 f5c_V2 f5c_A2 f5c_V f5c_A f5c_tau')
    sub_prem = [V1 >= 0, V2 >= 0, A1 > 0, A2 > 0, tau > 0, V_tot == V1 + V2, A_tot == A1 + A2]
    out.append((
        'f5c_subdivision_premises_sat',
        [],
        z3.And(*sub_prem, V1 * A2 != V2 * A1),
        'sat',
    ))
    out.append((
        'unsat_carried_depth_subdivision_invariance',
        sub_prem,
        z3.Xor(V_tot <= tau * A_tot, (V1 + V2) <= tau * (A1 + A2)),
        'unsat',
    ))
    out.append((
        '__control_unweighted_mean_subdivision_mutant',
        sub_prem,
        z3.Xor(V_tot <= tau * A_tot, V1 * A2 + V2 * A1 <= 2 * tau * A1 * A2),
        'sat',
    ))

    # 5d. Cycle guard preserving beta_1 = 1 on a 3-edge loop {e01, e12, e20} + 1 leaf {e23}.
    # Small edges: each edge has depth indicator keep_by_score[i] (False => candidate for pruning).
    # Simple-leaf guard: non-leaf edges (here {e01, e12, e20} even after dropping leaf e23) are NOT simple-leaf removable.
    prune_req = [z3.Bool(f'f5d_req_drop_{i}') for i in range(4)]
    is_leaf = [z3.BoolVal(False), z3.BoolVal(False), z3.BoolVal(False), z3.BoolVal(True)]
    dropped = [z3.And(prune_req[i], is_leaf[i]) for i in range(4)]
    # Graph starts with V=4, E=4, 1 component (beta_1 = 4 - 4 + 1 = 1).
    # Deleting the degree-1 leaf e23 removes 1 edge and 1 vertex (degree-1 endpoint 3).
    # Any cycle edge dropped without a degree-1 endpoint removes 1 edge and 0 vertices, lowering beta_1.
    v_rem = z3.If(dropped[3], 3, 4)
    e_rem = sum(z3.If(dropped[i], 0, 1) for i in range(4))
    beta1_guarded = e_rem - v_rem + 1
    out.append((
        'f5d_cycle_guard_premises_sat',
        [],
        z3.And(prune_req[0], prune_req[1], prune_req[2], prune_req[3]),
        'sat',
    ))
    out.append((
        'unsat_cycle_guard_preserves_handle',
        [],
        z3.And(z3.Or(*prune_req), beta1_guarded != 1),
        'unsat',
    ))
    # Controlled mutant: disable the simple-leaf guard so low-depth cycle edges drop too.
    e_unguarded = sum(z3.If(prune_req[i], 0, 1) for i in range(4))
    v_unguarded = z3.If(prune_req[3], 3, 4)
    beta1_unguarded = e_unguarded - v_unguarded + 1
    out.append((
        '__control_unguarded_threshold_breaks_handle',
        [],
        z3.And(z3.Or(*prune_req), beta1_unguarded != 1),
        'sat',
    ))

    # ---- Family 6: Symmetric exact-tie witness (SAT) ----
    # Exact tie d_excl == delta/2 on a regular 3D tube (t >= 3*delta, e.g. t = 3*delta, L = (3/2)*delta).
    delta, t, L = z3.Reals('f6_delta f6_t f6_L')
    out.append((
        'sat_exact_threshold_tie_on_symmetric_3d_tube',
        [delta > 0, t >= 3 * delta, L > 0],
        2 * t * L == delta * (4 * L + t),
        'sat',
    ))

    return out


def _to_exact_value(val):
    if isinstance(val, z3.RatNumRef):
        return str(val.as_fraction())
    if z3.is_true(val):
        return True
    if z3.is_false(val):
        return False
    return str(val)


def extract_witnesses(timeout_ms=10000, skipped_unknown=None):
    """Solve each SAT counterexample and symmetric-tie obligation for concrete witnesses.

    To guarantee readable small dyadic/rational coordinates for procedural C# test fixtures,
    fix delta = 1 and prefer small positive rational scales in the witness extraction solver
    while asserting that the exact obligation premises + goal hold identically. Any solver
    ``z3.unknown`` result is skipped and reported on stderr, and never treated as ``sat``.
    """
    rows = obligations()
    target_names = [
        name for (name, _prem, _goal, expected, *_) in rows
        if expected == 'sat' and (name.startswith('cex_') or name.startswith('sat_') or name.startswith('__control_'))
    ]
    by_name = {row[0]: row for row in rows}
    witnesses = {}

    for name in target_names:
        _n, premises, goal, _exp = by_name[name]
        s = z3.Solver()
        s.set(timeout=timeout_ms, random_seed=0)
        for p in premises:
            s.add(p)
        s.add(goal)
        # Anchor delta=1 and non-degenerate positive rational box where present so
        # models correspond directly to unit-noise procedural C# meshes; fallback cleanly if needed.
        pushed = False
        delta_vars = [c for c in z3.z3util.get_vars(z3.And(*(premises + [goal]))) if str(c).endswith('_delta')]
        if delta_vars:
            s.push()
            pushed = True
            for dv in delta_vars:
                s.add(dv == 1)
        res = s.check()
        if res != z3.sat and pushed:
            s.pop()
            res = s.check()
        if res == z3.unknown:
            reason = s.reason_unknown()
            if skipped_unknown is not None:
                skipped_unknown[name] = reason
            print(f'SKIPPED witness for {name}: z3 returned unknown ({reason})', file=sys.stderr)
            continue
        if res != z3.sat:
            raise RuntimeError(f'Expected SAT witness for {name}, got {res}')
        m = s.model()
        assignment = {}
        for d in m.decls():
            assignment[d.name()] = _to_exact_value(m[d])
        witnesses[name] = dict(sorted(assignment.items()))
    return witnesses


def run(timeout_ms=120000):
    return collect(obligations(), timeout_ms)


def main_cli(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path)
    parser.add_argument('--timeout-ms', type=int, default=120000)
    parser.add_argument('--witnesses', action='store_true')
    args = parser.parse_args(argv)
    import json

    if args.witnesses:
        skipped = {}
        data = json.dumps(extract_witnesses(args.timeout_ms, skipped_unknown=skipped), indent=2) + '\n'
        if skipped:
            print(
                f'Skipped {len(skipped)} witness(es) due to z3 unknown: {", ".join(sorted(skipped))}',
                file=sys.stderr,
            )
        if args.out:
            args.out.write_text(data, encoding='utf-8')
        else:
            print(data, end='')
        return 0

    result = run(args.timeout_ms)
    data = json.dumps(result, indent=2) + '\n'
    if args.out:
        args.out.write_text(data, encoding='utf-8')
    else:
        print(data, end='')
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main_cli())
