"""Z3 side search for frame-dependent ties in exact geometry decisions.

Models local decision thresholds and floating-point frame perturbations around exact
geometric/discrete ties:
1. MeshPostRepairCleanup.mostly_inside (0.5 vs 0.5 + 1e-6 margin): unguarded 1/2
   flips under 1e-12 frame jitter; the 1e-6 margin blocks all exact-1/2 ties
   under jitter <= 1e-9 while leaving the shifted boundary 0.5 + 1e-6 flippable.
2. MeshPostRepairCleanup.OpenBodies.Encloses (minWinding 0.5 fallback vs 0.75):
   hemisphere/planar boundary |w_exact| == 1/2 sits right on the 0.5 cliff
   (flips majority when a sample breaks a 4-vs-5 balance), whereas 0.75 keeps 1/2
   separated cleanly.
3. Majority voting parity (2 * votes > samples.Count, nSamples = 9): even sample
   counts allow exact 50/50 ties where +/-1 sample or complement symmetry flips
   the outcome, whereas any odd n = 2*k + 1 forbids 2 * votes == n (unless a
   small mesh with <= 8 triangles falls below nSamples = 9).
4. Carried-depth threshold exact tie (Q / A == delta / 2 on symmetric 4x4x1 stub):
   exact 2 * Q == delta * A flips under 1e-12 frame rounding, whereas conservative
   (1 + 1e-6) * tau hysteresis blocks all frame jitter <= 1e-10.
"""
import argparse
from fractions import Fraction
import json
from pathlib import Path
import sys

import z3

from check_pilot_obligations import check_expr, collect


def _to_exact_value(val):
    if z3.is_int_value(val):
        return val.as_long()
    if z3.is_rational_value(val):
        f = val.as_fraction()
        return f.numerator if f.denominator == 1 else f"{f.numerator}/{f.denominator}"
    if hasattr(val, 'approx'):
        approx = val.approx(20)
        f = approx.as_fraction()
        return f"~{float(Fraction(f.numerator, f.denominator)):.12g}"
    return str(val)


def obligations():
    out = []

    # ---- Family 1: MeshPostRepairCleanup.mostly_inside (0.5 vs 0.5 + 1e-6) ----
    # Exact geometric tie: inside share A_in / A_tot == 1/2 under frame-dependent
    # floating-point summation perturbation |err| <= eps.
    mu1 = z3.Q(1, 1000000)
    a_tot, a_in, eps1 = z3.Reals('f1_A_tot f1_A_in f1_eps')
    in1, tot1, in2, tot2 = z3.Reals('f1_in1 f1_tot1 f1_in2 f1_tot2')
    out.append((
        'sat_mostly_inside_unguarded_half_tie_flips',
        [
            a_tot > 0, 2 * a_in == a_tot, eps1 == z3.Q(1, 10**12),
            -eps1 * a_in <= in1 - a_in, in1 - a_in <= eps1 * a_in,
            -eps1 * a_tot <= tot1 - a_tot, tot1 - a_tot <= eps1 * a_tot,
            -eps1 * a_in <= in2 - a_in, in2 - a_in <= eps1 * a_in,
            -eps1 * a_tot <= tot2 - a_tot, tot2 - a_tot <= eps1 * a_tot,
        ],
        z3.And(2 * in1 > tot1, 2 * in2 <= tot2),
        'sat',
    ))

    in_p, tot_p = z3.Reals('f1p_in f1p_tot')
    f1_guard_premises = [
        a_tot > 0, 2 * a_in == a_tot, eps1 > 0, eps1 <= z3.Q(1, 10**9),
        -eps1 * a_in <= in_p - a_in, in_p - a_in <= eps1 * a_in,
        -eps1 * a_tot <= tot_p - a_tot, tot_p - a_tot <= eps1 * a_tot,
    ]
    out.append((
        'f1_mostly_inside_margin_premises_sat',
        f1_guard_premises,
        in_p > 0,
        'sat',
    ))
    out.append((
        'unsat_mostly_inside_margin_blocks_exact_half_tie',
        f1_guard_premises,
        in_p > (z3.Q(1, 2) + mu1) * tot_p,
        'unsat',
    ))

    a_tot_c, a_in_c = z3.Reals('f1c_A_tot f1c_A_in')
    in1_c, tot1_c, in2_c, tot2_c = z3.Reals('f1c_in1 f1c_tot1 f1c_in2 f1c_tot2')
    eps1_c = z3.Real('f1c_eps')
    out.append((
        '__control_mostly_inside_near_margin_flips',
        [
            a_tot_c > 0,
            a_in_c == (z3.Q(1, 2) + mu1) * a_tot_c,
            eps1_c == z3.Q(1, 10**12),
            -eps1_c * a_in_c <= in1_c - a_in_c, in1_c - a_in_c <= eps1_c * a_in_c,
            -eps1_c * a_tot_c <= tot1_c - a_tot_c, tot1_c - a_tot_c <= eps1_c * a_tot_c,
            -eps1_c * a_in_c <= in2_c - a_in_c, in2_c - a_in_c <= eps1_c * a_in_c,
            -eps1_c * a_tot_c <= tot2_c - a_tot_c, tot2_c - a_tot_c <= eps1_c * a_tot_c,
        ],
        z3.And(
            in1_c > (z3.Q(1, 2) + mu1) * tot1_c,
            in2_c <= (z3.Q(1, 2) + mu1) * tot2_c,
        ),
        'sat',
    ))

    # ---- Family 2: MeshPostRepairCleanup.OpenBodies.Encloses (0.5 vs 0.75) ----
    # Exact winding number 1/2 (planar wall / hemispherical open cap) flips at 0.5,
    # whereas default minWinding = 0.75 keeps |w_f| separated across frames.
    w_ex, eps2, w1, w2 = z3.Reals('f2_w_ex f2_eps f2_w1 f2_w2')
    out.append((
        'sat_encloses_half_winding_tie_flips',
        [
            w_ex == z3.Q(1, 2), eps2 == z3.Q(1, 10**12),
            -eps2 <= w1 - w_ex, w1 - w_ex <= eps2,
            -eps2 <= w2 - w_ex, w2 - w_ex <= eps2,
        ],
        z3.And(w1 > z3.Q(1, 2), w2 <= z3.Q(1, 2)),
        'sat',
    ))

    w_f = z3.Real('f2p_w_f')
    f2_premises = [
        w_ex == z3.Q(1, 2), eps2 > 0, eps2 <= z3.Q(1, 10**9),
        -eps2 <= w_f - w_ex, w_f - w_ex <= eps2,
    ]
    out.append((
        'f2_encloses_075_premises_sat',
        f2_premises,
        w_f > 0,
        'sat',
    ))
    out.append((
        'unsat_encloses_default_075_blocks_half_winding',
        f2_premises,
        z3.Or(w_f > z3.Q(3, 4), -w_f > z3.Q(3, 4)),
        'unsat',
    ))

    w_ex_c, w1_c, w2_c = z3.Reals('f2c_w_ex f2c_w1 f2c_w2')
    out.append((
        '__control_encloses_at_three_quarter_threshold_flips',
        [
            w_ex_c == z3.Q(3, 4), eps2 == z3.Q(1, 10**12),
            -eps2 <= w1_c - w_ex_c, w1_c - w_ex_c <= eps2,
            -eps2 <= w2_c - w_ex_c, w2_c - w_ex_c <= eps2,
        ],
        z3.And(w1_c > z3.Q(3, 4), w2_c <= z3.Q(3, 4)),
        'sat',
    ))

    # ---- Family 3: Majority vote parity 2 * votes > nSamples (even vs odd) ----
    n_e, k_e, v_e, v_e_plus = z3.Ints('f3e_n f3e_k f3e_votes f3e_votes_plus')
    out.append((
        'sat_even_sample_vote_admits_exact_half_tie',
        [
            k_e >= 1, n_e == 2 * k_e, 0 <= v_e, v_e <= n_e, v_e_plus == v_e + 1,
        ],
        z3.And(2 * v_e == n_e, 2 * v_e <= n_e, 2 * v_e_plus > n_e),
        'sat',
    ))

    n_o, k_o, v_o = z3.Ints('f3o_n f3o_k f3o_votes')
    f3_odd_premises = [k_o >= 0, n_o == 2 * k_o + 1, 0 <= v_o, v_o <= n_o]
    out.append((
        'f3_odd_sample_premises_sat',
        f3_odd_premises,
        n_o >= 1,
        'sat',
    ))
    out.append((
        'unsat_odd_sample_count_forbids_exact_half_tie',
        f3_odd_premises,
        2 * v_o == n_o,
        'unsat',
    ))

    n_sm, v_sm = z3.Ints('f3sm_n f3sm_votes')
    out.append((
        '__control_small_mesh_fallback_even_n_admits_tie',
        [
            z3.Or(n_sm == 4, n_sm == 6, n_sm == 8), 0 <= v_sm, v_sm <= n_sm,
        ],
        2 * v_sm == n_sm,
        'sat',
    ))

    # ---- Family 4: Carried-depth exact symmetric tie Q / A == delta / 2 ----
    delta, q_ex, a_ex, eps4 = z3.Reals('f4_delta f4_Q f4_A f4_eps')
    q1, a1, q2, a2 = z3.Reals('f4_Q1 f4_A1 f4_Q2 f4_A2')
    out.append((
        'sat_carried_depth_exact_tie_flips_under_frame',
        [
            delta > 0, q_ex > 0, a_ex > 0, 2 * q_ex == delta * a_ex,
            eps4 == z3.Q(1, 10**12),
            -eps4 * q_ex <= q1 - q_ex, q1 - q_ex <= eps4 * q_ex,
            -eps4 * a_ex <= a1 - a_ex, a1 - a_ex <= eps4 * a_ex,
            -eps4 * q_ex <= q2 - q_ex, q2 - q_ex <= eps4 * q_ex,
            -eps4 * a_ex <= a2 - a_ex, a2 - a_ex <= eps4 * a_ex,
        ],
        z3.And(2 * q1 <= delta * a1, 2 * q2 > delta * a2),
        'sat',
    ))

    mu4 = z3.Q(1, 1000000)
    q_p, a_p = z3.Reals('f4p_Q f4p_A')
    f4_guard_premises = [
        delta > 0, q_ex > 0, a_ex > 0, 2 * q_ex == delta * a_ex,
        eps4 > 0, eps4 <= z3.Q(1, 10**10),
        -eps4 * q_ex <= q_p - q_ex, q_p - q_ex <= eps4 * q_ex,
        -eps4 * a_ex <= a_p - a_ex, a_p - a_ex <= eps4 * a_ex,
    ]
    out.append((
        'f4_carried_depth_margin_premises_sat',
        f4_guard_premises,
        q_p > 0,
        'sat',
    ))
    out.append((
        'unsat_carried_depth_hysteresis_blocks_exact_tie',
        f4_guard_premises,
        2 * q_p > (1 + mu4) * delta * a_p,
        'unsat',
    ))

    delta_c, q_c, a_c, qp_c, ap_c, eps4_c = z3.Reals('f4c_delta f4c_Q f4c_A f4c_Qp f4c_Ap f4c_eps')
    out.append((
        '__control_carried_depth_eps_exceeds_margin_flips',
        [
            delta_c > 0, q_c > 0, a_c > 0, 2 * q_c == delta_c * a_c,
            eps4_c == z3.Q(1, 10**5),
            -eps4_c * q_c <= qp_c - q_c, qp_c - q_c <= eps4_c * q_c,
            -eps4_c * a_c <= ap_c - a_c, ap_c - a_c <= eps4_c * a_c,
        ],
        2 * qp_c > (1 + mu4) * delta_c * ap_c,
        'sat',
    ))

    return out


def extract_witnesses(timeout_ms=120000, skipped_unknown=None):
    """Solve each SAT obligation for concrete witnesses.

    Any solver ``z3.unknown`` result is skipped and reported on stderr, and never treated as ``sat``.
    """
    witnesses = {}
    for name, premises, goal, expected in obligations():
        if expected != 'sat':
            continue
        solver = z3.Solver()
        solver.set(timeout=timeout_ms, random_seed=0)
        solver.add(*premises, goal)
        res = solver.check()
        if res == z3.unknown:
            reason = solver.reason_unknown()
            if skipped_unknown is not None:
                skipped_unknown[name] = reason
            print(f'SKIPPED witness for {name}: z3 returned unknown ({reason})', file=sys.stderr)
            continue
        if res != z3.sat:
            raise RuntimeError(f'Expected SAT witness for {name}, got {res}')
        m = solver.model()
        witnesses[name] = {d.name(): _to_exact_value(m[d]) for d in sorted(m.decls(), key=lambda x: x.name())}
    return witnesses


def run(timeout_ms=120000):
    return collect(obligations(), timeout_ms)


def main_cli(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path)
    parser.add_argument('--timeout-ms', type=int, default=120000)
    parser.add_argument('--witnesses', action='store_true')
    args = parser.parse_args(argv)

    if args.witnesses:
        skipped = {}
        data = json.dumps(extract_witnesses(args.timeout_ms, skipped_unknown=skipped), indent=2) + '\n'
        if skipped:
            print(
                f'Skipped {len(skipped)} witness(es) due to z3 unknown: {", ".join(sorted(skipped))}',
                file=sys.stderr,
            )
    else:
        res = run(args.timeout_ms)
        data = json.dumps(res, indent=2) + '\n'
        if args.out:
            args.out.write_text(data, encoding='utf-8')
        else:
            print(data, end='')
        return 0 if res['passed'] else 1

    if args.out:
        args.out.write_text(data, encoding='utf-8')
    else:
        print(data, end='')
    return 0


if __name__ == '__main__':
    raise SystemExit(main_cli())
