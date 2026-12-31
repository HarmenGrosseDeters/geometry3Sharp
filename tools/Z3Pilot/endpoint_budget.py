"""Arithmetic checks for the Exact Boolean endpoint budget, with source drift guards."""
import z3

from check_pilot_obligations import check_expr, main, report, source_contract

SOURCE = 'mesh_ops/ExactMeshArrangement.cs'
ANCHORS = [
    ('if (EnableEarlyPieceBudgetCheck && MaxPieces > 0', 'int before = PointCount;',
     '856856e7b7f083f550e833420fd3696df2fb94cb69c7e8cff94e6c6cd7a2445b'),
    ('bool is_ghost_segment(Segment s)', 'int[] touched_points(InputTriangle t)',
     '245f71f1ab641e2cd1dc45104446d28274049392053d5e786189d730fee4f3c8'),
    # (this span also holds the loop of predict_pieces, which sums the pieces of all triangles. No row covers it, only this pin does; that
    # gParallel.ForRangeCapped runs every index once is assumed)
    ('int[] touched_points(InputTriangle t)', 'int predicted_pieces(int ti)',
     '791aa89e3f517c92e7c4f2957639cbc5060b27d4b657a6dd173b533eda0786fd'),
    ('int predicted_pieces(int ti)', 'void build_points()',
     '0df59a3ad2162a6fc1ac4727af5a41127de956f9f1881a78a9e7347c3f041fe9'),
    ('void prepare_triangle(int ti, PrepareScratch scratch)', 'void triangulate(int ti',
     '6a62249a9fe62e61c4ac17e7a0cd9e95502ba48465c5bb0b72ccbf919989a5af'),
    ('void intersect(int ti, int ui)', '// Devillers and Guigue (2002), the proper case',
     'afd70b4790259eedf045e88345f80dc5de4c2da4b0ae3486cc34ba13ff012d0a'),
    ('bool clip_into(InputTriangle t, int p, int q, int line)', '// r (on the line p-q)',
     '37d3b490a9c8cec889bc7f47512e2de804f9b0cbfd0947ad37166839f3176873'),
]

COVERED_SOURCE = 'mesh_ops/ExactMeshArrangement.CoveredLines.cs'
# where the premise lo <= part_begin <= part_end <= hi is made
COVERED_ANCHORS = [
    ('bool facet_interval(', '// the corners of triangle ti, turned so that', '212d53fc431dc281622601111c8775cc6634f4d199009cfdde8af00cb0e7c261'),
    ('bool cover_interval(', '// a few of the intervals with the same union', 'e07fcb33d419623f8e3224577e67aa3642a5c1701c5927e1dd5d7db5104ec876'),
    ('void uncovered_parts(int lo, int hi', '// two covers that touch at the point where one ends', '1e89904a6d03749d875a0fcddf91852d81b2bc6b15b54161b7901d0db92a355e'),
    ('Segment[] parts_of_edge(int ui, int k, int ti)', 'if (any == false)', '7c2b574cd37fe4f725c2a045f9a1bc8acb989ec7762b75fa47ab18b4f3022abe'),
    ('if (any == false)', 't.Segments = kept;', '9e6ab2aece8776b17cdf592d2abe7a699a154d81326c5521fc91f7cda43740aa'),
]


def geometry_obligations(timeout_ms):
    t0, t1, u0, u1, x = z3.Reals('t_lo t_hi u_lo u_hi section_coordinate')
    sections = [t0 <= t1, u0 <= u1]
    lo, hi = z3.If(t0 >= u0, t0, u0), z3.If(t1 <= u1, t1, u1)
    overlap = z3.And(t0 <= x, x <= t1, u0 <= x, x <= u1)
    rows = [
        ('section_max_min_can_change_membership', sections, overlap != z3.And(lo <= x, x <= hi), 'unsat'),
        ('coincident_section_endpoint_is_reachable', sections + [t0 < u0, u0 == t1, t1 < u1],
         z3.And(lo == hi, x == lo, overlap), 'sat'),
        ('selecting_smaller_section_start_can_leave_other_section',
         sections + [t0 < u0, lo <= hi], z3.And(x == t0, z3.Not(overlap)), 'sat'),
    ]
    result = [check_expr(*row, timeout_ms, 'QF_LRA') for row in rows]
    # Covered cut lines (#2363): intersect() then records parts [p, q] of the common section [lo, hi] (uncovered_parts, clip_parts), or single points
    # of it, instead of the whole; the recorded points are still points of both triangles, and what is left out (also in clip_into, a single point)
    # is not recorded, so it is in neither count. The ends of the parts are new known points; they are recorded and kept as vertices like the others.
    p, q, begin = z3.Reals('part_begin part_end begin_of_the_line')
    part = sections + [lo <= p, p <= q, q <= hi, p <= x, x <= q]
    result.append(check_expr('uncovered_part_can_leave_a_section', part, z3.Not(overlap), 'unsat', timeout_ms, 'QF_LRA'))
    result.append(check_expr('part_that_begins_before_the_common_section_can_leave_it',
                             sections + [lo <= hi, begin < lo, begin <= x, x <= hi], z3.Not(overlap), 'sat', timeout_ms, 'QF_LRA'))
    sa, sb, parameter = z3.Reals('edge_start_plane_sign edge_end_plane_sign segment_parameter')
    result.append(check_expr('proper_plane_section_endpoint_can_leave_source_edge',
                             [sa > 0, sb < 0, (1-parameter)*sa + parameter*sb == 0],
                             z3.Or(parameter <= 0, parameter >= 1), 'unsat', timeout_ms, 'QF_NRA'))

    # In the coplanar projection, normalize the receiving edge to (0,0)-(1,0).
    # Exchange P and Q if necessary so that P is above the line and Q below.
    px, py, qx, qy, cross = z3.Reals('px py qx qy crossing_x')
    den = py - qy
    num = qx*py - px*qy
    # Intersect the two lines in the normalized frame. The reciprocal test is
    # the product of the signs at the two receiving-edge endpoints.
    segment_crosses_line = [py > 0, qy < 0, cross*den == num]
    both_straddle = segment_crosses_line + [(-num)*(den-num) < 0]
    result.extend([
        check_expr('proper_coplanar_crossing_is_reachable', both_straddle,
                   z3.And(0 < cross, cross < 1), 'sat', timeout_ms, 'QF_NRA'),
        check_expr('proper_coplanar_crossing_can_leave_receiving_edge', both_straddle,
                   z3.Or(cross <= 0, cross >= 1), 'unsat', timeout_ms, 'QF_NRA'),
        check_expr('segment_can_cross_support_line_outside_receiving_edge', segment_crosses_line,
                   cross > 1, 'sat', timeout_ms, 'QF_NRA'),
    ])
    return result


def run(timeout_ms=8000):
    source_contract(SOURCE, ANCHORS)
    source_contract(COVERED_SOURCE, COVERED_ANCHORS)
    inner, edge, known, raw, limit = z3.Ints('interior boundary known raw limit')
    # The geometric premise is that the known points survive as distinct, non-corner vertices.
    points = [inner >= 0, edge >= 0, known >= 0, known <= inner + edge, known <= raw, limit > 0]
    pieces = 1 + 2*inner + edge
    lower = 1 + known
    prior_lower, prior_exact, later_exact = z3.Ints('prior_lower prior_exact later_exact')
    prefix = points + [0 <= prior_lower, prior_lower <= prior_exact, 0 <= later_exact]
    total = prior_exact + pieces + later_exact
    remain, point_refs, segment_refs = z3.Ints('remaining_budget point_references segment_references')
    max_int, max_long = 2**31-1, 2**63-1
    contribution = 1 + point_refs + 2*segment_refs
    remaining = remain - contribution
    known_edge, known_inner = z3.Ints('known_boundary known_interior')
    dropped = z3.Int('dropped_candidates')
    weighted = 1 + known_edge + 2*known_inner
    classified = [0 <= known_edge, known_edge <= edge, 0 <= known_inner, known_inner <= inner]
    # RegionClipping (#1775): segments partition into real_segments and ghost_segments via is_ghost_segment.
    # Known points after excluding ghosts (known_rc) are unconditionally retained; ghost endpoints may be dropped.
    real_segs, ghost_segs = z3.Ints('real_segments ghost_segments')
    known_rc, dropped_ghost = z3.Ints('known_non_ghost dropped_ghost_endpoints')
    extra_ghost_drop, extra_corner_drop = z3.Ints('extra_ghost_drop extra_corner_drop')
    rc_partition = [
        inner >= 0, edge >= 0, limit > 0,
        point_refs >= 0, real_segs >= 0, ghost_segs >= 0,
        segment_refs == real_segs + ghost_segs,
        known_rc >= 0, known_rc <= inner + edge,
        known_rc <= point_refs + 2 * real_segs,
        dropped_ghost >= 0, dropped_ghost <= 2 * ghost_segs,
    ]
    checks = [
        ('a_known_vertex_subset_can_exceed_the_exact_piece_count', points, lower > pieces, 'unsat'),
        ('counting_candidates_discarded_during_preparation_can_refuse_a_valid_budget',
         points + [dropped > 0, pieces <= limit], lower + dropped > limit, 'sat'),
        ('endpoint_prefix_can_refuse_a_budget_the_exact_count_accepts',
         prefix + [prior_lower + lower > limit], total <= limit, 'unsat'),
        ('using_nonstrict_comparison_can_refuse_equality',
         prefix, z3.And(prior_lower + lower == limit, total == limit), 'sat'),
        ('raw_reference_filter_can_skip_a_certifying_scan',
         points + [1 + raw <= limit], lower > limit, 'unsat'),
        ('raw_budget_subtraction_can_overflow',
         [0 <= remain, remain <= max_long, 0 <= point_refs, point_refs <= max_int,
          0 <= segment_refs, segment_refs <= max_int],
         z3.Or(remaining < -max_long-1, remaining > max_long), 'unsat'),
        ('weighting_certified_interior_endpoints_can_exceed_the_exact_count',
         classified, weighted > pieces, 'unsat'),
        ('weighting_can_certify_when_counting_each_endpoint_once_cannot',
         classified + [limit > 0, 1 + known_edge + known_inner <= limit],
         z3.And(weighted > limit, pieces > limit), 'sat'),
        ('unweighted_raw_filter_can_hide_a_weighted_certificate',
         classified + [known_edge + known_inner <= raw, limit > 0, 1 + raw <= limit],
         weighted > limit, 'sat'),
        ('doubled_raw_references_can_hide_a_weighted_certificate',
         classified + [known_edge + known_inner <= raw, limit > 0, 1 + 2*raw <= limit],
         weighted > limit, 'unsat'),
        ('ghost_excluded_lower_bound_can_exceed_exact_pieces',
         rc_partition, 1 + known_rc > pieces, 'unsat'),
        ('counting_ghost_endpoints_can_refuse_a_valid_budget',
         rc_partition + [ghost_segs > 0, dropped_ghost > 0, pieces <= limit],
         1 + known_rc + dropped_ghost > limit, 'sat'),
        ('raw_reference_filter_including_ghosts_can_skip_certifying_rc_scan',
         rc_partition + [1 + point_refs + 2 * segment_refs <= limit],
         1 + known_rc > limit, 'unsat'),
        ('treating_extra_segments_as_ghosts_stays_sound',
         rc_partition + [extra_ghost_drop >= 0, extra_ghost_drop <= known_rc],
         1 + (known_rc - extra_ghost_drop) > pieces, 'unsat'),
        ('canonical_corner_removal_beyond_raw_corners_stays_sound',
         rc_partition + [extra_corner_drop >= 0, extra_corner_drop <= known_rc],
         1 + (known_rc - extra_corner_drop) > pieces, 'unsat'),
    ]
    # R1 post-intersection open-region culling (#2409, #2538):
    # - intersect() records crossMeshMask[ti] |= 1UL << U.Mesh when T.Mesh != U.Mesh (point/segment/coplanar counts unchanged).
    # - prepare_triangle() skips when PostCulled != null && PostCulled[ti] (matching triangulate() returning no pieces).
    # - endpoint_budget_lower_bound() and predicted_pieces() both test is_culled(ti) = Culled[ti] || (PostCulled != null && PostCulled[ti]),
    #   so a post-culled triangle contributes 0 identically to both the lower bound and the predicted/exact piece count.
    post_culled = z3.Bool('post_culled')
    eff_lower = z3.If(post_culled, 0, 1 + known_rc)
    eff_pieces = z3.If(post_culled, 0, pieces)
    checks.extend([
        ('post_culled_lower_bound_never_exceeds_post_culled_pieces',
         rc_partition, eff_lower > eff_pieces, 'unsat'),
        ('post_culled_budget_exclusion_stays_sound',
         rc_partition + [0 <= prior_lower, prior_lower <= prior_exact, 0 <= later_exact,
                         prior_lower + eff_lower > limit],
         prior_exact + eff_pieces + later_exact <= limit, 'unsat'),
        ('post_culled_can_succeed_under_budget_where_unculled_exceeds',
         rc_partition + [0 <= prior_exact, 0 <= later_exact, post_culled,
                         prior_exact + later_exact <= limit,
                         prior_exact + pieces + later_exact > limit],
         prior_exact + eff_pieces + later_exact <= limit, 'sat'),
    ])
    return report([check_expr(*row, timeout_ms, 'QF_LIA') for row in checks] + geometry_obligations(timeout_ms))


if __name__ == '__main__':
    raise SystemExit(main(run))
