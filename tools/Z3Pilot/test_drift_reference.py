import json
import os
import pathlib
import unittest
from fractions import Fraction
from unittest.mock import patch

import drift_reference as dr

# Z3_PILOT_TIMEOUT_MS is the per-query timeout (UNKNOWN is a failure, never a pass)
TIMEOUT_MS = int(os.environ.get('Z3_PILOT_TIMEOUT_MS', '120000'))

# The counterexamples Z3 found for the mutants of the rule (2026-11-09, z3-solver 4.15.4), as regression cases:
# (mutant, vertices, script, the claim it breaks, the witness: start positions p, edit parameters q, the point x or y).
# They are replayed with fractions, without Z3: the mutant breaks the claim, the rule keeps all four.
PINNED = [
    ('no_ghosts', 3, (('contract', 0, 1),), 'H2',
     {'p0': '0', 'p1': '1/4', 'p2': '1/2', 'q0': '0', 'x': '0', 'y': '0'}),
    ('ghost_dies_with_its_vertex', 4, (('contract', 0, 1), ('contract', 1, 2)), 'H2',
     {'p0': '-3/4', 'p1': '-1/2', 'p2': '-1/4', 'p3': '0', 'q0': '0', 'q1': '0', 'x': '0', 'y': '-3/4'}),
    ('generic_carry_only', 3, (('move', 0), ('reanchor', 0)), 'H1',
     {'p0': '-1/4', 'p1': '0', 'p2': '-1/2', 'q0': '1/4', 'q1': '0', 'x': '1/4', 'y': '0'}),
    ('generic_ignores_lost_ghosts', 5, (('contract', 2, 1), ('contract', 1, 3), ('remove', 3)), 'H2',
     {'p0': '-3/4', 'p1': '-1/2', 'p2': '-3/2', 'p3': '-1/4', 'p4': '0', 'q0': '0', 'q1': '0', 'q2': '0', 'x': '0', 'y': '-3/2'}),
    ('generic_without_delta', 3, (('remove', 1),), 'H2',
     {'p0': '-1/4', 'p1': '-1/2', 'p2': '0', 'q0': '-1/4', 'x': '0', 'y': '-1/2'}),
    ('kept_vertex_anchor', 3, (('move', 0), ('contract', 1, 0)), 'H1',
     {'p0': '1/2', 'p1': '3/4', 'p2': '1/4', 'q0': '0', 'q1': '0', 'x': '0', 'y': '0'}),
    ('move_skips_ghosts', 3, (('contract', 0, 1), ('move', 1)), 'reported',
     {'p0': '0', 'p1': '1/2', 'p2': '0', 'q0': '0', 'q1': '3/4', 'x': '0', 'y': '0'}),
    # the joint move (try_move_pair; r{k} the position of its second vertex)
    ('pair_skips_second_vertex', 3, (('move_pair', 0, 2),), 'reported',
     {'p0': '0', 'p1': '0', 'p2': '0', 'q0': '0', 'r0': '1/2', 'x': '0', 'y': '0'}),
    ('pair_skips_second_ghosts', 3, (('contract', 1, 2), ('move_pair', 0, 2)), 'reported',
     {'p0': '0', 'p1': '1/4', 'p2': '0', 'q0': '0', 'q1': '1/2', 'r1': '3/4', 'x': '0', 'y': '0'}),
    ('pair_second_at_old_position', 3, (('move_pair', 1, 2),), 'reported',
     {'p0': '0', 'p1': '0', 'p2': '-1/4', 'q0': '0', 'r0': '0', 'x': '0', 'y': '0'}),
]


class DriftReferenceTests(unittest.TestCase):
    """Pilot 2, step 1b: the reference rule for SafeRounding's drift (drift_reference.py,
    docs/internal/design/SAFE_ROUNDING_D1_DRIFT.md)."""

    def test_reference_rule_obligations_mutants_and_replays(self):
        report = dr.run(TIMEOUT_MS)
        out = os.environ.get('Z3_DRIFT_REFERENCE_REPORT')
        if out:
            pathlib.Path(out).write_text(json.dumps(report, indent=2) + '\n')
        self.assertTrue(report['obligations_passed'], json.dumps(report, indent=2))
        rows = report['obligations']
        self.assertTrue(all(r['result'] == 'unsat' and r['assumptions_result'] == 'sat' and r['assumptions_replayed']
                            for r in rows))
        self.assertEqual([], report['failures'])
        # the rows: convexity (2), the lemma (5) and its joint-move instance (1), one per configuration of the search and
        # one per configuration of the joint-move search, the distance (3), the chain
        self.assertEqual(2 + 5 + 1 + len(dr.SEARCH) + len(dr.PAIR_SEARCH) + 3 + 1, len(rows))
        # every script of every configuration was asked
        singles = [r for r in rows if r['part'] == 'C' and not r['name'].startswith('chain_pair_')]
        pairs = [r for r in rows if r['name'].startswith('chain_pair_')]
        for (n, length), row in zip(dr.SEARCH, singles):
            self.assertEqual(sum(1 for _ in dr.scripts(n, length)), row['scripts'], row['name'])
        for (n, length), row in zip(dr.PAIR_SEARCH, pairs):
            self.assertEqual(sum(1 for _ in dr.scripts(n, length, pairs=True)), row['scripts'], row['name'])
        self.assertEqual(7038, sum(r['scripts'] for r in singles))
        self.assertEqual(2150, sum(r['scripts'] for r in pairs))
        # every mutant has a counterexample, replayed outside Z3
        muts = {m['name']: m for m in report['mutants']}
        self.assertEqual(set(dr.MUTANTS) | {'convexity_no_sum', 'convexity_two_corners', 'convexity_no_dot_bound',
                                            'lemma_G_J1_carry_only', 'lemma_G_J2_carry_only', 'lemma_G_J1_no_delta',
                                            'lemma_G_J2_no_delta', 'lemma_G_bound_no_acceptance',
                                            'lemma_pair_corners_first_only',
                                            'chain_step_with_2_4_model_only'}, set(muts))
        self.assertTrue(all(m['result'] == 'sat' and m['replayed'] for m in muts.values()))

    def test_pinned_counterexamples_break_the_mutant_and_not_the_rule(self):
        self.assertEqual(set(dr.MUTANTS), {p[0] for p in PINNED})
        for mutant, n, script, claim, witness in PINNED:
            with self.subTest(mutant=mutant):
                values = {k: Fraction(v) for k, v in witness.items()}
                self.assertEqual((n, script), dr.MUTANT_SCRIPTS[mutant])
                broken = dr.run_script(dr.QB, n, script, values, mutant)
                self.assertTrue(all(broken.side))
                self.assertTrue(broken.bad(claim, x=values['x'], y=values['y']))
                rule = dr.run_script(dr.QB, n, script, values)
                self.assertTrue(all(rule.side))
                for c in dr.CLAIMS:
                    self.assertFalse(rule.bad(c, x=values['x'], y=values['y']), c)
                # the true distance on the line (both sets are intervals) is within the rule's bound, and the
                # rule's bound within the apex rule's
                distance, bound, apex = dr.hausdorff_on_the_line(n, script, values)
                self.assertLessEqual(distance, bound)
                self.assertLessEqual(bound, apex)

    def test_pinned_lost_ghost_is_the_spike(self):
        # the case that needs ghosts and their loss: the start vertex 2 is a spike (at -3/2), both its segments
        # collapse onto vertex 3, which is then removed; without the lost ghosts in N the bound is 1/2, the spike's
        # tip is 3/4 from what is left
        mutant, n, script, _, witness = next(p for p in PINNED if p[0] == 'generic_ignores_lost_ghosts')
        values = {k: Fraction(v) for k, v in witness.items()}
        distance, bound, _ = dr.hausdorff_on_the_line(n, script, values, mutant)
        self.assertEqual((Fraction(3, 4), Fraction(1, 2)), (distance, bound))
        distance, bound, _ = dr.hausdorff_on_the_line(n, script, values)
        self.assertEqual((Fraction(3, 4), Fraction(3, 2)), (distance, bound))

    def test_the_rule_is_tighter_on_a_chain_of_contractions(self):
        # D1 on the line: 0, 1, .., 4, each vertex contracted into the next (kept in place). The apex rule adds up
        # 1 + 1 + 1 = 3 at vertex 3; the reference rule measures 3 from the anchors (the true move of start vertex
        # 0), but for the segments in between, and after moving back, far less: a second pass that moves vertex 3
        # back to 1.5 leaves 1.5 where the apex rule has 4.5
        values = {f'p{i}': Fraction(i) for i in range(5)}
        script = (('contract', 0, 1), ('contract', 1, 2), ('contract', 2, 3))
        distance, bound, apex = dr.hausdorff_on_the_line(5, script, values)
        self.assertEqual((Fraction(3), Fraction(3), Fraction(3)), (distance, bound, apex))
        values['q3'] = Fraction(3, 2)
        distance, bound, apex = dr.hausdorff_on_the_line(5, script + (('move', 3),), values)
        self.assertEqual((Fraction(3, 2), Fraction(3, 2), Fraction(9, 2)), (distance, bound, apex))
        # contractions side by side, each kept vertex read by the next edit: the apex rule chains them through M,
        # the reference rule does not (1 against 2)
        values = {f'p{i}': Fraction(i) for i in range(5)}
        script = (('contract', 0, 1), ('contract', 2, 1))
        distance, bound, apex = dr.hausdorff_on_the_line(5, script, values)
        self.assertEqual((Fraction(1), Fraction(1), Fraction(2)), (distance, bound, apex))

    def test_search_finds_a_mutant_and_nothing_for_the_rule(self):
        found = dr.search('no_ghosts', TIMEOUT_MS, configurations=[(3, 1)])
        self.assertIsNotNone(found)
        self.assertEqual('sat', found['result'])
        self.assertTrue(found['replayed'])
        self.assertIsNone(dr.search(None, TIMEOUT_MS, configurations=[(3, 1), (3, 2)]))

    def test_specification_is_what_the_model_reads(self):
        for key in dr.RULE:
            with self.subTest(key=key), patch.dict(dr.RULE, {key: 'something else'}):
                with self.assertRaises(ValueError):
                    dr.run(TIMEOUT_MS, configurations=[(3, 1)])
        with self.assertRaises(ValueError):
            dr.Chain(dr.QB, [Fraction(0), Fraction(1)], 'not a mutant')

    def test_unknown_or_sat_is_not_a_pass(self):
        original = dr._check

        def unknown(assumptions, bad, timeout_ms):
            if dr.z.is_true(bad):
                return original(assumptions, bad, timeout_ms)
            return None, dr.z.unknown, 0.0
        with patch.object(dr, '_check', unknown), patch.object(dr, 'search', lambda *a, **k: None):
            report = dr.run(TIMEOUT_MS, configurations=[(3, 1)])
        self.assertFalse(report['obligations_passed'])
        self.assertTrue(all(r['result'] == 'unknown' for r in report['obligations']))
        # a rule that is wrong fails the search: the chain without ghosts
        with patch.object(dr, 'run_script', lambda B, n, script, values, mutant=None: _no_ghosts(B, n, script, values)):
            report = dr.run(TIMEOUT_MS, configurations=[(3, 1)])
        self.assertFalse(report['obligations_passed'])
        self.assertTrue(any(f['script'] == [['contract', 0, 1]] and 'H2' in f['claims'] for f in report['failures']))

    def test_distance_constant(self):
        # the bridge of part D: r^2 >= R^2 (1 - u)^7 gives R <= r (1 + u)^4
        self.assertLessEqual(1 / (1 - dr.U) ** 7, (1 + dr.U) ** 8)
        self.assertGreater(1 / (1 - dr.U) ** 7, (1 + dr.U) ** 7)

    def test_source_contract(self):
        dr.source_contract()

    def test_source_contract_sees_code_drift(self):
        original = dr.ROOT.__class__.read_text
        changes = [
            ('MeshRoundingRepair.cs', 'movedV = movedV2 = -1;\n            vanishing = -1;', 'movedV = movedV2 = -1; Mesh.SetVertex(0, movedPos);\n            vanishing = -1;'),
            ('MeshRoundingRepair.cs', 'removed.Add(tT); removed.Add(tU);', 'removed.Add(tT); removed.Add(tU); movedV = c; movedPos = pa;'),
            ('MeshRoundingRepair.cs', 'if (p != Mesh.GetVertex(b)) {\n                foreach (int t in Mesh.VtxTrianglesItr(b)) {',
             'if (p != Mesh.GetVertex(b) && a > b) {\n                foreach (int t in Mesh.VtxTrianglesItr(b)) {'),
            ('Vector3d.cs', 'return Math.Sqrt(dx*dx + dy*dy + dz*dz);\n\t\t}\n        public double Distance(ref',
             'return Math.Sqrt(dx*dx + dy*dy) + Math.Abs(dz);\n\t\t}\n        public double Distance(ref'),
            # the seven mutants of the rule (PINNED), as changes of the code
            ('MeshRoundingRepair.cs', 'if (editKeptRef[i])\n                        continue;',
             'if (editKeptRef[i] || true)\n                        continue;'),                                    # no_ghosts
            ('MeshRoundingRepair.cs', 'ghostsAt[editKept] = list;\n                    else if', 'list.Clear();\n                    else if'),  # ghost_dies_with_its_vertex
            ('MeshRoundingRepair.cs', 'most = Math.Max(most, triangle_bound(t, Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c)));\n            }\n            foreach (int v in editCorners)',
             'most = Math.Max(most, refCarry[t]);\n            }\n            foreach (int v in editCorners)'),  # generic_carry_only
            ('MeshRoundingRepair.cs', 'editLost.Add(g);\n                    most = Math.Max(most, ghost_bound(g, -1, -1, Vector3d.Zero));',
             'editLost.Add(g);'),                                                                         # generic_ignores_lost_ghosts
            ('MeshRoundingRepair.cs', 'return most + step;', 'return most;'),                             # generic_without_delta
            ('MeshRoundingRepair.cs', 'Vector3d p0 = (g.at.a == v || g.at.a == gone) ? p : (g.at.a == movedV2)',
             'Vector3d p0 = (g.at.a == v || g.at.a == gone) ? g.a0 : (g.at.a == movedV2)'),          # kept_vertex_anchor (a ghost's)
            ('MeshRoundingRepair.cs', 'most = Math.Max(most, Math.Max(ghosts_bound(movedV, movedV, vanishing, movedPos), ghosts_bound(vanishing, movedV, vanishing, movedPos)));',
             'most = Math.Max(most, ghosts_bound(vanishing, movedV, vanishing, movedPos));'),             # move_skips_ghosts
            # the joint move (try_move_pair, search_pairs; the model is Chain.move_pair): the check at the second vertex dropped,
            # the second vertex's position left out of a bound, the room of the second vertex doubled, a second star not
            # removed, a candidate that is not judged by the joint move, a second moved vertex proposed elsewhere
            ('MeshRoundingRepair.cs', 'if (movedV2 >= 0)\n                    most = Math.Max(most, ghosts_bound(movedV2, movedV, vanishing, movedPos));', ''),
            ('MeshRoundingRepair.cs', 'most = Math.Max(most, ghosts_bound(movedV2, movedV, vanishing, movedPos));',
             'most = Math.Max(most, ghosts_bound(movedV2, movedV2, vanishing, movedPos2));'),
            ('MeshRoundingRepair.cs', '(g.at.b == movedV2) ? movedPos2 : Mesh.GetVertex(g.at.b)', 'Mesh.GetVertex(g.at.b)'),
            ('MeshRoundingRepair.cs', 'return (v == movedV) ? movedPos : (v == movedV2) ? movedPos2 : Mesh.GetVertex(v);',
             'return (v == movedV) ? movedPos : Mesh.GetVertex(v);'),
            ('MeshRoundingRepair.cs', 'double ru = room_at(u), rw = room_at(w);', 'double ru = room_at(u), rw = 2 * room_at(w);'),
            ('MeshRoundingRepair.cs', 'double su = ru / (1 << (SearchSizes - 1 - lu)), sw = rw / (1 << (SearchSizes - 1 - lw));',
             'double su = ru / (1 << (SearchSizes - 1 - lu)), sw = rw / (1 << (SearchSizes - 2 - lw));'),
            # the levels: a second vertex that moves by more than the room of the largest level, a level out of the range
            ('MeshRoundingRepair.cs', 'int lw = sum - lu;', 'int lw = sum - lu + 1;'),
            ('MeshRoundingRepair.cs', 'if (try_move_pair(u, pu, w, pw)) {', 'if (sw < rw && try_move_pair(u, pu, w, pw)) {'),
            ('MeshRoundingRepair.cs', 'foreach (int t in Mesh.VtxTrianglesItr(w)) {\n                // (a triangle at both: once)',
             'foreach (int t in new int[0]) {\n                // (a triangle at both: once)'),
            ('MeshRoundingRepair.cs', 'if (u == w || pu == Mesh.GetVertex(u)', 'if (pu == Mesh.GetVertex(u)'),
            ('MeshRoundingRepair.cs', 'set_vertex(w, pw);\n            foreach (int t in removed)', 'set_vertex(w, pw + Vector3d.One);\n            foreach (int t in removed)'),
            ('MeshRoundingRepair.cs', 'removed.Add(tT); removed.Add(tU);', 'removed.Add(tT); removed.Add(tU); movedV2 = c; movedPos2 = pa;'),
            # the conflict stage (search_conflicts, star_crossings): a partner moved by more than its room, a position written by the search, a
            # count that keeps its proposal on a path, or lists an edit's triangles
            ('MeshRoundingRepair.cs', 'double rw = room_at(w);\n                    if (!(rw > 0))', 'double rw = 2 * room_at(w);\n                    if (!(rw > 0))'),
            ('MeshRoundingRepair.cs', 'ConflictMoves++;\n', 'ConflictMoves++; set_vertex(u, cu);\n'),
            ('MeshRoundingRepair.cs', 'if (result.Count > most) {\n                        ok = false;', 'if (result.Count > most) {\n                        return false;'),
            ('MeshRoundingRepair.cs', 'result.Add(LockedKey(x, star[i]));', 'result.Add(LockedKey(x, star[i])); removed.Add(x);'),
            # the bookkeeping around the rule
            ('MeshRoundingRepair.cs', 'if (within_bound(proposed_drift(step), bound) == false)', 'if (within_bound(proposed_drift(0), bound) == false)'),
            ('MeshRoundingRepair.cs', 'if (stopped)\n                return false;\n            begin_edit();\n            foreach (int t in Mesh.VtxTrianglesItr(v)) {',
             'begin_edit();\n            foreach (int t in Mesh.VtxTrianglesItr(v)) {'),
            ('MeshRoundingRepair.cs', 'addedIds.Add(tid);\n            commit_drift();', 'commit_drift();'),
            # the position search: a candidate that is not judged by try_move, room_at used as a drift elsewhere
            ('MeshRoundingRepair.cs', 'if (try_move(v, c + s * d)) {', 'if (s < room && try_move(v, c + s * d)) {'),
            ('MeshRoundingRepair.cs', 'double bound = removed.Count > 0 ? maxLength_of(Mesh.GetTriangle(removed[0]).a) : double.NaN;\n            if (within_bound',
             'double bound = removed.Count > 0 ? maxLength_of(Mesh.GetTriangle(removed[0]).a) : double.NaN;\n            if (movedV >= 0 && room_at(movedV) > 0) return true;\n            if (within_bound'),
            ('MeshRoundingRepair.cs', 'set_reference(t, editDrift);', 'set_reference(t, 0);'),
            ('MeshRoundingRepair.cs', 'refCarry = new double[Mesh.MaxTriangleID];\n            for_triangles(Mesh, (t) => {',
             'refCarry = new double[Mesh.MaxTriangleID];\n            for_triangles(new DMesh3(), (t) => {'),
            ('MeshRoundingRepair.cs', 'int end = Math.Min(mesh.MaxTriangleID, (b + 1) * TriangleBlock);\n                for (int tid = b * TriangleBlock; tid < end; ++tid)\n                    if (mesh.IsTriangle(tid))',
             'int end = Math.Min(mesh.MaxTriangleID, (b + 1) * TriangleBlock - 1);\n                for (int tid = b * TriangleBlock; tid < end; ++tid)\n                    if (mesh.IsTriangle(tid))'),
            # the wrapper of the repair: a write before the records start, a volume that writes, a second entry
            ('MeshRoundingRepair.cs', 'VolumeBefore = signed_volume(centre);\n            ComponentsBefore = null;',
             'VolumeBefore = signed_volume(centre); Mesh.SetVertex(0, centre);\n            ComponentsBefore = null;'),
            # the component records (#1488): a write among them
            ('MeshRoundingRepair.cs', '                r.Volume = v6 / 6; r.Area = a2 / 2; r.Diagonal = box.DiagonalLength;',
             '                r.Volume = v6 / 6; r.Area = a2 / 2; r.Diagonal = box.DiagonalLength; Mesh.SetVertex(0, o);'),
            ('MeshRoundingRepair.cs', '                sum += n.x * (tmp0 + v2.x);', '                sum += n.x * (tmp0 + v2.x); Mesh.SetTriangle(t, tri);'),
            ('MeshRoundingRepair.cs', 'VolumeBefore = signed_volume(centre);\n            ComponentsBefore = null;',
             'VolumeBefore = 0;\n            ComponentsBefore = null;'),
            # the merge of a zero-length edge (#3250): no charge for the removed pair, a pair with one edge taken as kept, any short edge
            ('MeshRoundingRepair.cs', 'improves(0, uncovered, true)', 'improves(0, 0, true)'),
            ('MeshRoundingRepair.cs', 'added_has_edge(b, x), added_has_edge(b, y)));', 'true, true));'),
            # (the proof needs the whole method: no charge for a segment of the edge's own triangles, the link test or the last triangle's test dropped, a pair
            # that is not at b, a pair that is not listed as removed, a smaller bound, an edge that is always kept)
            ('MeshRoundingRepair.cs', 'if (inPair == false && added_has_edge(b, x) == false)', 'if (false)'),
            ('MeshRoundingRepair.cs', 'if (ok && steps != links) ok = false;', ''),
            ('MeshRoundingRepair.cs', 'if (added.Count == 0) return false;', ''),
            ('MeshRoundingRepair.cs', 'if (tv.a == b || tv.b == b || tv.c == b) { dead[i] = true; existingDead.Add(t); break; }', '{ dead[i] = true; existingDead.Add(t); break; }'),
            ('MeshRoundingRepair.cs', 'foreach (int t in existingDead) removed.Add(t);', ''),
            ('MeshRoundingRepair.cs', '0.5 * x.Distance(y)', '0.25 * x.Distance(y)'),
            ('MeshRoundingRepair.cs', 'double d = Math.Max(b.Distance(x), b.Distance(y));', 'double d = Math.Min(b.Distance(x), b.Distance(y));'),
            ('MeshRoundingRepair.cs', '            foreach (Index3i t in added)\n                if ((t.a == u', '            return true;\n            foreach (Index3i t in added)\n                if ((t.a == u'),
            ('MeshRoundingRepair.cs', '{ return p == pb && pa == p; }', '{ return p == pb; }'),
            ('MeshRoundingRepair.cs', '|| Mesh.GetVertex(c) != Mesh.GetVertex(d))', ')'),      # a folded pair whose third corners are apart
            # a new edit, or another bound of a known one
            ('MeshRoundingRepair.cs', 'improves(0, 2 * w, true)', 'improves(0, w, true)'),
            ('MeshRoundingRepair.cs', 'double surface = Math.Min(crossing, general);', 'double surface = 0.5 * Math.Min(crossing, general);'),
            # an accept before the drift check, the partner lists that write a record, a restore that a path misses, a test hook that keeps its proposal
            ('MeshRoundingRepair.cs', 'lastEvalCached = false;\n            rejectedBy = RejectNoGain;', 'lastEvalCached = false;\n            rejectedBy = RejectNoGain; if (removesContact) return true;'),
            ('MeshRoundingRepair.cs', 'partners.Remove(r);\n            }', 'partners.Remove(r); refCarry[r] = 0;\n            }'),
            ('MeshRoundingRepair.cs', 'movedV = movedV2 = -1;\n            rebuild_dirty_tree();', 'movedV = movedV2 = -1; if (check) return;\n            rebuild_dirty_tree();'),
            ('MeshRoundingRepair.cs', '            } finally {\n                movedV = sv; movedPos = sp;\n            }', '            } finally {\n                movedPos = sp; movedV = sv;\n            }'),
            ('MeshRoundingRepair.cs', '                VolumeAfter = signed_volume(centre);', '                apply(); VolumeAfter = signed_volume(centre);'),
            # the refusal of a jump over a part (#3463): it accepts an edit the core refused, moves a vertex, forgets the moved one, lists triangles, or leaves its own edit
            ('MeshRoundingRepair.cs', 'rejectedBy = RejectNewDefect;\n                accepted = false;\n            }\n            // (diagnostics',
             'rejectedBy = RejectNewDefect;\n                accepted = false;\n            } else accepted = true;\n            // (diagnostics'),
            ('MeshRoundingRepair.SweptParts.cs', 'removedNow.Clear();', 'removedNow.Clear(); set_vertex(0, movedPos);'),
            ('MeshRoundingRepair.SweptParts.cs', 'removedNow.Clear();', 'removedNow.Clear(); refCarry[0] = 0;'),
            ('MeshRoundingRepair.SweptParts.cs', 'removedNow.Clear();', 'removedNow.Clear(); movedPos2 = movedPos;'),
            ('MeshRoundingRepair.SweptParts.cs', 'removedNow.Clear();', 'removedNow.Clear(); removed.Clear();'),
            ('MeshRoundingRepair.SweptParts.cs', 'removedNow.Clear();', 'removedNow.Clear(); DMesh3 m = Mesh; m.SetVertex(0, movedPos);'),
            ('MeshRoundingRepair.SweptParts.cs', 'removedNow.Clear();', 'removedNow.Clear(); movedPos.x = 0;'),
            ('MeshRoundingRepair.SweptParts.cs', 'removedNow.Clear();', 'removedNow.Clear(); removed[0] = 0;'),
            ('MeshRoundingRepair.SweptParts.cs', 'removedNow.Clear();', 'removedNow.Clear(); maxLength = 1e9;'),
            ('MeshRoundingRepair.SweptParts.cs', 'removedNow.Clear();', 'removedNow.Clear(); apply();'),
            ('MeshRoundingRepair.SweptParts.cs', 'movedV = saveV; movedV2 = saveV2;', 'movedV = saveV;'),
            ('MeshRoundingRepair.SweptParts.cs', 'movedMany = null;\n            begin_edit();', 'movedMany = null;'),
            # the refusal of an edit that crosses the sheets (#3379): it accepts an edit that an earlier check refused, moves a vertex, or lists triangles
            ('MeshRoundingRepair.cs', 'if (accepted && RefuseCrossingEdits', 'accepted = true;\n            if (accepted && RefuseCrossingEdits'),
            ('MeshRoundingRepair.ContactOrder.cs', 'return more > 0;', 'set_vertex(0, movedPos); return more > 0;'),
            ('MeshRoundingRepair.ContactOrder.cs', 'return more > 0;', 'removed.Clear(); return more > 0;'),
            # the positions a caller forbids (#3130): a move that is allowed skips the rest, the joint move asks for one vertex only
            ('MeshRoundingRepair.cs', 'if (AllowedPositionF != null && AllowedPositionF(v, p) == false)\n                return false;',
             'if (AllowedPositionF != null)\n                return AllowedPositionF(v, p);'),
            ('MeshRoundingRepair.cs', '(AllowedPositionF(u, pu) == false || AllowedPositionF(w, pw) == false)', 'AllowedPositionF(u, pu) == false'),
            ('MeshRoundingRepair.cs', 'AllowedPositionF(b, p) == false)\n                return false;', 'AllowedPositionF(b, p) == false)\n                set_vertex(b, p);'),
            # the further parts of the class (read only for what belongs in the main file)
            ('MeshRoundingRepair.PairTests.cs', 'pairsStale.Add(tid);', 'pairsStale.Add(tid); set_vertex(0, movedPos);'),
            ('MeshRoundingRepair.Components.cs', 'lastCompTris = compTris;', 'lastCompTris = compTris; movedV = 0;'),
            ('MeshRoundingRepair.Components.cs', 'lastCompTris = compTris;', 'lastCompTris = compTris; try_merge_zero_length(0, 0);'),
        ]
        for name, old, new in changes:
            with self.subTest(change=new):
                # (a change of the main file may sit in any of the class files that the contract reads as one text)
                names = dr.CLASS_FILES if name == 'MeshRoundingRepair.cs' else (name,)
                folder = dr.ROOT / ('math' if name == 'Vector3d.cs' else 'mesh_ops')
                self.assertEqual(1, sum(original(folder / n, encoding='utf-8-sig').count(old) for n in names), old)

                def changed(path, *args, **kwargs):
                    text = original(path, *args, **kwargs)
                    return text.replace(old, new) if path.name in names else text
                with patch.object(dr.ROOT.__class__, 'read_text', changed):
                    with self.assertRaises(ValueError):
                        dr.source_contract()


def _no_ghosts(B, n, script, values):
    return _ORIGINAL_RUN_SCRIPT(B, n, script, values, 'no_ghosts')


_ORIGINAL_RUN_SCRIPT = dr.run_script


if __name__ == '__main__':
    unittest.main()
