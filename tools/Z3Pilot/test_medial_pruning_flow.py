from contextlib import redirect_stderr
import io
import unittest
from unittest import mock

import z3

from check_pilot_obligations import run_test
import medial_pruning_flow


class MedialPruningFlowTests(unittest.TestCase):
    def test_medial_pruning_flow(self):
        run_test(self, medial_pruning_flow.run, 'Z3_MEDIAL_PRUNING_FLOW_REPORT')

    def test_every_family_has_both_unsat_and_sat_checks(self):
        rows = medial_pruning_flow.obligations()
        names = [r[0] for r in rows]
        self.assertEqual(len(names), len(set(names)))

        families = {
            'f1_classical': lambda n: n.startswith('cex_length_')
            or n.startswith('cex_lambda_')
            or n.startswith('cex_theta_')
            or n.startswith('cex_sat_')
            or n.startswith('cex_unnormalized_')
            or n.startswith('cex_tessellation_'),
            'f2_desk_note': lambda n: n.startswith('cex_voronoi_')
            or n.startswith('cex_desk_note_'),
            'f3a_tri2': lambda n: '2d_triangular_bump' in n,
            'f3b_rib2': lambda n: '2d_rectangular_rib' in n,
            'f3c_corner2': lambda n: '2d_corner_fillet' in n,
            'f4a_ridge3': lambda n: '3d_ridge_bump' in n,
            'f4b_tube3': lambda n: n in (
                'f4b_3d_tube_premises_sat',
                'unsat_3d_tube_3delta_len_2delta_above_half_delta',
                '__control_3d_tube_short_stub_1delta',
            ),
            'f4c_desk3': lambda n: n in (
                'f4c_desk_note_defect_premises_sat',
                'unsat_desk_note_always_prunes_3delta_3d_tube',
                '__control_desk_note_3d_tube_above_4delta',
            ),
            'f5a_scale': lambda n: not n.startswith('cex_')
            and ('2k_scaling' in n or 'unscaled_threshold' in n),
            'f5b_kirchhoff': lambda n: 'kirchhoff' in n,
            'f5c_subdiv': lambda n: 'subdivision' in n,
            'f5d_cycle': lambda n: 'cycle_guard' in n or 'breaks_handle' in n,
            'f6_tie': lambda n: n == 'sat_exact_threshold_tie_on_symmetric_3d_tube',
        }
        expected_counts = {
            'f1_classical': (0, 6),
            'f2_desk_note': (0, 3),
            'f3a_tri2': (1, 2),
            'f3b_rib2': (1, 2),
            'f3c_corner2': (2, 3),
            'f4a_ridge3': (1, 2),
            'f4b_tube3': (1, 2),
            'f4c_desk3': (1, 2),
            'f5a_scale': (1, 2),
            'f5b_kirchhoff': (1, 2),
            'f5c_subdiv': (1, 2),
            'f5d_cycle': (1, 2),
            'f6_tie': (0, 1),
        }
        matched = 0
        for fam, pred in families.items():
            frows = [r for r in rows if pred(r[0])]
            matched += len(frows)
            unsat_n = sum(1 for r in frows if r[3] == 'unsat')
            sat_n = sum(1 for r in frows if r[3] == 'sat')
            self.assertEqual((unsat_n, sat_n), expected_counts[fam], fam)
        self.assertEqual(matched, len(rows))

    def test_witnesses_extract_concrete_assignments(self):
        skipped = {}
        witnesses = medial_pruning_flow.extract_witnesses(skipped_unknown=skipped)
        self.assertEqual(len(witnesses) + len(skipped), 20)
        self.assertTrue(set(witnesses).isdisjoint(skipped))
        if z3.get_version_string() == '4.15.4':
            self.assertEqual(len(skipped), 0)
            self.assertEqual(len(witnesses), 20)
        else:
            self.assertGreater(len(witnesses), 0)
        for name, vals in witnesses.items():
            self.assertGreater(len(vals), 0, name)

    def test_extract_witnesses_skips_and_reports_unknown_without_treating_as_sat(self):
        rows = medial_pruning_flow.obligations()
        target_names = [
            name for (name, _prem, _goal, expected, *_) in rows
            if expected == 'sat' and (name.startswith('cex_') or name.startswith('sat_') or name.startswith('__control_'))
        ]
        target = '__control_3d_ridge_bump_tight_049'
        target_idx = target_names.index(target)
        call_count = 0

        class StubDecl:
            def __init__(self, name):
                self._name = name

            def name(self):
                return self._name

        class StubModel:
            def __init__(self):
                self._decl = StubDecl('stub')

            def decls(self):
                return [self._decl]

            def __getitem__(self, d):
                return z3.IntVal(1)

        class UnknownForTargetSolver:
            def __init__(self):
                nonlocal call_count
                self._force_unknown = (call_count == target_idx)
                call_count += 1

            def set(self, *args, **kwargs):
                return None

            def add(self, *args):
                return None

            def push(self):
                return None

            def pop(self):
                return None

            def check(self):
                if self._force_unknown:
                    return z3.unknown
                return z3.sat

            def reason_unknown(self):
                if self._force_unknown:
                    return 'timeout'
                return ''

            def model(self):
                if self._force_unknown:
                    raise AssertionError('model() must not be called on unknown result')
                return StubModel()

        skipped = {}
        err = io.StringIO()
        with mock.patch('medial_pruning_flow.z3.Solver', new=UnknownForTargetSolver):
            with redirect_stderr(err):
                witnesses = medial_pruning_flow.extract_witnesses(skipped_unknown=skipped)

        self.assertNotIn(target, witnesses)
        self.assertEqual(skipped, {target: 'timeout'})
        self.assertIn(target, err.getvalue())
        self.assertIn('unknown', err.getvalue())
        self.assertEqual(len(witnesses) + len(skipped), len(target_names))

    def test_extract_witnesses_raises_on_unsat(self):
        class AlwaysUnsatSolver:
            def set(self, *args, **kwargs):
                return None

            def add(self, *args):
                return None

            def push(self):
                return None

            def pop(self):
                return None

            def check(self):
                return z3.unsat

        with mock.patch('medial_pruning_flow.z3.Solver', new=AlwaysUnsatSolver):
            with self.assertRaises(RuntimeError):
                medial_pruning_flow.extract_witnesses()


if __name__ == '__main__':
    unittest.main()
