from contextlib import redirect_stderr
import io
import unittest
from unittest import mock

import z3

from check_pilot_obligations import run_test
import frame_tie_search


class FrameTieSearchTests(unittest.TestCase):
    def test_frame_tie_search(self):
        run_test(self, frame_tie_search.run, 'Z3_FRAME_TIE_SEARCH_REPORT')

    def test_every_family_has_unsat_and_sat_obligations(self):
        rows = frame_tie_search.obligations()
        names = [r[0] for r in rows]
        self.assertEqual(len(names), len(set(names)))

        families = {
            'f1_mostly_inside': lambda n: 'mostly_inside' in n,
            'f2_encloses': lambda n: 'encloses' in n,
            'f3_majority_vote': lambda n: 'sample' in n or 'fallback_even' in n,
            'f4_carried_depth': lambda n: 'carried_depth' in n,
        }
        matched = 0
        for fam, pred in families.items():
            frows = [r for r in rows if pred(r[0])]
            matched += len(frows)
            unsat_n = sum(1 for r in frows if r[3] == 'unsat')
            sat_n = sum(1 for r in frows if r[3] == 'sat')
            self.assertEqual((unsat_n, sat_n), (1, 3), fam)
        self.assertEqual(matched, len(rows))

    def test_witnesses_extract_concrete_assignments(self):
        skipped = {}
        witnesses = frame_tie_search.extract_witnesses(skipped_unknown=skipped)
        self.assertEqual(len(witnesses) + len(skipped), 12)
        self.assertTrue(set(witnesses).isdisjoint(skipped))
        if z3.get_version_string() == '4.15.4':
            self.assertEqual(len(skipped), 0)
            self.assertEqual(len(witnesses), 12)
        else:
            self.assertGreater(len(witnesses), 0)
        for name, vals in witnesses.items():
            self.assertGreater(len(vals), 0, name)

    def test_extract_witnesses_skips_and_reports_unknown_without_treating_as_sat(self):
        sat_names = [name for name, _p, _g, exp in frame_tie_search.obligations() if exp == 'sat']
        target = sat_names[0]
        real_solver = z3.Solver
        call_count = 0

        class UnknownForFirstSolver:
            def __init__(self):
                nonlocal call_count
                self._force_unknown = (call_count == 0)
                call_count += 1
                self._inner = real_solver()

            def set(self, *args, **kwargs):
                return self._inner.set(*args, **kwargs)

            def add(self, *args):
                return self._inner.add(*args)

            def check(self):
                if self._force_unknown:
                    return z3.unknown
                return self._inner.check()

            def reason_unknown(self):
                if self._force_unknown:
                    return 'timeout'
                return self._inner.reason_unknown()

            def model(self):
                if self._force_unknown:
                    raise AssertionError('model() must not be called on unknown result')
                return self._inner.model()

        skipped = {}
        err = io.StringIO()
        with mock.patch('frame_tie_search.z3.Solver', new=UnknownForFirstSolver):
            with redirect_stderr(err):
                witnesses = frame_tie_search.extract_witnesses(skipped_unknown=skipped)

        self.assertNotIn(target, witnesses)
        self.assertEqual(skipped, {target: 'timeout'})
        self.assertIn(target, err.getvalue())
        self.assertIn('unknown', err.getvalue())
        self.assertEqual(len(witnesses) + len(skipped), len(sat_names))

    def test_extract_witnesses_raises_on_unsat(self):
        class AlwaysUnsatSolver:
            def set(self, *args, **kwargs):
                return None

            def add(self, *args):
                return None

            def check(self):
                return z3.unsat

        with mock.patch('frame_tie_search.z3.Solver', new=AlwaysUnsatSolver):
            with self.assertRaises(RuntimeError):
                frame_tie_search.extract_witnesses()


if __name__ == '__main__':
    unittest.main()
