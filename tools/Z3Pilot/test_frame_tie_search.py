import unittest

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
        witnesses = frame_tie_search.extract_witnesses()
        self.assertEqual(len(witnesses), 12)
        for name, vals in witnesses.items():
            self.assertGreater(len(vals), 0, name)


if __name__ == '__main__':
    unittest.main()
