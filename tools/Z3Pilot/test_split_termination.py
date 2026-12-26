import json
import math
import os
import pathlib
import unittest

import split_termination as st


class SplitTerminationTests(unittest.TestCase):
    """Pilot 4 (QA 2.0 T14): the termination of the midpoint split of DMeshAABBTree3's build (split_termination.py)."""

    @classmethod
    def setUpClass(cls):
        cls.report = st.run(int(os.environ.get('Z3_PILOT_TIMEOUT_MS', '120000')))
        out = os.environ.get('Z3_SPLIT_TERMINATION_REPORT')
        if out:
            pathlib.Path(out).write_text(json.dumps(cls.report, indent=2) + '\n')

    def test_obligations_hold_and_are_not_vacuous(self):
        self.assertTrue(self.report['passed'], json.dumps(self.report, indent=2))
        for r in self.report['obligations']:
            self.assertEqual(r['expected'], r['result'], r['name'])
            self.assertEqual('sat', r['assumptions_result'], r['name'])

    def test_the_midpoint_witnesses_replay_in_plain_floats(self):
        by_name = {r['name']: r for r in self.report['obligations']}
        onto_b = by_name['O2_midpoint_can_round_onto_b_(the_case_of_the_guard)']['witness']
        a, b = float(onto_b['a']), float(onto_b['b'])
        self.assertTrue(a < b and (b + a) * 0.5 == b)
        onto_a = by_name['O2_midpoint_can_round_onto_a']['witness']
        a, b = float(onto_a['a']), float(onto_a['b'])
        self.assertTrue(a < b and (b + a) * 0.5 == a)
        for name, sign in (('O2b_midpoint_can_be_plus_infinity_(finite_centers)', 1), ('O2b_midpoint_can_be_minus_infinity_(finite_centers)', -1)):
            w = by_name[name]['witness']
            a, b = float(w['a']), float(w['b'])
            self.assertTrue(a < b and math.isfinite(a) and math.isfinite(b))
            self.assertTrue(math.isinf((b + a) * 0.5) and (b + a) * 0.5 * sign > 0, name)

    def test_the_obligation_set(self):
        names = [r['name'] for r in self.report['obligations']]
        self.assertEqual(6, sum(n.startswith('O1_') for n in names))
        self.assertEqual(2, sum(n.startswith('O2b_') for n in names))
        self.assertEqual(len(set(names)), len(names))


if __name__ == '__main__':
    unittest.main()
