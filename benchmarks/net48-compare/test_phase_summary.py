import csv
import os
import tempfile
import unittest

import phase_summary as ps


class PhaseSummaryTests(unittest.TestCase):
    def write(self, rows):
        f = tempfile.NamedTemporaryFile('w', suffix='.csv', delete=False, newline='')
        w = csv.writer(f)
        w.writerow('stratum,runtime,round,threads,mask,case,op,phase,ms'.split(','))
        w.writerows(rows)
        f.close()
        self.addCleanup(os.remove, f.name)
        return f.name

    def test_median_over_rounds_then_sum_over_cases(self):
        rows = []
        for rt, vals in (('net10.0', (10, 12, 11)), ('net48', (20, 40, 30))):
            for i, v in enumerate(vals):
                rows.append(['s', rt, i + 1, 'all', '', 'a', 'union', 'rounding', v])
                rows.append(['s', rt, i + 1, 'all', '', 'b', 'union', 'rounding', 2 * v])
        m = ps.medians(self.write(rows))
        self.assertEqual(33.0, m[('net10.0', 'rounding')])   # 11 + 22
        self.assertEqual(90.0, m[('net48', 'rounding')])     # 30 + 60

    def test_share_is_b_minus_a_over_c_minus_a(self):
        self.assertAlmostEqual(0.5, ps.share(10, 15, 20))
        self.assertAlmostEqual(0.0, ps.share(10, 10, 20))
        self.assertAlmostEqual(1.0, ps.share(10, 20, 20))
        self.assertIsNone(ps.share(10, 12, 10))    # no excess
        self.assertIsNone(ps.share(10, 12, 9))

    def test_total_sums_only_undotted_phases(self):
        m = {('net48', 'rounding'): 10.0, ('net48', 'rounding.search'): 4.0, ('net48', 'pairs'): 5.0}
        self.assertEqual(15.0, ps.total(m, 'net48'))

    def test_render_has_the_share_column_for_three_runtimes(self):
        rows = []
        for rt, v in (('net10.0', 10), ('net10.0-ns20', 12), ('net48', 20)):
            rows.append(['s', rt, 1, 'all', '', 'a', 'union', 'rounding', v])
        out = ps.render(ps.medians(self.write(rows)))
        self.assertIn('library share of the excess', out)
        self.assertIn('| rounding | 10 | 12 | 20 | 0.20 |', out)
        self.assertIn('**0.20**', out)

    def test_render_without_ns20_has_no_share_column(self):
        rows = [['s', rt, 1, 'all', '', 'a', 'union', 'rounding', v] for rt, v in (('net10.0', 10), ('net48', 20))]
        self.assertNotIn('library share', ps.render(ps.medians(self.write(rows))))


if __name__ == '__main__':
    unittest.main()
