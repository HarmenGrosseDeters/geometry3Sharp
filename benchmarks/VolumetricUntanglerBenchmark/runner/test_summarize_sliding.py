#!/usr/bin/env python3
"""Unit tests for summarize_sliding.py (amended #3092 pre-registration gates)."""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import summarize_sliding as ss


def make_row(name="1", status="Success", fail_class="NONE", oracle_ok="True", min_sj="0.15",
             folds="0", hd_pct="0.3", elapsed_s="1.5", pow2="", par=""):
    return {
        "name": name, "status": status, "fail_class": fail_class,
        "oracle_ok": oracle_ok, "min_sj": min_sj, "folded_bquads": folds,
        "hausdorff_pct": hd_pct, "elapsed_s": elapsed_s,
        "pow2_exact": pow2, "par_exact": par,
    }


class SummarizeSlidingTests(unittest.TestCase):
    def test_go_on_90_fixed_denominator(self):
        rows = [make_row(name=str(i)) for i in range(82)]
        rows += [make_row(name=str(i), min_sj="0.05", fail_class="Q_LowMinSJ") for i in range(82, 90)]
        rows += [make_row(name=str(i), status="SkippedPrep", oracle_ok="False", hd_pct="") for i in range(90, 100)]
        r = ss.evaluate(rows, expected_prepared=90)
        self.assertEqual(r["verdict"], "GO")
        self.assertEqual(r["denom"], 90)
        self.assertEqual(r["prep_skips"], 10)
        self.assertEqual(r["full_ok"], 82)

    def test_kill_rule_3_hausdorff_over_05(self):
        rows = [make_row(name=str(i), hd_pct="0.8") for i in range(90)]
        r = ss.evaluate(rows, expected_prepared=90)
        self.assertEqual(r["verdict"], "KILL")
        self.assertTrue(any("Kill 3" in k for k in r["kills"]))

    def test_fixed_denominator_does_not_exclude_qfold(self):
        rows = [make_row(name=str(i)) for i in range(60)]
        rows += [make_row(name=str(i), status="InvertedElements", fail_class="Q_2D_QuadFold", oracle_ok="False", folds="5") for i in range(60, 90)]
        r = ss.evaluate(rows, expected_prepared=90)
        self.assertEqual(r["denom"], 90)
        self.assertEqual(r["full_ok"], 60)
        self.assertEqual(r["verdict"], "KILL")
        self.assertTrue(any("Kill 2" in k for k in r["kills"]))


if __name__ == "__main__":
    unittest.main()
