#!/usr/bin/env python3
"""Unit tests for summarize_sliding.py (amended #3092 gates + Amendment #3 resolution scan)."""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import summarize_sliding as ss


def make_row(name="1", track="1C-sliding", hexes="1000", status="Success", fail_class="NONE",
             oracle_ok="True", min_sj="0.15", folds="0", hd_pct="0.3", elapsed_s="1.5",
             pow2="", par=""):
    return {
        "track": track, "name": name, "hexes": hexes, "status": status, "fail_class": fail_class,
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

    def test_stage0_paired_denominator_never_exceeds_90(self):
        c1 = [make_row(name=str(i)) for i in range(90)]
        c1 += [make_row(name=str(i), status="SkippedPrep", oracle_ok="False", hd_pct="") for i in range(90, 100)]
        s0 = [make_row(name=str(i), track="1S-stage0", hd_pct="1.4") for i in range(84)]
        s0 += [make_row(name=str(i), track="1S-stage0", status="Cancelled", fail_class="T_Timeout", oracle_ok="False", hd_pct="0", folds="0") for i in range(84, 90)]
        s0 += [make_row(name=str(i), track="1S-stage0", hd_pct="0") for i in range(90, 97)]
        s0 += [make_row(name=str(i), track="1S-stage0", status="Timeout", oracle_ok="False", hd_pct="") for i in range(97, 100)]
        r = ss.evaluate(c1, s0, expected_prepared=90)
        self.assertEqual(r["stage0"]["valid"], 84)
        self.assertEqual(r["stage0"]["denom"], 90)
        self.assertEqual(r["stage0"]["all_rows_valid"], 91)
        self.assertEqual(r["stage0"]["all_rows_n"], 100)
        self.assertEqual(r["stage0"]["hd_measured"], 84)
        self.assertAlmostEqual(r["stage0"]["med_hd"], 1.4, places=3)
        self.assertEqual(r["stage0"]["fold_ok"], 84)
        self.assertNotIn("91/90", r["markdown"])
        self.assertIn("84/90", r["markdown"])

    def test_timeout_zero_hd_and_folds_excluded(self):
        rows = [make_row(name=str(i), hd_pct="0.8", folds="0") for i in range(89)]
        rows += [make_row(name="89", status="Cancelled", fail_class="T_Timeout", oracle_ok="False", hd_pct="0", folds="0", elapsed_s="120")]
        r = ss.evaluate(rows, expected_prepared=90)
        self.assertEqual(r["hd_measured"], 89)
        self.assertAlmostEqual(r["med_hd"], 0.8, places=3)
        self.assertEqual(r["fold_ok"], 89)

    def test_real_data_determinism_gate(self):
        rows = [make_row(name=str(i), pow2="true", par="true") for i in range(89)]
        rows += [make_row(name="89", pow2="false", par="true")]
        r = ss.evaluate(rows, expected_prepared=90)
        self.assertEqual(r["verdict"], "KILL")
        self.assertEqual(r["determinism"]["pow2_true"], 89)
        self.assertEqual(r["determinism"]["pow2_false"], 1)
        self.assertEqual(r["determinism"]["par_true"], 90)

    def test_multicap_feasible_and_infeasible_and_cap_violation(self):
        # 20k: 30 feasible, 40k: 65 feasible (>=63/90), 60k: 50 feasible -> FEASIBLE
        rows = []
        for i in range(90):
            rows.append(make_row(name=str(i), track="1C-cap20k", hexes="19000", hd_pct="0.4" if i < 30 else "0.9", elapsed_s="10", pow2="true", par="true"))
            rows.append(make_row(name=str(i), track="1C-cap40k", hexes="39000", hd_pct="0.4" if i < 65 else "0.7", elapsed_s="15"))
            rows.append(make_row(name=str(i), track="1C-cap60k", hexes="55000", hd_pct="0.4" if i < 50 else "0.6", elapsed_s="18" if i < 50 else "25"))
        r = ss.evaluate(rows, expected_prepared=90)
        self.assertEqual(r["mode"], "multicap")
        self.assertEqual(r["verdict"], "FEASIBLE")
        self.assertEqual(r["exit_code"], 0)
        self.assertEqual(r["caps"][40000]["feas_ok"], 65)
        self.assertEqual(r["determinism"]["pow2_true"], 90)

        # Hard cap violation turns verdict INFEASIBLE
        rows[0]["hexes"] = "20001"
        r2 = ss.evaluate(rows, expected_prepared=90)
        self.assertEqual(r2["verdict"], "INFEASIBLE")
        self.assertEqual(r2["cap_violations"], 1)

        # All caps < 63/90 -> INFEASIBLE
        rows_inf = []
        for i in range(90):
            rows_inf.append(make_row(name=str(i), track="1C-cap20k", hexes="19000", hd_pct="0.8", elapsed_s="12", pow2="true", par="true"))
            rows_inf.append(make_row(name=str(i), track="1C-cap40k", hexes="39000", hd_pct="0.4" if i < 20 else "0.6", elapsed_s="18"))
            rows_inf.append(make_row(name=str(i), track="1C-cap60k", hexes="59000", hd_pct="0.4" if i < 30 else "0.55", elapsed_s="25"))
        r3 = ss.evaluate(rows_inf, expected_prepared=90)
        self.assertEqual(r3["verdict"], "INFEASIBLE")
        self.assertEqual(r3["exit_code"], 1)
        self.assertEqual(r3["max_cap_feasible"], 20)

    def test_phase_timing_table(self):
        rows = [
            dict(make_row(name="1", track="1C-cap20k", hexes="12000", hd_pct="0.8", elapsed_s="10.0"),
                 note="cap=20000 ph[oct=1.000,samp=2.000,bvh=0.500;s_reb=0.400,s_proj=2.100,s_unt=3.500,s_eval=0.500;r0=0.200/1.000/1.500,r1=0.200/1.100/2.000]"),
            dict(make_row(name="2", track="1C-cap20k", hexes="15000", hd_pct="0.7", elapsed_s="14.0"),
                 note="cap=20000 ph[oct=2.000,samp=4.000,bvh=1.000;s_reb=0.600,s_proj=3.000,s_unt=5.000,s_eval=0.800;r0=0.300/1.500/2.500,r1=0.300/1.500/2.500]"),
        ]
        r = ss.evaluate(rows, expected_prepared=0)
        self.assertIn("### Phase Times (s) — median / p90", r["markdown"])
        self.assertIn("rounds=4", r["markdown"])
        self.assertIn("1.500 / 1.000", r["markdown"])


if __name__ == "__main__":
    unittest.main()
