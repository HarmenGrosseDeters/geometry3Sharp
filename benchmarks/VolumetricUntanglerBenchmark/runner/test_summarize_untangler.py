#!/usr/bin/env python3
"""Unit tests for summarize_untangler.py."""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import summarize_untangler as su


def make_row(
    track="1B-projected",
    name="1001",
    hexes="1000",
    status="Success",
    fail_class="NONE",
    init_inv="10",
    final_inv="0",
    untangle_s="1.25",
    min_sj="0.25",
    oracle_ok="True",
    boundary_exact="True",
    pow2_exact="",
    par_exact="",
    inv_on_bnd="0",
    inv_interior="0",
    inv_with_2d_fold="0",
    folded_bquads="0",
    edge_folded_bquads="0",
    cad_flip_bquads="0",
    reflex_bquads="0",
    collapsed_bquads="0",
    note="",
):
    return {
        "track": track,
        "dataset": "thingi",
        "name": name,
        "hexes": hexes,
        "free_vtx": "500",
        "bquads": "200",
        "status": status,
        "fail_class": fail_class,
        "init_invalid": init_inv,
        "final_invalid": final_inv,
        "stages": "2",
        "sweeps": "12",
        "untangle_s": untangle_s,
        "prep_s": "2.0",
        "min_sj": min_sj,
        "oracle_ok": oracle_ok,
        "boundary_exact": boundary_exact,
        "pow2_exact": pow2_exact,
        "par_exact": par_exact,
        "inv_on_bnd": inv_on_bnd,
        "inv_interior": inv_interior,
        "inv_with_2d_fold": inv_with_2d_fold,
        "folded_bquads": folded_bquads,
        "edge_folded_bquads": edge_folded_bquads,
        "cad_flip_bquads": cad_flip_bquads,
        "reflex_bquads": reflex_bquads,
        "collapsed_bquads": collapsed_bquads,
        "note": note,
    }


def ok_canary(name="canary-cube-n4-clean"):
    return make_row(track="canary", name=name, pow2_exact="true", par_exact="true")


class SummarizeUntanglerTests(unittest.TestCase):
    def test_clean_passing_run_passes(self):
        ids = ["1", "2"]
        rows = [
            make_row(name="1", pow2_exact="true", par_exact="true"),
            make_row(name="2", pow2_exact="true", par_exact="true"),
        ]
        res = su.evaluate([ok_canary()], [("2-perturbed", rows, False)], ids)
        self.assertEqual(res["verdict"], "PASS")
        self.assertEqual(res["exit_code"], 0)
        self.assertEqual(res["total_over_20"], 0)
        self.assertIn("2/2 (100.0%)", res["markdown"])

    def test_over_20s_rule_is_flagged(self):
        ids = [str(i) for i in range(1, 22)]
        rows = [make_row(name=str(i), untangle_s="1.0") for i in range(1, 21)]
        rows.append(make_row(name="21", untangle_s="21.5"))
        res = su.evaluate([ok_canary()], [("1A-raw-pillow", rows, False)], ids)
        self.assertEqual(res["verdict"], "WARN")
        self.assertEqual(res["exit_code"], 0)
        self.assertEqual(res["total_over_20"], 1)
        self.assertIn("21.500", res["markdown"])
        self.assertIn("`21`", res["markdown"])

    def test_silent_oracle_fail_kills_run(self):
        ids = ["1"]
        rows = [make_row(name="1", oracle_ok="False", note="SILENT_ORACLE_FAIL: corner orient")]
        res = su.evaluate([ok_canary()], [("1A-raw-pillow", rows, False)], ids)
        self.assertEqual(res["verdict"], "KILL")
        self.assertEqual(res["exit_code"], 1)
        self.assertTrue(any("SILENT_ORACLE_FAIL" in r for r in res["kill_reasons"]))

    def test_q2d_quad_fold_feasible_denominator(self):
        ids = ["1", "2", "3"]
        rows = [
            make_row(name="1"),
            make_row(
                name="2",
                status="InvertedElements",
                fail_class="Q_2D_QuadFold",
                final_inv="5",
                min_sj="-1.0",
                oracle_ok="False",
                inv_on_bnd="5",
                inv_with_2d_fold="4",
                folded_bquads="12",
                edge_folded_bquads="7",
                cad_flip_bquads="3",
                reflex_bquads="4",
                collapsed_bquads="1",
            ),
            make_row(name="3", folded_bquads="2"),
        ]
        res = su.evaluate([ok_canary()], [("1B-projected", rows, True)], ids)
        s = res["summaries"][0]
        self.assertEqual(s["ok_count"], 2)
        self.assertEqual(s["eval_count"], 3)
        self.assertEqual(s["feas_ok"], 2)
        self.assertEqual(s["feas_den"], 2)
        self.assertEqual(s["qfold_info"]["count"], 1)
        self.assertEqual(s["qfold_info"]["sum_folded"], 12)
        self.assertEqual(s["qfold_info"]["inv_with_2d_fold"], 4)
        self.assertEqual(s["ok_with_fold"], 1)

    def test_missing_id_invalidates_run(self):
        ids = ["1", "2"]
        rows = [make_row(name="1")]
        res = su.evaluate([ok_canary()], [("1A-raw-pillow", rows, False)], ids)
        self.assertEqual(res["verdict"], "INVALID")
        self.assertEqual(res["exit_code"], 1)
        self.assertTrue(any("missing 1" in r for r in res["invalid_reasons"]))

    def test_invariance_failure_invalidates_run(self):
        ids = ["1", "2"]
        rows = [
            make_row(name="1", pow2_exact="false", par_exact="true"),
            make_row(name="2", pow2_exact="true", par_exact="false"),
        ]
        res = su.evaluate([ok_canary()], [("2-perturbed", rows, False)], ids)
        self.assertEqual(res["verdict"], "INVALID")
        self.assertEqual(res["exit_code"], 1)
        self.assertTrue(any("pow2_exact=false" in r for r in res["invalid_reasons"]))
        self.assertTrue(any("par_exact=false" in r for r in res["invalid_reasons"]))

    def test_proof_based_pin_classes_and_extra_class_rendered(self):
        ids = ["1", "2", "3", "4"]
        rows = [
            make_row(name="1"),
            make_row(name="2", status="InvertedElements", fail_class="P_BndPinProven", final_inv="1", min_sj="-1.0", oracle_ok="False", inv_on_bnd="1"),
            make_row(name="3", status="InvertedElements", fail_class="C_BndConstrained", final_inv="2", min_sj="-1.0", oracle_ok="False", inv_on_bnd="2"),
            make_row(name="4", status="InvertedElements", fail_class="X_UnexpectedClass", final_inv="1", min_sj="-1.0", oracle_ok="False", inv_on_bnd="1"),
        ]
        res = su.evaluate([ok_canary()], [("1A-raw-pillow", rows, False), ("2-perturbed", [make_row(name=i) for i in ids], False)], ids)
        md = res["markdown"]
        self.assertIn("`P_BndPinProven`", md)
        self.assertIn("`C_BndConstrained`", md)
        self.assertIn("`X_UnexpectedClass`", md)
        self.assertNotIn("`Q_BndPinLock`", md)
        self.assertIn("regression check only", md)


if __name__ == "__main__":
    unittest.main()
