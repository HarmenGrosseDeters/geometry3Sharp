#!/usr/bin/env python3
"""Unit tests for benchmarks/TerrainSlopesAndBasins/run_terrain.py."""

import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_terrain as rt


def _clean_basins_drv(**overrides):
    rec = {
        "ok": True,
        "status": "Ok",
        "message": "",
        "leaf_count": 2,
        "closed_node_count": 1,
        "closed_leaf_count": 1,
        "closed_nodes": [
            {
                "is_leaf": True,
                "min_height": 10.0,
                "level": 10.0,
                "spill_level": 12.0,
                "depth": 2.0,
                "capacity": 50.0,
                "area_spill": 40.0,
                "vol_half": 12.0,
                "area_half": 20.0,
            }
        ],
    }
    rec.update(overrides)
    return rec


def _clean_basins_judge(**overrides):
    rec = {
        "all_finite": True,
        "ref_leaf_count": 2,
        "n_flats_gt1": 1,
        "max_flat_size": 4,
        "ref_closed_node_count": 1,
        "ref_closed_leaf_count": 1,
        "ref_total_closed_leaf_capacity": 50.0,
        "ref_closed_nodes": [
            {
                "is_leaf": True,
                "min_height": 10.0,
                "level": 10.0,
                "spill_level": 12.0,
                "depth": 2.0,
                "capacity": 50.0,
                "area_spill": 40.0,
                "vol_half": 12.0,
                "area_half": 20.0,
            }
        ],
    }
    rec.update(overrides)
    return rec


def _clean_slope_drv(**overrides):
    rec = {
        "ok": True,
        "status": "Success",
        "is_complete": True,
        "message": "",
        "cut_volume": 100.0,
        "fill_volume": 25.0,
        "volume": 125.0,
        "piece_vol_sum": 125.0,
        "used_toe_lowering": 1e-6,
    }
    rec.update(overrides)
    return rec


def _clean_slope_judge(**overrides):
    rec = {
        "reg_n_tris": 100,
        "comp_n_tris": 1000,
        "reg_all_finite": True,
        "reg_valid_indices": True,
        "reg_dup_vert_tris": 0,
        "comp_all_finite": True,
        "comp_valid_indices": True,
        "comp_dup_vert_tris": 0,
        "inverted_slope_tris": 0,
        "steep_slope_tris": 0,
        "max_slope_ratio_vs_spec": 0.999999,
        "n_catch_pts": 80,
        "catch_nonfinite": 0,
        "catch_off_footprint": 0,
        "max_catch_terrain_err": 1e-9,
        "inverted_comp_tris": 0,
        "xy_overlap_pairs": 0,
        "terr_area2d": 6400.0,
        "comp_area2d": 6400.0,
        "area2d_rel_err": 0.0,
        "overlay_area_rel_err": 0.0,
        "bbox_err": 0.0,
        "ref_cut_vol": 100.0,
        "ref_fill_vol": 25.0,
        "ref_cut_area": 50.0,
        "ref_fill_area": 15.0,
    }
    rec.update(overrides)
    return rec


class TestRunTerrain(unittest.TestCase):
    def test_selfcheck_canaries_and_14_planted(self):
        res = rt.run_selfcheck()
        self.assertTrue(res["selftest_ok"])
        self.assertEqual(res["basins_canary"]["verdict"], "right")
        for scen in rt.SLOPE_SCENARIOS:
            self.assertEqual(res["slopes_canary"][scen]["verdict"], "right")
        self.assertEqual(res["planted_count"], 14)

    def test_basins_verdict_fail_closed_missing_and_malformed(self):
        drv = _clean_basins_drv()
        self.assertEqual(rt.classify_basins_verdict(drv, _clean_basins_judge())[0], "right")
        self.assertEqual(rt.classify_basins_verdict(drv, _clean_basins_judge(), timed_out=True)[0], "timeout")
        self.assertEqual(rt.classify_basins_verdict(drv, _clean_basins_judge(), crashed=True)[0], "crash")
        self.assertEqual(rt.classify_basins_verdict(drv, _clean_basins_judge(), patch_failed=True), ("not_judged", "patch_load_failed", {}))
        self.assertEqual(rt.classify_basins_verdict(_clean_basins_drv(ok=False, status="InvalidInput"), _clean_basins_judge())[0], "refused")
        # Driver omits a second closed node (prefix of ref_closed_nodes -> zip alone would miss it)
        j_two = _clean_basins_judge(ref_closed_node_count=2, ref_closed_leaf_count=2)
        j_two["ref_closed_nodes"].append(dict(j_two["ref_closed_nodes"][0], min_height=20.0, level=20.0, spill_level=22.0))
        self.assertEqual(rt.classify_basins_verdict(drv, j_two)[0], "wrong_basins")

        for k in rt.REQUIRED_BASINS_JUDGE_KEYS:
            j = _clean_basins_judge()
            del j[k]
            v, det, _ = rt.classify_basins_verdict(drv, j)
            self.assertEqual(v, "not_judged", f"missing basins key {k} not fail-closed")
            self.assertIn(k, det)
        for bad in (None, 0, 1, "true"):
            v, _, _ = rt.classify_basins_verdict(drv, _clean_basins_judge(all_finite=bad))
            self.assertEqual(v, "not_judged")
        for ik in ("ref_leaf_count", "n_flats_gt1", "max_flat_size", "ref_closed_node_count", "ref_closed_leaf_count"):
            for bad in (None, True, -1, "0"):
                v, _, _ = rt.classify_basins_verdict(drv, _clean_basins_judge(**{ik: bad}))
                self.assertEqual(v, "not_judged")
        for bad_cap in (None, float("nan"), float("inf"), "50.0", True):
            v, _, _ = rt.classify_basins_verdict(drv, _clean_basins_judge(ref_total_closed_leaf_capacity=bad_cap))
            self.assertEqual(v, "not_judged")
        # Malformed closed node elements must fail-closed to not_judged before sorting
        bad_nodes = [
            "not_a_dict",
            {},
            dict(_clean_basins_drv()["closed_nodes"][0], min_height=None),
            dict(_clean_basins_drv()["closed_nodes"][0], capacity=float("nan")),
            dict(_clean_basins_drv()["closed_nodes"][0], is_leaf="false"),
            dict(_clean_basins_drv()["closed_nodes"][0], is_leaf=1),
        ]
        for bn in bad_nodes:
            v_drv, _, _ = rt.classify_basins_verdict(_clean_basins_drv(closed_nodes=[bn]), _clean_basins_judge())
            self.assertEqual(v_drv, "not_judged", f"malformed driver node {bn!r} did not fail closed")
            v_ref, _, _ = rt.classify_basins_verdict(drv, _clean_basins_judge(ref_closed_nodes=[bn]))
            self.assertEqual(v_ref, "not_judged", f"malformed judge node {bn!r} did not fail closed")

    def test_slope_verdict_fail_closed_missing_and_malformed(self):
        drv = _clean_slope_drv()
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge())[0], "right")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(), timed_out=True)[0], "timeout")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(), crashed=True)[0], "crash")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(), patch_failed=True), ("not_judged", "patch_load_failed", {}))
        self.assertEqual(rt.classify_slope_verdict(_clean_slope_drv(status="NoDaylight", is_complete=False), _clean_slope_judge())[0], "refused")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(overlay_area_rel_err=0.05))[0], "not_judged")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(comp_n_tris=0, bbox_err=None))[0], "wrong_shape")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(inverted_comp_tris=1))[0], "wrong_shape")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(xy_overlap_pairs=1))[0], "wrong_shape")
        self.assertEqual(rt.classify_slope_verdict(_clean_slope_drv(used_toe_lowering=0.1), _clean_slope_judge(), tolerance=0.05)[0], "wrong_toe_or_catch")
        self.assertEqual(rt.classify_slope_verdict(_clean_slope_drv(fill_volume=35.0, volume=135.0, piece_vol_sum=135.0), _clean_slope_judge())[0], "wrong_volume")

        for k in rt.REQUIRED_SLOPE_JUDGE_KEYS:
            j = _clean_slope_judge()
            del j[k]
            v, det, _ = rt.classify_slope_verdict(drv, j)
            self.assertEqual(v, "not_judged", f"missing slope key {k} not fail-closed")
            self.assertIn(k, det)
        for bk in ("reg_all_finite", "reg_valid_indices", "comp_all_finite", "comp_valid_indices"):
            for bad in (None, 0, 1, "true"):
                v, _, _ = rt.classify_slope_verdict(drv, _clean_slope_judge(**{bk: bad}))
                self.assertEqual(v, "not_judged")
        for ik in ("reg_n_tris", "comp_n_tris", "inverted_slope_tris", "steep_slope_tris", "xy_overlap_pairs"):
            for bad in (None, True, -1, "0"):
                v, _, _ = rt.classify_slope_verdict(drv, _clean_slope_judge(**{ik: bad}))
                self.assertEqual(v, "not_judged")

    def test_resume_provenance_and_split_mismatch(self):
        prov = {
            "library_commit": "abc123",
            "harness_sha256": "h1",
            "driver_sha256": "d1",
            "judge_cpp_sha256": "j1",
            "library_dll_sha256": "l1",
        }
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "rows.jsonl")
            row = {"idx": 0, "split": "main", "mode": "basins"}
            row.update(prov)
            with open(p, "w", encoding="utf-8") as f:
                f.write(json.dumps(row) + "\n")
            self.assertEqual(rt._load_existing_rows(p, prov, expected_split="main"), {(0, "basins")})
            with self.assertRaises(RuntimeError):
                rt._load_existing_rows(p, prov, expected_split="stress")
            for k in prov:
                bad = dict(prov)
                bad[k] = "other"
                with self.assertRaises(RuntimeError):
                    rt._load_existing_rows(p, bad, expected_split="main")

    def test_help_formatting_timeout_and_synthetic_patches(self):
        help_txt = rt.build_parser().format_help()
        self.assertIn("95%", help_txt)
        self.assertFalse(issubclass(rt._CaseTimeout, Exception))
        self.assertTrue(issubclass(rt._CaseTimeout, BaseException))
        for k in ("syn_flat_sheet", "syn_terraced_bowl", "syn_triple_equal_saddle", "syn_flat_rim_shelf", "syn_stepped_plateau"):
            p = rt.make_synthetic_stress_patch(k)
            self.assertEqual(len(p["z_rows"]), rt.PATCH_CELLS + 1)
            self.assertEqual(len(p["z_rows"][0]), rt.PATCH_CELLS + 1)


if __name__ == "__main__":
    unittest.main()
