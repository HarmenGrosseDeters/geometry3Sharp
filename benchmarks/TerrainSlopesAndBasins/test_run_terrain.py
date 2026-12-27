#!/usr/bin/env python3
"""Unit tests for benchmarks/TerrainSlopesAndBasins/run_terrain.py."""

import argparse
import contextlib
import io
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
        "reg_comp_missing": 0,
        "max_reg_comp_z_err": 1e-10,
        "reg_border_edges": 84,
        "reg_border_non_toe_edges": 80,
        "catch_missing_reg_border": 0,
        "max_catch_to_reg_border_err": 1e-9,
        "reg_border_missing_catch": 0,
        "max_reg_border_to_catch_err": 1e-9,
        "active_toe_samples": 16,
        "toe_missing_on_region": 0,
        "max_toe_region_err": 1e-6,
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
        "oracle_reaches_boundary": False,
        "oracle_active_cells": 400,
        "oracle_cut_vol": 100.0,
        "oracle_fill_vol": 25.0,
        "oracle_max_z_err": 0.01,
        "oracle_p99_z_err": 0.005,
        "oracle_mean_z_err": 0.002,
        "oracle_l1_vol_diff": 0.1,
        "oracle_wrong_side_vol": 0.0,
        "oracle_undecided_vol": 0.0,
    }
    rec.update(overrides)
    return rec


class TestRunTerrain(unittest.TestCase):
    def test_selfcheck_canaries_and_37_planted(self):
        res = rt.run_selfcheck()
        self.assertTrue(res["selftest_ok"])
        self.assertEqual(res["basins_canary"]["verdict"], "right")
        for scen in rt.SLOPE_SCENARIOS:
            self.assertEqual(res["slopes_canary"][scen]["verdict"], "right")
        self.assertFalse(res["daylight_canary"]["daylighting_reaches_boundary"])
        self.assertTrue(res["daylight_canary"]["nodaylight_reaches_boundary"])
        self.assertEqual(res["planted_count"], 37)
        # (the hollow behind the ridge holds about 8.5 m³; behind 7 mm the judge takes both answers and says so)
        for height, undecided in ((0.007, 8.5), (0.06, 0.0)):
            ridge = res["ridge_canary"][height]
            self.assertAlmostEqual(ridge["undecided_volume"], undecided, delta=0.5)
            self.assertAlmostEqual(ridge["fill_volume"], ridge["oracle_fill_volume"], delta=1.0)
        self.assertEqual(res["level_ground_canary"], "right")
        by_name = {p["name"]: p["detail"] for p in res["planted"]}
        self.assertTrue(by_name["P18_wrong_side_cut_pad"].startswith("wrong_side_vol="))
        self.assertTrue(by_name["P19_wrong_side_auto_open"].startswith("wrong_side_vol="))
        self.assertTrue(by_name["P21_slope_3x_flatter_auto_open"].startswith("oracle_p99_z_err="))
        self.assertTrue(by_name["P25_region_half_steep_cut_pad"].startswith("max_reg_comp_z_err="))
        self.assertTrue(by_name["P26_catch_in_corner_cut_pad"].startswith("max_catch_to_reg_border_err="))
        self.assertTrue(by_name["P27_catch_first_3_pts_cut_pad"].startswith("max_reg_border_to_catch_err="))
        self.assertTrue(by_name["P28_region_half_steep_fill_pad"].startswith("max_reg_comp_z_err="))
        self.assertTrue(by_name["P29_catch_in_corner_fill_pad"].startswith("max_catch_to_reg_border_err="))
        self.assertTrue(by_name["P30_catch_first_3_pts_fill_pad"].startswith("max_reg_border_to_catch_err="))
        self.assertTrue(by_name["P31_region_half_steep_auto_open"].startswith("max_reg_comp_z_err="))
        self.assertTrue(by_name["P32_catch_in_corner_auto_open"].startswith("max_catch_to_reg_border_err="))
        self.assertTrue(by_name["P33_catch_first_3_pts_auto_open"].startswith("max_reg_border_to_catch_err="))
        self.assertTrue(by_name["P34_catch_extra_chord_cut_pad"].startswith("max_catch_to_reg_border_err="))
        self.assertTrue(by_name["P35_catch_extra_chord_fill_pad"].startswith("max_catch_to_reg_border_err="))
        self.assertTrue(by_name["P36_catch_extra_chord_auto_open"].startswith("max_catch_to_reg_border_err="))
        self.assertTrue(by_name["P37_catch_open_marked_closed_auto_open"].startswith("max_catch_to_reg_border_err="))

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
        v_nd_t, d_nd_t, diag_nd_t = rt.classify_slope_verdict(
            _clean_slope_drv(status="NoDaylight", is_complete=False),
            None,
            daylight_rec={"oracle_reaches_boundary": True, "oracle_cut_vol": 420.0, "oracle_fill_vol": 0.0},
        )
        self.assertEqual(v_nd_t, "refused")
        self.assertIn("genuine=True", d_nd_t)
        self.assertIs(diag_nd_t["nodaylight_genuine"], True)
        v_nd_f, d_nd_f, diag_nd_f = rt.classify_slope_verdict(
            _clean_slope_drv(status="NoDaylight", is_complete=False),
            None,
            daylight_rec={"oracle_reaches_boundary": False, "oracle_cut_vol": 120.0, "oracle_fill_vol": 0.0},
        )
        self.assertEqual(v_nd_f, "refused")
        self.assertIn("genuine=False", d_nd_f)
        self.assertIs(diag_nd_f["nodaylight_genuine"], False)

        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(overlay_area_rel_err=0.05))[0], "not_judged")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(comp_n_tris=0, bbox_err=None))[0], "wrong_shape")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(inverted_comp_tris=1))[0], "wrong_shape")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(xy_overlap_pairs=1))[0], "wrong_shape")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(reg_n_tris=0))[0], "wrong_shape")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(n_catch_pts=0))[0], "wrong_toe_or_catch")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(toe_missing_on_region=1))[0], "wrong_toe_or_catch")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(max_toe_region_err=0.2), tolerance=0.05)[0], "wrong_toe_or_catch")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(oracle_wrong_side_vol=2.0))[0], "wrong_shape")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(oracle_p99_z_err=0.25))[0], "wrong_shape")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(oracle_max_z_err=0.5))[0], "wrong_shape")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(oracle_l1_vol_diff=25.0))[0], "wrong_shape")
        # the limits hold for designs of any size: 5 cm, 1 % of the volume and 5 litres (Tolerance is 0.05)
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(oracle_max_z_err=0.06), tolerance=0.05)[0], "wrong_shape")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(oracle_p99_z_err=0.03), tolerance=0.05)[0], "wrong_shape")
        small = dict(oracle_cut_vol=0.2, oracle_fill_vol=0.0, ref_cut_vol=0.2, ref_fill_vol=0.0)
        small_drv = _clean_slope_drv(cut_volume=0.2, fill_volume=0.0, volume=0.2, piece_vol_sum=0.2)
        self.assertEqual(rt.classify_slope_verdict(small_drv, _clean_slope_judge(oracle_l1_vol_diff=0.004, **small))[0], "right")
        self.assertEqual(rt.classify_slope_verdict(small_drv, _clean_slope_judge(oracle_l1_vol_diff=0.01, **small))[0], "wrong_shape")
        # where cut and fill meet at the toe, SlopeRegion has two heights, up to twice the toe lowering apart
        low = _clean_slope_drv(used_toe_lowering=9e-6)
        self.assertEqual(rt.classify_slope_verdict(low, _clean_slope_judge(max_reg_comp_z_err=1.7e-5))[0], "right")
        self.assertEqual(rt.classify_slope_verdict(low, _clean_slope_judge(max_reg_comp_z_err=2.1e-5))[0], "wrong_shape")
        self.assertEqual(rt.classify_slope_verdict(drv, _clean_slope_judge(max_reg_comp_z_err=2.1e-5))[0], "wrong_shape")
        self.assertEqual(rt.classify_slope_verdict(_clean_slope_drv(used_toe_lowering=0.1), _clean_slope_judge(), tolerance=0.05)[0], "wrong_toe_or_catch")
        self.assertEqual(rt.classify_slope_verdict(_clean_slope_drv(fill_volume=35.0, volume=135.0, piece_vol_sum=135.0), _clean_slope_judge())[0], "wrong_volume")

        for k in rt.REQUIRED_SLOPE_JUDGE_KEYS:
            j = _clean_slope_judge()
            del j[k]
            v, det, _ = rt.classify_slope_verdict(drv, j)
            self.assertEqual(v, "not_judged", f"missing slope key {k} not fail-closed")
            self.assertIn(k, det)
        for bk in ("reg_all_finite", "reg_valid_indices", "comp_all_finite", "comp_valid_indices", "oracle_reaches_boundary"):
            for bad in (None, 0, 1, "true"):
                v, _, _ = rt.classify_slope_verdict(drv, _clean_slope_judge(**{bk: bad}))
                self.assertEqual(v, "not_judged")
        for ik in ("reg_n_tris", "comp_n_tris", "inverted_slope_tris", "steep_slope_tris", "xy_overlap_pairs", "active_toe_samples", "toe_missing_on_region", "oracle_active_cells"):
            for bad in (None, True, -1, "0"):
                v, _, _ = rt.classify_slope_verdict(drv, _clean_slope_judge(**{ik: bad}))
                self.assertEqual(v, "not_judged")

    def test_plan_catalog_autodownload_and_pin_verification(self):
        with tempfile.TemporaryDirectory() as td:
            # 1. Auto-download from an empty directory fails on wrong catalog count
            orig_dl = rt._download_one
            try:
                def fake_dl_wrong_count(_url, dst):
                    with open(dst, "w", encoding="utf-8") as f:
                        json.dump({"datasets": [{"files": [{"name": f"tile_{i:05d}.tif"} for i in range(130)]}]}, f)
                    return True

                rt._download_one = fake_dl_wrong_count
                with self.assertRaisesRegex(RuntimeError, "catalog count mismatch"):
                    rt.plan_cases(td, seed=rt.SEED_TERRAIN)
                self.assertTrue(os.path.exists(os.path.join(td, "index.json")))
                # --allow-live-catalog permits non-pinned synthetic catalog
                out_p, n_cat, n_cases = rt.plan_cases(td, seed=rt.SEED_TERRAIN, allow_live_catalog=True)
                self.assertEqual(n_cat, 130)
                self.assertEqual(n_cases, 130)
                self.assertTrue(os.path.exists(out_p))
            finally:
                rt._download_one = orig_dl

        # 2. Wrong catalog sorted-names SHA-256 fails even when count == EXPECTED_CATALOG_COUNT
        with tempfile.TemporaryDirectory() as td:
            idx_p = os.path.join(td, "index.json")
            with open(idx_p, "w", encoding="utf-8") as f:
                json.dump(
                    {"datasets": [{"files": [{"name": f"dgm1_fake_{i:05d}.tif"} for i in range(rt.EXPECTED_CATALOG_COUNT)]}]},
                    f,
                )
            with self.assertRaisesRegex(RuntimeError, "SHA-256 mismatch"):
                rt.plan_cases(td, seed=rt.SEED_TERRAIN)

        # 3. Per-tile SHA-256 verification fails on altered bytes
        with tempfile.TemporaryDirectory() as td:
            tile_p = os.path.join(td, "sample.tif")
            with open(tile_p, "wb") as f:
                f.write(b"original_tile_bytes")
            good_sha = rt._sha256_file(tile_p)
            rt._verify_tile_sha256(tile_p, good_sha)
            with open(tile_p, "wb") as f:
                f.write(b"corrupted_tile_bytes")
            with self.assertRaisesRegex(RuntimeError, "Tile SHA-256 mismatch"):
                rt._verify_tile_sha256(tile_p, good_sha)

    def test_report_names_right_designs_that_are_mostly_undecided(self):
        rows = [
            {"idx": i, "tile_id": f"t{i}", "kind": "real_utm", "mode": "fill_pad", "verdict": verdict, "detail": "", "elapsed_ms": 1.0,
             "oracle_cut_vol": 0.0, "oracle_fill_vol": fill, "oracle_undecided_vol": undecided}
            for i, (verdict, fill, undecided) in enumerate(
                [("right", 100.0, 0.9), ("right", 100.0, 1.1), ("right", 0.1, 0.004), ("right", 0.1, 0.006), ("wrong_shape", 100.0, 5.0)])
        ]
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "rows.jsonl")
            with open(path, "w", encoding="utf-8") as f:
                f.writelines(json.dumps(r) + "\n" for r in rows)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(rt.cmd_report(argparse.Namespace(rows=path)), 0)
        self.assertIn("Right with more undecided volume than the volume limit: 2/5", out.getvalue())
        self.assertEqual([l.split()[1] for l in out.getvalue().splitlines() if l.startswith("  undecided:")], ["idx=1", "idx=3"])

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
