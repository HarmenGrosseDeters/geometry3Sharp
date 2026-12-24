#!/usr/bin/env python3
"""Unit tests for benchmarks/OpenScadComparison/run_comparison.py."""
import importlib.util
import json
import math
import pathlib
import tempfile
import unittest
from unittest import mock

MOD_PATH = pathlib.Path(__file__).resolve().parent / "run_comparison.py"
SPEC = importlib.util.spec_from_file_location("run_comparison", MOD_PATH)
RC = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(RC)


class RunComparisonTests(unittest.TestCase):
    def test_select_rows_ids_max_and_rejections(self):
        rows = [{"id": "a"}, {"id": "b"}, {"id": "c"}, {"id": "d"}]
        self.assertEqual([r["id"] for r in RC.select_rows(rows, "c,a")], ["c", "a"])
        self.assertEqual([r["id"] for r in RC.select_rows(rows, "c a, d", 2)], ["c", "a"])
        self.assertEqual([r["id"] for r in RC.select_rows(rows, "", 2)], ["a", "b"])
        for bad in ("missing", "   ", ",,,", "a,a"):
            with self.assertRaises(ValueError, msg=bad):
                RC.select_rows(rows, bad)
        with self.assertRaises(ValueError):
            RC.select_rows([], "")

    def test_leaf_openscad_args_forces_fn_define(self):
        args = RC.build_leaf_openscad_args(32, pathlib.Path("leaf_0.off"), pathlib.Path("leaf_0.scad"))
        self.assertIn("-D", args)
        idx = args.index("-D")
        self.assertEqual(args[idx + 1], "$fn=32")
        self.assertIn("--backend=Manifold", args)

    def test_sanitize_text_strips_abs_and_resolved_roots_without_mangling_words(self):
        with tempfile.TemporaryDirectory() as td:
            real_cache = pathlib.Path(td) / "cache"
            real_cache.mkdir()
            link_cache = pathlib.Path(td) / "cache_link"
            link_cache.symlink_to(real_cache)
            msg = f"failed to read cache file at {real_cache}/foo.scad and {link_cache}/bar.scad"
            s = RC.sanitize_text(msg, roots=[("<cache>", str(link_cache)), ("<cache>", "cache")])
            self.assertIn("read cache file", s)
            self.assertNotIn(str(real_cache), s)
            self.assertNotIn(str(link_cache), s)
        long_s = RC.sanitize_text("x" * 200, max_len=50)
        self.assertEqual(len(long_s), 50)
        self.assertTrue(long_s.endswith("..."))

    def test_extract_leaf_calls_handles_modifiers_2d_and_comments_in_args(self):
        csg = """
        union() {
            cube([2, 2, 2] /* ) comment */);
            *text("disabled");
            %sphere(r=5);
            linear_extrude(height=3) { circle(r=1); }
            projection() { cube([1, 1, 1]); }
        }
        """
        leaves, unsup = RC.extract_leaf_calls_from_csg(csg)
        self.assertEqual([x[0] for x in leaves], ["cube", "cube"])
        self.assertEqual(unsup, ["projection"])

    def test_extract_leaf_calls_rejects_bad_syntax_and_excessive_depth(self):
        with self.assertRaises(ValueError):
            RC.extract_leaf_calls_from_csg("union() { cube([1,1,1]); ")
        deep = "group() { " * (RC.MAX_CSG_DEPTH + 2) + "cube([1,1,1]);" + " }" * (RC.MAX_CSG_DEPTH + 2)
        with self.assertRaises(ValueError):
            RC.extract_leaf_calls_from_csg(deep)

    def test_extract_leaf_calls_root_override(self):
        csg = """
        union() {
            text("ignored");
            !difference() { cube([4, 4, 4]); cylinder(r=1, h=5); }
        }
        """
        leaves, unsup = RC.extract_leaf_calls_from_csg(csg)
        self.assertEqual([x[0] for x in leaves], ["cube", "cylinder"])
        self.assertEqual(unsup, [])

    def test_find_includes_ignores_comments_and_preserves_strings(self):
        txt = """
        // include <Fake1/a.scad>
        /*
        include <Fake2/b.scad>
        */
        s = "http://example.com"; include <BOSL2/std.scad>
        a = "/*"; include <BOSL/constants.scad> b = "*/";
        use <local.scad>
        """
        self.assertEqual(RC.find_includes(txt), ["BOSL2/std.scad", "BOSL/constants.scad", "local.scad"])

    def test_repo_cache_key_avoids_collision(self):
        k1 = RC.repo_cache_key("a/b", "111111111111aaaa")
        k2 = RC.repo_cache_key("a_b", "111111111111bbbb")
        self.assertNotEqual(k1, k2)

    def test_fetch_github_scad_handles_bad_json(self):
        fake = mock.Mock(returncode=0, stdout="not json")
        with tempfile.TemporaryDirectory() as td:
            with mock.patch.object(RC.subprocess, "run", return_value=fake):
                self.assertFalse(RC.fetch_github_scad("o/r", "abc", "a.scad", pathlib.Path(td) / "a.scad"))

    def test_validate_resume_state_rejects_failed_canary_mismatch_and_duplicates(self):
        with self.assertRaises(ValueError):
            RC.validate_resume_state({"canary_ok": False}, [], "sha1", "v1", 32, 120)
        ok_canary = {"canary_ok": True, "git_sha": "sha1", "openscad_version": "v1", "fn": 32, "timeout_s": 120}
        RC.validate_resume_state(ok_canary, [{"id": "m1", "git_sha": "sha1", "openscad_version": "v1", "fn": 32, "timeout_s": 120}], "sha1", "v1", 32, 120)
        with self.assertRaises(ValueError):
            RC.validate_resume_state(ok_canary, [], "sha2", "v1", 32, 120)
        with self.assertRaises(ValueError):
            RC.validate_resume_state(ok_canary, [], "sha1", "v1", 64, 120)
        with self.assertRaises(ValueError):
            RC.validate_resume_state({"canary_ok": True}, [{"id": "m1", "fn": 64, "timeout_s": 99}], "sha1", "v1", 32, 120)
        with self.assertRaises(ValueError):
            RC.validate_resume_state(ok_canary, [{"id": "m1"}, {"id": "m1"}], "sha1", "v1", 32, 120)

    def test_compute_summary_filters_nonfinite_negative_bool_and_counts_all_wasted_ms(self):
        canary = {"kind": "canary", "id": "canary", "canary_ok": True, "canary_returncode": 0, "canary_wall_ms": 100, "canary_summary": "PASS ```"}
        results = [
            {
                "id": "m1", "license": "MIT", "stratum": "bool_only", "g3_status": "ok",
                "g3_clean": True, "manifold_ok": True, "manifold_clean": True,
                "manifold_vol_rel_diff": 1e-8, "manifold_hausdorff_upper": 1e-7,
                "manifold_hausdorff_converged": True, "g3_ms": 50, "g3_wall_ms": 150,
                "manifold_ms": 100, "time_ratio_eval": 0.5, "time_ratio_wall": 1.5,
            },
            {
                "id": "m2", "license": "MIT", "stratum": "extrude_or_unsupported",
                "g3_status": "unsupported", "csg_ms": 20, "g3_wall_ms": 120, "unsupported_counts": {"text": 2},
            },
            {
                "id": "m3", "license": "CC0-1.0", "stratum": "hull",
                "g3_status": "failed", "csg_ms": 10, "leaf_export_ms": 40, "g3_wall_ms": 200,
                "manifold_ok": False, "manifold_ms": 300,
            },
            {
                "id": "m4", "license": "MIT", "stratum": "polyhedron",
                "g3_status": "csg_export_timeout", "csg_ms": 1000,
            },
            {
                "id": "m5", "license": "MIT", "stratum": "bool_only", "g3_status": "ok",
                "g3_clean": True, "manifold_ok": True, "manifold_clean": True,
                "manifold_vol_rel_diff": float("nan"), "manifold_hausdorff_upper": float("inf"),
                "g3_ms": 10, "g3_wall_ms": 10, "manifold_ms": 10,
            },
            {
                "id": "m6", "license": "MIT", "stratum": "bool_only", "g3_status": "ok",
                "g3_clean": True, "manifold_ok": True, "manifold_clean": True,
                "manifold_vol_rel_diff": -1.0,
            },
            {
                "id": "m7", "license": "MIT", "stratum": "bool_only", "g3_status": "ok",
                "g3_clean": True, "manifold_ok": True, "manifold_clean": True,
                "manifold_vol_rel_diff": True,
            },
        ]
        s = RC.compute_summary(results)
        self.assertEqual(s["total"], 7)
        self.assertEqual(s["vol_compared"], 1)
        self.assertEqual(s["vol_pass_1e6"], 1)
        self.assertTrue(math.isfinite(s["vol_median"]))
        self.assertEqual(s["wasted_ms"], 1550)
        self.assertEqual(s["total_ms"], 1960)

        with tempfile.TemporaryDirectory() as td:
            md = pathlib.Path(td) / "out.md"
            RC.write_markdown(str(md), "deadbeef", "OpenSCAD version 2026.11-RC1", 32, 120, canary, results)
            txt = md.read_text(encoding="utf-8")
            for mid in ("m1", "m2", "m3", "m4", "m5", "m6", "m7"):
                self.assertIn(f"| {mid} |", txt)
            self.assertIn("text:2", txt)
            self.assertIn("PASS ` ` `", txt)

    def test_load_existing_jsonl_roundtrip(self):
        with tempfile.TemporaryDirectory() as td:
            jp = pathlib.Path(td) / "r.jsonl"
            canary = {"kind": "canary", "id": "canary", "canary_ok": True}
            rows = [{"id": "scad_01", "g3_status": "ok"}, {"id": "scad_02", "g3_status": "empty"}]
            jp.write_text("\n".join(json.dumps(x) for x in [canary, *rows]) + "\n", encoding="utf-8")
            c2, r2 = RC.load_existing_jsonl(str(jp))
            self.assertTrue(c2["canary_ok"])
            self.assertEqual([x["id"] for x in r2], ["scad_01", "scad_02"])


if __name__ == "__main__":
    unittest.main()
