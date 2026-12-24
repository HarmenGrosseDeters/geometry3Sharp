#!/usr/bin/env python3
"""Unit tests for benchmarks/OpenScadComparison/run_comparison.py."""
import importlib.util
import json
import pathlib
import tempfile
import unittest

MOD_PATH = pathlib.Path(__file__).resolve().parent / "run_comparison.py"
SPEC = importlib.util.spec_from_file_location("run_comparison", MOD_PATH)
RC = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(RC)


class RunComparisonTests(unittest.TestCase):
    def test_select_rows_ids_and_max(self):
        rows = [{"id": "a"}, {"id": "b"}, {"id": "c"}, {"id": "d"}]
        self.assertEqual([r["id"] for r in RC.select_rows(rows, "c,a")], ["c", "a"])
        self.assertEqual([r["id"] for r in RC.select_rows(rows, "c a, d", 2)], ["c", "a"])
        self.assertEqual([r["id"] for r in RC.select_rows(rows, "", 2)], ["a", "b"])
        with self.assertRaises(ValueError):
            RC.select_rows(rows, "missing")

    def test_leaf_openscad_args_forces_fn_define(self):
        args = RC.build_leaf_openscad_args(32, pathlib.Path("leaf_0.off"), pathlib.Path("leaf_0.scad"))
        self.assertIn("-D", args)
        idx = args.index("-D")
        self.assertEqual(args[idx + 1], "$fn=32")
        self.assertIn("--backend=Manifold", args)

    def test_sanitize_text_strips_local_paths_and_truncates(self):
        s = RC.sanitize_text(
            "ERROR: /tmp/g3_openscad_xyz/scad_01/model.scad line 1\n  details",
            roots=[("<tmp>", "/tmp/g3_openscad_xyz")],
            max_len=120,
        )
        self.assertNotIn("/tmp/g3_openscad_xyz", s)
        self.assertIn("<tmp>/scad_01/model.scad", s)
        self.assertNotIn("\n", s)
        long_s = RC.sanitize_text("x" * 200, max_len=50)
        self.assertEqual(len(long_s), 50)
        self.assertTrue(long_s.endswith("..."))

    def test_extract_leaf_calls_handles_modifiers_and_2d(self):
        csg = """
        union() {
            cube([2, 2, 2]);
            *text("disabled");
            %sphere(r=5);
            linear_extrude(height=3) { circle(r=1); }
            projection() { cube([1, 1, 1]); }
        }
        """
        leaves, unsup = RC.extract_leaf_calls_from_csg(csg)
        self.assertEqual([x[0] for x in leaves], ["cube", "cube"])
        self.assertEqual(unsup, ["projection"])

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

    def test_compute_summary_and_markdown_no_dropped_models(self):
        canary = {"kind": "canary", "id": "canary", "canary_ok": True, "canary_returncode": 0, "canary_wall_ms": 100, "canary_summary": "PASS"}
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
                "g3_status": "unsupported", "g3_wall_ms": 120, "unsupported_counts": {"text": 2},
            },
            {
                "id": "m3", "license": "CC0-1.0", "stratum": "hull",
                "g3_status": "failed", "g3_wall_ms": 200, "manifold_ok": False, "manifold_ms": 300,
            },
            {
                "id": "m4", "license": "MIT", "stratum": "polyhedron",
                "g3_status": "csg_export_timeout", "csg_ms": 1000,
            },
        ]
        s = RC.compute_summary(results)
        self.assertEqual(s["total"], 4)
        self.assertEqual(s["status_counts"], {"csg_export_timeout": 1, "failed": 1, "ok": 1, "unsupported": 1})
        self.assertEqual(s["vol_pass_1e6"], 1)
        self.assertEqual(s["wasted_ms"], 1500)
        self.assertEqual(s["total_ms"], 1870)

        with tempfile.TemporaryDirectory() as td:
            md = pathlib.Path(td) / "out.md"
            RC.write_markdown(str(md), "deadbeef", "OpenSCAD version 2026.11-RC1", 32, 120, canary, results)
            txt = md.read_text(encoding="utf-8")
            for mid in ("m1", "m2", "m3", "m4"):
                self.assertIn(f"| {mid} |", txt)
            self.assertIn("text:2", txt)
            self.assertIn("Time without a result (Rule 10)", txt)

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
