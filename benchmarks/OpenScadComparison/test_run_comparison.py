#!/usr/bin/env python3
"""Unit tests for benchmarks/OpenScadComparison/run_comparison.py."""
import importlib.util
import json
import math
import os
import pathlib
import stat
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

MOD_PATH = pathlib.Path(__file__).resolve().parent / "run_comparison.py"
SPEC = importlib.util.spec_from_file_location("run_comparison", MOD_PATH)
RC = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(RC)


def _write_exec(path: pathlib.Path, code: str):
    path.write_text(code, encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IEXEC)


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

    def test_validate_cli_args_and_paths_and_git_inputs(self):
        RC.validate_cli_args(32, 120, 0)
        for bad in ((2, 120, 0), (5000, 120, 0), (32, 0, 0), (32, 120, -1)):
            with self.assertRaises(ValueError, msg=str(bad)):
                RC.validate_cli_args(*bad)
        with tempfile.TemporaryDirectory() as td:
            base = pathlib.Path(td)
            (base / "sub").mkdir()
            self.assertEqual(RC.resolve_under_base(base, "sub/a.scad"), (base / "sub" / "a.scad").resolve())
            with self.assertRaises(ValueError):
                RC.resolve_under_base(base, "../escape.scad")
            with self.assertRaises(ValueError):
                RC.ensure_repo_checkout("badrepo", "a" * 40, base)
            with self.assertRaises(ValueError):
                RC.ensure_repo_checkout("owner/repo", "--upload-pack=bad", base)
        for bad_id in ("", ".", "..", "a/b", "a..b/c"):
            with self.assertRaises(ValueError, msg=bad_id):
                RC.validate_model_id(bad_id)

    def test_leaf_openscad_args_forces_fn_define(self):
        args = RC.build_leaf_openscad_args(32, pathlib.Path("leaf_0.off"), pathlib.Path("leaf_0.scad"))
        self.assertIn("-D", args)
        idx = args.index("-D")
        self.assertEqual(args[idx + 1], "$fn=32")
        self.assertIn("--backend=Manifold", args)

    def test_sanitize_text_strips_echo_and_paths_without_mangling_words(self):
        with tempfile.TemporaryDirectory() as td:
            real_cache = pathlib.Path(td) / "cache"
            real_cache.mkdir()
            link_cache = pathlib.Path(td) / "cache_link"
            link_cache.symlink_to(real_cache)
            msg = f"ECHO: secret coords [1,2,3]\nfailed to read cache file at {real_cache}/foo.scad and {link_cache}/bar.scad"
            s = RC.sanitize_text(msg, roots=[("<cache>", str(link_cache)), ("<cache>", "cache")])
            self.assertNotIn("ECHO:", s)
            self.assertNotIn("secret coords", s)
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

    def test_extract_leaf_calls_rejects_bad_syntax_missing_semicolon_and_depth(self):
        for bad in (
            "union() { cube([1,1,1]); ",
            "cube([1,1,1]) cube([2,2,2]);",
            "group() { " * (RC.MAX_CSG_DEPTH + 2) + "cube([1,1,1]);" + " }" * (RC.MAX_CSG_DEPTH + 2),
        ):
            with self.assertRaises(ValueError, msg=bad[:40]):
                RC.extract_leaf_calls_from_csg(bad)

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

    def test_find_includes_and_transitive_scan(self):
        txt = """
        // include <Fake1/a.scad>
        /*
        include <Fake2/b.scad>
        */
        s = "; include <Fake3/c.scad>";
        t = "http://example.com"; include <a.scad> include <BOSL2/std.scad>
        a = "/*"; include <BOSL/constants.scad> b = "*/";
        use <local.scad>
        """
        self.assertEqual(RC.find_includes(txt), ["a.scad", "BOSL2/std.scad", "BOSL/constants.scad", "local.scad"])

        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            (root / "entry.scad").write_text("include <helper.scad>\n", encoding="utf-8")
            (root / "helper.scad").write_text("include <BOSL2/std.scad>\n", encoding="utf-8")
            self.assertEqual(RC.scan_transitive_includes(root / "entry.scad", [root]), ["helper.scad", "BOSL2/std.scad"])

    def test_repo_cache_key_avoids_collision(self):
        k1 = RC.repo_cache_key("a/b", "111111111111aaaa")
        k2 = RC.repo_cache_key("a_b", "111111111111bbbb")
        self.assertNotEqual(k1, k2)

    def test_fetch_github_scad_handles_bad_json_and_array(self):
        with tempfile.TemporaryDirectory() as td:
            for out in ("not json", '[{"name":"dir"}]'):
                fake = mock.Mock(returncode=0, stdout=out)
                with mock.patch.object(RC.subprocess, "run", return_value=fake):
                    self.assertFalse(RC.fetch_github_scad("o/r", "a" * 40, "a.scad", pathlib.Path(td) / "a.scad"))

    def test_validate_resume_state_requires_canary_and_all_metadata_keys(self):
        ok_meta = {"git_sha": "sha1", "openscad_version": "v1", "fn": 32, "timeout_s": 120, "skip_cgal": False}
        ok_canary = {"canary_ok": True, **ok_meta}
        ok_row = {"id": "m1", **ok_meta}
        RC.validate_resume_state(ok_canary, [ok_row], "sha1", "v1", 32, 120, False)

        # Rows without canary must fail (prevents silent wipe).
        with self.assertRaises(ValueError):
            RC.validate_resume_state(None, [ok_row], "sha1", "v1", 32, 120, False)
        # Failed canary must fail.
        with self.assertRaises(ValueError):
            RC.validate_resume_state({**ok_canary, "canary_ok": False}, [], "sha1", "v1", 32, 120, False)
        # Missing metadata key on canary or row must fail.
        for key in ok_meta:
            c_missing = {k: v for k, v in ok_canary.items() if k != key}
            with self.assertRaises(ValueError, msg=f"canary missing {key}"):
                RC.validate_resume_state(c_missing, [ok_row], "sha1", "v1", 32, 120, False)
            r_missing = {k: v for k, v in ok_row.items() if k != key}
            with self.assertRaises(ValueError, msg=f"row missing {key}"):
                RC.validate_resume_state(ok_canary, [r_missing], "sha1", "v1", 32, 120, False)
        # Mismatch on skip_cgal or fn must fail.
        with self.assertRaises(ValueError):
            RC.validate_resume_state(ok_canary, [ok_row], "sha1", "v1", 32, 120, True)
        with self.assertRaises(ValueError):
            RC.validate_resume_state(ok_canary, [ok_row], "sha1", "v1", 64, 120, False)
        # Duplicate row IDs must fail.
        with self.assertRaises(ValueError):
            RC.validate_resume_state(ok_canary, [ok_row, ok_row], "sha1", "v1", 32, 120, False)

    def test_clean_rate_keeps_g3_failure_in_denominator(self):
        """Planted failure where Manifold solves and g3 fails must stay in denominator (never 2/2 vs 1/2)."""
        canary = {"kind": "canary", "id": "canary", "canary_ok": True, "canary_returncode": 0, "canary_wall_ms": 100, "canary_summary": "PASS"}
        results = [
            {
                "id": "m1", "license": "MIT", "stratum": "bool_only", "g3_status": "ok",
                "g3_clean": True, "manifold_ok": True, "manifold_clean": True,
                "manifold_vol_rel_diff": 0.0, "manifold_hausdorff_upper": 0.0,
                "manifold_hausdorff_converged": True, "g3_ms": 10, "g3_wall_ms": 50,
                "manifold_ms": 20, "time_ratio_eval": 0.5, "time_ratio_wall": 2.5,
            },
            {
                "id": "m2", "license": "MIT", "stratum": "bool_only", "g3_status": "ok",
                "g3_clean": True, "manifold_ok": True, "manifold_clean": False,
                "manifold_vol_rel_diff": 1e-8, "manifold_hausdorff_upper": 1e-7,
                "manifold_hausdorff_converged": False, "g3_ms": 10, "g3_wall_ms": 50,
                "manifold_ms": 20, "time_ratio_eval": 0.5, "time_ratio_wall": 2.5,
            },
            {
                "id": "m3", "license": "MIT", "stratum": "bool_only", "g3_status": "failed",
                "g3_clean": None, "manifold_ok": True, "manifold_clean": True,
                "csg_ms": 5, "leaf_export_ms": 10, "g3_wall_ms": 100, "manifold_ms": 20,
            },
            {
                "id": "m4", "license": "MIT", "stratum": "extrude_or_unsupported",
                "g3_status": "unsupported", "unsupported_counts": {"text": 1},
            },
        ]
        s = RC.compute_summary(results)
        self.assertEqual(s["supported_count"], 3)
        self.assertEqual(s["g3_clean_count"], 2)
        self.assertEqual(s["manifold_clean"], 2)
        self.assertEqual(s["ref_solved_g3_failed"], 1)
        self.assertEqual(s["m_solved_g3_failed"], 1)
        self.assertEqual(s["h_compared"], 2)
        self.assertEqual(s["h_converged"], 1)

        with tempfile.TemporaryDirectory() as td:
            md = pathlib.Path(td) / "out.md"
            RC.write_markdown(str(md), "deadbeef", "OpenSCAD version 2026.11-RC1", 32, 120, canary, results)
            txt = md.read_text(encoding="utf-8")
            self.assertIn("g3 `2/3` (not clean `1`, not judged `0`), Manifold `2/3` (not clean `1`, not judged `0`), CGAL `0/3` (not clean `0`, not judged `3`)", txt)
            self.assertIn("ref solved & g3 failed: `1`", txt)
            self.assertIn("`2/2` bounded (`1` converged)", txt)

    def test_compute_summary_filters_nonfinite_negative_bool_and_counts_cgal_compare_ms(self):
        canary = {"kind": "canary", "id": "canary", "canary_ok": True, "canary_returncode": 0, "canary_wall_ms": 100, "canary_summary": "PASS ```"}
        results = [
            {
                "id": "m1|pipe", "license": "MIT", "stratum": "bool_only", "g3_status": "ok",
                "g3_clean": True, "manifold_ok": True, "manifold_clean": True,
                "manifold_vol_rel_diff": 1e-8, "manifold_hausdorff_upper": 1e-7,
                "manifold_hausdorff_converged": True, "g3_ms": 50, "g3_wall_ms": 150,
                "manifold_ms": 100, "cgal_compare_ms": 80, "cgal_compare_err": "timeout",
                "time_ratio_eval": 0.5, "time_ratio_wall": 1.5,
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
        self.assertEqual(s["wasted_ms"], 1630)
        self.assertEqual(s["total_ms"], 2040)

        with tempfile.TemporaryDirectory() as td:
            md = pathlib.Path(td) / "out.md"
            RC.write_markdown(str(md), "deadbeef", "OpenSCAD version 2026.11-RC1", 32, 120, canary, results)
            txt = md.read_text(encoding="utf-8")
            self.assertIn("m1\\|pipe", txt)
            self.assertIn("text:2", txt)
            self.assertIn("PASS ` ` `", txt)

    def test_export_leaves_stops_at_first_failure(self):
        calls = []

        def fake_run(openscad_bin, args, timeout_s, cwd=None, env=None, sanitize_roots=()):
            calls.append(args)
            return False, 5, 1, None, "boom"

        leaves = [("cube", f"cube([{i},1,1]);") for i in range(5)]
        with tempfile.TemporaryDirectory() as td:
            with mock.patch.object(RC, "run_openscad", side_effect=fake_run):
                missing, ms = RC.export_leaves_with_budget("openscad", leaves, pathlib.Path(td) / "leaves", 32, 30, td, {})
        self.assertEqual(len(calls), 1)
        self.assertEqual(len(missing), 1)
        self.assertEqual(ms, 5)

    def test_relative_scad_dir_empty_ref_output_and_all_done_resume_end_to_end(self):
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            scad_dir = root / "scad"
            scad_dir.mkdir()
            (scad_dir / "a.scad").write_text("cube([1,1,1]);\n", encoding="utf-8")
            manifest = root / "manifest.csv"
            manifest.write_text("id,local_path,license,stratum\nm1,a.scad,MIT,bool_only\n", encoding="utf-8")

            # Fake openscad: writes .csg and leaf .off, exits 0 WITHOUT writing ref_manifold.off.
            fake_scad = root / "fake_openscad.py"
            _write_exec(fake_scad, """#!/usr/bin/env python3
import pathlib, sys
args = sys.argv[1:]
if "--version" in args:
    print("OpenSCAD version fake-1.0")
    sys.exit(0)
out = pathlib.Path(args[args.index("-o") + 1])
inp = pathlib.Path(args[-1])
if not inp.exists():
    print(f"ERROR: input not found: {inp}", file=sys.stderr)
    sys.exit(1)
if out.suffix == ".csg":
    out.write_text("cube([1,1,1]);\\n", encoding="utf-8")
elif out.name.startswith("leaf_"):
    out.write_text("OFF\\n0 0 0\\n", encoding="utf-8")
# For ref_manifold.off: intentionally exit 0 without creating the file.
sys.exit(0)
""")
            fake_dotnet = root / "fake_dotnet.py"
            _write_exec(fake_dotnet, """#!/usr/bin/env python3
import json, pathlib, sys
args = sys.argv[1:]
if "--canary" in args:
    print("CANARY OVERALL: PASS")
    sys.exit(0)
if "--output" in args:
    pathlib.Path(args[args.index("--output") + 1]).write_text("mesh", encoding="utf-8")
print(json.dumps({"status": "ok", "clean": True, "elapsed_ms": 5, "volume": 1.0, "triangles": 12}))
""")
            out_jsonl = root / "out.jsonl"
            out_md = root / "out.md"
            cmd = [
                sys.executable, str(MOD_PATH),
                "--openscad", str(fake_scad),
                "--manifest", str(manifest),
                "--scad-dir", "scad",
                "--dll", "unused.dll",
                "--skip-cgal",
                "--out-jsonl", str(out_jsonl),
                "--out-md", str(out_md),
            ]
            # Shim `dotnet` via a temp bin dir on PATH.
            bin_dir = root / "bin"
            bin_dir.mkdir()
            dotnet_shim = bin_dir / "dotnet"
            dotnet_shim.symlink_to(fake_dotnet)
            env = dict(os.environ, PATH=f"{bin_dir}:{os.environ['PATH']}")

            r = subprocess.run(cmd, cwd=str(root), env=env, capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, msg=r.stderr + r.stdout)
            rows = [json.loads(line) for line in out_jsonl.read_text(encoding="utf-8").splitlines() if line.strip()]
            self.assertEqual(len(rows), 2)
            m1 = rows[1]
            self.assertEqual(m1["g3_status"], "ok")
            # Exit 0 without ref_manifold.off must NOT count as manifold_ok=True.
            self.assertFalse(m1["manifold_ok"])
            self.assertEqual(m1["manifold_err"], "empty_output")

            # Now delete out_md and run all-done --resume: must keep rows and regenerate out_md.
            out_md.unlink()
            r2 = subprocess.run([*cmd, "--resume"], cwd=str(root), env=env, capture_output=True, text=True)
            self.assertEqual(r2.returncode, 0, msg=r2.stderr + r2.stdout)
            self.assertTrue(out_md.exists())
            self.assertIn("| m1 |", out_md.read_text(encoding="utf-8"))
            rows2 = [json.loads(line) for line in out_jsonl.read_text(encoding="utf-8").splitlines() if line.strip()]
            self.assertEqual(len(rows2), 2)

    def test_three_models_g3_failure_judges_references_independently_through_main(self):
        """Three supported models, g3 fails on b (no comparison emitted), OpenSCAD solves a & b cleanly and c uncleanly -> 2/3, not 1/3."""
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            scad_dir = root / "scad"
            scad_dir.mkdir()
            for name in ("a", "b", "c"):
                (scad_dir / f"{name}.scad").write_text(f"cube([1,1,1]); // {name}\n", encoding="utf-8")
            manifest = root / "manifest.csv"
            manifest.write_text(
                "id,local_path,license,stratum\n"
                "a,a.scad,MIT,bool_only\n"
                "b,b.scad,MIT,bool_only\n"
                "c,c.scad,MIT,bool_only\n",
                encoding="utf-8",
            )

            fake_scad = root / "fake_openscad.py"
            _write_exec(fake_scad, """#!/usr/bin/env python3
import pathlib, sys
args = sys.argv[1:]
if "--version" in args:
    print("OpenSCAD version fake-1.0")
    sys.exit(0)
out = pathlib.Path(args[args.index("-o") + 1])
inp = pathlib.Path(args[-1])
if out.suffix == ".csg":
    out.write_text(inp.read_text(encoding="utf-8"), encoding="utf-8")
elif out.name.startswith("leaf_"):
    out.write_text("OFF\\n0 0 0\\n", encoding="utf-8")
else:
    tag = "unclean" if "// c" in inp.read_text(encoding="utf-8") else "clean"
    out.write_text(f"OFF\\n# {tag}\\n", encoding="utf-8")
sys.exit(0)
""")
            fake_dotnet = root / "fake_dotnet.py"
            _write_exec(fake_dotnet, """#!/usr/bin/env python3
import json, pathlib, sys
args = sys.argv[1:]
if "--canary" in args:
    print("CANARY OVERALL: PASS")
    sys.exit(0)
if args[1] == "--compare":
    a_path, b_path = pathlib.Path(args[2]), pathlib.Path(args[3])
    b_txt = b_path.read_text(encoding="utf-8")
    b_clean = "# unclean" not in b_txt
    print(json.dumps({
        "g3_clean": True,
        "ref_clean": b_clean,
        "ref_not_clean_reason": None if b_clean else "self_intersection",
        "volume_rel_diff": 0.0,
        "hausdorff_lower": 0.0,
        "hausdorff_upper": 0.0,
        "hausdorff_converged": True,
        "ref_triangles": 12,
    }))
    sys.exit(0)
csg_txt = pathlib.Path(args[2]).read_text(encoding="utf-8")
if "// b" in csg_txt:
    # Behaves like Program.cs: on g3 failure, NO output mesh and NO comparison field.
    print(json.dumps({"status": "failed", "message": "boom", "clean": None, "elapsed_ms": 7}))
    sys.exit(1)
out_mesh = pathlib.Path(args[args.index("--output") + 1])
out_mesh.write_text("mesh", encoding="utf-8")
cmp_ref = pathlib.Path(args[args.index("--compare") + 1])
ref_clean = "# unclean" not in cmp_ref.read_text(encoding="utf-8")
print(json.dumps({
    "status": "ok",
    "clean": True,
    "elapsed_ms": 5,
    "volume": 1.0,
    "triangles": 12,
    "comparison": {
        "g3_clean": True,
        "ref_clean": ref_clean,
        "ref_not_clean_reason": None if ref_clean else "self_intersection",
        "volume_rel_diff": 0.0,
        "hausdorff_lower": 0.0,
        "hausdorff_upper": 0.0,
        "hausdorff_converged": True,
        "ref_triangles": 12,
    },
}))
""")
            bin_dir = root / "bin"
            bin_dir.mkdir()
            (bin_dir / "dotnet").symlink_to(fake_dotnet)
            env = dict(os.environ, PATH=f"{bin_dir}:{os.environ['PATH']}")
            out_jsonl = root / "out.jsonl"
            out_md = root / "out.md"
            cmd = [
                sys.executable, str(MOD_PATH),
                "--openscad", str(fake_scad),
                "--manifest", str(manifest),
                "--scad-dir", str(scad_dir),
                "--dll", "unused.dll",
                "--out-jsonl", str(out_jsonl),
                "--out-md", str(out_md),
            ]
            r = subprocess.run(cmd, cwd=str(root), env=env, capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, msg=r.stderr + r.stdout)

            rows = [json.loads(line) for line in out_jsonl.read_text(encoding="utf-8").splitlines() if line.strip()]
            by_id = {row["id"]: row for row in rows if row.get("kind") != "canary"}
            self.assertEqual(by_id["b"]["g3_status"], "failed")
            self.assertTrue(by_id["b"]["manifold_ok"])
            self.assertTrue(by_id["b"]["manifold_clean"])
            self.assertTrue(by_id["b"]["cgal_ok"])
            self.assertTrue(by_id["b"]["cgal_clean"])

            md = out_md.read_text(encoding="utf-8")
            self.assertIn("g3 `2/3` (not clean `1`, not judged `0`)", md)
            self.assertIn("Manifold `2/3` (not clean `1`, not judged `0`)", md)
            self.assertIn("CGAL `2/3` (not clean `1`, not judged `0`)", md)
            self.assertIn("ref solved & g3 failed: `1` [M:`1`, C:`1`]", md)

    def test_parse_error_and_unjudged_reference_never_count_as_not_clean(self):
        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            scad_dir = root / "scad"
            scad_dir.mkdir()
            (scad_dir / "bad.scad").write_text("cube([1,1,1]) cube([2,2,2]);\n", encoding="utf-8")
            manifest = root / "manifest.csv"
            manifest.write_text("id,local_path,license,stratum\nbad,bad.scad,MIT,bool_only\n", encoding="utf-8")

            fake_scad = root / "fake_openscad.py"
            _write_exec(fake_scad, """#!/usr/bin/env python3
import pathlib, sys
args = sys.argv[1:]
if "--version" in args:
    print("OpenSCAD version fake-1.0")
    sys.exit(0)
out = pathlib.Path(args[args.index("-o") + 1])
if out.suffix == ".csg":
    out.write_text("cube([1,1,1]) cube([2,2,2]);\\n", encoding="utf-8")
else:
    out.write_text("OFF\\n# clean\\n", encoding="utf-8")
sys.exit(0)
""")
            fake_dotnet = root / "fake_dotnet.py"
            _write_exec(fake_dotnet, """#!/usr/bin/env python3
import sys
if "--canary" in sys.argv[1:]:
    print("CANARY OVERALL: PASS")
    sys.exit(0)
# Simulate --compare failing to judge the exported reference mesh.
print("not json")
sys.exit(1)
""")
            bin_dir = root / "bin"
            bin_dir.mkdir()
            (bin_dir / "dotnet").symlink_to(fake_dotnet)
            env = dict(os.environ, PATH=f"{bin_dir}:{os.environ['PATH']}")
            out_jsonl = root / "out.jsonl"
            out_md = root / "out.md"
            cmd = [
                sys.executable, str(MOD_PATH),
                "--openscad", str(fake_scad),
                "--manifest", str(manifest),
                "--scad-dir", str(scad_dir),
                "--dll", "unused.dll",
                "--skip-cgal",
                "--out-jsonl", str(out_jsonl),
                "--out-md", str(out_md),
            ]
            r = subprocess.run(cmd, cwd=str(root), env=env, capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, msg=r.stderr + r.stdout)

            rows = [json.loads(line) for line in out_jsonl.read_text(encoding="utf-8").splitlines() if line.strip()]
            bad = rows[1]
            self.assertEqual(bad["g3_status"], "parse_error")
            self.assertTrue(bad["manifold_ok"])
            self.assertIsNone(bad.get("manifold_clean"))
            self.assertIn("manifold_judge_err", bad)
            md = out_md.read_text(encoding="utf-8")
            self.assertIn("g3 `0/1` (not clean `1`, not judged `0`)", md)
            self.assertIn("Manifold `0/1` (not clean `0`, not judged `1`)", md)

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
