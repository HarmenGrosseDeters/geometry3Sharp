#!/usr/bin/env python3
"""Unit tests for benchmarks/MeshAutoRepairThingi/run_autorepair.py (pure Python stdlib)."""

import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_autorepair as ra


def _clean_judge_rec(**overrides):
    rec = {
        "in_n_tris": 191,
        "in_diag": 1.7320508,
        "in_max_bdr_comp_diag": 0.0,
        "in_exact_si_pairs": 0,
        "in_si_capped": False,
        "out_n_tris": 192,
        "out_all_finite": True,
        "out_valid_indices": True,
        "out_dup_vert_tris": 0,
        "out_boundary_edges": 0,
        "out_nonmanifold_edges": 0,
        "out_bowtie_verts": 0,
        "out_inconsistent_edges": 0,
        "out_dup_tris": 0,
        "out_degen_tris": 0,
        "out_outer_inverted_components": 0,
        "out_exact_si_pairs": 0,
        "out_si_capped": False,
        "hd_in_to_out_rel": 1e-6,
        "hd_out_to_in_rel": 1e-6,
        "hd_sym_rel": 1e-6,
        "wn_iou_valid": True,
        "wn_iou": 0.995,
    }
    rec.update(overrides)
    return rec


class TestRunAutoRepair(unittest.TestCase):
    def test_selfcheck_canary_and_15_planted(self):
        res = ra.run_selfcheck()
        self.assertTrue(res["selftest_ok"])
        self.assertEqual(res["planted_count"], 15)
        for mode in ra.MODES:
            self.assertEqual(res["canary"][mode]["verdict"], "right")

    def test_verdict_fail_closed_on_every_missing_key(self):
        drv = {"apply_ok": True}
        for key in ra.REQUIRED_JUDGE_KEYS:
            j = _clean_judge_rec()
            del j[key]
            verdict, detail = ra.classify_autorepair_verdict(drv, j)
            self.assertEqual(verdict, "not_judged", f"missing key {key} was not fail-closed")
            self.assertIn(key, detail)

    def test_verdict_priority_and_thresholds(self):
        drv = {"apply_ok": True}
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec())[0], "right")
        # Pre-existing SIs preserved (out_si <= in_si) stay right under MeshAutoRepair contract
        self.assertEqual(
            ra.classify_autorepair_verdict(drv, _clean_judge_rec(in_exact_si_pairs=5, out_exact_si_pairs=5))[0],
            "right",
        )
        # Newly introduced SIs fail as wrong_self_intersection
        self.assertEqual(
            ra.classify_autorepair_verdict(drv, _clean_judge_rec(in_exact_si_pairs=5, out_exact_si_pairs=6))[0],
            "wrong_self_intersection",
        )
        # Capped SIs fail closed to not_judged
        self.assertEqual(
            ra.classify_autorepair_verdict(drv, _clean_judge_rec(out_si_capped=True))[0],
            "not_judged",
        )
        # Timeout / crash / load / refused / empty / open / topo / degen / shape
        self.assertEqual(ra.classify_autorepair_verdict(None, None, timed_out=True)[0], "timeout")
        self.assertEqual(ra.classify_autorepair_verdict(None, None, crashed=True)[0], "crash")
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(), load_failed=True), ("not_judged", "load_failed"))
        self.assertEqual(ra.classify_autorepair_verdict({"apply_ok": False}, _clean_judge_rec())[0], "refused")
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(out_n_tris=0))[0], "wrong_empty")
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(out_boundary_edges=3))[0], "open_unrepaired")
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(out_bowtie_verts=1))[0], "wrong_topology")
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(out_outer_inverted_components=1))[0], "wrong_topology")
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(out_degen_tris=1))[0], "wrong_degenerate")
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(hd_in_to_out_rel=0.025))[0], "wrong_shape")
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(hd_out_to_in_rel=0.025))[0], "wrong_shape")
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(wn_iou=0.85))[0], "wrong_shape")
        # Open input allows fill up to 0.55 * hole_diag / in_diag, but rejects beyond
        self.assertEqual(
            ra.classify_autorepair_verdict(
                drv, _clean_judge_rec(in_max_bdr_comp_diag=0.5, in_diag=1.0, hd_out_to_in_rel=0.20)
            )[0],
            "right",
        )
        self.assertEqual(
            ra.classify_autorepair_verdict(
                drv, _clean_judge_rec(in_max_bdr_comp_diag=0.5, in_diag=1.0, hd_out_to_in_rel=0.35)
            )[0],
            "wrong_shape",
        )

    def test_verdict_fail_closed_on_malformed_types(self):
        drv = {"apply_ok": True}
        for bk in ("in_si_capped", "out_si_capped", "out_all_finite", "out_valid_indices", "wn_iou_valid"):
            for bad in (None, 0, 1, "false"):
                j = _clean_judge_rec(**{bk: bad})
                verdict, detail = ra.classify_autorepair_verdict(drv, j)
                self.assertEqual(verdict, "not_judged", f"{bk}={bad!r} was not fail-closed")
                self.assertIn(bk, detail)
        for ik in (
            "in_n_tris", "in_exact_si_pairs", "out_n_tris", "out_dup_vert_tris",
            "out_boundary_edges", "out_nonmanifold_edges", "out_bowtie_verts",
            "out_inconsistent_edges", "out_dup_tris", "out_degen_tris",
            "out_outer_inverted_components", "out_exact_si_pairs",
        ):
            for bad in (None, True, False, -1, "0", 1.5):
                j = _clean_judge_rec(**{ik: bad})
                verdict, detail = ra.classify_autorepair_verdict(drv, j)
                self.assertEqual(verdict, "not_judged", f"{ik}={bad!r} was not fail-closed")
                self.assertIn(ik, detail)

    def test_resume_provenance_refuses_mismatch(self):
        prov = {
            "library_commit": "abc123",
            "harness_sha256": "h1",
            "driver_sha256": "d1",
            "judge_cpp_sha256": "j1",
            "library_dll_sha256": "l1",
        }
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "rows.jsonl")
            row = {"idx": 0, "split": "main", "mode": "default"}
            row.update(prov)
            with open(p, "w", encoding="utf-8") as f:
                f.write(json.dumps(row) + "\n")
            done = ra._load_existing_rows(p, prov, expected_split="main")
            self.assertEqual(done, {(0, "default")})
            with self.assertRaises(RuntimeError):
                ra._load_existing_rows(p, prov, expected_split="stress")
            for key in prov:
                bad_prov = dict(prov)
                bad_prov[key] = "different"
                with self.assertRaises(RuntimeError):
                    ra._load_existing_rows(p, bad_prov, expected_split="main")

    def test_help_formatting_and_timeout_base_exception(self):
        help_text = ra.build_parser().format_help()
        self.assertIn("95%", help_text)
        self.assertFalse(issubclass(ra._CaseTimeout, Exception))
        self.assertTrue(issubclass(ra._CaseTimeout, BaseException))

    def test_raw_file_map_1col_and_2col_and_shuffle_determinism(self):
        with tempfile.TemporaryDirectory() as td:
            tsv1 = os.path.join(td, "one.tsv")
            with open(tsv1, "w", encoding="utf-8") as f:
                f.write("raw_meshes/100026.stl\nraw_meshes/200001.obj\n")
            self.assertEqual(
                ra._load_raw_file_map(tsv1),
                {"100026": "raw_meshes/100026.stl", "200001": "raw_meshes/200001.obj"},
            )
            tsv2 = os.path.join(td, "two.tsv")
            with open(tsv2, "w", encoding="utf-8") as f:
                f.write("raw_meshes/100026.stl\t12345\nraw_meshes/200001.obj\t67890\n")
            self.assertEqual(
                ra._load_raw_file_map(tsv2),
                {"100026": "raw_meshes/100026.stl", "200001": "raw_meshes/200001.obj"},
            )
        seq = list(range(50))
        self.assertEqual(ra.deterministic_shuffle(seq, 42), ra.deterministic_shuffle(seq, 42))
        self.assertNotEqual(ra.deterministic_shuffle(seq, 42), ra.deterministic_shuffle(seq, 43))
        lo, hi = ra.wilson_ci(50, 100)
        self.assertAlmostEqual(lo, 0.4038, places=3)
        self.assertAlmostEqual(hi, 0.5962, places=3)

    def test_thingi_tree_pagination_and_count_guard(self):
        from unittest import mock

        self.assertEqual(
            ra._parse_next_link('<https://example.test/p2?cursor=abc>; rel="next"'),
            "https://example.test/p2?cursor=abc",
        )
        self.assertEqual(
            ra._parse_next_link('<https://example.test/p1>; rel="prev", <https://example.test/p3>; rel="next"'),
            "https://example.test/p3",
        )
        self.assertIsNone(ra._parse_next_link('<https://example.test/p1>; rel="prev"'))
        self.assertIsNone(ra._parse_next_link(None))

        class _FakeResp:
            def __init__(self, payload, link=None):
                self._payload = json.dumps(payload).encode("utf-8")
                self.headers = {"Link": link} if link else {}

            def read(self):
                return self._payload

            def __enter__(self):
                return self

            def __exit__(self, *args):
                return False

        pages = {
            "https://example.test/p1": _FakeResp(
                [{"path": "raw_meshes/10.stl", "size": 100}, {"path": "raw_meshes/20.obj", "size": 200}],
                '<https://example.test/p2>; rel="next"',
            ),
            "https://example.test/p2": _FakeResp(
                [{"path": "raw_meshes/30.stl", "size": 300}, {"path": "raw_meshes/README.txt", "size": 10}],
                None,
            ),
        }

        with mock.patch.object(ra.urllib.request, "urlopen", side_effect=lambda req, timeout=60: pages[req.full_url]):
            rows = ra._fetch_thingi_raw_files("https://example.test/p1", expected_count=3)
            self.assertEqual(rows, [("10", "raw_meshes/10.stl", 100), ("20", "raw_meshes/20.obj", 200), ("30", "raw_meshes/30.stl", 300)])
            with self.assertRaises(RuntimeError):
                ra._fetch_thingi_raw_files("https://example.test/p1", expected_count=4)

        cycle_fn = lambda req, timeout=60: _FakeResp(
            [{"path": "raw_meshes/10.stl", "size": 1}], '<https://example.test/p1>; rel="next"'
        )
        with mock.patch.object(ra.urllib.request, "urlopen", side_effect=cycle_fn):
            with self.assertRaises(RuntimeError):
                ra._fetch_thingi_raw_files("https://example.test/p1", expected_count=2)

        with tempfile.TemporaryDirectory() as td:
            with open(os.path.join(td, "geometry_data.csv"), "w", encoding="utf-8") as f:
                f.write("file_id,num_faces\n10,500\n")
            with open(os.path.join(td, "input_summary.csv"), "w", encoding="utf-8") as f:
                f.write("ID,Closed,Edge manifold,Vertex manifold,No degenerate faces,No duplicated faces,PWN,Single Component\n10,FALSE,TRUE,TRUE,TRUE,TRUE,TRUE,TRUE\n")
            with open(os.path.join(td, "raw_files.tsv"), "w", encoding="utf-8") as f:
                f.write("raw_meshes/10.stl\t100\n")
            with self.assertRaises(RuntimeError):
                ra.plan_cases(td)


if __name__ == "__main__":
    unittest.main()
