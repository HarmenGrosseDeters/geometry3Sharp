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
        "hd_out_to_in_outside_holes_rel": 1e-6,
        "hd_out_to_in_excess_rel": 0.0,
        "hd_sym_rel": 1e-6,
        "wn_iou_valid": True,
        "wn_iou": 0.995,
        "lost_comp_count": 0,
        "lost_comp_area_frac": 0.0,
        "invented_comp_count": 0,
        "invented_comp_area_frac": 0.0,
    }
    rec.update(overrides)
    return rec


class TestRunAutoRepair(unittest.TestCase):
    def test_selfcheck_canary_and_21_planted(self):
        res = ra.run_selfcheck()
        self.assertTrue(res["selftest_ok"])
        self.assertEqual(res["planted_count"], 21)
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
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(hd_out_to_in_outside_holes_rel=0.025))[0], "wrong_shape")
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(hd_out_to_in_excess_rel=0.005))[0], "wrong_shape")
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(wn_iou=0.85))[0], "wrong_shape")
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(lost_comp_area_frac=0.005))[0], "wrong_shape")
        self.assertEqual(ra.classify_autorepair_verdict(drv, _clean_judge_rec(invented_comp_area_frac=0.005))[0], "wrong_shape")
        # Open input allows fill up to 0.55 * hole_diag / in_diag INSIDE the hole, but rejects outside or beyond
        self.assertEqual(
            ra.classify_autorepair_verdict(
                drv, _clean_judge_rec(in_max_bdr_comp_diag=0.5, in_diag=1.0, hd_out_to_in_rel=0.20)
            )[0],
            "right",
        )
        self.assertEqual(
            ra.classify_autorepair_verdict(
                drv, _clean_judge_rec(in_max_bdr_comp_diag=0.5, in_diag=1.0, hd_out_to_in_rel=0.20, hd_out_to_in_outside_holes_rel=0.05)
            )[0],
            "wrong_shape",
        )
        self.assertEqual(
            ra.classify_autorepair_verdict(
                drv, _clean_judge_rec(in_max_bdr_comp_diag=0.5, in_diag=1.0, hd_out_to_in_rel=0.35)
            )[0],
            "wrong_shape",
        )

    def test_classify_shape_only_independent_of_earlier_verdicts(self):
        # Even when out_degen_tris > 0 or out_boundary_edges > 0 fires first, classify_shape_only reports shape status.
        rec_degen_bad_shape = _clean_judge_rec(out_degen_tris=5, hd_in_to_out_rel=0.10)
        self.assertEqual(ra.classify_autorepair_verdict({"apply_ok": True}, rec_degen_bad_shape)[0], "wrong_degenerate")
        ok, detail = ra.classify_shape_only(rec_degen_bad_shape)
        self.assertFalse(ok)
        self.assertIn("hd_in_to_out_rel", detail)

        rec_degen_good_shape = _clean_judge_rec(out_degen_tris=5)
        ok2, _ = ra.classify_shape_only(rec_degen_good_shape)
        self.assertTrue(ok2)

        ok3, _ = ra.classify_shape_only(_clean_judge_rec(out_n_tris=0))
        self.assertIsNone(ok3)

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
            "lost_comp_count", "invented_comp_count",
        ):
            for bad in (None, True, False, -1, "0", 1.5):
                j = _clean_judge_rec(**{ik: bad})
                verdict, detail = ra.classify_autorepair_verdict(drv, j)
                self.assertEqual(verdict, "not_judged", f"{ik}={bad!r} was not fail-closed")
                self.assertIn(ik, detail)

    def test_cpp_judge_mutation_guards(self):
        """Exercise the real C++ judge binary to kill C++ judge mutants (area_eps, barycentric samples,
        side-by-side inverted component, WN signs, near-surface sampling & 20-pt threshold, hole size,
        non-adjacent SI pairs, SI cap, and 5% inconsistent-edge gate)."""
        def run_judge(td, name, vi, ti, vo, to_tris, extra_args=()):
            pin = os.path.join(td, f"{name}_in.g3ar")
            pout = os.path.join(td, f"{name}_out.g3ar")
            ra.write_g3ar(pin, vi, ti)
            ra.write_g3ar(pout, vo, to_tris)
            cmd = [ra.JUDGE_BIN] + list(extra_args) + [pin, pout]
            jrec, _, jto, jcr, jerr = ra._run_subprocess_json(cmd, 30.0)
            self.assertFalse(jto or jcr, f"{name} failed: {jerr}")
            self.assertIsInstance(jrec, dict)
            return jrec

        with tempfile.TemporaryDirectory(prefix="g3ar_mut_") as td:
            v_cube, t_cube = ra._make_box_verts_tris(0, 0, 0, 1, 1, 1, invert=False)
            v_inv, t_inv = ra._make_box_verts_tris(0, 0, 0, 1, 1, 1, invert=True)

            # 1. area_eps = 1e-12 * diag^2 (kills mutant 1e-9): slender tri area = 5e-11 (~1.67e-11 * diag^2) -> 0 degen
            v_sl = list(v_cube) + [(0.5, 1e-10, 1.0)]
            t_sl = [t for t in t_cube if t not in ((4, 5, 6), (4, 6, 7))] + [
                (4, 5, 8), (5, 6, 8), (6, 7, 8), (7, 4, 8)
            ]
            j1 = run_judge(td, "area_1e11", v_cube, t_cube, v_sl, t_sl)
            self.assertEqual(j1["out_degen_tris"], 0)
            self.assertEqual(ra.classify_autorepair_verdict({"apply_ok": True}, j1)[0], "right")

            # 2. Interior & off-center Hausdorff samples (kills vertices-only AND centroid-only mutants)
            v_tri = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)]
            t_tri = [(0, 1, 2)]
            # Four tiny patches covering ONLY the 3 vertices and the centroid (1/3, 1/3, 0)
            v_pts, t_pts = [], []
            eps = 0.005
            for cx, cy in ((0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0 / 3.0, 1.0 / 3.0)):
                b = len(v_pts)
                v_pts.extend([(cx, cy, 0.0), (cx + eps, cy, 0.0), (cx, cy + eps, 0.0)])
                t_pts.append((b, b + 1, b + 2))
            j2 = run_judge(td, "bary_samples", v_tri, t_tri, v_pts, t_pts)
            self.assertGreater(j2["hd_in_to_out"], 0.20)

            # 3. Side-by-side inverted component MUST NOT be excused as a hollow cavity
            v_s2, t_s2 = ra._make_box_verts_tris(2, 0, 0, 3, 1, 1, invert=True)
            v_side, t_side = ra._merge_meshes(v_cube, t_cube, v_s2, t_s2)
            j3 = run_judge(td, "side_inverted", v_side, t_side, v_side, t_side)
            self.assertEqual(j3["out_outer_inverted_components"], 1)
            self.assertEqual(j3["out_cavity_components"], 0)
            self.assertEqual(ra.classify_autorepair_verdict({"apply_ok": True}, j3)[0], "wrong_topology")

            # 4. Output winding number MUST keep its sign (kills fabs(wo) > 0.5)
            j4 = run_judge(td, "out_wn_sign", v_cube, t_cube, v_inv, t_inv)
            self.assertTrue(j4["wn_iou_valid"])
            self.assertLess(j4["wn_iou"], 0.05)

            # 5. Input winding number MUST use |wi| > 0.5 (kills wi > 0.5 on inverted input repaired to positive output)
            j5 = run_judge(td, "in_wn_abs", v_inv, t_inv, v_cube, t_cube)
            self.assertTrue(j5["wn_iou_valid"])
            self.assertGreater(j5["wn_iou"], 0.99)
            self.assertEqual(ra.classify_autorepair_verdict({"apply_ok": True}, j5)[0], "right")

            # 6. Near-surface points & 20-point threshold (kills "no near-surface points" AND "400 instead of 20")
            va, ta = ra._make_box_verts_tris(0.0, 0.0, 0.0, 0.04, 0.04, 0.04, invert=False)
            vb, tb = ra._make_box_verts_tris(0.96, 0.96, 0.96, 1.0, 1.0, 1.0, invert=False)
            v_tiny2, t_tiny2 = ra._merge_meshes(va, ta, vb, tb)
            j6 = run_judge(td, "near_surf_20", v_tiny2, t_tiny2, v_tiny2, t_tiny2)
            self.assertTrue(j6["wn_iou_valid"])
            self.assertGreaterEqual(j6["wn_in_inside"], 20)
            self.assertLess(j6["wn_in_inside"], 400)
            self.assertGreater(j6["wn_iou"], 0.99)

            # 7. Hole size must reflect the boundary component, not the whole model diagonal
            fv, ft = ra._make_subdivided_box(12)
            ft_small_hole = [t for t in ft if not (
                all(abs(fv[i][2] - 1.0) < 1e-9 for i in t)
                and 0.41 <= sum(fv[i][0] for i in t) / 3.0 <= 0.59
                and 0.41 <= sum(fv[i][1] for i in t) / 3.0 <= 0.59
            )]
            vo_bump = list(fv)
            for idx_v, (x, y, z) in enumerate(vo_bump):
                if abs(z - 1.0) < 1e-9 and abs(x - 0.5) < 0.02 and abs(y - 0.5) < 0.02:
                    vo_bump[idx_v] = (x, y, 1.20)
            j7 = run_judge(td, "small_hole_bump", fv, ft_small_hole, vo_bump, ft)
            self.assertLess(j7["in_max_bdr_comp_diag"], 0.35)
            self.assertGreater(j7["hd_out_to_in_outside_holes_rel"], 0.05)
            self.assertEqual(ra.classify_autorepair_verdict({"apply_ok": True}, j7)[0], "wrong_shape")

            # 8. Exact SI must find non-adjacent triangle pairs in F (kills j == i + 1 mutant)
            v_na = [
                (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),  # tri 0 (z=0)
                (5.0, 0.0, 0.0), (6.0, 0.0, 0.0), (5.0, 1.0, 0.0),  # tri 1 (far)
                (7.0, 0.0, 0.0), (8.0, 0.0, 0.0), (7.0, 1.0, 0.0),  # tri 2 (far)
                (9.0, 0.0, 0.0), (10.0, 0.0, 0.0), (9.0, 1.0, 0.0),  # tri 3 (far)
                (11.0, 0.0, 0.0), (12.0, 0.0, 0.0), (11.0, 1.0, 0.0),  # tri 4 (far)
                (0.25, 0.25, -0.5), (0.25, 0.25, 0.5), (0.5, 0.25, 0.5),  # tri 5 pierces tri 0
            ]
            t_na = [(0, 1, 2), (3, 4, 5), (6, 7, 8), (9, 10, 11), (12, 13, 14), (15, 16, 17)]
            j8 = run_judge(td, "non_adj_si", v_na, t_na, v_na, t_na)
            self.assertEqual(j8["out_exact_si_pairs"], 1)

            # 9. SI cap via --si-cap 5 must set si_capped=True and fail closed to not_judged
            v_o2, t_o2 = ra._make_box_verts_tris(0.5, 0.5, 0.5, 1.5, 1.5, 1.5, invert=False)
            v_si, t_si = ra._merge_meshes(v_cube, t_cube, v_o2, t_o2)
            j9 = run_judge(td, "si_cap", v_cube, t_cube, v_si, t_si, extra_args=("--si-cap", "5"))
            self.assertTrue(j9["out_si_capped"])
            self.assertEqual(j9["out_exact_si_pairs"], 5)
            self.assertEqual(ra.classify_autorepair_verdict({"apply_ok": True}, j9)[0], "not_judged")

            # 10. > 5% inconsistent input edges must invalidate wn_iou (kills removing 5% gate)
            v_4, t_4 = ra._make_subdivided_box(4)
            t_flip = list(t_4)
            for idx_t in range(0, 100, 10):  # 10 scattered tris -> 30 inconsistent / 288 interior edges = 10.4% > 5%
                a, b, c = t_flip[idx_t]
                t_flip[idx_t] = (a, c, b)
            j10 = run_judge(td, "inc_edge_5pct", v_4, t_flip, v_4, t_4)
            self.assertFalse(j10["wn_iou_valid"])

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
