#!/usr/bin/env python3
"""python3 -m unittest benchmarks/MeshAutoRepairThingi/test_random_rates.py   (no network; needs the built driver and judge)"""
import contextlib
import io
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import random_rates as rr
import run_autorepair as ra

box, merge = ra._make_box_verts_tris, ra._merge_meshes
OK = {"apply_ok": True}


def judged(vi, ti, vo, to):
    with tempfile.TemporaryDirectory() as td:
        a, b = os.path.join(td, "a"), os.path.join(td, "b")
        ra.write_g3ar(a, vi, ti)
        ra.write_g3ar(b, vo, to)
        j, _, late, crashed, err = ra._run_subprocess_json([ra.JUDGE_BIN, a, b], 60)
    assert j and not late and not crashed, err
    return j


class Judge(unittest.TestCase):
    def setUp(self):
        self.big = box(0, 0, 0, 10, 10, 10)

    def verdict(self, given, result, drv=OK):
        return rr.classify_robust(drv, judged(*given, *result))[0]

    def test_same_mesh(self):
        j = judged(*self.big, *self.big)
        self.assertEqual((j["vis_share"], j["vis_two_sided"], j["vis_lost_one"], j["vis_lost_two"]), (1, 0, 0, 0))
        self.assertEqual(rr.classify_robust(OK, j)[0], "right")

    def test_walls_inside_a_union_may_go(self):
        two = merge(*box(0, 0, 0, 1, 1, 1), *box(0.5, 0, 0, 1.5, 1, 1))
        j = judged(*two, *box(0, 0, 0, 1.5, 1, 1))
        self.assertLess(j["vis_share"], 0.95)
        self.assertGreater(j["hd_in_to_out_rel"], 0.02)
        self.assertEqual(rr.classify_robust(OK, j)[0], "right")
        self.assertEqual(self.verdict(two, two), "wrong_self_intersection")     # (the input had the crossing too: no excuse here)

    def test_lost_fin(self):
        fin = merge(*self.big, *box(10, 4, 4, 13, 4.05, 6))
        self.assertEqual(self.verdict(fin, self.big), "lost_surface")

    def test_a_small_loss_counts_and_a_smaller_one_does_not(self):
        tiny = merge(*self.big, *box(11, 5, 5, 11.6, 5.6, 5.6))       # 0.4 % of the surface, 0.9 to 1.6 from the box
        self.assertEqual(self.verdict(tiny, self.big), "lost_surface")
        dust = merge(*self.big, *box(11, 5, 5, 11.02, 5.02, 5.02))
        self.assertEqual(rr.classify_robust(OK, judged(*dust, *self.big))[0], "right")

    def test_open_sheet_is_told_apart(self):
        sheet = [(12, 0, 0), (12, 10, 0), (12, 10, 10), (12, 0, 10)]
        given = merge(*self.big, sheet, [(0, 1, 2), (0, 2, 3)])
        j = judged(*given, *self.big)
        self.assertAlmostEqual(j["vis_two_sided"], 1 / 7, delta=0.03)
        self.assertEqual(j["vis_lost_one"], 0)
        self.assertEqual(rr.classify_robust(OK, j)[0], "lost_open_surface")

    def test_direction_of_the_faces_does_not_matter(self):
        turned = box(0, 0, 0, 10, 10, 10, invert=True)
        j = judged(*turned, *self.big)
        self.assertEqual((j["vis_two_sided"], j["vis_lost_one"]), (0, 0))
        self.assertEqual(rr.classify_robust(OK, j)[0], "right")

    def test_a_triangle_hides_only_what_is_behind_it(self):
        plate = [(0, 0, 0), (10, 0, 0), (10, 10, 0), (0, 10, 0)], [(0, 1, 2), (0, 2, 3)]
        both = merge(*plate, [(0, 0, 0.001), (10, 0, 0.001), (0, 10, 0.001)], [(0, 1, 2)])      # (over half of the plate: the other half is seen from both sides)
        self.assertAlmostEqual(judged(*both, *both)["vis_two_sided"], 1 / 3, delta=0.04)

    def test_filled_hollow_and_added_body(self):
        hollow = merge(*self.big, *box(2, 2, 2, 8, 8, 8, invert=True))
        self.assertEqual(self.verdict(hollow, self.big), "other_solid")
        self.assertEqual(self.verdict(self.big, merge(*self.big, *box(12, 0, 0, 14, 2, 2))), "added_surface")

    def test_refusal_and_open_result(self):
        self.assertEqual(self.verdict(self.big, self.big, {"apply_ok": False}), "refused")
        self.assertEqual(self.verdict(self.big, (self.big[0], self.big[1][1:])), "open_unrepaired")

    def test_missing_measure_is_never_right(self):
        j = judged(*self.big, *self.big)
        for k in ("vis_lost_one", "vis_lost_two", "vis_samples", "vis_two_sided"):
            self.assertEqual(rr.classify_robust(OK, {**j, k: None})[0], "not_judged")
        self.assertEqual(rr.classify_robust(OK, {**j, "vis_samples": 0})[0], "not_judged")


class Script(unittest.TestCase):
    def test_canary_through_the_library(self):
        with tempfile.TemporaryDirectory() as td:
            f = os.path.join(td, "in")
            rr.write_canary(f)
            r = rr.repair_and_judge(f, "robust", td)
            self.assertTrue(rr.canary_ok(r), r)
            self.assertFalse(rr.canary_ok({**r, "out_signed_volume": 1.4}))
            self.assertFalse(rr.canary_ok({**r, "verdict": "refused"}))
            self.assertEqual(r["path"], "ExactResolve")

    def test_shards_cover_the_slice_once(self):
        with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
            f = os.path.join(td, "c")
            whole = rr.plan(f, "web", 1600, 10)
            self.assertEqual([r["idx"] for r in whole], list(range(1600, 1610)))
            parts = [r for s in range(3) for r in rr.plan(f, "web", 1600, 10, s, 3)]
            self.assertEqual(sorted(r["id"] for r in parts), sorted(r["id"] for r in whole))
            with self.assertRaises(SystemExit):
                rr.plan(f, "web", 1995, 10)
            with self.assertRaises(SystemExit):
                rr.plan(f, "web", 0, 1, ids=["nothing"])

    def test_summary_counts(self):
        base = {"source": "web", "tris": 9, "ms": 10, "vis_samples": 5, "vis_two_sided": 0.0, "mode": "robust", "detail": "d", "path": "Solidify"}
        rows = [{"source": "canary", "id": rr.CANARY, "verdict": "right", "out_signed_volume": 1.5, "library_commit": "abc"},
                {**base, "id": "a", "verdict": "right", "marks": "None"}, {**base, "id": "b", "verdict": "lost_surface", "marks": "OuterSurface"},
                {**base, "id": "c", "verdict": "lost_surface", "marks": "None", "in_degen_tris": 2}, {**base, "id": "d", "verdict": "refused", "vis_two_sided": 0.9},
                {"source": "web", "id": "e", "mode": "load", "verdict": "load_failed"}, {**base, "id": "a", "verdict": "refused"}]
        with tempfile.TemporaryDirectory() as td:
            f, out = os.path.join(td, "r"), io.StringIO()
            with open(f, "w") as w:
                w.write("".join(f"2026 row| {json.dumps(r)}\n" for r in rows))
            with contextlib.redirect_stdout(out):
                self.assertEqual(rr.summary([f]), 0)
                with open(f, "w") as w:
                    w.write("".join(json.dumps(r) + "\n" for r in rows[1:]))
                self.assertEqual(rr.summary([f]), 2)      # (no canary)
        t = out.getvalue()
        for part in ("right, all files: 1 of 4", "right, solids: 1 of 3", "solids with a defect: 0 of 1", "a success but wrong: 2 of 4", "(silent): 1 of 4", "load_failed 1 (e)"):
            self.assertIn(part, t)


if __name__ == "__main__":
    unittest.main()
