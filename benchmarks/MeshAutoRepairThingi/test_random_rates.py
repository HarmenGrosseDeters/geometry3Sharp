#!/usr/bin/env python3
"""python3 -m unittest benchmarks/MeshAutoRepairThingi/test_random_rates.py   (no network; needs the built driver and judge)"""
import contextlib
import io
import json
import math
import os
import sys
import tempfile
import unittest
import unittest.mock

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


class MeshFix(unittest.TestCase):
    def test_judged_as_our_repair_and_counted_by_the_better_way(self):
        # a crossing left in the result is a fault for MeshFix as for our repair
        j = judged(*box(0, 0, 0, 1, 1, 1), *merge(*box(0, 0, 0, 1, 1, 1), *box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5)))
        self.assertEqual(rr.classify("meshfix_all", OK, j)[0], rr.classify("robust", OK, j)[0])
        self.assertNotEqual(rr.classify("meshfix", OK, j)[0], "right")
        rows = [{"source": "web", "id": "a", "mode": m, "verdict": v, "group": "clean"} for m, v in (("robust", "wrong_shape"), ("meshfix", "lost_body"), ("meshfix_all", "right"))]
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            rr.against_meshfix(rows)
        self.assertIn("| web | clean | 1 | 0 | 1 | 0 | 1 |", out.getvalue())


    def test_gets_the_corners_joined(self):
        v, f = box(0, 0, 0, 1, 1, 1)
        lv, lf = rr.loose(v, f)
        lv, lf = [tuple(-0.0 if x == 0 and i % 2 else x for x in p) for i, p in enumerate(lv)], list(lf) + [(0, 1, 0)]
        self.assertEqual(len(lv), 36)
        wv, wf = rr.welded(lv, lf)
        self.assertEqual((len(wv), len(wf)), (8, 12))
        self.assertEqual([[tuple(wv[i]) for i in t] for t in wf], [[tuple(v[i]) for i in t] for t in f])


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

    def test_a_thin_piece_beside_something_that_stays(self):
        # the big box (diagonal 17.3, so 0.2 % are 0.035) with a rib all along its top, in one piece; the result has no rib
        def ribbed(wide, high):
            section = [(0, 0), (10, 0), (10, 10), (4 + wide, 10), (4, 10), (0, 10), (4 + wide, 10 + high), (4, 10 + high)]
            around, cap = [0, 1, 2, 3, 6, 7, 4, 5], [(0, 1, 2), (0, 2, 3), (0, 3, 4), (0, 4, 5), (3, 6, 7), (3, 7, 4)]
            v = [(x, *p) for x in (0, 10) for p in section]
            t = [(a, c, b) for a, b, c in cap] + [(a + 8, b + 8, c + 8) for a, b, c in cap]
            for a, b in zip(around, around[1:] + around[:1]):
                t += [(a, b, b + 8), (a, b + 8, a + 8)]
            return v, t
        for wide, high, verdict in ((0.08, 0.1, "lost_fine"), (0.02, 0.045, "look_fine"), (0.08, 0.03, "right")):
            j = judged(*ribbed(wide, high), *self.big)
            self.assertEqual((j["vis_lost_one"], rr.classify_robust(OK, j)[0]), (0, verdict))
            self.assertEqual(rr.classify_robust(OK, j, fine=False)[0], "right")
            if verdict == "lost_fine":
                self.assertAlmostEqual(j["vis_lost_one_fine"], 10 * (0.08 + 2 * 0.065) / 602, delta=0.0009)     # (70 samples, 3 times their deviation)
                self.assertEqual(j["vis_lost_one_fine"], judged(*ribbed(wide, high), *self.big)["vis_lost_one_fine"])

    def test_open_sheet_is_told_apart(self):
        sheet = [(12, 0, 0), (12, 10, 0), (12, 10, 10), (12, 0, 10)]
        given = merge(*self.big, sheet, [(0, 1, 2), (0, 2, 3)])
        j = judged(*given, *self.big)
        self.assertAlmostEqual(j["vis_two_sided"], 1 / 7, delta=0.03)
        self.assertEqual(j["vis_lost_one"], 0)
        self.assertEqual(rr.classify_robust(OK, j)[0], "lost_open_surface")

    def test_a_lid_over_a_rim_of_many_pieces(self):
        n = 8       # (the big box without its top, and a rim of loose triangles: no edge is shared, so no hole has the size of the opening)
        v, t = [], []
        for x in range(n):
            for y in range(n):
                a, b, c, d = (x * 10 / n, y * 10 / n), ((x + 1) * 10 / n, y * 10 / n), ((x + 1) * 10 / n, (y + 1) * 10 / n), (x * 10 / n, (y + 1) * 10 / n)
                for q in ((a, c, b), (a, d, c)):
                    faces = [[(*p, 0.0) for p in q]] + [[f(p) for p in q[::o]] for f, o in ((lambda p: (p[0], 0.0, p[1]), -1), (lambda p: (p[0], 10.0, p[1]), 1),
                                                                                           (lambda p: (0.0, p[0], p[1]), 1), (lambda p: (10.0, p[0], p[1]), -1))]
                    for f in faces:
                        t.append((len(v), len(v) + 1, len(v) + 2))
                        v += f
        cup = (v, t)
        j = judged(*cup, *self.big)
        self.assertGreater(j["hd_out_to_in_outside_holes_rel"], 0.02)
        self.assertGreater(j["add_far"], 0.1)
        self.assertEqual(j["add_free"], 0)
        self.assertEqual(rr.classify_robust(OK, j)[0], "look_lid")
        self.assertEqual(self.verdict(cup, merge(*self.big, *box(12, 0, 0, 12.6, 0.6, 0.6))), "added_surface")
        self.assertEqual(rr.classify_robust(OK, dict(j, add_free=0.0011))[0], "added_surface")
        self.assertEqual(rr.classify_robust(OK, dict(j, in_boundary_edges=0))[0], "added_surface")
        self.assertEqual(self.verdict(self.big, merge(*self.big, *box(12, 0, 0, 12.2, 0.2, 0.2))), "added_surface")         # (0.04 % of the surface, beside a closed box)
        self.assertEqual(self.verdict(self.big, merge(*self.big, *box(3, 3, 3, 7, 7, 7, invert=True))), "added_surface")
        self.assertEqual(rr.classify_robust(OK, dict(j, add_far=0))[0], "added_surface")

    def test_sheets_made_thick_are_looked_at(self):
        plate = [(0, 0, 0), (10, 0, 0), (10, 10, 0), (0, 10, 0)], [(0, 1, 2), (0, 2, 3)]
        thick, thin = box(0, 0, -0.05, 10, 10, 0.05), box(0, 0, -0.05, 9, 10, 0.05)
        said = {"apply_ok": True, "marks": "OpenSurface, ThickenedSurface"}
        self.assertEqual(self.verdict(plate, thick, said), "look_sheets")
        self.assertEqual(self.verdict(plate, thin, said), "lost_open_surface")
        self.assertEqual(self.verdict(merge(*self.big, [(12, 0, 0), (12, 3, 0), (12, 3, 3)], [(0, 1, 2)]), self.big, said), "lost_open_surface")
        hollow = merge(*self.big, *box(2, 2, 2, 8, 8, 8, invert=True))
        self.assertEqual(self.verdict(hollow, self.big, said), "other_solid")        # (a solid gets no such excuse)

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

    def test_small_filled_hollows_are_listed(self):
        hollow = merge(*self.big, *box(4, 4, 4, 7, 7, 7, invert=True))      # (2.7 % of the volume: the overlap alone does not see it)
        self.assertEqual(self.verdict(hollow, self.big), "look_hollow")
        self.assertEqual(self.verdict(hollow, hollow), "right")
        moved = merge(*self.big, *box(4.05, 4.05, 4.05, 6.95, 6.95, 6.95, invert=True))   # (walls moved by 0.3 % of the diagonal: that is no fill)
        self.assertEqual(self.verdict(hollow, moved), "right")
        self.assertEqual(self.verdict(hollow, merge(*self.big, *box(4, 4, 4, 7, 7, 7))), "look_hollow")      # (turned into a second body)
        many = [box(x, y, z, x + 1.2, y + 1.2, z + 1.2, invert=True) for x in (1, 4, 7) for y in (1, 4, 7) for z in (1, 4, 7)]
        given = self.big
        for m in many:
            given = merge(*given, *m)
        self.assertIn(self.verdict(given, self.big), ("look_hollow", "other_solid"))
        two = merge(*self.big, *box(5, 1, 1, 15, 9, 9))                      # (walls inside a union are no hollow)
        self.assertEqual(rr.classify_robust(OK, dict(judged(*two, *two), out_exact_si_pairs=0))[0], "right")

    def test_refusal_and_open_result(self):
        self.assertEqual(self.verdict(self.big, self.big, {"apply_ok": False}), "refused")
        self.assertEqual(self.verdict(self.big, (self.big[0], self.big[1][1:])), "open_unrepaired")

    def test_missing_measure_is_never_right(self):
        j = judged(*self.big, *self.big)
        for k in ("vis_lost_one", "vis_lost_one_fine", "vis_lost_two", "vis_samples", "vis_two_sided"):
            self.assertEqual(rr.classify_robust(OK, {**j, k: None})[0], "not_judged")
        self.assertEqual(rr.classify_robust(OK, {**j, "vis_samples": 0})[0], "not_judged")

    def test_large_meshes_use_all_threads(self):
        n, rows = 40, range(41)
        flat = [(x, y, 0.0) for x in rows for y in rows]
        tris = [t for x in range(n) for y in range(n) for a in [x * (n + 1) + y] for t in ((a, a + n + 1, a + n + 2), (a, a + n + 2, a + 1))]
        for at in (0, len(flat) - 1) * 4:        # (one far point, in the first or in the last block of work)
            bent = list(flat)
            bent[at] = (*bent[at][:2], 30.0)
            j = judged(flat, tris, bent, tris)
            self.assertAlmostEqual(j["hd_out_to_in"], 30.0, places=6)
            self.assertAlmostEqual(j["hd_out_to_in_outside_holes_rel"] + j["hd_out_to_in_excess_rel"], self.first(j), places=9)
            self.assertGreater(j["hd_out_to_in_excess_rel"], 0)
            self.assertAlmostEqual(judged(bent, tris, flat, tris)["hd_in_to_out"], 30.0, places=6)

    def first(self, j):
        self.known = getattr(self, "known", None) or j["hd_out_to_in_outside_holes_rel"] + j["hd_out_to_in_excess_rel"]
        return self.known

    def test_hidden_body_lost(self):
        hollow = merge(*self.big, *box(1, 1, 1, 9, 9, 9, invert=True))
        given = merge(*hollow, *box(4, 4, 4, 5.2, 5.2, 5.2))
        j = judged(*given, *hollow)
        self.assertEqual((j["vis_lost_one"], j["vis_lost_two"], j["lost_comp_count"]), (0, 0, 1))
        self.assertEqual(rr.classify_robust(OK, {**j, "wn_iou": 0.95})[0], "lost_body")
        self.assertEqual(rr.classify_robust(OK, {**j, "wn_iou": 0.95, "lost_comp_area_frac": 0, "invented_comp_area_frac": 0.5})[0], "added_body")

    def test_limit_of_the_crossing_count(self):
        j = dict(judged(*self.big, *self.big), in_exact_si_pairs=0, out_exact_si_pairs=0)
        full = dict(j, in_si_capped=True, in_exact_si_pairs=200000)
        self.assertEqual(rr.classify("default", OK, full)[0], "right")                                          # fewer than the file has
        self.assertEqual(rr.classify("default", OK, dict(j, out_si_capped=True, out_exact_si_pairs=200000))[0], "wrong_self_intersection")
        self.assertEqual(rr.classify("default", OK, dict(full, out_si_capped=True, out_exact_si_pairs=200000))[0], "not_judged")
        self.assertEqual(rr.classify("robust", OK, dict(full, out_si_capped=True, out_exact_si_pairs=200000))[0], "wrong_self_intersection")


class Script(unittest.TestCase):
    def test_which_results_are_measured_part_by_part(self):
        fine = {"verdict": "right", "marks": "None", "df_lost": [0] * 4, "df_added": [0] * 4, "df_unclear": [0] * 4, "df_outside": 0, "df_parts_gone": 0, "hd_out_to_in_rel": 0}
        doubted = dict(fine, verdict="lost_fine")
        names = [f"{i:032x}" for i in range(600)]
        self.assertTrue(all(rr.to_inspect(doubted, n) for n in names))
        self.assertFalse(any(rr.to_inspect(dict(doubted, marks="OuterSurface"), n) or rr.to_inspect(dict(doubted, verdict="refused"), n) for n in names))
        drawn = [n for n in names if rr.to_inspect(fine, n)]
        self.assertTrue(70 < len(drawn) < 130, len(drawn))
        self.assertEqual(drawn, [n for n in names if rr.to_inspect(fine, n)])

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
                rr.plan(f, "web", 3635, 10)
            with self.assertRaises(SystemExit):
                rr.plan(f, "web", 0, 1, ids=["nothing"])

    def test_small_files_and_hard_ones(self):
        with tempfile.TemporaryDirectory() as td:
            f = os.path.join(td, "c")
            rows = rr.plan(f, "small", 0, 2300)
            self.assertEqual(len({r["id"] for r in rows}), 2300)
            self.assertFalse({r["id"] for r in rows} & {r["id"] for r in rr.plan(f, "web", 0, 3640)})
        light = {"dmg_largest_lid": 0, "dmg_turned_edges": 0, "dmg_open_edges": 0, "dmg_crossings": 0}
        self.assertFalse(rr.hard(light))
        for k in ("crossings", "copies", "inward", "thin", "many_edges"):
            self.assertTrue(rr.hard({**light, "dmg_" + k: 1}), k)
        self.assertFalse(rr.hard({**light, "dmg_largest_lid": 0.01, "dmg_open_edges": 0.1}))

    def test_a_file_that_no_run_could_judge_is_measured_itself(self):
        with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
            c, out = os.path.join(td, "c"), os.path.join(td, "r")
            with open(c, "w") as w:
                w.write(json.dumps({"id": "a", "idx": 0, "source": "web", "path": "x/a.stl"}))

            def fetch(url, f):
                with open(f, "w") as w:
                    w.write("solid a\n" + "".join("facet normal 0 0 0\nouter loop\n" + "".join("vertex %g %g %g\n" % box(0, 0, 0, 1, 1, 1)[0][k] for k in t) + "endloop\nendfacet\n"
                                                  for t in box(0, 0, 0, 1, 1, 1)[1]) + "endsolid a\n")
                return True
            real = rr.repair_and_judge
            late = lambda src, mode, d, *_: {"mode": mode, "verdict": "timeout", "detail": "", "ms": 9} if os.path.getsize(src) < 600 else real(src, mode, d)
            with unittest.mock.patch.object(ra, "_download_one", fetch), unittest.mock.patch.object(rr, "repair_and_judge", late), unittest.mock.patch.object(rr, "canary_ok", lambda r: True):
                self.assertEqual(rr.run(c, out, os.path.join(td, "d"), ["robust"]), 0)
            with open(out) as f:
                rows = [json.loads(x) for x in f][1:]
            self.assertEqual([(r["mode"], r["verdict"]) for r in rows], [("robust", "timeout"), ("input", "measured")])
            self.assertEqual((rows[1]["vis_two_sided"], rows[1]["in_n_tris"]), (0, 12))

    def test_summary_lists_what_somebody_must_look_at(self):
        base = {"source": "web", "tris": 9, "ms": 10, "vis_samples": 5, "vis_two_sided": 0.0, "detail": "d", "path": "Solidify"}
        rows = [{"source": "canary", "id": rr.CANARY, "verdict": "right", "out_signed_volume": 1.5, "library_commit": "abc"}]
        for i, v, m in (("a", "right", "None"), ("b", "look_lid", "None"), ("c", "look_sheets", "ThickenedSurface"), ("d", "added_body", "None")):
            rows += [{**base, "id": i, "mode": "robust", "verdict": v, "marks": m}, {**base, "id": i, "mode": "default", "verdict": "right"}]
        rows += [{**base, "id": "e", "mode": m, "verdict": "timeout", "vis_samples": None} for m in ("robust", "default")]

        def text(rs, rc, **kw):
            with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()) as out:
                f = os.path.join(td, "r")
                with open(f, "w") as w:
                    w.write("".join(json.dumps(r) + "\n" for r in rs))
                self.assertEqual(rr.summary([f], 5, 1, **kw), rc)
            return out.getvalue()
        t = text(rows, 0)
        for part in ("right, all files: 1 of 5", "wrong: 1 of 5", "looked at, not counted as right: 2 of 5; if all of them are right, all files: 3 of 5", "b look_lid SILENT; c look_sheets\n", "lowest value for solids): 1 of 5"):
            self.assertIn(part, t)
        self.assertIn("some modes of e", text(rows[:-1], 3))
        self.assertIn("lowest value for solids): 1 of 5", text(rows[:-2] + [{"source": "web", "id": "e", "mode": "load", "verdict": "load_failed"}], 0))
        with self.assertRaises(SystemExit):
            text(rows, 0, without={"nothing"})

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
                with open(f, "w") as w:
                    w.write("".join(json.dumps(r) + "\n" for r in rows))
                self.assertEqual(rr.summary([f], 5, 1), 0)
                self.assertEqual(rr.summary([f], 6, 1), 3)
                self.assertEqual(rr.summary([f], 5, 2), 3)
                self.assertEqual(rr.summary([f], 5, 1, {"a"}), 0)
        t = out.getvalue()
        for part in ("right, all files: 1 of 5", "files with a defect: 0 of 2", "right, solids: 1 of 3", "solids with a defect: 0 of 1", "a success but wrong: 2 of 5", "(silent): 1 of 5", "load_failed 1 (e)",
                     "measure 4 (the other 1 ", "was not compared because the directions of the faces in the file contradict each other or enclose too little: 1 of 1 (a)",
                     "missing are 1 of 6 files", "missing are 1 of 2 shards", "right, all files: 0 of 4"):
            self.assertIn(part, t)


class Pairs(unittest.TestCase):
    """the paired comparison on made rows with known answers, and on the real programs"""
    def test_mcnemar(self):
        for won, lost, p in ((6, 0, 0.03125), (5, 0, 0.0625), (9, 1, 0.021484375), (3, 3, 1), (0, 0, 1)):
            self.assertAlmostEqual(rr.mcnemar(won, lost), p)
            self.assertAlmostEqual(rr.mcnemar(lost, won), p)

    def table(self, won, lost, files=300, source="web"):
        rows = []
        for i in range(files):
            new, old = ("right", "lost_surface") if i < won else ("lost_surface", "right") if i < won + lost else ("right", "right") if i % 2 else ("refused", "lost_body")
            for m, v in zip(rr.PAIR, (new, old)):
                rows.append({"source": source, "id": f"f{i}", "mode": m, "verdict": v, "plain": v, "ms": 10})
        with tempfile.TemporaryDirectory() as td:
            f = os.path.join(td, "r")
            with open(f, "w") as w:
                w.writelines(json.dumps(r) + "\n" for r in rows)
            with contextlib.redirect_stdout(io.StringIO()) as o:
                rr.pairs([f])
        return o.getvalue()

    def test_the_bar(self):
        self.assertIn(": CLEARLY BETTER", self.table(9, 0))
        self.assertIn("net +9 of 300", self.table(9, 0))
        for won, lost in ((8, 0), (0, 9), (24, 15), (0, 0)):         # (net 8; the wrong way round; net 9, but p = 0.2)
            self.assertIn("not clearly better", self.table(won, lost), (won, lost))
        self.assertNotIn("better", self.table(9, 0, source="thingi"))
        self.assertNotIn("better", self.table(9, 0, files=200))
        self.assertIn("won 2: f0, f1\nlost 1: f2", self.table(2, 1))

    def test_a_mark_changes_nothing(self):
        big = box(0, 0, 0, 10, 10, 10)
        plate = [(0, 0, 0), (10, 0, 0), (10, 10, 0), (0, 10, 0)], [(0, 1, 2), (0, 2, 3)]
        for given, result, plain in ((big, big, "right"), (plate, box(0, 0, -0.05, 10, 10, 0.05), "look_sheets"), (merge(*big, *box(10, 4, 4, 13, 4.05, 6)), big, "lost_surface")):
            j = judged(*given, *result)
            self.assertEqual({rr.verdict_without_marks({"apply_ok": True, "marks": m}, j) for m in ("None", "ThickenedSurface", "OuterSurface")}, {plain})
        self.assertEqual(rr.verdict_without_marks({"apply_ok": False, "marks": "None"}, judged(*big, *big)), "refused")

    def test_near_the_limit_it_is_made_three_times(self):
        def times(ms):
            left = list(ms)
            def runs(cmd, limit):
                if cmd[0] != "dotnet":
                    return {}, 0, False, False, ""
                x = left.pop(0)
                open(cmd[-1], "w").close()
                return ({"apply_ok": True, "elapsed_ms": x}, x, False, False, "") if x < 1000 * rr.STOP_S else (None, x, True, False, "")
            with tempfile.TemporaryDirectory() as td, unittest.mock.patch.object(ra, "_run_subprocess_json", runs):
                r = rr.repair_and_judge("in", "robust_old", td, True)
            return r["verdict"] == "timeout", len(ms) - len(left), r["plain"] == "timeout"
        self.assertEqual(times([90000, 1, 1]), (False, 1, False))
        self.assertEqual(times([130000, 110000, 115000]), (False, 3, False))
        self.assertEqual(times([110000, 125000, 130000]), (True, 3, True))
        self.assertEqual(times([119000, 200000, 200000]), (True, 3, True))
        self.assertEqual(times([150000, 1, 1]), (True, 1, True))
        self.assertEqual(times([200000, 1, 1]), (True, 1, True))


def damage(v, t):
    with tempfile.TemporaryDirectory() as td:
        a = os.path.join(td, "a")
        ra.write_g3ar(a, v, t)
        d, _, late, crashed, err = ra._run_subprocess_json(["dotnet", ra.DRIVER_DLL, "damage", a], 60)
    assert d and not late and not crashed and "crash" not in d, (d, err)
    return {k[4:]: x for k, x in d.items()}


def tube(x0, x1, r, lids=False, n=32):
    v = [(x, r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for x in (x0, x1) for i in range(n)]
    t = [f for i in range(n) for f in ((i, (i + 1) % n, n + i), ((i + 1) % n, n + (i + 1) % n, n + i))]
    if lids:
        t += [(0, i + 1, i) for i in range(1, n - 1)] + [(n, n + i, n + i + 1) for i in range(1, n - 1)]
    return v, t


class Lost(unittest.TestCase):
    """where the lost surface lies: inside another part of the file, or free"""
    def lost(self, a, b):
        with tempfile.TemporaryDirectory() as td:
            pa, pb = os.path.join(td, "a"), os.path.join(td, "b")
            ra.write_g3ar(pa, *a)
            ra.write_g3ar(pb, *b)
            d, _, late, crashed, err = ra._run_subprocess_json(["dotnet", ra.DRIVER_DLL, "lost", pa, pb], 60)
        self.assertFalse(late or crashed or "crash" in d, (d, err))
        return d["lo_lost"], d["lo_free"]

    def test_a_tube_seen_only_through_the_ends_of_another_is_not_free(self):
        lost, free = self.lost(ra._merge_meshes(*tube(-1, 1, 0.1), *tube(-1, 1, 0.05)), tube(-1, 1, 0.1, True))
        self.assertGreater(lost, 0.05)
        self.assertLess(free, 0.001)

    def test_a_tube_beside_or_through_another_is_free(self):
        outer = tube(-1, 1, 0.1)
        lost, free = self.lost(ra._merge_meshes(*outer, *tube(-2, -1.2, 0.05, True)), tube(-1, 1, 0.1, True))
        self.assertGreater(lost, 0.1)
        self.assertEqual(free, lost)
        lost, free = self.lost(ra._merge_meshes(*outer, *tube(-2, 0.9, 0.05, True)), tube(-1, 1, 0.1, True))
        self.assertAlmostEqual(free, 0.314 / (1.257 + 0.314), delta=0.05)     # (the part outside)


class Damage(unittest.TestCase):
    """the damage of a file before the repair, on files with a known one"""
    def test_a_closed_box_also_without_shared_corners(self):
        v, t = box(0, 0, 0, 1, 1, 1)
        loose = [v[i] for x in t for i in x], [(3 * i, 3 * i + 1, 3 * i + 2) for i in range(len(t))]
        for m in ((v, t), loose):
            d = damage(*m)
            self.assertEqual({k: x for k, x in d.items() if x}, {"parts": 1})

    def test_open_box(self):
        v, t = box(0, 0, 0, 1, 1, 1)
        top = [x for x in t if not all(v[i][2] == 1 for i in x)]
        self.assertEqual(len(top), len(t) - 2)
        d = damage(v, top)
        self.assertAlmostEqual(d["open_edges"], 4 / 17)
        self.assertAlmostEqual(d["open_length"], 4 / 5 ** 0.5)
        self.assertAlmostEqual(d["lid_area"], 0.2)
        self.assertAlmostEqual(d["largest_lid"], 0.2)
        self.assertEqual((d["rims"], d["turned_edges"], d["crossing_pairs"]), (1, 0, 0))

    def test_a_turned_triangle_a_copy_and_a_second_box(self):
        v, t = box(0, 0, 0, 1, 1, 1)
        a, b, c = t[0]
        d = damage(v, [(a, c, b), *t[1:]])
        self.assertAlmostEqual(d["turned_edges"], 3 / 18)
        self.assertEqual(d["open_edges"], 0)
        d = damage(*merge(v, t, [v[a], v[b], v[c]], [(0, 1, 2)]))
        self.assertAlmostEqual(d["copies"], 1 / 13)
        self.assertEqual(d["open_edges"], 0)
        d = damage(*merge(v, t, *box(0.5, 0.2, 0.2, 1.5, 0.8, 0.8)))
        self.assertEqual(d["parts"], 2)
        self.assertGreater(d["crossing_pairs"], 3)

    def test_three_walls_at_one_edge(self):
        v, t = box(0, 0, 0, 1, 1, 1)
        fin = [v[t[0][0]], v[t[0][1]], (3, 3, 3)]
        d = damage(*merge(v, t, fin, [(0, 1, 2)]))
        self.assertAlmostEqual(d["many_edges"], 1 / 20)
        self.assertAlmostEqual(d["open_edges"], 2 / 20)


class LightDamage(unittest.TestCase):
    """run branch: the groups and the rule which results are looked at"""
    CLEAN = {"verdict": "right", "df_lost": [0] * 4, "df_added": [0] * 4, "df_unclear": [0] * 4, "df_outside": 0, "df_parts_gone": 0, "hd_out_to_in_rel": 0}

    def test_groups(self):
        d = {"dmg_largest_lid": 0, "dmg_turned_edges": 0, "dmg_open_edges": 0, "dmg_crossings": 0}
        self.assertEqual(rr.group(d), "none")
        self.assertEqual(rr.group({**d, "dmg_crossings": 0.1}), "overlaps")
        self.assertEqual(rr.group({**d, "dmg_open_edges": 0.1, "dmg_largest_lid": 0.001}), "small_holes")
        self.assertEqual(rr.group({**d, "dmg_open_edges": 0.1, "dmg_largest_lid": 0.0011}), "large_hole")
        self.assertEqual(rr.group({**d, "dmg_turned_edges": 0.1}), "turned_small")
        self.assertEqual(rr.group({**d, "dmg_turned_edges": 0.1, "dmg_largest_lid": 0.1}), "turned")
        self.assertEqual(rr.group({"dmg_error": "timeout"}), "unknown")

    def test_what_is_looked_at(self):
        c = self.CLEAN
        self.assertEqual(rr.to_look(c), [])
        self.assertEqual(rr.to_look({**c, "df_lost": [0.002, 0.002, 0, 0]}), [])       # (a layer thinner than a cell lights up a row in some positions only)
        self.assertEqual(rr.to_look({**c, "df_lost": [0.002, 0.002, 0, 0.001]}), ["lost"])
        self.assertEqual(rr.to_look({**c, "df_added": [0.002] * 4}), ["added"])
        self.assertEqual(rr.to_look({**c, "df_unclear": [0.009] * 4}), [])
        self.assertEqual(rr.to_look({**c, "df_unclear": [0.01] * 4}), ["unclear"])
        self.assertEqual(rr.to_look({**c, "df_outside": 0.0011}), ["outside"])
        self.assertEqual(rr.to_look({**c, "df_parts_gone": 1}), ["part gone"])
        self.assertEqual(rr.to_look({**c, "hd_out_to_in_rel": 0.011}), ["added surface"])
        self.assertEqual(rr.to_look({**c, "verdict": "look_hollow"}), ["judge look_hollow"])
        self.assertEqual(rr.to_look({"verdict": "timeout"}), ["judge timeout", "not measured"])
        self.assertEqual(rr.to_look({"verdict": "refused"}), [])


if __name__ == "__main__":
    unittest.main()
