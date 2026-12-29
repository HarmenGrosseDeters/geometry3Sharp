#!/usr/bin/env python3
"""python3 -m unittest benchmarks/MeshAutoRepairThingi/test_random_rates.py   (no network; needs the built driver and judge)"""
import contextlib
import io
import json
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


class HardList(unittest.TestCase):
    def test_the_catalogue_is_complete(self):
        with open(rr.HARD_LIST, newline="", encoding="utf-8") as f:
            rows = list(rr.csv.DictReader(f))
        self.assertEqual(len({r["file_id"] for r in rows}), len(rows))
        for r in rows:
            self.assertIn(r["source"], rr.LISTS, r["file_id"])
            self.assertIn(r["file_id"], os.path.basename(r["path"]))
            self.assertTrue(all(r[k] for k in r if k not in ("last_result", "last_commit")), r["file_id"])
            self.assertEqual(bool(r["last_result"]), bool(r["last_commit"]), r["file_id"])

    def test_a_change_is_named_and_a_file_not_run_is_not(self):
        head = "source,file_id,path,triangles,kind,right_result,how_known,last_result,last_commit,ref\n"
        with tempfile.TemporaryDirectory() as td:
            cat, run = os.path.join(td, "c.csv"), os.path.join(td, "r.jsonl")
            with open(cat, "w") as f:
                f.write(head + "".join(f"web,{i},g/{i}.glb,1,k,w,h,{last},c,r\n" for i, last in (("a", "right"), ("b", "right"), ("c", "refused [OuterSurface]"), ("d", "right"))))
            with open(run, "w") as f:
                for i, verdict, marks in (("a", "right", "None"), ("b", "right", "OuterSurface"), ("c", "refused", "OuterSurface")):
                    f.write(json.dumps({"id": i, "source": "web", "mode": "robust", "verdict": verdict, "marks": marks}) + "\n")
            text = io.StringIO()
            with contextlib.redirect_stdout(text):
                self.assertEqual(rr.compare_hard(run, cat), 1)
        self.assertIn("right [OuterSurface] CHANGED", text.getvalue())
        self.assertIn("| not run |", text.getvalue())

    def compare(self, td, listed, rows):
        """listed: id and last result; rows: id, mode, verdict, marks"""
        cat, run = os.path.join(td, "c.csv"), os.path.join(td, "r.jsonl")
        with open(cat, "w") as f:
            f.write("source,file_id,path,triangles,kind,right_result,how_known,last_result,last_commit,ref\n")
            f.writelines(f"web,{i},g/{i}.glb,1,k,w,h,{last},{'c' if last else ''},r\n" for i, last in listed)
        with open(run, "w") as f:
            f.writelines(json.dumps({"id": i, "source": "web", "mode": mode, "verdict": verdict, "marks": marks}) + "\n" for i, mode, verdict, marks in rows)
        text = io.StringIO()
        with contextlib.redirect_stdout(text):
            changed = rr.compare_hard(run, cat)
        return changed, text.getvalue()

    def test_a_right_result_that_is_lost_counts_and_so_does_a_time_out(self):
        with tempfile.TemporaryDirectory() as td:
            changed, text = self.compare(td, [("a", "right"), ("b", "refused")], [("a", "robust", "refused", "None"), ("b", "robust", "timeout", "None")])
        self.assertEqual(changed, 2)
        self.assertIn("refused CHANGED", text)
        self.assertIn("timeout CHANGED", text)

    def test_a_file_that_could_not_be_loaded_is_shown(self):
        with tempfile.TemporaryDirectory() as td:
            changed, text = self.compare(td, [("a", "right")], [("a", "load", "not_fetched", "None")])
        self.assertEqual(changed, 1)
        self.assertIn("not_fetched CHANGED", text)

    def test_a_file_without_a_baseline_is_no_change(self):
        with tempfile.TemporaryDirectory() as td:
            changed, text = self.compare(td, [("a", "")], [("a", "robust", "right", "None")])
        self.assertEqual(changed, 0)
        self.assertIn("| no baseline | right |", text)

    def test_the_plan_holds_every_row_of_the_catalogue(self):
        with open(rr.HARD_LIST, newline="", encoding="utf-8") as f:
            listed = [(r["source"], r["file_id"], r["path"]) for r in rr.csv.DictReader(f)]
        with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
            rows = rr.plan_hard(os.path.join(td, "cases.jsonl"))
            with open(os.path.join(td, "cases.jsonl")) as f:
                written = [json.loads(x) for x in f]
        self.assertEqual([(r["source"], r["id"], r["path"]) for r in rows], listed)
        self.assertEqual(written, rows)

    def test_only_the_asked_files_are_run(self):
        with open(rr.HARD_LIST, newline="", encoding="utf-8") as f:
            ids = [r["file_id"] for r in rr.csv.DictReader(f)][1:3]
        ran = []

        def fake(cases, out, data, modes):
            with open(cases) as f:
                ran.extend(json.loads(x)["id"] for x in f)
            open(out, "w").close()

        with tempfile.TemporaryDirectory() as td, unittest.mock.patch.object(rr, "run", fake), contextlib.redirect_stdout(io.StringIO()):
            rr.hard(os.path.join(td, "r.jsonl"), td, ids)
        self.assertEqual(ran, ids)

    def test_an_id_that_is_not_listed_is_refused(self):
        with self.assertRaises(SystemExit) as stop, contextlib.redirect_stdout(io.StringIO()):
            rr.hard("unused", "unused", ["no-such-file"])
        self.assertIn("no-such-file", str(stop.exception))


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
        for k in ("vis_lost_one", "vis_lost_two", "vis_samples", "vis_two_sided"):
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
            late = lambda src, mode, d: {"mode": mode, "verdict": "timeout", "detail": "", "ms": 9} if os.path.getsize(src) < 600 else real(src, mode, d)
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


if __name__ == "__main__":
    unittest.main()
