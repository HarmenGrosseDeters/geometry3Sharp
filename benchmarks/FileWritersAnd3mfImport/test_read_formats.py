#!/usr/bin/env python3
"""python3 -m unittest benchmarks/FileWritersAnd3mfImport/test_read_formats.py   (no network; needs the built driver, numpy, scipy, trimesh, lib3mf, lxml, networkx)"""
import contextlib
import io
import json
import os
import struct
import sys
import tempfile
import unittest
import unittest.mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import read_formats as rf


class ReadFormats(unittest.TestCase):
    def test_known_answers_and_planted_faults(self):
        self.assertEqual(rf.selfcheck(), [])

    def test_empty_and_not_finite(self):
        v, f = rf.box(0)
        T, none = v[f], np.zeros((0, 3, 3))
        self.assertEqual(rf.compare(none, none)["verdict"], "both_empty")
        self.assertEqual(rf.compare(T, none)["verdict"], "look")
        self.assertEqual(rf.compare(np.where(T == 1, np.inf, T), T)["verdict"], "wrong")
        self.assertEqual(rf.compare(T, np.where(T == 1, np.nan, T))["verdict"], "not_judged")

    def test_a_silently_cut_file_fails_the_selfcheck(self):
        real = rf.judge
        for verdict in ("not_judged", "refused_by_both"):
            fake = lambda path, fmt, work: {"verdict": verdict, "reason": "", "code": "Ok", "said": False} if path.endswith("cut.stl") else real(path, fmt, work)
            with unittest.mock.patch.object(rf, "judge", fake), unittest.mock.patch.object(rf, "WRITTEN", ()):
                self.assertEqual(len(rf.selfcheck()), 1)

    def test_a_missing_package_stops_the_run(self):
        with tempfile.TemporaryDirectory() as td, unittest.mock.patch.object(rf.ga, "load_with_trimesh", side_effect=ModuleNotFoundError(name="x")):
            v, f = rf.box(0)
            with self.assertRaises(SystemExit):
                rf.judge(rf.write_with_trimesh(v, f, "stl_bin", td), "stl", td)

    def test_an_error_of_the_comparison_costs_one_row_only(self):
        with tempfile.TemporaryDirectory() as td, unittest.mock.patch.object(rf, "compare", side_effect=ValueError("text of the file")):
            v, f = rf.box(0)
            r = rf.judge(rf.write_with_trimesh(v, f, "stl_bin", td), "stl", td)
            self.assertEqual((r["verdict"], r["reason"]), ("not_judged", "compare_ValueError"))

    def test_rows_lose_the_texts_of_programs(self):
        secret = "/home/x/secret file"
        raw = {"id": "a", "verdict": "crash", "reason": "driver_crash:" + secret, "formats": {"obj": {"verdict": "crash", "reason": "writer_exception:IOException", "message": secret, "bytes": 5},
               "off": {"verdict": "wrong", "reason": "triangles 3"}}, "warnings": [secret, secret], "ref_err": "ValueError: " + secret, "load_error": secret, "error": ""}
        got = rf.clean_row(raw)
        self.assertNotIn("secret", json.dumps(got))
        self.assertEqual((got["reason"], got["warnings"], got["ref_err"], got["load_error"]), ("driver_crash", 2, "ValueError", "text"))
        self.assertEqual(got["formats"], {"obj": {"verdict": "crash", "reason": "writer_exception:IOException", "message": "text", "bytes": 5}, "off": {"verdict": "wrong", "reason": "triangles 3"}})

    def test_every_planned_case_needs_a_row(self):
        with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()) as out:
            c, r = os.path.join(td, "c"), os.path.join(td, "r")
            cases = [{"id": i, "split": "main", "regime": g} for i in "ab" for g in ("none", "far")]
            for path, xs in ((c, cases), (r, cases)):
                with open(path, "w") as w:
                    w.write("".join(json.dumps(x) + "\n" for x in xs))
            self.assertEqual(rf.complete([c], [r], 1), 0)
            self.assertEqual(rf.complete([c], [r], 2), 3)
            with open(r, "w") as w:
                w.write("".join(json.dumps(x) + "\n" for x in cases[1:]))
            self.assertEqual(rf.complete([c], [r], 1), 3)
            self.assertIn("a main none", out.getvalue())

    def test_polygons_of_other_formats(self):
        with tempfile.TemporaryDirectory() as td:
            corners = "0 1 0\n0 0 0\n2 0 0\n2 0.2 0\n0.2 0.2 0\n0.2 1 0\n"
            for ext, text in (("off", "OFF\n6 1 0\n" + corners + "6 2 3 4 5 0 1\n"), ("obj", "".join("v " + x + "\n" for x in corners.splitlines()) + "f\t3 4 5 6 1 2\nf 1 2 3\n"),
                              ("ply", "ply\nformat ascii 1.0\nelement vertex 6\nproperty float x\nproperty float y\nproperty float z\nelement face 2\nproperty list uchar int vertex_indices\nend_header\n"
                               + corners + "6 2 3 4 5 0 1\n3 0 1 2\n")):
                p = os.path.join(td, "x." + ext)
                with open(p, "w") as w:
                    w.write(text)
                self.assertEqual(rf.polygons(p, ext), (1, 0), ext)
                self.assertIn(rf.judge(p, ext, td)["verdict"], ("right", "look"), ext)

    def test_refusals(self):
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "x.off")
            with open(p, "w") as w:
                w.write("OFF\nnothing\n")
            self.assertEqual(rf.judge(p, "off", td)["verdict"], "refused_by_both")

    def test_polygons_go_to_the_list_for_a_look(self):
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "x.obj")
            with open(p, "w") as w:     # (an L: a fan from its first corner covers it wrongly, our reader triangulates it)
                w.write("v 0 1 0\nv 0 0 0\nv 2 0 0\nv 2 0.2 0\nv 0.2 0.2 0\nv 0.2 1 0\nf 3 4 5 6 1 2\nf 1 2 3\n")
            r = rf.judge(p, "obj", td)
            self.assertEqual((r["polygons"], r["polygons_over_256"]), (1, 0))
            self.assertIn(r["verdict"], ("right", "look"))

    def test_glb_features(self):
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "x.glb")
            g = json.dumps({"extensionsRequired": ["KHR_draco_mesh_compression", "KHR_materials_unlit"], "nodes": [{"skin": 0}], "meshes": [{"primitives": [{"mode": 1}]}]}).encode()
            with open(p, "wb") as w:
                w.write(b"glTF" + struct.pack("<IIII", 2, 0, len(g), 0) + g)
            self.assertEqual(rf.glb_features(p), ["KHR_draco_mesh_compression", "skin", "not_only_triangles"])

    def test_plan_and_summary(self):
        with tempfile.TemporaryDirectory() as td:
            f, out = os.path.join(td, "c"), io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(len(rf.plan(f, "obj", 0, 44)), 44)
                self.assertEqual([r["idx"] for r in rf.plan(f, "glb", 1600, 4, 1, 2)], [1601, 1603])
                rows = [{"kind": "canary", "id": "x", "commit": "abc"}, {"kind": "glb", "id": "a", "format": "glb", "verdict": "right", "read_ms": 3},
                        {"kind": "glb", "id": "b", "format": "glb", "verdict": "wrong", "reason": "triangles_lost"}, {"kind": "glb", "id": "c", "format": "glb", "verdict": "refused_empty"}]
                with open(f, "w") as w:
                    w.write("".join("log row| " + json.dumps(r) + "\n" for r in rows))
                self.assertEqual(rf.summary([f]), 0)
                self.assertEqual(rf.summary([f], 3, 1), 0)
                self.assertEqual(rf.summary([f], 4, 1), 3)
                self.assertEqual(rf.summary([f], 3, 2), 3)
                with open(f, "a") as w:
                    w.write(json.dumps({"kind": "glb", "id": "d", "format": "glb", "verdict": "not_fetched", "reason": "x"}) + "\n")
                self.assertEqual(rf.summary([f], 4, 1), 0)
                with self.assertRaises(SystemExit):
                    rf.plan(f, "obj", 0, 45)
            self.assertIn("| real | glb | 2 | 1 (", out.getvalue())
            self.assertIn("| 1 of 2 | 1 |", out.getvalue())
            self.assertIn("| 1 of 3 | 1 |", out.getvalue())
            self.assertIn("triangles_lost", out.getvalue())


if __name__ == "__main__":
    unittest.main()
