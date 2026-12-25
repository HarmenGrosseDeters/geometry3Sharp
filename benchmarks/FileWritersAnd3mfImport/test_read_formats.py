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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import read_formats as rf


class ReadFormats(unittest.TestCase):
    def test_known_answers_and_planted_faults(self):
        self.assertEqual(rf.selfcheck(), [])

    def test_empty_and_not_finite(self):
        v, f = rf.box(0)
        T, none = v[f], np.zeros((0, 3, 3))
        self.assertEqual(rf.compare(none, none)["verdict"], "right")
        self.assertEqual(rf.compare(T, none)["verdict"], "wrong")
        self.assertEqual(rf.compare(T, np.where(T == 1, np.nan, T))["verdict"], "not_judged")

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
                self.assertEqual(len(rf.plan(f, "obj", 0, 100)), 44)
                self.assertEqual([r["idx"] for r in rf.plan(f, "glb", 1600, 4, 1, 2)], [1601, 1603])
                rows = [{"kind": "canary", "id": "x", "commit": "abc"}, {"kind": "glb", "id": "a", "format": "glb", "verdict": "right", "read_ms": 3},
                        {"kind": "glb", "id": "b", "format": "glb", "verdict": "wrong", "reason": "triangles_lost"}, {"kind": "glb", "id": "c", "format": "glb", "verdict": "refused_empty"}]
                with open(f, "w") as w:
                    w.write("".join("log row| " + json.dumps(r) + "\n" for r in rows))
                self.assertEqual(rf.summary([f]), 0)
            self.assertIn("| real | glb | 2 | 1 (", out.getvalue())
            self.assertIn("triangles_lost", out.getvalue())


if __name__ == "__main__":
    unittest.main()
