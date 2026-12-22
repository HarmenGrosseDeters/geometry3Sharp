#!/usr/bin/env python3
"""Tests of compare_tools.py that need no other tool: the layer check of the slicer, the surface of a tetrahedral mesh, the report."""
import contextlib
import io
import json
import os
import sys
import tempfile
import unittest

try:
    import numpy as np
except ImportError:
    np = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import compare_tools as c


@unittest.skipIf(np is None, "needs numpy")
class Layers(unittest.TestCase):
    PIXEL, LAYER = 0.2, 0.5

    def solid(self):
        with tempfile.TemporaryDirectory() as d:
            c.cube(os.path.join(d, "a.obj"), False)
            v, f = c.read_obj(os.path.join(d, "a.obj"))
        # an L: two overlapping boxes, not symmetric
        return np.concatenate([v * [1, 2, 0.5], v * [1.5, 0.4, 0.5] + [2, 0, 0]]), np.concatenate([f, f + 8])

    def slices(self, v, f, n=300):
        low, high = v.min(0), v.max(0)
        grid = (np.arange(n) - n / 2 + 0.5) * self.PIXEL
        middle = (low + high) / 2
        return [c.inside_rows(v, f, low[2] + (i + 0.5) * self.LAYER, middle[0] + grid, middle[1] + grid)[0] for i in range(round((high[2] - low[2]) / self.LAYER))]

    def test_right_layers_in_any_orientation(self):
        v, f = self.solid()
        layers = self.slices(v, f)
        for turned in (layers, [np.rot90(m) for m in layers], [m[::-1] for m in layers]):
            found = c.compare_layers(v, f, turned, self.LAYER, self.PIXEL)
            self.assertEqual((found["missing"], found["extra"], found["open"]), (0, 0, 0))

    def test_a_hole_and_a_filled_area_are_seen(self):
        v, f = self.solid()
        layers = self.slices(v, f)
        hole, filled = [m.copy() for m in layers], [m.copy() for m in layers]
        for m in hole:
            m[150:180, 85:120] = False
        for m in filled:
            m[200:220, 200:230] = True
        self.assertGreater(c.compare_layers(v, f, hole, self.LAYER, self.PIXEL)["missing"], 0.01)
        self.assertGreater(c.compare_layers(v, f, filled, self.LAYER, self.PIXEL)["extra"], 0.01)

    def test_an_open_file_is_not_decided(self):
        v, f = self.solid()
        found = c.compare_layers(v, np.delete(f, [8, 9], 0), self.slices(v, f), self.LAYER, self.PIXEL)     # without one side
        self.assertGreater(found["open"], 0.01)

    def test_surface_of_tetrahedra(self):
        v = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 1]], float)
        sv, sf = c.boundary_of_tets(v, [[0, 1, 2, 3], [1, 2, 3, 4]])
        self.assertEqual((len(sv), len(sf)), (5, 6))
        t = sv[sf]
        volume = np.einsum("ij,ij->i", np.cross(t[:, 0], t[:, 1]), t[:, 2]).sum() / 6
        self.assertAlmostEqual(volume, 1 / 6 + 1 / 3)


class Report(unittest.TestCase):
    def report(self, repair_of_the_broken_cube):
        def row(group, model, tool, reason, **more):
            return {"set": group, "model": model, "tool": tool, "reason": reason, "seconds": 1.0, "wall": 2.0, **more}
        rows = [row("canary", "cube", "meshfix", ""), row("canary", "broken cube", "printprep repair", repair_of_the_broken_cube),
                row("random", "1", "meshfix", "too_thin"), row("random", "2", "meshfix", "not_clean", NotClean="self-intersections"),
                row("random", "3", "meshfix", "hidden_lost"), row("random", "4", "meshfix", "large_cap"),
                row("random", "1", "prusaslicer", "missing", missing=0.2, extra=0.0, open=0.0)]
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()) as out:
            path = os.path.join(d, "r.jsonl")
            with open(path, "w") as f:
                f.writelines(json.dumps(r) + "\n" for r in rows)
            code = c.report(path)
        return code, out.getvalue()

    def test_counts(self):
        code, text = self.report("large_cap")
        self.assertEqual(code, 0)
        self.assertIn("| meshfix | 3 | 2 | 1 | 1 | 1.00 | 1.0 |", text)
        self.assertIn("not_clean (self-intersections) 1", text)
        self.assertIn("0 of 1 right", text)

    def test_meshfix_counts_with_its_best_way(self):
        rows = [{"set": "a", "model": "1", "tool": t, "reason": r} for t, r in (("meshfix", "not_clean"), ("meshfix from file", "too_thin"), ("meshlab", ""))]
        self.assertEqual([r["reason"] for r in c.best_meshfix(rows)], ["not_clean", "too_thin", "", "too_thin"])

    def test_a_wrong_canary_fails(self):
        self.assertEqual(self.report("")[0], 1)


if __name__ == "__main__":
    unittest.main()
