#!/usr/bin/env python3
"""Tests of compare_tools.py that need no other tool: the layer check of the slicer, the surface of a tetrahedral mesh, the report."""
import contextlib
import io
import json
import os
import sys
import tempfile
import unittest
import unittest.mock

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
            c.cube(os.path.join(d, "a.obj"))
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


    def test_closed_files_are_told_from_sheets(self):
        with tempfile.TemporaryDirectory() as d:
            c.cube(os.path.join(d, "a.obj"))
            v, f = c.read_obj(os.path.join(d, "a.obj"))
        self.assertTrue(c.is_closed(v, f))
        self.assertTrue(c.is_closed(v[f].reshape(-1, 3), np.arange(3 * len(f)).reshape(-1, 3)))     # without shared points, as in STL
        self.assertFalse(c.is_closed(v, f[1:]))


try:
    import manifold3d  # noqa: F401
    import open3d  # noqa: F401
    import second_judge
except (ImportError, OSError):     # (OSError: a system library of Open3D is missing)
    second_judge = None


@unittest.skipIf(second_judge is None, "needs open3d and manifold3d")
class SecondJudge(unittest.TestCase):
    def cube(self, kind="cube"):
        with tempfile.TemporaryDirectory() as d:
            c.cube(os.path.join(d, "a.obj"), kind)
            return c.read_obj(os.path.join(d, "a.obj"))

    def reason(self, given, made, mm=1.0):
        return second_judge.judge(*given, *made, mm)["reason"]

    def test_verdicts(self):
        v, f = self.cube()
        hollow = self.cube("hollow cube")
        two = np.concatenate([v, v * 0.5 + [30, 0, 0]]), np.concatenate([f, f + 8])
        crossing = np.concatenate([v, v * [1, 0.5, 0.5] + [10, 5, 5]]), np.concatenate([f, f + 8])
        plate = v * [1, 1, 0.01], f
        self.assertEqual(self.reason((v, f), (v, f)), "")
        self.assertEqual(self.reason(hollow, (v, f)), "")                      # hidden surface does not count
        self.assertEqual(self.reason((v, f), (v, f[:, ::-1])), "not_solid")    # inside out
        self.assertEqual(self.reason((v, f), (v, f[1:])), "not_solid")
        self.assertEqual(self.reason(crossing, crossing), "not_solid")
        self.assertEqual(self.reason(two, (v, f)), "shape_lost")
        self.assertEqual(self.reason((v, f), two), "shape_added")
        self.assertEqual(self.reason(plate, plate), "too_thin")
        self.assertEqual(self.reason(plate, plate, 5.0), "")

    def test_reads_text_stl_as_meshfix_writes_it(self):
        v, f = self.cube()
        with tempfile.TemporaryDirectory() as d:
            given, made = os.path.join(d, "a.obj"), os.path.join(d, "b.stl")
            c.write_obj(given, v, f)
            with open(made, "w") as s:
                s.write("solid\n" + "".join("facet normal 0 0 0\nouter loop\n" + "".join("vertex %g %g %g\n" % tuple(p) for p in v[t]) + "endloop\nendfacet\n" for t in f) + "endsolid\n")
            with unittest.mock.patch("sys.argv", ["", given, made]), contextlib.redirect_stdout(io.StringIO()) as out:
                second_judge.main()
        self.assertEqual(json.loads(out.getvalue()[4:])["reason"], "")

    def test_parts_that_touch_are_no_fault(self):
        v, f = self.cube()
        touching = np.concatenate([v, v + [20, 0, 0]]), np.concatenate([f, f + 8])
        self.assertEqual(self.reason(touching, touching), "")


class Report(unittest.TestCase):
    def report(self, repair_of_the_broken_cube, second=None):
        def row(group, model, tool, reason, **more):
            return {"set": group, "model": model, "tool": tool, "reason": reason, "seconds": 1.0, "wall": 2.0, **more}
        rows = [row("canary", "cube", "meshfix", ""), row("canary", "broken cube", "printprep repair", repair_of_the_broken_cube),
                row("random", "1", "meshfix", "too_thin"), row("random", "2", "meshfix", "not_clean", NotClean="self-intersections"),
                row("random", "3", "meshfix", "hidden_lost"), row("random", "4", "meshfix", "large_cap"),
                row("random", "1", "prusaslicer", "missing", missing=0.2, extra=0.0, open=0.0)]
        for r, verdict in zip(rows, second or []):
            r.update(second=verdict, second_row={})
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()) as out:
            path = os.path.join(d, "r.jsonl")
            with open(path, "w") as f:
                f.writelines(json.dumps(r) + "\n" for r in rows)
            code = c.report(path)
        return code, out.getvalue()

    def test_counts(self):
        code, text = self.report("flat_side")
        self.assertEqual(code, 0)
        self.assertIn("| meshfix | 3 | 2 | 1 | 1 | 1 | - | 1.00 | 1.0 | - | - |", text)
        self.assertIn("not_clean (self-intersections) 1", text)
        self.assertIn("0 of 1 right", text)

    def test_the_expected_verdicts_on_the_broken_cube(self):
        def code(tool, reason):
            with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
                path = os.path.join(d, "r.jsonl")
                with open(path, "w") as f:
                    f.write(json.dumps({"set": "canary", "model": "broken cube", "tool": tool, "reason": reason, "seconds": 1.0, "wall": 2.0}))
                return c.report(path)
        for tool, right in (("printprep repair", "flat_side"), ("printprep wrap", "hollow"), ("printprep prepare", "flat_side")):
            self.assertEqual((code(tool, right), code(tool, "")), (0, 1), tool)

    def test_meshfix_counts_with_its_best_way(self):
        rows = [{"set": "a", "model": "1", "tool": t, "reason": r} for t, r in (("meshfix", "not_clean"), ("meshfix from file", "too_thin"), ("meshlab", ""))]
        self.assertEqual([r["reason"] for r in c.best_of(rows)], ["not_clean", "too_thin", "", "too_thin"])

    def test_printprep_without_corrections_is_the_repair_or_else_the_skin(self):
        rows = [{"set": "a", "model": "1", "tool": t, "reason": r, "second": s, "wall": 1} for t, r, s in
                (("printprep repair", "shape_lost", "shape_lost"), ("printprep wrap", "hidden_lost", ""), ("printprep prepare", "", ""))]
        last = c.best_of(rows)[-1]
        self.assertEqual((last["tool"], last["reason"], last["second"]), ("PrintPrep, repair or else skin", "hidden_lost", ""))

    def test_the_skin_after_a_failed_repair_takes_the_time_of_both(self):
        def last(reason, wrap_seconds):
            rows = [{"set": "a", "model": "1", "tool": "printprep repair", "reason": reason, "seconds": 2, "wall": 3, "one_thread": {"seconds": 5}},
                    {"set": "a", "model": "1", "tool": "printprep wrap", "reason": "", **wrap_seconds, "wall": 300, "one_thread": {"wall": 300}}]
            return c.best_of(rows)[-1]
        self.assertEqual((last("shape_lost", {"seconds": 4})["seconds"], last("shape_lost", {})["seconds"]), (6, 302))
        self.assertEqual(last("too_thin", {"seconds": 4})["one_thread"], {"seconds": 305})
        self.assertEqual(last("", {"seconds": 4})["seconds"], 2)

    def test_a_closed_flat_side_is_a_number_of_its_own(self):
        rows = [{"set": "a", "model": "1", "tool": t, "reason": r, "seconds": 2, "wall": 3} for t, r in (("printprep repair", "flat_side"), ("printprep wrap", "hollow"))]
        self.assertEqual([(r["reason"], r["seconds"]) for r in c.best_of(rows)][-1], ("flat_side", 2))

    def test_a_wrong_canary_fails(self):
        self.assertEqual(self.report("")[0], 1)

    def test_the_second_judge_has_control_cases_too(self):
        code, text = self.report("flat_side", ["", "shape_lost", "", "not_solid"])
        self.assertEqual(code, 0)
        self.assertIn("disagree on 1 of 4 results\n- 1 meshfix: too_thin, second judge printable", text)
        self.assertEqual(self.report("flat_side", ["not_solid", "shape_lost"])[0], 1)      # refuses a clean cube
        self.assertEqual(self.report("flat_side", ["", ""])[0], 1)                         # takes everything

    def test_a_file_our_reader_cannot_read_is_run_and_counts_against_us(self):
        with tempfile.TemporaryDirectory() as d:
            model, source, cli = (os.path.join(d, n) for n in ("m.stl", "judged.obj", "cli"))
            with open(cli, "w") as f:
                f.write("#!/bin/sh\nexit 1\n")
            os.chmod(cli, 0o755)
            original, c.read_original = c.read_original, lambda path: ([[0.0, 0, 0], [1, 0, 0], [0, 1, 0]], [[0, 1, 2]])
            try:
                points, faces, _, who = c.read_by_both(cli, model, source)
                self.assertEqual((len(points), len(faces), who, os.path.exists(source)), (3, 1, "our reader", True))
                c.read_original = lambda path: 1 / 0
                self.assertIsNone(c.read_by_both(cli, model, source)[0])
            finally:
                c.read_original = original


if __name__ == "__main__":
    unittest.main()
