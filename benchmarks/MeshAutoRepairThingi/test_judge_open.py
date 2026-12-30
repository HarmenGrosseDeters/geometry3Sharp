"""Planted results with a known answer for judge_open.h and judge_open.py."""
import os
import subprocess
import tempfile
import unittest

import judge_open as jo
import run_autorepair as ra

HERE = os.path.dirname(os.path.abspath(__file__))
FACES = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6), (1, 2, 6), (1, 6, 5), (3, 0, 4), (3, 4, 7)]     # bottom, top, front, back, right, left


def box(x0, y0, z0, x1, y1, z1, inside_out=False, leave=()):
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    return v, [(a, c, b) if inside_out else (a, b, c) for i, (a, b, c) in enumerate(FACES) if i // 2 not in leave]


def join(*parts):
    v, t = [], []
    for a, b in parts:
        t += [tuple(i + len(v) for i in f) for f in b]
        v += a
    return v, t


class Planted(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.TemporaryDirectory()
        cls.judge = os.path.join(cls.dir.name, "judge")
        subprocess.run(["g++", "-O2", "-std=c++17", "-pthread", "-o", cls.judge, os.path.join(HERE, "judge_autorepair.cpp")], check=True)

    @classmethod
    def tearDownClass(cls):
        cls.dir.cleanup()

    def judged(self, a, b):
        names = []
        for k, (v, t) in enumerate((a, b)):
            f = os.path.join(self.dir.name, f"{k}.g3ar")
            ra.write_g3ar(f, v, t)
            names.append(f)
        r = jo.measure(*names, judge=self.judge)
        return (*jo.verdict(r), r)

    def test_same_solid_is_right(self):
        self.assertEqual(self.judged(box(0, 0, 0, 3, 2, 1), box(0, 0, 0, 3, 2, 1))[0], "right")

    def test_overlapping_solids_and_their_union_are_right(self):
        self.assertEqual(self.judged(join(box(0, 0, 0, 2, 2, 2), box(1, 0, 0, 3, 2, 2)), box(0, 0, 0, 3, 2, 2))[0], "right")     # (the walls between them are not seen)

    def test_small_lost_part_is_wrong(self):
        # 0.1 % of the surface: no share of the whole surface shows it
        v, why, r = self.judged(join(box(0, 0, 0, 10, 10, 10), box(5, 5, 10.2, 5.4, 5.4, 10.6)), box(0, 0, 0, 10, 10, 10))
        self.assertLess(r["lost_5"], 0.01)
        self.assertNotEqual(v, "right", why)
        self.assertGreater(r["part_5_ext"], 0.03)

    def test_swallowed_part_is_not_right(self):
        body = box(0, 0, 0, 10, 10, 10, leave=(1,))         # an open box with a small cube in it, closed and filled
        self.assertNotEqual(self.judged(join(body, box(5, 5, 5, 6, 6, 6)), box(0, 0, 0, 10, 10, 10))[0], "right")

    def test_lost_wall_is_wrong(self):
        a = join(box(0, 0, 0, 10, 10, 1), box(0, 0, 1, 10, 0.2, 9))
        self.assertEqual(self.judged(a, box(0, 0, 0, 10, 10, 1))[0], "wrong")

    def test_lid_over_an_opening_is_undecided(self):
        self.assertEqual(self.judged(box(0, 0, 0, 10, 10, 10, leave=(1,)), box(0, 0, 0, 10, 10, 10))[0], "undecided")

    def test_filled_hollow_is_undecided_and_named(self):
        v, why, r = self.judged(join(box(0, 0, 0, 10, 10, 10), box(2, 2, 2, 8, 8, 8, inside_out=True)), box(0, 0, 0, 10, 10, 10))
        self.assertEqual(v, "undecided")
        self.assertIn("empty space is filled", why)
        self.assertAlmostEqual(r["filled_closed"], 0.216, delta=0.03)

    def test_hollowed_solid_is_undecided_and_named(self):
        v, why, r = self.judged(box(0, 0, 0, 10, 10, 10), join(box(0, 0, 0, 10, 10, 10), box(.1, .1, .1, 9.9, 9.9, 9.9, inside_out=True)))
        self.assertEqual(v, "undecided")
        self.assertIn("space inside a closed skin is empty", why)
        self.assertGreater(r["hollowed"], 0.9)

    def test_scale_and_place_do_not_matter(self):
        def moved(m, s, d):
            return [(x * s + d, y * s, z * s) for x, y, z in m[0]], m[1]
        a, b = join(box(0, 0, 0, 10, 10, 1), box(3, 3, 1, 4, 4, 9)), box(0, 0, 0, 10, 10, 1)
        self.assertEqual(self.judged(a, b)[2], self.judged(moved(a, 1024, 0), moved(b, 1024, 0))[2])

    def test_repeated_runs_agree(self):
        a, b = join(box(0, 0, 0, 10, 10, 1), box(3, 3, 1, 4, 4, 9)), box(0, 0, 0, 10, 10, 1)
        self.assertEqual(self.judged(a, b)[2], self.judged(a, b)[2])


if __name__ == "__main__":
    unittest.main()
