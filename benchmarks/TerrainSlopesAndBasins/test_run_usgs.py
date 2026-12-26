"""run_usgs.py without the network: the grid of a patch and the draw's independence. Needs numpy."""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_usgs as U  # noqa: E402

N = U.CELLS + 1


def points(z, keep=lambda i, j: True, scale=1.0, at=(1000.0, 2000.0)):
    return np.array([(at[0] + (i + 0.5 - N / 2) / scale, at[1] + (j + 0.5 - N / 2) / scale, z(i, j)) for j in range(N) for i in range(N) if keep(i, j)])


class Grid(unittest.TestCase):
    def test_rows_run_along_y_and_scale_is_metres_per_unit(self):
        for scale in (1.0, 0.7):
            g = U.grid(points(lambda i, j: 2 * i + 0.25 * j, scale=scale), 1000.0, 2000.0, scale)
            self.assertEqual((N, N), g.shape)
            self.assertEqual(2 * 5 + 0.25 * 7, g[7, 5])

    def test_several_points_give_their_mean(self):
        p = points(lambda i, j: 1.0)
        g = U.grid(np.concatenate([p, p + [0, 0, 1]]), 1000.0, 2000.0, 1.0)
        self.assertTrue((g == 1.5).all())

    def test_gaps_are_filled_from_their_neighbours(self):
        g = U.grid(points(lambda i, j: 3.0 + i, keep=lambda i, j: not (20 <= i < 24 and 30 <= j < 34)), 1000.0, 2000.0, 1.0)
        self.assertTrue(np.isfinite(g).all())
        self.assertTrue((g[30:34, 20:24] > 21).all() and (g[30:34, 20:24] < 28).all())

    def test_less_than_half_is_dropped(self):
        self.assertIsNone(U.grid(points(lambda i, j: 1.0, keep=lambda i, j: i < 40), 1000.0, 2000.0, 1.0))
        self.assertIsNotNone(U.grid(points(lambda i, j: 1.0, keep=lambda i, j: i < 41), 1000.0, 2000.0, 1.0))


class Draw(unittest.TestCase):
    def setUp(self):
        self.cloud = U.Cloud

    def tearDown(self):
        U.Cloud = self.cloud

    def test_a_dropped_draw_is_counted_and_changes_no_other_tile(self):
        class Fake:
            def __init__(self, name):
                self.name = name

            def random_middle(self, rng):
                return None if self.name == "hole" else (float(rng.randrange(100)), 0.0)

            def ground(self, x, y, half):
                return points(lambda i, j: x + 0.01 * i, at=(x, y))

        U.Cloud = Fake
        tiles = [U.draw(["a", "hole"], 7, i) for i in range(12)]
        self.assertTrue(any(t["dropped"] for t in tiles))
        self.assertEqual(tiles[5], U.draw(["a", "hole"], 7, 5))
        self.assertGreater(len({t["sha256"] for t in tiles}), 6)
        self.assertNotEqual(tiles[5]["sha256"], U.draw(["a", "hole"], 8, 5)["sha256"])


if __name__ == "__main__":
    unittest.main()
