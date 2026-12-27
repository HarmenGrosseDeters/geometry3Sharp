"""run_usgs.py without the network: the grid of a patch and the draw's independence. Needs numpy."""
import io
import json
import os
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_usgs as U  # noqa: E402

CELLS = U.R.PATCH_CELLS
N = CELLS + 1


def points(z, keep=lambda i, j: True, scale=1.0, at=(1000.0, 2000.0), n=N):
    return np.array([(at[0] + (i + 0.5 - n / 2) / scale, at[1] + (j + 0.5 - n / 2) / scale, z(i, j)) for j in range(n) for i in range(n) if keep(i, j)])


class Grid(unittest.TestCase):
    def test_rows_run_along_y_and_scale_is_metres_per_unit(self):
        for scale in (1.0, 0.7):
            g = U.grid(points(lambda i, j: 2 * i + 0.25 * j, scale=scale), 1000.0, 2000.0, scale, CELLS)
            self.assertEqual((N, N), g.shape)
            self.assertEqual(2 * 5 + 0.25 * 7, g[7, 5])

    def test_several_points_give_their_mean(self):
        p = points(lambda i, j: 1.0)
        g = U.grid(np.concatenate([p, p + [0, 0, 1]]), 1000.0, 2000.0, 1.0, CELLS)
        self.assertTrue((g == 1.5).all())

    def test_gaps_are_filled_from_their_neighbours(self):
        g = U.grid(points(lambda i, j: 3.0 + i, keep=lambda i, j: not (20 <= i < 24 and 30 <= j < 34)), 1000.0, 2000.0, 1.0, CELLS)
        self.assertTrue(np.isfinite(g).all())
        self.assertTrue((g[30:34, 20:24] > 21).all() and (g[30:34, 20:24] < 28).all())

    def test_less_than_half_is_dropped(self):
        self.assertIsNone(U.grid(points(lambda i, j: 1.0, keep=lambda i, j: i < 40), 1000.0, 2000.0, 1.0, CELLS))
        self.assertIsNotNone(U.grid(points(lambda i, j: 1.0, keep=lambda i, j: i < 41), 1000.0, 2000.0, 1.0, CELLS))


class Fake:
    """a cloud whose ground rises by up to 40 m"""

    def __init__(self, name):
        self.name = name

    def random_middle(self, rng):
        self.rise = rng.random() * 0.5
        return None if self.name == "hole" else (float(rng.randrange(100)), 0.0)

    def ground(self, x, y, half):
        n = 2 * round(half / 1.1) + 1
        return points(lambda i, j: x + self.rise * i, at=(x, y), n=n)


class Draw(unittest.TestCase):
    def setUp(self):
        self.kept = U.Cloud, U.WAITS, U.urllib.request.urlopen

    def tearDown(self):
        U.Cloud, U.WAITS, U.urllib.request.urlopen = self.kept

    def test_a_dropped_draw_is_counted_and_changes_no_other_tile(self):
        U.Cloud = Fake
        tiles = [U.draw(["a", "hole"], 7, "random", i) for i in range(12)]
        self.assertTrue(any(t["dropped"] for t in tiles))
        self.assertEqual(tiles[5], U.draw(["a", "hole"], 7, "random", 5))
        self.assertEqual(12, len({t["sha256"] for t in tiles}))
        self.assertNotEqual(tiles[5]["sha256"], U.draw(["a", "hole"], 8, "random", 5)["sha256"])

    def test_the_steep_group_has_the_relief(self):
        U.Cloud = Fake
        steep = [U.draw(["a"], 7, "steep", i) for i in range(8)]
        self.assertTrue(all(t["relief"] >= U.STEEP_RELIEF for t in steep))
        for t in steep:  # (240 m wide; the relief is that of the middle 80 m)
            row = t["z_rows"][0]
            self.assertEqual((241, 241), (len(t["z_rows"]), len(row)))
            self.assertAlmostEqual((row[240] - row[0]) / 3, t["relief"], delta=0.01)
        self.assertTrue(any("less relief than the limit" in t["dropped"] for t in steep))
        self.assertTrue(any(U.draw(["a"], 7, "random", i)["relief"] < U.STEEP_RELIEF for i in range(20)))

    def test_a_failed_download_ends_the_run_and_a_missing_file_is_a_drop(self):
        U.WAITS = (0, 0)
        calls = []

        def answer(error):
            def urlopen(url, timeout):
                calls.append(url)
                raise error
            return urlopen

        for error in (U.urllib.error.URLError("reset"), U.urllib.error.HTTPError("u", 503, "slow down", {}, None), U.http.client.IncompleteRead(b"")):
            calls.clear()
            U.urllib.request.urlopen = answer(error)
            with self.assertRaisesRegex(RuntimeError, "download failed 3 times"):
                U.draw(["a"], 7, "random", 0)
            self.assertEqual(3, len(calls))
        for code in (403, 404):
            calls.clear()
            U.urllib.request.urlopen = answer(U.urllib.error.HTTPError("u", code, "no", {}, None))
            with self.assertRaisesRegex(RuntimeError, "nothing in 600 draws"):
                U.draw(["a"], 7, "random", 0)
            self.assertEqual(600, len(calls))

    def test_an_empty_list_of_files_is_a_drop(self):
        for empty in ("null", "{}"):
            answers = {"ept.json": '{"bounds": [0, 0, 0, 1, 1, 1]}', "0-0-0-0.json": empty}
            U.urllib.request.urlopen = lambda url, timeout: io.BytesIO(answers[url.rsplit("/", 1)[1]].encode())
            with self.assertRaisesRegex(U.Dropped, "no list of files"):
                U.Cloud("a")


class Rates(unittest.TestCase):
    def test_a_slope_that_leaves_the_patch_is_counted_apart(self):
        rows = [("cut_pad", "right", None)] * 3 + [("cut_pad", "refused", True)] * 2 + [("cut_pad", "refused", False), ("cut_pad", "wrong_shape", None)]
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "rows")
            with open(path, "w", encoding="utf-8") as f:
                f.writelines(json.dumps({"mode": m, "verdict": v, "nodaylight_genuine": g}) + "\n" for m, v, g in rows)
            self.assertIn("cut_pad: 3 of 5 right (23.1 to 88.2 %), 2 leave the patch", U.rates(path))


if __name__ == "__main__":
    unittest.main()
