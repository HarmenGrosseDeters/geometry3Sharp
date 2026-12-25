#!/usr/bin/env python3
"""Offline tests of real_sample.py (no network, no Pillow)."""
import contextlib
import io
import itertools
import os
import struct
import tempfile
import unittest

import importlib.util

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location("real_sample", os.path.join(HERE, "real_sample.py"))
s = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(s)


class SampleTests(unittest.TestCase):
    def test_window_candidates_repeat_for_a_seed_differ_between_seeds_and_never_repeat(self):
        a = list(itertools.islice(s.window_candidates(1), 100))
        self.assertEqual(a, list(itertools.islice(s.window_candidates(1), 100)))
        self.assertNotEqual(a, list(itertools.islice(s.window_candidates(2), 100)))
        self.assertEqual(len(set(a)), 100)
        self.assertEqual(len({c[0] for c in a[:20]}), 20)                       # every tile once before the second round
        self.assertTrue(all(1 <= c[2] <= 19 and 1 <= c[3] <= 19 for c in a))

    def test_thingi_sample_is_seeded_without_repeats_and_keeps_the_triangle_range(self):
        rows = [{"file_id": str(i), "num_faces": str(i * 10)} for i in range(1, 201)]
        have = {str(i) for i in range(1, 201) if i != 50}
        a = s.thingi_sample(rows, have, 30, 7, 1000)
        self.assertEqual(a, s.thingi_sample(rows, have, 30, 7, 1000))
        self.assertNotEqual(a, s.thingi_sample(rows, have, 30, 8, 1000))
        self.assertEqual(len(set(a)), 30)
        self.assertTrue(all(10 <= int(k) <= 100 and k != "50" for k in a))      # 100 to 1000 triangles, with a file
        with self.assertRaises(RuntimeError):
            s.thingi_sample(rows, have, 91, 7, 1000)

    def test_window_is_the_centre_and_bad_heights_become_nodata(self):
        tile = [float(r * 10 + c) for r in range(6) for c in range(6)]
        tile[14], tile[15] = float("nan"), 1e30
        out, valid = s.crop_window(tile, 6, 6, 2)
        self.assertEqual(out, [s.NODATA, s.NODATA, 32.0, 33.0])
        self.assertEqual(valid, 2)

    def test_geotiff_holds_the_heights_at_the_strip_offset(self):
        data = s.geotiff_bytes([1.0, 2.0, 3.0, 4.0, 5.0, 6.0], 3, 2, 100.0, 200.0, 10.0)
        tags = {}
        for i in range(struct.unpack("<H", data[8:10])[0]):
            tag, _, _, val = struct.unpack("<HHII", data[10 + 12 * i:22 + 12 * i])
            tags[tag] = val
        self.assertEqual((tags[256], tags[257], tags[279]), (3, 2, 24))
        self.assertEqual(struct.unpack("<6f", data[tags[273]:tags[273] + 24]), (1.0, 2.0, 3.0, 4.0, 5.0, 6.0))
        self.assertEqual(struct.unpack("<6d", data[tags[33922]:tags[33922] + 48]), (0.0, 0.0, 0.0, 100.0, 200.0, 0.0))
        self.assertEqual(struct.unpack("<2d", data[tags[33550]:tags[33550] + 16]), (10.0, 10.0))

    def test_refuses_the_repository_a_full_folder_and_an_empty_sample(self):
        with tempfile.TemporaryDirectory() as t, contextlib.redirect_stderr(io.StringIO()):
            open(os.path.join(t, "x"), "w").close()
            for argv in (["--out", os.path.join(s.ROOT, "data"), "--usgs", "1"], ["--out", t, "--usgs", "1"],
                         ["--out", os.path.join(t, "new")], ["--out", os.path.join(t, "new"), "--usgs", "101"]):
                with self.assertRaises(SystemExit, msg=argv):
                    s.main(argv)
            self.assertFalse(os.path.exists(os.path.join(s.ROOT, "data")))


if __name__ == "__main__":
    unittest.main()
