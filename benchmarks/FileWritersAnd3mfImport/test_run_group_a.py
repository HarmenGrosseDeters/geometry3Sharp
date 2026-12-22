# Unit tests for benchmarks/FileWritersAnd3mfImport/run_group_a.py (no network, no mesh files).
import contextlib
import importlib.util
import io
import json
import os
import sys
import tempfile
import unittest
import zipfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_group_a as ga

HAS_NUMPY = importlib.util.find_spec("numpy") is not None
HAS_JUDGE_DEPS = all(importlib.util.find_spec(m) is not None for m in ("numpy", "scipy", "trimesh", "lib3mf"))


class PureStdlibTests(unittest.TestCase):
    def test_wilson_bounds(self):
        lo, hi = ga.wilson(0, 0)
        self.assertEqual((lo, hi), (0.0, 0.0))
        lo, hi = ga.wilson(100, 100)
        self.assertGreater(lo, 95.0)
        self.assertAlmostEqual(hi, 100.0, places=6)
        lo, hi = ga.wilson(0, 100)
        self.assertAlmostEqual(lo, 0.0, places=6)
        self.assertLess(hi, 5.0)
        lo, hi = ga.wilson(50, 100)
        self.assertAlmostEqual(lo, 40.38, delta=0.2)
        self.assertAlmostEqual(hi, 59.62, delta=0.2)

    def test_seeded_shuffle_deterministic(self):
        items = [str(i) for i in range(50)]
        a = ga.seeded_shuffle(items, ga.SEED_WRITERS)
        b = ga.seeded_shuffle(items, ga.SEED_WRITERS)
        c = ga.seeded_shuffle(items, ga.SEED_3MF)
        self.assertEqual(a, b)
        self.assertEqual(sorted(a), sorted(items))
        self.assertNotEqual(a, c)

    def test_sanitize_strips_paths(self):
        s = ga.sanitize_text("Error reading /home/user/secret/mesh.stl and C:\\Users\\me\\file.3mf")
        self.assertNotIn("/home/user", s)
        self.assertNotIn("C:\\Users", s)
        self.assertIn("<path>", s)

    def test_xml_build_item_counter(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "two.3mf")
            ga._write_canary_3mf(p)
            unit, n_items = ga._count_3mf_build_items_xml(p)
            self.assertEqual(unit, "inch")
            self.assertEqual(n_items, 2)

    def test_summary_writers_counts_all_statuses(self):
        ok_fmt = {
            "verdict": "right", "reason": "ok", "write_ms": 12.0,
            "format_limit_collapsed": False, "format_limit_opened": False, "format_limit_nonmanifold": False,
        }
        rows = [
            {
                "commit": "abc", "split": "main", "id": "1", "regime": "none", "status": "ok", "tris": 100,
                "formats": {
                    f: (
                        {**ok_fmt, "format_limit_collapsed": True} if f == "stl_bin"
                        else ({**ok_fmt, "verdict": "wrong", "reason": "writer_precision_collapse", "bad_tris": 2, "max_rel_err": 1e-16} if f == "off" else ok_fmt)
                    )
                    for f in ga.FORMATS
                },
            },
            {"commit": "abc", "split": "main", "id": "2", "regime": "none", "status": "timeout"},
            {"commit": "abc", "split": "main", "id": "3", "regime": "none", "status": "input_unreadable"},
        ]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "rows.jsonl")
            with open(p, "w") as f:
                for r in rows:
                    f.write(json.dumps(r) + "\n")
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                ga.summarize_writers([p], split="main")
        txt = buf.getvalue()
        self.assertIn("models=3, loaded=1, input_unreadable=1, timeout=1, crash=0", txt)
        self.assertIn("| `obj` | 2 | 1 | 50.0%", txt)
        self.assertIn("| `off` | 2 | 0 | 0.0%", txt)
        self.assertIn("writer_precision_collapse", txt)

    def test_summary_3mf_counts_and_readers(self):
        rows = [
            {"commit": "abc", "split": "main", "id": "r:a.3mf", "license": "MIT", "source_group": "real_slicer_cad", "verdict": "right", "ref_reader": "lib3mf", "read_ms": 10.0},
            {"commit": "abc", "split": "main", "id": "r:b.3mf", "license": "MIT", "source_group": "real_slicer_cad", "verdict": "right", "ref_reader": "trimesh_fallback", "read_ms": 20.0},
            {"commit": "abc", "split": "main", "id": "r:c.3mf", "license": "BSD-2-Clause", "source_group": "lib3mf_tests", "verdict": "refused_invalid", "ref_reader": "none", "read_ms": 5.0},
            {"commit": "abc", "split": "main", "id": "r:d.3mf", "license": "BSD-2-Clause", "source_group": "lib3mf_tests", "verdict": "wrong", "ref_reader": "lib3mf", "reason": "unit_mismatch", "read_ms": 15.0},
        ]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "rows3.jsonl")
            with open(p, "w") as f:
                for r in rows:
                    f.write(json.dumps(r) + "\n")
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                ga.summarize_3mf([p], split="main")
        txt = buf.getvalue()
        self.assertIn("'lib3mf': 2", txt)
        self.assertIn("'trimesh_fallback': 1", txt)
        self.assertIn("| `all` | 4 | 3 | 2 | 66.7%", txt)
        self.assertIn("unit_mismatch", txt)


@unittest.skipUnless(HAS_NUMPY, "numpy not installed")
class GeometryJudgeUnitTests(unittest.TestCase):
    def test_raw_bin_roundtrip_and_volume(self):
        import numpy as np

        V, F = ga._box_mesh((0.0, 0.0, 0.0), (2.0, 3.0, 4.0))
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "b.bin")
            ga.write_raw_bin(p, V, F)
            V2, F2 = ga.read_raw_bin(p)
        self.assertTrue(np.array_equal(V, V2))
        self.assertTrue(np.array_equal(F, F2))
        self.assertAlmostEqual(ga.signed_volume_tris(V[F]), 24.0, places=12)
        n_valid, bnd, nm, closed = ga.topology_closedness(V[F])
        self.assertEqual((n_valid, bnd, nm, closed), (12, 0, 0, True))
        # Removing one triangle opens the surface (3 boundary edges)
        n_valid2, bnd2, nm2, closed2 = ga.topology_closedness(V[F[:-1]])
        self.assertEqual((n_valid2, bnd2, nm2, closed2), (11, 3, 0, False))

    @unittest.skipUnless(HAS_JUDGE_DEPS, "scipy not installed")
    def test_compare_reordered_and_small_scale_precision_loss(self):
        import numpy as np

        V, F = ga._box_mesh((0.0, 0.0, 0.0), (1e-12, 1e-12, 1e-12))
        V = V + np.array([1.23456789e-13, -2.34567891e-13, 3.45678912e-13])
        T_in, T_ref, _, tol, _ = ga.format_reference_and_tol("obj", V, F)

        # Reordered with cyclic vertex shifts -> right (ok_reordered)
        T_reord = T_in[::-1][:, [1, 2, 0], :]
        ok, reason, bad, _ = ga.compare_triangle_arrays(T_reord, T_ref, tol)
        self.assertTrue(ok)
        self.assertEqual(reason, "ok_reordered")
        self.assertEqual(bad, 0)

        # Reordered with flipped winding -> wrong (flipped_orientation)
        T_flip = T_in[::-1][:, [0, 2, 1], :]
        ok, reason, _, _ = ga.compare_triangle_arrays(T_flip, T_ref, tol)
        self.assertFalse(ok)
        self.assertEqual(reason, "flipped_orientation")

        # Fixed-15-decimal rounding at 1e-12 scale -> fast reject with position_precision_exceeded
        T_round = np.round(T_in, 15)
        ok, reason, bad, _ = ga.compare_triangle_arrays(T_round, T_ref, tol)
        self.assertFalse(ok)
        self.assertEqual(reason, "position_precision_exceeded")
        self.assertEqual(bad, len(T_in))


@unittest.skipUnless(HAS_JUDGE_DEPS and os.path.exists(ga.TOOL), "judge dependencies or C# tool not built")
class FullSelfCheckTest(unittest.TestCase):
    def test_canaries_and_planted_errors(self):
        self.assertEqual(ga.run_selfcheck(), [])


if __name__ == "__main__":
    unittest.main()
