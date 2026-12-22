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
HAS_SCIPY = HAS_NUMPY and importlib.util.find_spec("scipy") is not None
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

    def test_sanitize_strips_paths_keeps_ratios(self):
        s = ga.sanitize_text("Error reading /home/user/secret/mesh.stl and C:\\Users\\me\\file.3mf (10/18 ok)")
        self.assertNotIn("/home/user", s)
        self.assertNotIn("C:\\Users", s)
        self.assertIn("<path>", s)
        self.assertIn("10/18 ok", s)

    def test_xml_build_item_counter_and_external_paths(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "two.3mf")
            ga._write_canary_3mf(p)
            unit, n_items, has_ext = ga._inspect_3mf_xml(p)
            self.assertEqual((unit, n_items, has_ext), ("inch", 2, False))
            self.assertEqual(ga._count_3mf_build_items_xml(p), ("inch", 2))

            p_ext = os.path.join(d, "prod.3mf")
            with zipfile.ZipFile(p_ext, "w") as z:
                z.writestr(
                    "3D/3dmodel.model",
                    '<?xml version="1.0" encoding="UTF-8"?>'
                    '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"'
                    ' xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">'
                    '<resources/><build><item objectid="1" p:path="/3D/sub.model"/></build></model>',
                )
            self.assertEqual(ga._inspect_3mf_xml(p_ext), ("millimeter", 1, True))

    def test_summary_writers_counts_dedup_and_mixed_commits(self):
        ok_fmt = {
            "verdict": "right", "reason": "ok", "write_ms": 12.0,
            "format_limit_collapsed": False, "format_limit_opened": False, "format_limit_nonmanifold": False,
        }
        rows = [
            # Duplicate id "1": stale missing_input row followed by completed row -> last row wins
            {"commit": "abc", "split": "main", "id": "1", "regime": "none", "status": "missing_input"},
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
            {"commit": "abc", "split": "main", "id": "4", "regime": "none", "status": "missing_input"},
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
            self.assertIn("models=4, loaded=1, input_unreadable=1, timeout=1, crash=0, missing_input=1", txt)
            self.assertIn("| `obj` | 2 | 1 | 50.0%", txt)
            self.assertIn("| `off` | 2 | 0 | 0.0%", txt)
            self.assertIn("writer_precision_collapse", txt)

            p_mix = os.path.join(d, "mix.jsonl")
            with open(p_mix, "w") as f:
                f.write(json.dumps({"commit": "def", "split": "main", "id": "9", "regime": "none", "status": "timeout"}) + "\n")
            with self.assertRaises(ValueError):
                ga.summarize_writers([p, p_mix], split="main")

    def test_summary_3mf_counts_readers_and_unsupported(self):
        rows = [
            {"commit": "abc", "split": "main", "id": "r:a.3mf", "license": "MIT", "source_group": "real_slicer_cad", "verdict": "missing_input"},
            {"commit": "abc", "split": "main", "id": "r:a.3mf", "license": "MIT", "source_group": "real_slicer_cad", "verdict": "right", "ref_reader": "lib3mf", "read_ms": 10.0},
            {"commit": "abc", "split": "main", "id": "r:b.3mf", "license": "MIT", "source_group": "real_slicer_cad", "verdict": "right", "ref_reader": "trimesh_fallback", "read_ms": 20.0},
            {"commit": "abc", "split": "main", "id": "r:c.3mf", "license": "BSD-2-Clause", "source_group": "lib3mf_tests", "verdict": "refused_invalid", "ref_reader": "none", "read_ms": 5.0},
            {"commit": "abc", "split": "main", "id": "r:d.3mf", "license": "BSD-2-Clause", "source_group": "lib3mf_tests", "verdict": "wrong", "ref_reader": "lib3mf", "reason": "unit_mismatch", "read_ms": 15.0},
            {"commit": "abc", "split": "main", "id": "r:e.3mf", "license": "BSD-2-Clause", "source_group": "lib3mf_tests", "verdict": "ref_unsupported", "ref_reader": "trimesh_fallback", "reason": "trimesh_no_production_path_support", "read_ms": 8.0},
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
        self.assertIn("'trimesh_fallback': 2", txt)
        self.assertIn("ref_unsupported=1, missing_input=0", txt)
        self.assertIn("| `all` | 5 | 3 | 2 | 66.7%", txt)
        self.assertIn("unit_mismatch", txt)


@unittest.skipUnless(HAS_NUMPY, "numpy not installed")
class GeometryJudgeUnitTests(unittest.TestCase):
    def test_raw_bin_roundtrip_validation_and_volume(self):
        import struct
        import numpy as np

        V, F = ga._box_mesh((0.0, 0.0, 0.0), (2.0, 3.0, 4.0))
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "b.bin")
            ga.write_raw_bin(p, V, F)
            V2, F2 = ga.read_raw_bin(p)

            # Negative count rejected
            p_neg = os.path.join(d, "neg.bin")
            with open(p_neg, "wb") as f:
                f.write(b"G3RF" + struct.pack("<ii", -1, 0))
            with self.assertRaises(ValueError):
                ga.read_raw_bin(p_neg)

            # Truncated payload rejected
            p_trunc = os.path.join(d, "trunc.bin")
            with open(p_trunc, "wb") as f:
                f.write(b"G3RF" + struct.pack("<ii", 2, 0) + b"\0" * 10)
            with self.assertRaises(ValueError):
                ga.read_raw_bin(p_trunc)

            # Out-of-range face index rejected
            p_oob = os.path.join(d, "oob.bin")
            ga.write_raw_bin(p_oob, V[:3], np.array([[0, 1, 5]], dtype=np.int64))
            with self.assertRaises(ValueError):
                ga.read_raw_bin(p_oob)

        self.assertTrue(np.array_equal(V, V2))
        self.assertTrue(np.array_equal(F, F2))
        self.assertAlmostEqual(ga.signed_volume_tris(V[F]), 24.0, places=12)
        n_valid, bnd, nm, closed = ga.topology_closedness(V[F])
        self.assertEqual((n_valid, bnd, nm, closed), (12, 0, 0, True))
        # Removing one triangle opens the surface (3 boundary edges)
        n_valid2, bnd2, nm2, closed2 = ga.topology_closedness(V[F[:-1]])
        self.assertEqual((n_valid2, bnd2, nm2, closed2), (11, 3, 0, False))

    @unittest.skipUnless(HAS_SCIPY, "scipy not installed")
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

        # Exact tol==0 (stl_bin) fast path on reordered triangles
        _, T_f32, _, tol_zero, _ = ga.format_reference_and_tol("stl_bin", V, F)
        ok_z, reason_z, bad_z, _, perm_z = ga.compare_triangle_arrays(
            T_f32[::-1][:, [2, 0, 1], :], T_f32, tol_zero, return_perm=True
        )
        self.assertTrue(ok_z)
        self.assertEqual((reason_z, bad_z), ("ok_reordered", 0))
        self.assertEqual(len(perm_z), len(T_f32))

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

    @unittest.skipUnless(HAS_JUDGE_DEPS, "judge dependencies not installed")
    def test_reordered_with_preexisting_degenerate_triangle_and_3mf_fallback_paths(self):
        import numpy as np

        # 1. Reordered lossless OBJ with a pre-existing degenerate triangle must pass with 0 collapsed and 0 error
        V, F = ga._box_mesh((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
        # Add collinear zero-area triangle at index 0
        V_ext = np.vstack([V, np.array([[0.5, 0.0, 0.0]])])
        F_in = np.vstack([np.array([[0, 8, 1]], dtype=np.int64), F])
        F_reord = F_in[::-1]
        with tempfile.TemporaryDirectory() as d:
            p_obj = os.path.join(d, "reord.obj")
            with open(p_obj, "w") as f:
                for v in V_ext:
                    f.write(f"v {float(v[0])!r} {float(v[1])!r} {float(v[2])!r}\n")
                for t in F_reord:
                    f.write(f"f {int(t[0])+1} {int(t[1])+1} {int(t[2])+1}\n")
            j = ga.judge_written_file("obj", V_ext, F_in, p_obj)
            self.assertEqual(j["verdict"], "right", j)
            self.assertEqual(j["collapsed_tris"], 0)
            self.assertEqual(j["max_abs_err"], 0.0)

            # 2. Invalid 3MF (malformed XML): refused -> refused_invalid; accepted -> wrong (accepted_ref_invalid)
            p_bad = os.path.join(d, "bad.3mf")
            with zipfile.ZipFile(p_bad, "w") as z:
                z.writestr("3D/3dmodel.model", "<model><broken")
            j_ref = ga.judge_3mf_import_case(p_bad, {"ok": False, "code": "FileParsingError", "message": "bad xml"}, [])
            self.assertEqual(j_ref["verdict"], "refused_invalid")
            j_acc = ga.judge_3mf_import_case(p_bad, {"ok": True, "code": "Ok", "unit": "millimeter"}, [])
            self.assertEqual(j_acc["verdict"], "wrong")
            self.assertEqual(j_acc["reason"], "accepted_ref_invalid")

            # 3. Production Extension p:path file rejected by lib3mf -> trimesh yields 0 tris -> ref_unsupported (never silent right!)
            p_prod = os.path.join(d, "prod_no_rels.3mf")
            with zipfile.ZipFile(p_prod, "w") as z:
                z.writestr(
                    "3D/3dmodel.model",
                    '<?xml version="1.0" encoding="UTF-8"?>'
                    '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"'
                    ' xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">'
                    '<resources/><build><item objectid="1" p:path="/3D/sub.model"/></build></model>',
                )
            j_prod = ga.judge_3mf_import_case(p_prod, {"ok": True, "code": "Ok", "unit": "millimeter"}, [])
            self.assertEqual(j_prod["verdict"], "ref_unsupported")
            self.assertEqual(j_prod["reason"], "trimesh_no_production_path_support")

            # 4. Valid 3MF missing _rels/.rels (rejected by lib3mf, read by trimesh_fallback)
            p_fb = os.path.join(d, "fallback.3mf")
            verts_xml = "".join(f'<vertex x="{v[0]}" y="{v[1]}" z="{v[2]}"/>' for v in V)
            tris_xml = "".join(f'<triangle v1="{t[0]}" v2="{t[1]}" v3="{t[2]}"/>' for t in F)
            with zipfile.ZipFile(p_fb, "w") as z:
                z.writestr(
                    "3D/3dmodel.model",
                    '<?xml version="1.0" encoding="UTF-8"?>'
                    '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
                    f'<resources><object id="1" type="model"><mesh><vertices>{verts_xml}</vertices>'
                    f'<triangles>{tris_xml}</triangles></mesh></object></resources>'
                    '<build><item objectid="1"/></build></model>',
                )
            j_fb = ga.judge_3mf_import_case(p_fb, {"ok": True, "code": "Ok", "unit": "millimeter"}, [V[F]])
            self.assertEqual(j_fb["ref_reader"], "trimesh_fallback")
            self.assertEqual(j_fb["verdict"], "right", j_fb)


@unittest.skipUnless(HAS_JUDGE_DEPS and os.path.exists(ga.TOOL), "judge dependencies or C# tool not built")
class FullSelfCheckTest(unittest.TestCase):
    def test_canaries_and_planted_errors(self):
        self.assertEqual(ga.run_selfcheck(), [])


if __name__ == "__main__":
    unittest.main()
