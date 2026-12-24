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
            self.assertIn("models=4, loaded=1, closed=0, input_unreadable=1, timeout=1, crash=0, missing_input=1", txt)
            self.assertIn("| `obj` | 2 | 1 | 50.0%", txt)
            self.assertIn("| `off` | 2 | 0 | 0.0%", txt)
            self.assertIn("writer_precision_collapse", txt)

            p_mix = os.path.join(d, "mix.jsonl")
            with open(p_mix, "w") as f:
                f.write(json.dumps({"commit": "def", "split": "main", "id": "9", "regime": "none", "status": "timeout"}) + "\n")
            with self.assertRaises(ValueError):
                ga.summarize_writers([p, p_mix], split="main")

            # Mixed harness_sha256 with same commit must also be rejected
            p_mix_h = os.path.join(d, "mix_h.jsonl")
            with open(p_mix_h, "w") as f:
                f.write(json.dumps({"commit": "abc", "harness_sha256": "111", "split": "main", "id": "1", "regime": "none", "status": "timeout"}) + "\n")
                f.write(json.dumps({"commit": "abc", "harness_sha256": "222", "split": "main", "id": "2", "regime": "none", "status": "timeout"}) + "\n")
            with self.assertRaises(ValueError):
                ga.summarize_writers([p_mix_h], split="main")

    def test_summary_3mf_counts_readers_no_mesh_geometry_and_unsupported(self):
        rows = [
            {"commit": "abc", "split": "main", "id": "r:a.3mf", "license": "MIT", "source_group": "real_slicer_cad", "verdict": "missing_input"},
            {"commit": "abc", "split": "main", "id": "r:a.3mf", "license": "MIT", "source_group": "real_slicer_cad", "verdict": "right", "ref_reader": "lib3mf", "read_ms": 10.0},
            {"commit": "abc", "split": "main", "id": "r:b.3mf", "license": "MIT", "source_group": "real_slicer_cad", "verdict": "right", "ref_reader": "trimesh_fallback", "read_ms": 20.0},
            {"commit": "abc", "split": "main", "id": "r:c.3mf", "license": "BSD-2-Clause", "source_group": "lib3mf_tests", "verdict": "refused_invalid", "ref_reader": "none", "read_ms": 5.0},
            {"commit": "abc", "split": "main", "id": "r:d.3mf", "license": "BSD-2-Clause", "source_group": "lib3mf_tests", "verdict": "wrong", "ref_reader": "lib3mf", "reason": "unit_mismatch", "read_ms": 15.0},
            {"commit": "abc", "split": "main", "id": "r:e.3mf", "license": "BSD-2-Clause", "source_group": "lib3mf_tests", "verdict": "ref_unsupported", "ref_reader": "trimesh_fallback", "reason": "trimesh_no_production_path_support", "read_ms": 8.0},
            {"commit": "abc", "split": "main", "id": "r:f.3mf", "license": "BSD-2-Clause", "source_group": "lib3mf_tests", "verdict": "no_mesh_geometry", "ref_reader": "lib3mf", "reason": "zero_triangles_both", "read_ms": 4.0},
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
        self.assertIn("'lib3mf': 3", txt)
        self.assertIn("'trimesh_fallback': 2", txt)
        self.assertIn("no_mesh_geometry=1, ref_unsupported=1, missing_input=0", txt)
        self.assertIn("| `all` | 6 | 3 | 2 | 66.7%", txt)
        self.assertIn("### By reference reader", txt)
        self.assertIn("| `lib3mf` | 3 | 2 | 1 | 50.0%", txt)
        self.assertIn("| `trimesh_fallback` | 2 | 1 | 1 | 100.0%", txt)
        self.assertIn("unit_mismatch", txt)

    def test_time_limit_enforces_budget_and_provenance_keys(self):
        import time

        with self.assertRaises(ga._CaseTimeout):
            with ga._time_limit(0.0):
                pass
        with self.assertRaises(ga._CaseTimeout):
            with ga._time_limit(0.05):
                time.sleep(0.5)
        prov = ga.collect_provenance()
        for k in ("commit", "library_commit", "harness_sha256", "driver_sha256", "library_dll_sha256"):
            self.assertIn(k, prov)
        self.assertEqual(len(prov["harness_sha256"]), 64)
        self.assertEqual(len(prov["driver_sha256"]), 64)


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
    def test_writer_verdict_paths_kill_all_mutants(self):
        import numpy as np
        import trimesh

        V, F = ga._box_mesh((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))

        def write_obj(path, verts, faces):
            with open(path, "w") as f:
                for v in verts:
                    f.write(f"v {float(v[0])!r} {float(v[1])!r} {float(v[2])!r}\n")
                for t in faces:
                    f.write(f"f {int(t[0])+1} {int(t[1])+1} {int(t[2])+1}\n")

        with tempfile.TemporaryDirectory() as d:
            # 1. Reordered lossless OBJ with pre-existing degenerate triangle -> right, 0 collapsed
            V_ext = np.vstack([V, np.array([[0.5, 0.0, 0.0]])])
            F_in = np.vstack([np.array([[0, 8, 1]], dtype=np.int64), F])
            p_obj = os.path.join(d, "reord.obj")
            write_obj(p_obj, V_ext, F_in[::-1])
            j = ga.judge_written_file("obj", V_ext, F_in, p_obj)
            self.assertEqual(j["verdict"], "right", j)
            self.assertEqual(j["collapsed_tris"], 0)
            self.assertEqual(j["max_abs_err"], 0.0)

            # 2. Unreadable/corrupt file -> wrong with reader_error (never right)
            p_corrupt = os.path.join(d, "corrupt.glb")
            with open(p_corrupt, "wb") as f:
                f.write(b"CORRUPT_GLB_HEADER")
            j_err = ga.judge_written_file("glb", V, F, p_corrupt)
            self.assertEqual(j_err["verdict"], "wrong")
            self.assertTrue(j_err["reason"].startswith("reader_error:"), j_err)

            # 3. Written 3MF failing lib3mf conformance (missing _rels/.rels) while trimesh loads matching mesh
            p_3mf_bad = os.path.join(d, "norels.3mf")
            v_xml = "".join(f'<vertex x="{v[0]}" y="{v[1]}" z="{v[2]}"/>' for v in V)
            t_xml = "".join(f'<triangle v1="{t[0]}" v2="{t[1]}" v3="{t[2]}"/>' for t in F)
            with zipfile.ZipFile(p_3mf_bad, "w") as z:
                z.writestr(
                    "3D/3dmodel.model",
                    '<?xml version="1.0" encoding="UTF-8"?>'
                    '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
                    f'<resources><object id="1" type="model"><mesh><vertices>{v_xml}</vertices>'
                    f'<triangles>{t_xml}</triangles></mesh></object></resources>'
                    '<build><item objectid="1"/></build></model>',
                )
            j_l3 = ga.judge_written_file("3mf", V, F, p_3mf_bad)
            self.assertEqual(j_l3["verdict"], "wrong")
            self.assertEqual(j_l3["reason"], "lib3mf_conformance_failed")
            self.assertFalse(j_l3["lib3mf_ok"])

            # 4. Surface opened rule: 1e-13 vertex split (< tol) opens closed box with 0 collapses & 0 non-manifold
            V_split = np.vstack([V, V[:1] + np.array([[1e-13, 0.0, 0.0]])])
            F_split = F.copy()
            F_split[0, 0] = 8
            p_open = os.path.join(d, "opened.obj")
            write_obj(p_open, V_split, F_split)
            j_open = ga.judge_written_file("obj", V, F, p_open)
            self.assertEqual(j_open["verdict"], "wrong")
            self.assertEqual(j_open["reason"], "writer_precision_opened")

            # 5. glTF tight tolerance: 1e-5 shift must be caught (kills 1e4x looser glTF tolerance mutant)
            V_gs = V.copy()
            V_gs[0, 0] += 1e-5
            p_gltf = os.path.join(d, "shift.glb")
            with open(p_gltf, "wb") as f:
                f.write(trimesh.Trimesh(vertices=V_gs, faces=F, process=False).export(file_type="glb"))
            j_gs = ga.judge_written_file("glb", V, F, p_gltf)
            self.assertEqual(j_gs["verdict"], "wrong")
            self.assertEqual(j_gs["reason"], "position_precision_exceeded")

            # 6. Non-finite tolerance guard: coords > float32 max produce NaN glTF tol; must reject
            p_gltf_ok = os.path.join(d, "box.glb")
            with open(p_gltf_ok, "wb") as f:
                f.write(trimesh.Trimesh(vertices=V, faces=F, process=False).export(file_type="glb"))
            j_nan = ga.judge_written_file("glb", V * 1e39, F, p_gltf_ok)
            self.assertEqual(j_nan["verdict"], "wrong")
            self.assertEqual(j_nan["reason"], "non_finite_tolerance")

            # 7. Open-mesh extra triangle: kills length-check-replaced-by-truncation mutant (in_closed=False)
            V_o = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [2, 0, 0], [3, 0, 0], [2, 1, 0]], dtype=np.float64)
            F_o1 = np.array([[0, 1, 2]], dtype=np.int64)
            F_o2 = np.array([[0, 1, 2], [3, 4, 5]], dtype=np.int64)
            p_extra = os.path.join(d, "extra_open.obj")
            write_obj(p_extra, V_o, F_o2)
            j_ex = ga.judge_written_file("obj", V_o, F_o1, p_extra)
            self.assertEqual(j_ex["verdict"], "wrong")
            self.assertEqual(j_ex["reason"], "tri_count_mismatch:2!=1")

    @unittest.skipUnless(HAS_JUDGE_DEPS, "judge dependencies not installed")
    def test_3mf_verdict_paths_lib3mf_and_trimesh_fallback_kill_all_mutants(self):
        import numpy as np

        V, F = ga._box_mesh((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
        v_xml = "".join(f'<vertex x="{v[0]}" y="{v[1]}" z="{v[2]}"/>' for v in V)
        t_xml = "".join(f'<triangle v1="{t[0]}" v2="{t[1]}" v3="{t[2]}"/>' for t in F)

        def write_full_3mf(path, body_xml):
            with zipfile.ZipFile(path, "w") as z:
                z.writestr(
                    "[Content_Types].xml",
                    '<?xml version="1.0" encoding="UTF-8"?>'
                    '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
                    '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
                    '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
                    '</Types>',
                )
                z.writestr(
                    "_rels/.rels",
                    '<?xml version="1.0" encoding="UTF-8"?>'
                    '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
                    '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
                    '</Relationships>',
                )
                z.writestr("3D/3dmodel.model", body_xml)

        with tempfile.TemporaryDirectory() as d:
            # 1. Malformed XML -> refused_invalid / accepted_ref_invalid
            p_bad = os.path.join(d, "bad.3mf")
            with zipfile.ZipFile(p_bad, "w") as z:
                z.writestr("3D/3dmodel.model", "<model><broken")
            self.assertEqual(
                ga.judge_3mf_import_case(p_bad, {"ok": False, "code": "FileParsingError", "message": "bad"}, [])["verdict"],
                "refused_invalid",
            )
            j_acc = ga.judge_3mf_import_case(p_bad, {"ok": True, "code": "Ok", "unit": "millimeter"}, [])
            self.assertEqual((j_acc["verdict"], j_acc["reason"]), ("wrong", "accepted_ref_invalid"))

            # 2. Production Extension p:path (both empty and partially inline) rejected by lib3mf -> ref_unsupported
            p_prod_partial = os.path.join(d, "prod_partial.3mf")
            with zipfile.ZipFile(p_prod_partial, "w") as z:
                z.writestr(
                    "3D/3dmodel.model",
                    '<?xml version="1.0" encoding="UTF-8"?>'
                    '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"'
                    ' xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">'
                    f'<resources><object id="1" type="model"><mesh><vertices>{v_xml}</vertices>'
                    f'<triangles>{t_xml}</triangles></mesh></object></resources>'
                    '<build><item objectid="1"/><item objectid="2" p:path="/3D/sub.model"/></build></model>',
                )
            j_prod = ga.judge_3mf_import_case(p_prod_partial, {"ok": True, "code": "Ok", "unit": "millimeter"}, [V[F]])
            self.assertEqual((j_prod["verdict"], j_prod["reason"]), ("ref_unsupported", "trimesh_no_production_path_support"))

            # 3. trimesh_fallback (2 build items, no _rels/.rels): baseline + all 5 mutant killers
            p_fb = os.path.join(d, "fb2.3mf")
            with zipfile.ZipFile(p_fb, "w") as z:
                z.writestr(
                    "3D/3dmodel.model",
                    '<?xml version="1.0" encoding="UTF-8"?>'
                    '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
                    f'<resources><object id="1" type="model"><mesh><vertices>{v_xml}</vertices>'
                    f'<triangles>{t_xml}</triangles></mesh></object></resources>'
                    '<build><item objectid="1"/><item objectid="1" transform="1 0 0 0 1 0 0 0 1 3 0 0"/></build></model>',
                )
            p0 = V[F]
            p1 = (V + np.array([3.0, 0.0, 0.0]))[F]
            ok_info = {"ok": True, "code": "Ok", "unit": "millimeter", "warnings": []}

            j_ok = ga.judge_3mf_import_case(p_fb, ok_info, [p0, p1])
            self.assertEqual((j_ok["ref_reader"], j_ok["verdict"]), ("trimesh_fallback", "right"))
            # 3a. unit mismatch
            j_u = ga.judge_3mf_import_case(p_fb, {**ok_info, "unit": "inch"}, [p0, p1])
            self.assertEqual(j_u["verdict"], "wrong")
            self.assertIn("unit_mismatch", j_u["reason"])
            # 3b. part count mismatch (same triangles merged into 1 part)
            j_p = ga.judge_3mf_import_case(p_fb, ok_info, [np.concatenate([p0, p1], axis=0)])
            self.assertEqual(j_p["verdict"], "wrong")
            self.assertIn("parts_mismatch", j_p["reason"])
            # 3c. triangle count mismatch
            j_t = ga.judge_3mf_import_case(p_fb, ok_info, [p0[:-1], p1])
            self.assertEqual(j_t["verdict"], "wrong")
            self.assertIn("total_tris_mismatch", j_t["reason"])
            # 3d. geometry mismatch (same unit, parts, tris, volume, shifted box)
            j_g = ga.judge_3mf_import_case(p_fb, ok_info, [p0 + np.array([4.0, 0.0, 0.0]), p1])
            self.assertEqual(j_g["verdict"], "wrong")
            self.assertIn("merged_", j_g["reason"])
            # 3e. refused-valid -> refused (never right)
            j_r = ga.judge_3mf_import_case(p_fb, {"ok": False, "code": "FileParsingError", "message": "err"}, [])
            self.assertEqual(j_r["verdict"], "refused")

            # 4. lib3mf branch: refused-valid, total-tris mismatch, volume-only mismatch, zero-triangle no_mesh_geometry
            p_l3 = os.path.join(d, "canary.3mf")
            ga._write_canary_3mf(p_l3)
            ref3 = ga.load_3mf_with_lib3mf(p_l3)
            # 4a. refused-valid -> refused
            j_l3_ref = ga.judge_3mf_import_case(p_l3, {"ok": False, "code": "FileParsingError", "message": "err"}, [])
            self.assertEqual((j_l3_ref["ref_reader"], j_l3_ref["verdict"]), ("lib3mf", "refused"))
            # 4b. total-tris mismatch (1 triangle dropped in part 0)
            j_l3_tr = ga.judge_3mf_import_case(
                p_l3, {"ok": True, "code": "Ok", "unit": "inch", "warnings": []}, [ref3["parts"][0][:-1], ref3["parts"][1]]
            )
            self.assertEqual(j_l3_tr["verdict"], "wrong")
            self.assertIn("total_tris_mismatch", j_l3_tr["reason"])

            # 4c. volume-only mismatch on thin box (passes compare_triangle_arrays, fails _check_volume_match)
            Vt, Ft = ga._box_mesh((0.0, 0.0, 0.0), (100.0, 100.0, 0.05))
            vxt = "".join(f'<vertex x="{v[0]}" y="{v[1]}" z="{v[2]}"/>' for v in Vt)
            txt = "".join(f'<triangle v1="{t[0]}" v2="{t[1]}" v3="{t[2]}"/>' for t in Ft)
            p_thin = os.path.join(d, "thin.3mf")
            write_full_3mf(
                p_thin,
                '<?xml version="1.0" encoding="UTF-8"?>'
                '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
                f'<resources><object id="1" type="model"><mesh><vertices>{vxt}</vertices>'
                f'<triangles>{txt}</triangles></mesh></object></resources>'
                '<build><item objectid="1"/></build></model>',
            )
            Vt_pert = Vt.copy()
            Vt_pert[Vt_pert[:, 2] > 0.0, 2] += 0.001
            j_vol = ga.judge_3mf_import_case(p_thin, ok_info, [Vt_pert[Ft]])
            self.assertEqual((j_vol["ref_reader"], j_vol["verdict"]), ("lib3mf", "wrong"))
            self.assertIn("vol", j_vol["reason"])
            self.assertNotIn("position_precision", j_vol["reason"])

            # 4d. zero-triangle 3MF (0 build items) -> no_mesh_geometry, NEVER right
            p_empty = os.path.join(d, "empty_build.3mf")
            write_full_3mf(
                p_empty,
                '<?xml version="1.0" encoding="UTF-8"?>'
                '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
                '<resources/><build/></model>',
            )
            j_empty = ga.judge_3mf_import_case(p_empty, ok_info, [])
            self.assertEqual((j_empty["ref_reader"], j_empty["verdict"]), ("lib3mf", "no_mesh_geometry"))

            # 4e. zero-triangle trimesh_fallback -> no_mesh_geometry, NEVER right
            p_empty_fb = os.path.join(d, "empty_fb.3mf")
            with zipfile.ZipFile(p_empty_fb, "w") as z:
                z.writestr(
                    "3D/3dmodel.model",
                    '<?xml version="1.0" encoding="UTF-8"?>'
                    '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
                    '<resources><object id="1" type="model"><mesh><vertices><vertex x="0" y="0" z="0"/></vertices>'
                    '<triangles/></mesh></object></resources><build><item objectid="1"/></build></model>',
                )
            j_empty_fb = ga.judge_3mf_import_case(p_empty_fb, ok_info, [np.zeros((0, 3, 3), dtype=np.float64)])
            self.assertEqual((j_empty_fb["ref_reader"], j_empty_fb["verdict"]), ("trimesh_fallback", "no_mesh_geometry"))

    @unittest.skipUnless(HAS_JUDGE_DEPS, "judge dependencies not installed")
    def test_timeout_inside_judge_is_never_a_verdict(self):
        import time
        from unittest import mock

        def slow(*_args, **_kwargs):
            time.sleep(5.0)

        V, F = ga._box_mesh((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "c.3mf")
            ga._write_canary_3mf(p)
            parts = ga.load_3mf_with_lib3mf(p)["parts"]
            info = {"ok": True, "code": "Ok", "unit": "inch", "warnings": []}
            with mock.patch.object(ga, "load_with_trimesh", slow), self.assertRaises(ga._CaseTimeout):
                with ga._time_limit(0.1):
                    ga.judge_written_file("3mf", V, F, p)
            with mock.patch.object(ga, "load_3mf_with_lib3mf", slow), self.assertRaises(ga._CaseTimeout):
                with ga._time_limit(0.1):
                    ga.judge_3mf_import_case(p, info, parts)


@unittest.skipUnless(HAS_JUDGE_DEPS and os.path.exists(ga.TOOL), "judge dependencies or C# tool not built")
class FullSelfCheckTest(unittest.TestCase):
    def test_canaries_and_planted_errors(self):
        self.assertEqual(ga.run_selfcheck(), [])


if __name__ == "__main__":
    unittest.main()
