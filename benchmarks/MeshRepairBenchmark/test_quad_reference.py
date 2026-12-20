import contextlib
import io
import json
import os
import sys
import tempfile
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import quad_reference as qr  # noqa: E402


class TestQuadReference(unittest.TestCase):
    def test_run_tmesh_eval_nonzero_exit_with_json_is_error(self):
        fake = mock.Mock(returncode=1, stdout='{"oracle_ok": true, "q_status": "Success"}\n', stderr="boom")
        with mock.patch.object(qr.subprocess, "run", return_value=fake):
            row = qr.run_tmesh_eval("fake.dll", "tmesh", "/tmp/123.stl", 0.04, 10)
        self.assertEqual(row["q_status"], "EvalError")
        self.assertFalse(row["oracle_ok"])
        self.assertEqual(row["id"], "123")
        self.assertIn("rc=1", row["q_error"])

    def test_run_tmesh_eval_bad_json_line_does_not_crash(self):
        fake = mock.Mock(returncode=0, stdout="{not valid json\n", stderr="")
        with mock.patch.object(qr.subprocess, "run", return_value=fake):
            row = qr.run_tmesh_eval("fake.dll", "tmesh", "/tmp/456.stl", 0.04, 10)
        self.assertEqual(row["q_status"], "BadOutput")
        self.assertFalse(row["oracle_ok"])
        self.assertEqual(row["id"], "456")

    def test_med_filters_bool_nan_and_sentinels(self):
        self.assertEqual(qr.med([-1, None, True, False, float("nan"), 2.0, 4.0], min_val=0), "3")
        self.assertEqual(qr.med([-1, None, True], min_val=0), "-")

    def test_report_splits_boundaries_quality_and_other(self):
        ids = [f"m{i}" for i in range(150)]
        rows = [
            # idx 49 -> tuning(0:50), quality boundary PASS (f/t=1.5, H=0.5)
            {"id": "m49", "file": "m49.stl", "q_status": "Success", "oracle_ok": True, "faces": 150, "target_faces": 100, "hausdorff_max_s": 0.5, "in_tris": 100, "in_euler": 2, "quads": 150, "verts": 152, "irregular": 8, "aspect_p95": 1.2, "corner_p95": 5.0, "t_total_ms": 1000},
            # idx 50 -> preview(50:120), quality FAIL (f/t=1.51)
            {"id": "m50", "file": "m50.stl", "q_status": "Success", "oracle_ok": True, "faces": 151, "target_faces": 100, "hausdorff_max_s": 0.4, "in_tris": 100, "in_euler": 2, "quads": 151, "verts": 153, "irregular": 8, "aspect_p95": -1, "corner_p95": -1, "t_total_ms": 1000},
            # idx 119 -> preview(50:120), quality FAIL (H=0.51)
            {"id": "m119", "file": "m119.stl", "q_status": "Success", "oracle_ok": True, "faces": 100, "target_faces": 100, "hausdorff_max_s": 0.51, "in_tris": 100, "in_euler": 2, "quads": 100, "verts": 102, "irregular": 8, "t_total_ms": 1000},
            # idx 120 -> held-out(120:150), Success_Failed_Strict_Oracle
            {"id": "m120", "file": "m120.stl", "q_status": "Success", "oracle_ok": False, "faces": 100, "target_faces": 100, "hausdorff_max_s": -1, "in_tris": 100, "in_euler": 2, "uv_folded_pre_round": 3, "t_total_ms": 1000},
            # unlisted -> other, Timeout with stale tmesh_reason must group under Timeout
            {"id": "extra", "file": "extra.stl", "q_status": "Timeout", "oracle_ok": False, "tmesh_reason": "flipped_quads:foo", "in_tris": 100, "in_euler": 2, "t_total_ms": 1000},
            # bool rejected in quality check
            {"id": "m121", "file": "m121.stl", "q_status": "Success", "oracle_ok": True, "faces": 100, "target_faces": 100, "hausdorff_max_s": True, "in_tris": 100, "in_euler": 2, "t_total_ms": 1000},
        ]
        with tempfile.TemporaryDirectory() as tmp:
            raw_dir = os.path.join(tmp, "raw")
            os.makedirs(raw_dir)
            with open(os.path.join(raw_dir, "tmesh.jsonl"), "w") as fh:
                for r in rows:
                    fh.write(json.dumps(r) + "\n")
            list_path = os.path.join(tmp, "ids.txt")
            with open(list_path, "w") as fh:
                fh.write("\n".join(ids) + "\n")
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                qr.cmd_report([tmp, list_path])
        out = buf.getvalue()
        self.assertIn("**all** (N=6): Status==Success `5/6 (83.3 %)`, validity `oracle_ok` `4/6 (66.7 %)`, quality (`f/t<=1.5 & H<=0.5s`) `1/6 (16.7 %)`", out)
        self.assertIn("**tuning(0:50)** (N=1):", out)
        self.assertIn("**preview(50:120)** (N=2):", out)
        self.assertIn("**held-out(120:150)** (N=2):", out)
        self.assertIn("**other** (N=1):", out)
        self.assertIn("| all | 6 | 5 (83.3 %) | 1 | 1 | 0.0526 | 5 | 1.2 | 1 |", out)
        self.assertIn("`Success_Failed_Strict_Oracle`: 1 (examples: ['m120'])", out)
        self.assertIn("`Timeout`: 1 (examples: ['extra'])", out)


if __name__ == "__main__":
    unittest.main()
