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
    def judge(self, **proc):
        with mock.patch.dict(os.environ, {"QUAD_JUDGE_DLL": "fake.dll"}), mock.patch.object(qr.subprocess, "run", return_value=mock.Mock(**proc)):
            return qr.run_judge("default", "/tmp/123.stl", 0.04, 10)

    def test_run_judge_without_a_row_is_an_error(self):
        for out in ("", "{not valid json}\n", "Usage\n"):
            row = self.judge(returncode=1, stdout=out, stderr="boom")
            self.assertEqual((row["q_status"], row["clean"]), ("JudgeError", False))
        self.assertTrue(self.judge(returncode=0, stdout='log\n{"clean": true}\n', stderr="")["clean"])

    def test_run_judge_a_killed_judge_keeps_the_closed_result(self):
        first = b'{"q_status": "Success", "t_total_ms": 5, "judge_status": "NotFinished", "clean": false}\n{"q_sta'
        with mock.patch.dict(os.environ, {"QUAD_JUDGE_DLL": "fake.dll"}), mock.patch.object(qr.subprocess, "run", side_effect=qr.subprocess.TimeoutExpired("x", 1, output=first)) as run:
            row = qr.run_judge("default", "/tmp/123.stl", 0.04, 10)
            self.assertEqual(run.call_args.kwargs["timeout"], 10 + qr.JUDGE_TIMEOUT + 60)   # the judge stops itself after JUDGE_TIMEOUT
        self.assertEqual(run.call_args.kwargs["env"]["QUAD_JUDGE_TIMEOUT_S"], str(qr.JUDGE_TIMEOUT))
        self.assertEqual((row["q_status"], row["judge_status"], row["clean"]), ("Success", "NotFinished", False))
        self.assertEqual(qr.not_clean_reasons(row), ["not judged"])
        with mock.patch.dict(os.environ, {"QUAD_JUDGE_DLL": "fake.dll"}), mock.patch.object(qr.subprocess, "run", side_effect=qr.subprocess.TimeoutExpired("x", 1)):
            self.assertEqual(qr.run_judge("default", "/tmp/123.stl", 0.04, 10)["q_status"], "Timeout")

    def test_run_judge_a_remeshing_over_the_timeout_is_a_timeout(self):
        row = self.judge(returncode=0, stdout='{"clean": true, "q_status": "Success", "t_total_ms": 10001}\n', stderr="")
        self.assertEqual((row["q_status"], row["clean"]), ("Timeout", False))

    def test_a_model_after_the_deadline_gets_a_row(self):
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            with open(os.path.join(tmp, "ids"), "w") as fh:
                fh.write("1\n2\n")
            qr.cmd_run([os.path.join(tmp, "ids"), os.path.join(tmp, "out"), "--tools", "ours,quadriflow", "--deadline-min", "1e-12"])
            data = qr.load(os.path.join(tmp, "out"))
        self.assertEqual({t: [(r["file"], r["q_status"]) for r in rows] for t, rows in data.items()}, {t: [("1.stl", "NotRun"), ("2.stl", "NotRun")] for t in ("ours", "quadriflow")})

    def test_retries_run_only_where_the_default_is_refused(self):
        def fake(mode, mesh, edge, timeout, output=None):
            calls.append((mode, os.path.basename(mesh)))
            return {"q_status": "Success" if mode == "retries" or "1.stl" in mesh else "NoFaces", "clean": True, "tool": mode}
        calls = []
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(qr, "HERE", tmp), mock.patch.object(qr, "run_judge", fake), \
                mock.patch.dict(os.environ, {"QUAD_JUDGE_DLL": "fake.dll"}), contextlib.redirect_stdout(io.StringIO()):
            os.makedirs(os.path.join(tmp, "data", "ids", "meshes"))
            for i in "12":
                open(os.path.join(tmp, "data", "ids", "meshes", i + ".stl"), "w").close()
            with open(os.path.join(tmp, "ids"), "w") as fh:
                fh.write("1\n2\n")
            qr.cmd_run([os.path.join(tmp, "ids"), os.path.join(tmp, "out"), "--tools", "ours,retries"])
            data = qr.load(os.path.join(tmp, "out"))
        self.assertEqual(calls, [("default", "1.stl"), ("default", "2.stl"), ("retries", "2.stl")])
        self.assertEqual([r.get("same_as_default", False) for r in data["retries"]], [True, False])
        self.assertEqual([r["tool"] for r in data["retries"]], ["retries", "retries"])

    def test_med_filters_bool_nan_and_sentinels(self):
        self.assertEqual(qr.med([-1, None, True, False, float("nan"), 2.0, 4.0], min_val=0), "3")
        self.assertEqual(qr.med([-1, None, True], min_val=0), "-")

    def test_report_counts_clean_folded_and_far(self):
        good = {"q_status": "Success", "clean": True, "at_density": True, "topo_ok": True, "tri_closed": True, "manifold": True, "h": 0.5, "folded": 0, "faces": 100, "target_faces": 100, "inj": 20, "inj_found": 19, "self_int": 1}
        rows = [good, dict(good, at_density=False, h=0.7), dict(good, clean=False, folded=2, fold_layers=3, inj=None, inj_found=None),
                dict(good, clean=False, h=1.5, folded=1, fold_crossed=1, inj=None, inj_found=None), dict(good, clean=False, h=1.01, inj=None, inj_found=None),
                dict(good, clean=False, h=None, topo_ok=False, inj=None, inj_found=None), {"q_status": "Success", "clean": False, "judge_status": "Timeout"}, {"q_status": "NoFaces", "clean": False}]
        with tempfile.TemporaryDirectory() as tmp:
            os.makedirs(os.path.join(tmp, "raw"))
            with open(os.path.join(tmp, "raw", "ours.jsonl"), "w") as fh:
                fh.write("".join(json.dumps(r) + "\n" for r in rows))
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                qr.cmd_report([tmp])
        out = buf.getvalue()
        self.assertIn("| ours | 8 | 7 (87.5 %) | 5 (62.5 %) | 2 (25.0 %) | 1 (12.5 %) | 0 (0.0 %) | 2 | 2 | 3 | 0.6 |", out)
        for part in ("distance 3", "crossed face 1", "layered 1", "topology 1", "not judged 1", "38 of 40 found"):
            self.assertIn(part, out)


if __name__ == "__main__":
    unittest.main()
