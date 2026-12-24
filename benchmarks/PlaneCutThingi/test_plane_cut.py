# python3 benchmarks/PlaneCutThingi/test_plane_cut.py: the summary of plane_cut.py (no network, no dotnet)
import contextlib, io, json, os, sys, tempfile, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import plane_cut as pc

class Summary(unittest.TestCase):
    def test_groups_kinds_and_missing_rows(self):
        row = {"verdict": "ok", "tris": 10, "defects": "", "solid": True, "cuts": 3, "exact": 1, "contacts": 0, "solid_ms": 5, "solid_max_ms": 9, "points_redrawn": 2, "points_unused": 0, "bad": ["edge 2: volume 1e-2"], "plain_unmarked": ["edge 1: bowties"], "plain_right_marked": 3}
        rows = [dict(row, case="1", id="1", cells={"plain random right": 2, "plain edge wrong": 1, "plain edge marked": 4, "solid random right": 2, "solid edge wrong": 1}),
                dict(row, case="2", id="2", solid=False, defects="not closed", bad=[], cells={"plain axis refused": 3, "solid axis refused": 3}), {"case": "3", "id": "3", "verdict": "timeout"}]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "job.log")
            with open(p, "w") as f:
                f.writelines("2026-12-22T00:00:00Z row| " + json.dumps(r) + "\n" for r in rows + rows[:1])
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                pc.summary([p])
        text = out.getvalue()
        self.assertIn("on 3 random", text); self.assertIn("Without a row: 1.", text)
        self.assertIn("### clean solids: 1 models", text)
        self.assertIn("| `SolidPlaneCut` (both halves) | ordinary, 2 | 2 | 0 | 0 | 0 | 0 |", text)
        self.assertIn("| `MeshPlaneCut` (one half) | difficult, 5 | 0 | 1 | 4 | 0 | 1 |", text)
        self.assertIn("clean solids: 1\n\n- 1: edge 1: bowties", text); self.assertIn("marked all the same: 3.", text)
        self.assertIn("| `SolidPlaneCut` (both halves) | difficult, 1 | 0 | 1 | 0 | 0 | 1 |", text)
        self.assertIn("| `SolidPlaneCut` (both halves) | ordinary, 3 | 0 | 0 | 0 | 3 | 0 |", text)
        self.assertIn("- 1: edge 2: volume 1e-2", text); self.assertIn("- 3: timeout", text)
        self.assertIn("4 drawn again, 0 left out, in 2 models", text)

class Local(unittest.TestCase):
    def test_the_jobs_follow_the_cores_and_the_free_memory(self):
        for cores, free, jobs in ((28, 64e9, 13), (28, 13e9, 8), (4, 14e9, 1), (8, 1e9, 1), (2, 64e9, 1), (28, None, 4), (None, 64e9, 1)):
            self.assertEqual(pc.default_jobs(cores, free), jobs, (cores, free))
        free = pc.free_memory()
        if sys.platform in ("linux", "win32"):      # (the others do not tell)
            self.assertTrue(free is not None and 1e6 < free < 1e14, free)

    def test_a_failed_case_is_tried_again_and_its_last_row_counts(self):
        tries, running, most = {}, set(), []
        def measure(c, d, timeout, tool):
            running.add(c["case"]); time.sleep(0.02)
            tries[c["case"]] = n = tries.get(c["case"], 0) + 1
            most.append(len(running)); running.discard(c["case"])
            verdict = {"slow": "timeout" if n == 1 else "ok", "bad": "process failed" if n == 1 else "ok"}.get(c["case"], "ok")
            return {"case": c["case"], "id": c["id"], "verdict": verdict, "wall_s": 0, "truncated": c["case"] == "long"}
        old, pc.measure = pc.measure, measure
        try:
            with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
                out, cases = os.path.join(d, "rows.jsonl"), [{"case": k, "id": k} for k in ("a", "slow", "bad", "b", "long")]
                got = pc.run_parallel(cases, d, out, 1, "", 3)
                self.assertEqual({"a": "ok", "slow": "ok", "bad": "ok", "b": "ok", "long": "ok"}, {k: r["verdict"] for k, r in got.items()})
                self.assertEqual({"slow", "bad", "long"}, {k for k, r in got.items() if r["alone"]})
                self.assertEqual({"a": 3, "slow": 1, "bad": 1, "b": 3, "long": 1}, {k: r["jobs"] for k, r in got.items()})
                self.assertEqual([1, 1, 1], most[-3:])
                with open(out, "a") as f:
                    f.write('{"case": "a", "verd')      # (a line cut off)
                self.assertEqual({"ok"}, {r["verdict"] for r in pc.run_parallel(cases, d, out, 1, "", 3).values()})
                self.assertEqual({"a": 1, "slow": 2, "bad": 2, "b": 1, "long": 2}, tries)
        finally:
            pc.measure = old

    def test_an_error_holds_no_local_path(self):
        class P: stderr, returncode = "Unhandled exception. System.IO.FileNotFoundException: Could not find file 'C:\\Users\\someone\\x.stl'.", 3
        self.assertEqual("System.IO.FileNotFoundException, exit code 3", pc.what_failed(P))

if __name__ == "__main__":
    unittest.main()
