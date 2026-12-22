# python3 benchmarks/PlaneCutThingi/test_plane_cut.py: the summary of plane_cut.py (no network, no dotnet)
import contextlib, io, json, os, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import plane_cut as pc

class Summary(unittest.TestCase):
    def test_groups_kinds_and_missing_rows(self):
        row = {"verdict": "ok", "tris": 10, "defects": "", "solid": True, "cuts": 3, "exact": 1, "contacts": 0, "solid_ms": 5, "solid_max_ms": 9, "bad": ["edge 2: volume 1e-2"]}
        rows = [dict(row, case="1", id="1", cells={"plain random right": 2, "plain edge wrong": 1, "solid random right": 2, "solid edge wrong": 1}),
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
        self.assertIn("| `SolidPlaneCut` (both halves) | ordinary, 2 | 2 | 0 | 0 | 0 |", text)
        self.assertIn("| `SolidPlaneCut` (both halves) | difficult, 1 | 0 | 1 | 0 | 1 |", text)
        self.assertIn("| `SolidPlaneCut` (both halves) | ordinary, 3 | 0 | 0 | 3 | 0 |", text)
        self.assertIn("- 1: edge 2: volume 1e-2", text); self.assertIn("- 3: timeout", text)

if __name__ == "__main__":
    unittest.main()
