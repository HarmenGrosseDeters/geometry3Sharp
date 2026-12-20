# python3 benchmarks/MeshOffsetThingi/test_thingi_sdf_offset.py: the summary of thingi_sdf_offset.py (no network, no dotnet)
import contextlib, io, json, os, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import thingi_sdf_offset as t

def row(i, v, **kw):
    r = {"case": f"{i}-Outward-0.02", "id": str(i), "mode": "Outward", "fraction": 0.02, "tris": 100, "verdict": v, "ms": 10}
    r.update(kw)
    return r

def write(d, name, rows):
    p = os.path.join(d, name)
    with open(p, "w") as f:
        f.write("".join(json.dumps(r) + "\n" for r in rows))
    return p

class Summary(unittest.TestCase):
    def run_summary(self, rows, mitered=()):
        with tempfile.TemporaryDirectory() as d:
            p = write(d, "o.jsonl", rows + rows[:1])      # (a duplicate case counts once)
            m = [write(d, "m.jsonl", mitered)] if mitered else []
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                t.summary([p], m)
        return out.getvalue()

    def test_rates_and_classes(self):
        s = self.run_summary([
            row(1, "ok", status="Success", res_tris=500, band_deviation_over_d=0.1, ref_status="Success", hd_over_d=0.5, hd_converged=True),
            row(2, "defect", status="Success", defects="intersecting,band-uncertified"),
            row(3, "refused-input", status="InvalidInput", rep_verdict="ok", rep_status="Success"),
            row(4, "refused-input", status="InsideOut", rep_verdict="refused", rep_status="Failed"),
            row(5, "refused", status="NotResolved"),
            row(6, "timeout"), row(7, "empty", status="Empty"),
            row(8, "defect", status="Success", defects="band-uncertified", band_deviation_over_d=None, hd_over_d=None),   # (non-finite values are null)
        ])
        self.assertIn("(8 cases, 8 models)", s)
        self.assertIn("| Outward | 0.02 | 8 | 1 | 1 | 2 | 2 | 1 | 1 | 14.3 | 28.6 | 28.6 | 14.3 | 14.3 |", s)     # rates over the 6 cases that are not empty
        self.assertIn("defect / intersecting,band-uncertified", s)
        self.assertIn("| InsideOut | refused / Failed | 1 |", s)
        self.assertIn("| InvalidInput | ok | 1 |", s)
        self.assertIn("| Outward | 0.02 | 1 | 0.500 | 0.500 | 0.500 | 0 |", s)                                       # the Hausdorff table
        self.assertEqual(s.count("| 1 | 100 |"), 0)                                                                   # an ok case is not listed

    def test_cross_table_against_the_mitered_rows(self):
        s = self.run_summary(
            [row(1, "ok", status="Success"), row(2, "ok", status="Success"), row(3, "refused", status="NotResolved"), row(4, "ok", status="Success")],
            [row(1, "ok"), row(2, "timeout"), row(3, "ok"), row(4, "refused", status="Failed")])
        self.assertIn("(4 of 4 cases found)", s)
        self.assertIn("| Outward | 0.02 | 2 | 1 | 1 | 1 | 1 | 1 | 2 of 2 |", s)

    def test_census_metrics_and_slow_list(self):
        s = self.run_summary([
            row(1, "ok", status="Success", band_certified=True, ms=25000),
            row(2, "defect", status="Success", band_certified=False, defects="band-uncertified", ms=500),
            row(3, "refused", status="NotResolved", ms=100),
            row(4, "repair-failed", ms=None, rep_repair_ms=22000),
            row(5, "empty", status="Empty", ms=10),
            row(6, "timeout", timeout_s=300),
        ])
        self.assertIn("| Outward | 0.02 | 6 | 1 | 1 | 1 | 0 | 2 | 1 | 20.0 | 20.0 | 0.0 | 40.0 | 20.0 |", s)
        self.assertIn("| Outward | 0.02 | 60.0 | 50.0 | 3 | 25000 | 1 |", s)
        self.assertIn("### Cases >= 20 s", s)
        self.assertIn("| 1 | 100 | Outward | 0.02 | ok | 25000 |  |", s)
        self.assertIn("| 4 | 100 | Outward | 0.02 | repair-failed |  | 22000 |", s)
        self.assertIn("| 6 | 100 | Outward | 0.02 | timeout |", s)

    def test_all_empty_group(self):
        s = self.run_summary([row(1, "empty", status="Empty", ms=10)])
        self.assertIn("| Outward | 0.02 | - | - | 0 | 10 | 0 |", s)

if __name__ == "__main__":
    unittest.main()
