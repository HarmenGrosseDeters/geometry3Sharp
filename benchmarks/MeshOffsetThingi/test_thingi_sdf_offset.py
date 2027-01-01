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

    def test_missing_surface_table(self):
        s = self.run_summary([
            row(1, "ok", status="Success", ms=100, band_certified=True, uncertified_tris=0, surface_complete=True, missing_distance_over_d=0.0, centre_over_extent=16.0),
            row(2, "defect", status="Success", ms=100, band_certified=False, uncertified_tris=0, surface_complete=False, missing_distance_over_d=0.9, defects="missing-surface",
                peak_mb=100, centre_over_extent=16.5, rm_ms=250, rm_peak_mb=200, rm_surface_complete=True, rm_band_certified=True, rm_missing_distance_over_d=0.0),
            row(3, "defect", status="Success", ms=100, band_certified=False, uncertified_tris=4, surface_complete=False, missing_distance_over_d=0.8, defects="band-uncertified,missing-surface",
                peak_mb=100, rm_ms=150, rm_status="Cancelled"),
        ])
        self.assertIn("| Outward | 0.02 | 3 | 1 | 2 | 2 | 2 | 1 | 1 | 2 | 2.5 | 2.5 | 100 / 200 |", s)
        self.assertIn("computed around the origin): 1", s)

    def test_all_empty_group(self):
        s = self.run_summary([row(1, "empty", status="Empty", ms=10)])
        self.assertIn("| Outward | 0.02 | - | - | 0 | 10 | 0 |", s)

    def test_auroc_exact_and_ties(self):
        self.assertEqual(t.auroc([10, 20], [1, 2]), 1.0)
        self.assertEqual(t.auroc([1, 2], [10, 20]), 0.0)
        self.assertEqual(t.auroc([1, 2], [1, 2]), 0.5)
        self.assertEqual(t.auroc([1], [1]), 0.5)
        self.assertIsNone(t.auroc([], [1]))
        self.assertIsNone(t.auroc([1], []))

    def test_lfs_verdict_thresholds_and_direction(self):
        # Clean separation: AUROC=1.0, IQR non-overlapping
        auc, v = t.lfs_verdict([10, 11, 12, 13, 14], [1, 2, 3, 4, 5], True)
        self.assertEqual(auc, 1.0)
        self.assertEqual(v, "separates")
        # Killed: overlapping and AUROC < 0.70
        auc, v = t.lfs_verdict([1, 2, 3, 4, 5], [1, 2, 3, 4, 5], True)
        self.assertEqual(auc, 0.5)
        self.assertEqual(v, "killed")
        # Boundary: AUROC = 18/25 = 0.72, overlapping IQRs (p25=4.0 <= n75=4.5) -> killed
        auc, v = t.lfs_verdict([2.0, 4.0, 5.0, 6.0, 7.0], [1.0, 2.5, 3.5, 4.5, 5.5], True)
        self.assertAlmostEqual(auc, 0.72, places=6)
        self.assertEqual(v, "killed")
        # Boundary: AUROC = 18/25 = 0.72, non-overlapping IQRs (p25=6.0 > n75=4.0) -> inconclusive
        auc, v = t.lfs_verdict([2.5, 6.0, 6.5, 7.0, 7.5], [1.0, 2.0, 3.0, 4.0, 8.0], True)
        self.assertAlmostEqual(auc, 0.72, places=6)
        self.assertEqual(v, "inconclusive")
        # Boundary: AUROC = 19/25 = 0.76, non-overlapping IQRs (p25=6.0 > n75=4.0) -> separates (kills 0.75->0.80 mutant)
        auc, v = t.lfs_verdict([3.5, 6.0, 6.5, 7.0, 7.5], [1.0, 2.0, 3.0, 4.0, 8.0], True)
        self.assertAlmostEqual(auc, 0.76, places=6)
        self.assertEqual(v, "separates")
        # Boundary: AUROC = 16/25 = 0.64 < 0.70, non-overlapping IQRs (p25=5 > n75=4) -> killed (kills dropping `auc < 0.70 or`)
        auc, v = t.lfs_verdict([0.0, 5.0, 6.0, 7.0, 8.0], [1.0, 2.0, 3.0, 4.0, 100.0], True)
        self.assertAlmostEqual(auc, 0.64, places=6)
        self.assertEqual(v, "killed")
        # Boundary: exact AUROC = 22.5/30 = 0.75, non-overlapping IQRs (p25=6.0 > n75=4.75) -> separates (kills >= -> >)
        auc, v = t.lfs_verdict([3.0, 6.0, 7.0, 8.0, 9.0], [1.0, 2.0, 3.0, 4.0, 5.0, 10.0], True)
        self.assertAlmostEqual(auc, 0.75, places=6)
        self.assertEqual(v, "separates")
        # Boundary: exact AUROC = 17.5/25 = 0.70, non-overlapping IQRs (p25=5.0 > n75=4.0) -> inconclusive (kills < -> <=)
        auc, v = t.lfs_verdict([2.0, 5.0, 5.5, 6.0, 6.5], [1.0, 2.0, 2.5, 4.0, 7.0], True)
        self.assertAlmostEqual(auc, 0.70, places=6)
        self.assertEqual(v, "inconclusive")
        # Boundary: AUROC = 20/25 = 0.80, overlapping IQRs (p25=5.0 <= n75=6.0) -> inconclusive
        auc, v = t.lfs_verdict([3.0, 5.0, 8.0, 9.0, 10.0], [1.0, 2.0, 4.0, 6.0, 7.0], True)
        self.assertAlmostEqual(auc, 0.80, places=6)
        self.assertEqual(v, "inconclusive")
        # Touching IQRs: p25(pos) == n75(neg) -> NOT non-overlapping -> inconclusive (AUROC >= 0.75)
        auc, v = t.lfs_verdict([4.0, 4.0, 8.0, 9.0, 10.0], [1.0, 2.0, 3.0, 4.0, 5.0], True)
        self.assertEqual(v, "inconclusive")
        auc, v = t.lfs_verdict([1.0, 2.0, 3.0, 4.0, 4.0], [4.0, 4.0, 6.0, 7.0, 8.0], False)
        self.assertEqual(v, "inconclusive")
        # Boundary: len(pos) == 4 uses small-n rule, not >= 5 rule
        auc, v = t.lfs_verdict([10.0, 11.0, 12.0, 13.0], [1.0, 2.0, 3.0, 4.0, 5.0], True)
        self.assertEqual(v, "small-n>p90")
        # Reversed direction (smaller = worse)
        auc, v = t.lfs_verdict([0.01, 0.02, 0.03, 0.04, 0.05], [0.5, 0.6, 0.7, 0.8, 0.9], False)
        self.assertEqual(auc, 1.0)
        self.assertEqual(v, "separates")
        # Small-n rule
        auc, v = t.lfs_verdict([100.0, 120.0], [1, 2, 3, 4, 5, 6, 7, 8, 9, 10], True)
        self.assertEqual(v, "small-n>p90")
        auc, v = t.lfs_verdict([8.0, 120.0], [1, 2, 3, 4, 5, 6, 7, 8, 9, 10], True)
        self.assertEqual(v, "small-n<=p90")
        auc, v = t.lfs_verdict([0.1], [1, 2, 3, 4, 5, 6, 7, 8, 9, 10], False)
        self.assertEqual(v, "small-n<p10")
        auc, v = t.lfs_verdict([0.1, 2.0], [1, 2, 3, 4, 5, 6, 7, 8, 9, 10], False)
        self.assertEqual(v, "small-n>=p10")

    def test_lfs_summary_in_report(self):
        rows = [
            row(i, "ok", status="Success", ms=100, res_tris=1000, cell_over_lfs_wall_min=0.2 + 0.01 * i, lfs_min_comp_diag_over_diag=0.8 + 0.01 * i)
            for i in range(1, 7)
        ] + [
            row(7, "ok", status="Success", ms=None, res_tris=None, cell_over_lfs_wall_min=0.25),
            row(8, "ok", status="Success", ms=25000, res_tris=1000, cell_over_lfs_wall_min=1.5),
            row(9, "ok", status="Success", ms=100, res_tris=1_500_000, cell_over_lfs_wall_min=1.6),
            row(16, "ok", status="Success", ms=100, res_tris=1000, cell_over_lfs_wall_min=9.9, lfs_wall_cancelled=True),
        ] + [
            row(i, "defect", status="Success", defects="band-uncertified", cell_over_lfs_wall_min=2.0 + 0.1 * i, lfs_min_comp_diag_over_diag=0.05 + 0.01 * i)
            for i in range(10, 15)
        ] + [
            row(20, "refused", status="NotResolved", cell_over_lfs_wall_min=5.0),
            row(21, "refused", status="GridTooLarge", cell_over_lfs_wall_min=6.0),
            row(22, "timeout", timeout_s=300, cell_over_lfs_wall_min=7.0),
        ]
        rows += [
            # Separate cohort (Inward, 0.005): must NOT pool into Outward 0.02 baseline or failure count
            row(30, "ok", case="30-Inward-0.005", mode="Inward", fraction=0.005, status="Success", cell_over_lfs_wall_min=0.1),
            row(31, "defect", case="31-Inward-0.005", mode="Inward", fraction=0.005, status="Success", defects="band-uncertified", cell_over_lfs_wall_min=9.0),
            # Cohort with no ok peer (Inward, 0.05): omitted cleanly
            row(32, "refused", case="32-Inward-0.05", mode="Inward", fraction=0.05, status="NotResolved", cell_over_lfs_wall_min=8.0),
        ]
        s = self.run_summary(rows)
        self.assertIn("### Local feature size (LFS) separation (#3134 K4 Step 0, per mode and fraction)", s)
        # ok_all excludes cancelled row 16 and Inward 0.005 row 30 -> 9 ok rows (1..9)
        self.assertIn("| Outward | 0.02 | band-uncertified | `cell_over_lfs_wall_min` | hi=worse | 5 | 9 |", s)
        self.assertIn("| separates |", s)
        self.assertIn("| Outward | 0.02 | band-uncertified | `lfs_min_comp_diag_over_diag` | lo=worse | 5 | 6 |", s)
        self.assertIn("| Outward | 0.02 | refused / NotResolved | `cell_over_lfs_wall_min` | hi=worse | 1 | 9 |", s)
        self.assertIn("| Outward | 0.02 | refused / GridTooLarge | `cell_over_lfs_wall_min` | hi=worse | 1 | 9 |", s)
        # oversized includes rows 8 (ms>=20s), 9 (res_tris>=1M), 22 (timeout); ok_not_over excludes 8, 9, and cancelled 16 -> 7 rows (1..7)
        self.assertIn("| Outward | 0.02 | oversized (>=20s or >=1M) | `cell_over_lfs_wall_min` | hi=worse | 3 | 7 |", s)
        # Separate Inward 0.005 cohort compared strictly against its own 1 ok row
        self.assertIn("| Inward | 0.005 | band-uncertified | `cell_over_lfs_wall_min` | hi=worse | 1 | 1 |", s)
        # Cohort without ok peer is omitted from the LFS section
        lfs_part = s.split("### Local feature size (LFS) separation", 1)[1]
        self.assertNotIn("| Inward | 0.05 |", lfs_part)
        self.assertIn("| small-n>p90 |", s)
        # Non-LFS rows, bool-only rows, and cancelled-only wall rows omit the LFS section
        plain = self.run_summary([row(1, "ok", status="Success")])
        self.assertNotIn("Local feature size (LFS)", plain)
        bool_only = self.run_summary([row(1, "ok", status="Success", cell_over_lfs_wall_min=True)])
        self.assertNotIn("Local feature size (LFS)", bool_only)
        cancelled_only = self.run_summary([row(1, "ok", status="Success", cell_over_lfs_wall_min=1.0, lfs_wall_cancelled=True)])
        self.assertNotIn("Local feature size (LFS)", cancelled_only)

    # a version that threw (out of memory) leaves no time: the offset is named and left out, the summary does not crash
    def test_versions_names_an_offset_whose_version_threw(self):
        def full(i, status="Success"):
            r = row(i, "ok", A_reason="")
            for n in ("A", "D", "K", "DK"):
                r.update({f"{n}_{k}": v for k, v in dict(ms=1000, mb=100, status=status, cert=True, complete=True, unc=0, tris=9, bound=0.1, far=0.0, reason="", factor=1, finer=False,
                    finer_tried=False, free=True, closed=True, clean="", missing_pct=0.0, missing_thick_pct=0.0, missing_far=0.0, false_complete=False).items()})
            return r
        bad = {k: v for k, v in full(7).items() if not k.startswith("DK_")}
        bad.update(verdict="error", error="OutOfMemoryException")
        with tempfile.TemporaryDirectory() as d:
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                t.versions([write(d, "v.jsonl", [full(1), full(2, "LargePartMissing"), bad])])
        s = out.getvalue()
        self.assertIn("(3 offsets of 3 models, 2 with a result)", s)
        self.assertIn("1 offsets ended with an error", s)
        self.assertIn("- 7 Outward 0.02: no result of DK (error OutOfMemoryException)", s)
        self.assertRegex(s, r"\| DK \| 2 \| 2 \| 2 \|.* 0 \| 2 \| 1\.00 \|")      # (LargePartMissing has a result, and is not WRONG)

if __name__ == "__main__":
    unittest.main()
