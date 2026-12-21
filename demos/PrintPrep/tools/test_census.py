"""The two registered numbers of #3248 in census_stage3.py, and the sample selection of fetch_thingi10k.py."""
import csv
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import census_stage3 as census      # noqa: E402
import fetch_thingi10k as fetch     # noqa: E402


def row(i, printable=True, reason="", overall="Pass", left_out="", **more):
    return {"model_id": str(i), "printable": printable, "not_printable_reason": reason, "overall": overall, "left_out": left_out,
            "thin_area_solid_100mm": 0.0, "thin_area_solid_200mm": 0.0, **more}


class PrintableSectionTests(unittest.TestCase):
    def test_left_out_files_leave_the_denominator_and_missing_rows_do_not(self):
        rows = [row(1), row(2, overall="Pass:ReducedWall"), row(3, False, "shape_lost", "Fail"), row(4, False, "load", "Fail", "flat")]
        text = census.printable_section(rows, ["5"])
        self.assertIn("**A, printable as a solid part: 2 / 4 = 50.0 %", text)
        self.assertIn("B, whole chain `Pass` (hollow, drain holes, toolpaths): 1 / 4", text)
        self.assertIn("Left out: 1 (flat 1); A over all files: 2 / 5", text)
        self.assertIn("| `no_row` | 1 | 25.0 %", text)

    def test_other_scale_readings_change_the_thickness_only(self):
        thin = row(1, False, "too_thin", thin_area_solid_200mm=0.0, thin_area_solid_100mm=0.2)
        self.assertTrue(census.printable_at(thin, "thin_area_solid_200mm"))
        self.assertFalse(census.printable_at(thin, "thin_area_solid_100mm"))
        self.assertFalse(census.printable_at(row(2, False, "shape_lost"), "thin_area_solid_200mm"))
        self.assertFalse(census.printable_at(row(3, thin_area_solid_100mm=0.06), "thin_area_solid_100mm"))
        self.assertFalse(census.printable_at(row(4, False, "repair:failed", thin_area_solid_100mm=None), "thin_area_solid_100mm"))

    def test_wilson_interval(self):
        lo, hi = census.wilson(540, 600)     # 90 %: the published value is 0.8734 to 0.9216
        self.assertAlmostEqual(lo, 0.8734, 3)
        self.assertAlmostEqual(hi, 0.9216, 3)

    def test_thin_limit_is_the_one_of_the_check(self):
        with open(os.path.join(HERE, "../src/PrintPrep.Core/Checks/PrintableCheck.cs"), encoding="utf-8") as f:
            self.assertIn("MaxThinArea = %s;" % census.MAX_THIN_AREA, f.read())


class SampleTests(unittest.TestCase):
    def test_a_longer_random_sample_starts_with_the_shorter_one(self):
        files = {str(k): f"raw_meshes/{k}.stl" for k in range(50)}
        a, b = fetch.build_random_sample(files, 1, 10), fetch.build_random_sample(dict(reversed(files.items())), 1, 30)
        self.assertEqual(a, b[:10])
        self.assertEqual(len({r[0] for r in b}), 30)

    def test_shards_cover_the_selection_once(self):
        rows = list(range(100))
        parts = [fetch.select(rows, 10, 25, s, 4) for s in range(4)]
        self.assertEqual(sorted(sum(parts, [])), list(range(10, 35)))
        self.assertEqual(fetch.select(rows, 0, 0, 0, 1), rows)

    def test_the_committed_sample_has_no_duplicate(self):
        with open(os.path.join(HERE, "../data/random_1000.csv"), encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len({r["file_id"] for r in rows}), 1000)
        self.assertEqual({r["stratum"] for r in rows}, {"random"})


if __name__ == "__main__":
    unittest.main()
