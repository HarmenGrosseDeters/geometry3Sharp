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
        self.assertIn("Left out: 1 (flat 1; IDs 4); A over all files: 2 / 5", text)
        self.assertIn("| `no_row` | 1 | 25.0 %", text)

    def test_unusable_share_counts_models_without_any_hole(self):
        # no hole placed: the drain step is skipped, the row is Unusable
        rows = [row(i, overall="Unusable", drain_status="Skip", cavities=1, usability_issues=["no_hole_position"]) for i in range(3)]
        rows += [row(8, drain_status="Pass", cavities=1), row(9, overall="Refused:TooThin", drain_status="Skip")]
        self.assertIn("`Unusable`: 3 of 4 that reached the drain step", census.printable_section(rows, []))

    def test_stricter_readings_only_take_models_away(self):
        text = census.printable_section([row(1, thin_feature=True), row(2, thin_feature=False, parts_off_bed=1), row(3, False, "load", thin_feature=False)], [])
        self.assertIn("on a large part, from thick material): 1 / 3", text)
        self.assertIn("(they need supports): 1 / 3", text)
        self.assertIn("solid part: 2 / 3", text)

    def test_a_solid_only_run_shows_no_chain_rate(self):
        text = census.printable_section([row(1, overall="Skip"), row(2, False, "repair:failed", "Fail")], [])
        self.assertIn("1 / 2", text)
        self.assertNotIn("whole chain", text.lower())

    def test_other_scale_readings_change_the_thickness_only(self):
        thin = row(1, False, "too_thin", thin_area_solid_200mm=0.0, thin_area_solid_100mm=0.2)
        self.assertTrue(census.printable_at(thin, "thin_area_solid_200mm"))
        self.assertFalse(census.printable_at(thin, "thin_area_solid_100mm"))
        self.assertFalse(census.printable_at(row(2, False, "shape_lost"), "thin_area_solid_200mm"))
        self.assertFalse(census.printable_at(row(3, thin_area_solid_100mm=0.06), "thin_area_solid_100mm"))
        self.assertFalse(census.printable_at(row(4, False, "repair:failed", thin_area_solid_100mm=None), "thin_area_solid_100mm"))

    def test_scaled_parts_are_a_number_of_their_own(self):
        rows = [row(1), row(2, False, "too_thin", printable_scaled=True), row(3, False, "too_thin", printable_scaled=False), row(4, False, "shape_lost")]
        text = census.printable_section(rows, ["5"])
        self.assertIn("**A, printable as a solid part: 1 / 5", text)
        self.assertIn("at most 200 mm: 2 / 5", text)
        self.assertNotIn("C2", text)
        rows += [row(6, False, "too_thin", printable_scaled=False, printable_thickened=True), row(7, False, "too_thin", printable_scaled_thickened=True)]
        text = census.printable_section(rows, ["5"])
        self.assertIn("no scaling: 2 / 7", text)
        self.assertIn("scaling or thickening: 4 / 7", text)
        self.assertNotIn("C3", text)
        rows += [row(8, False, "shape_lost", printable_wrapped=True), row(9, False, "shape_lost", printable_wrapped=False, printable_scaled_wrapped=True),
                 row(10, False, "shape_lost", printable_wrapped=False, not_printable_wrapped_reason="shape_lost", wrapped_visible_kept=True),
                 row(11, False, "too_thin", printable_scaled=True, printable_wrapped=False, not_printable_wrapped_reason="shape_lost", wrapped_visible_kept=True)]
        rows.append(row(12, False, "shape_lost", printable_wrapped=False, wrapped_visible_kept=False, scaled_wrapped_visible_kept=True, scaled_wrapped_visible_kept_strict=True))
        text = census.printable_section(rows, ["5"])
        self.assertIn("also at 100 mm): 3 / 12", text)
        self.assertIn("(looked at from 2,048 directions): 8 / 12", text)
        self.assertIn("comparison with older numbers: 7 / 12", text)
        self.assertIn("**A, printable as a solid part: 1 / 12", text)
        self.assertIn("scaling or thickening: 5 / 12", text)
        self.assertIn("if 64 directions decided what is hidden: 1\n", text)
        self.assertNotIn("C1", census.printable_section([row(1)], []))

    def test_a_hollow_skin_does_not_count_and_a_flat_side_is_a_number_of_its_own(self):
        kept, hollow, unclear = ({"verdict": v} for v in ("kept", "hollow", "unclear"))
        rows = [row(1), row(2, False, "shape_lost", printable_wrapped=True, wrapped_volume=kept, scaled_wrapped_volume=None),
                row(3, False, "large_cap", printable_wrapped=True, wrapped_volume=hollow, scaled_wrapped_volume=None, printable_flat_cap=True),
                row(4, False, "shape_lost", printable_wrapped=True, wrapped_volume=unclear, scaled_wrapped_volume=None),
                row(5, False, "shape_lost", printable_wrapped=False, wrapped_visible_kept_strict=True, wrapped_volume=hollow, printable_scaled_wrapped=True, scaled_wrapped_volume=kept),
                row(6, False, "shape_lost", printable_wrapped=True, wrapped_volume=None, scaled_wrapped_volume=None),      # could not be measured
                row(7, False, "large_cap", printable_wrapped=False, printable_flat_cap=False, wrapped_volume=None, scaled_wrapped_volume=None)]
        text = census.printable_section(rows, [])
        self.assertIn("(looked at from 2,048 directions): 3 / 7", text)
        self.assertIn("no progress of the code): 4 / 7", text)
        self.assertIn("no reference for it can be trusted: 3\n", text)
        self.assertIn("A, printable as a solid part: 1 / 7", text)

    def test_open_shells_are_a_number_of_their_own(self):
        kept, hollow = {"verdict": "kept"}, {"verdict": "hollow"}
        skin = lambda i, shell, **more: row(i, False, "shape_lost", **{"printable_wrapped": True, "wrapped_volume": hollow, "wrapped_volume_behind_gaps": shell, **more})
        rows = [row(1), skin(2, kept), skin(3, hollow), skin(4, kept, printable_wrapped=False),
                skin(5, hollow, scaled_wrapped_visible_kept_strict=True, scaled_wrapped_volume=hollow, scaled_wrapped_volume_behind_gaps=kept),
                skin(6, kept, printable_flat_cap=True)]
        text = census.printable_section(rows, [])
        self.assertIn("no progress of the code): 2 / 6", text)
        self.assertIn("(no solids, not in C): 2; C with them: 4 / 6", text)
        self.assertNotIn("thin-walled", census.printable_section([row(1), skin(2, None)], []))

    def test_a_repaired_part_that_lacks_only_hidden_surface_is_in_c_but_not_by_the_rule_before(self):
        r = {"printable": False, "not_printable_reason": "shape_lost", "printable_hidden_gone": True}
        self.assertTrue(census.in_c(r, False))
        self.assertFalse(census.in_c(r, False, census.WRAPPED))
        self.assertFalse(census.in_c({**r, "printable_hidden_gone": False}, True))

    def test_web_files_that_are_no_solids_are_counted_apart(self):
        web = lambda i, ok, share: row(i, ok, "" if ok else "too_thin", stratum="web-by", solid_share=share)
        text = census.printable_section([web(1, True, 1.0), web(2, False, 0.5), web(3, True, 0.49), web(4, False, 0.0), web(5, False, None)], ["6"])
        self.assertIn("solid part: 2 / 6", text)            # the main number keeps every file
        self.assertIn("bounds a solid): 1 / 4", text)       # unread and missing files stay in
        self.assertIn("(open sheets): 1 / 2", text)
        self.assertNotIn("open sheets", census.printable_section([row(1, solid_share=0.1, stratum="random")], []))

    def test_wilson_interval(self):
        lo, hi = census.wilson(540, 600)     # 90 %: the published value is 0.8734 to 0.9216
        self.assertAlmostEqual(lo, 0.8734, 3)
        self.assertAlmostEqual(hi, 0.9216, 3)

    def test_thin_limit_is_the_one_of_the_check(self):
        with open(os.path.join(HERE, "../src/PrintPrep.Core/Checks/PrintableCheck.cs"), encoding="utf-8") as f:
            self.assertIn("MaxThinArea = %s;" % census.MAX_THIN_AREA, f.read())
        with open(os.path.join(HERE, "../src/PrintPrep.Core/Checks/VisibleSurface.cs"), encoding="utf-8") as f:
            self.assertIn("MinSolid = %s;" % census.MIN_SOLID, f.read())


class WebSampleTests(unittest.TestCase):
    GOOD = {"license": "by", "faceCount": 12}

    def test_only_open_licenses_and_still_models(self):
        uid = "0123456789abcdef" * 2
        self.assertTrue(fetch.web_eligible(uid, self.GOOD))
        self.assertTrue(fetch.web_eligible(uid, {**self.GOOD, "license": "cc0"}))
        for change in ({"license": "by-nc"}, {"license": None}, {"isAgeRestricted": True}, {"animationCount": 1}, {"faceCount": 0}, {"faceCount": 1_000_001}):
            self.assertFalse(fetch.web_eligible(uid, {**self.GOOD, **change}), change)
        self.assertFalse(fetch.web_eligible("../" + uid, self.GOOD))

    def test_the_committed_list(self):
        with open(os.path.join(HERE, "../data/web_random_order.csv"), encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(2000, len({r["file_id"] for r in rows}))
        for r in rows:
            self.assertRegex(r["path"], r"^glbs/000-\d{3}/%s\.glb$" % r["file_id"])
            self.assertIn(r["stratum"], ("web-by", "web-cc0"))

    def test_each_list_has_its_source(self):
        self.assertTrue(fetch.model_url("glbs/000-001/a.glb").startswith(fetch.WEB_BASE + "/glbs/"))
        self.assertTrue(fetch.model_url("raw_meshes/1.stl").startswith(fetch.BASE + "/resolve/main/raw_meshes/"))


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

    def test_ids_select_known_models_only(self):
        rows = [(str(i), "p", "random") for i in range(9)]
        self.assertEqual([r[0] for r in fetch.select(rows, 0, 5, 0, 1, ["7", "2", "7"])], ["7", "2"])
        with self.assertRaises(SystemExit):
            fetch.select(rows, 0, 5, 0, 1, ["77"])

    def test_the_committed_sample_has_no_duplicate(self):
        with open(os.path.join(HERE, "../data/random_order.csv"), encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len({r["file_id"] for r in rows}), 10000)
        self.assertEqual({r["stratum"] for r in rows}, {"random"})


if __name__ == "__main__":
    unittest.main()
