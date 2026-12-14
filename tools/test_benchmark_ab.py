import json, os, sys, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import benchmark_ab as ab


def row(case, op, ms, h="h1", ok=True, clean=None):
    d = {"case": case, "op": op, "ms": ms, "hash": h, "ok": ok}
    if clean is not None:
        d["rounding_clean"] = clean
    return json.dumps(d)


class Parse(unittest.TestCase):
    def test_json_lines_only(self):
        out = "noise\n" + row("c", "union", [10, 12]) + "\n{bad json\n" + row("c", "difference", [5]) + "\n"
        r = ab.parse_rows(out)
        self.assertEqual(sorted(r), [("c", "difference"), ("c", "union")])
        self.assertEqual(r[("c", "union")]["ms"], [10.0, 12.0])


def runs(times, h="h1", op="union"):
    return [ab.parse_rows(row("c", op, [t], h)) for t in times]


class Summary(unittest.TestCase):
    def test_a_clear_regression_is_flagged(self):
        rows = ab.summarize(runs([100, 101, 99, 100, 102]), runs([110, 111, 109, 112, 110]))
        self.assertTrue(rows[0]["regression"])
        self.assertEqual(ab.exit_code(rows), 1)

    def test_overlapping_ranges_are_noise_even_with_a_slower_median(self):
        rows = ab.summarize(runs([100, 90, 120, 100, 110]), runs([105, 95, 125, 112, 108]))
        self.assertTrue(rows[0]["overlap"])
        self.assertFalse(rows[0]["regression"])
        self.assertEqual(ab.exit_code(rows), 0)

    def test_a_speedup_is_not_a_regression(self):
        rows = ab.summarize(runs([100, 101, 99]), runs([60, 61, 59]))
        self.assertFalse(rows[0]["regression"])
        self.assertIn("faster", ab.report(rows))

    def test_a_different_hash_fails_even_if_faster(self):
        rows = ab.summarize(runs([100, 100], "h1"), runs([50, 50], "h2"))
        self.assertFalse(rows[0]["hash_equal"])
        self.assertEqual(ab.exit_code(rows), 1)
        self.assertIn("HASH DIFFERS", ab.report(rows))

    def test_b_unclean_where_a_is_clean_fails_and_is_named(self):
        rows = ab.summarize([ab.parse_rows(row("c", "union", [10], clean=True))], [ab.parse_rows(row("c", "union", [10], clean=False))])
        self.assertEqual((rows[0]["clean_a"], rows[0]["clean_b"]), (True, False))
        self.assertEqual(ab.exit_code(rows), 1)
        self.assertIn("REGRESSION (NOT CLEAN)", ab.report(rows))

    def test_unclean_on_both_sides_is_shown_but_does_not_fail(self):
        rows = ab.summarize([ab.parse_rows(row("c", "union", [10], clean=False))], [ab.parse_rows(row("c", "union", [10], clean=False))])
        self.assertEqual(ab.exit_code(rows), 0)
        text = ab.report(rows)
        self.assertIn("not clean on both sides (known)", text)
        self.assertIn("NO / NO", text)

    def test_b_clean_where_a_is_not_and_missing_fields_do_not_fail(self):
        rows = ab.summarize([ab.parse_rows(row("c", "union", [10], clean=False))], [ab.parse_rows(row("c", "union", [10], clean=True))])
        self.assertEqual(ab.exit_code(rows), 0)
        rows = ab.summarize([ab.parse_rows(row("d", "union", [10]))], [ab.parse_rows(row("d", "union", [10]))])
        self.assertIsNone(rows[0]["clean_a"])
        self.assertEqual(ab.exit_code(rows), 0)
        self.assertIn("- / -", ab.report(rows))

    def test_a_failed_run_fails(self):
        rows = ab.summarize([ab.parse_rows(row("c", "union", [10], ok=False))], [ab.parse_rows(row("c", "union", [10]))])
        self.assertEqual(ab.exit_code(rows), 1)

    def test_a_case_that_only_one_side_ran_is_reported_missing(self):
        rows = ab.summarize(runs([100]), [])
        self.assertIn("missing", ab.report(rows))


    def test_a_side_with_fewer_runs_is_incomplete_and_fails(self):
        rows = ab.summarize(runs([100, 100, 100]), runs([100, 100]))
        self.assertTrue(rows[0]["incomplete"])
        self.assertEqual(ab.exit_code(rows), 1)
        self.assertIn("INCOMPLETE", ab.report(rows))


    def test_a_case_that_drops_out_of_the_same_pairs_on_both_sides_is_incomplete(self):
        rows = ab.summarize(runs([100, 100]), runs([100, 100]), expected=5)
        self.assertTrue(rows[0]["incomplete"])
        self.assertEqual(ab.exit_code(rows), 1)
        self.assertEqual(ab.exit_code(ab.summarize(runs([100] * 5), runs([100] * 5), expected=5)), 0)

    def test_rows_without_any_timing_fail(self):
        empty = [ab.parse_rows(row("c", "union", []))]
        rows = ab.summarize(empty, empty)
        self.assertEqual((rows[0]["n_a"], rows[0]["n_b"]), (0, 0))
        self.assertEqual(ab.exit_code(rows), 1)
        self.assertIn("missing", ab.report(rows))


class Switch(unittest.TestCase):
    def test_in_process_rows_become_runs_per_side(self):
        def sd(side, ms, h):
            return json.dumps({"case": "c", "op": "union", "ms": ms, "hash": h, "ok": True, "side": side})
        out = sd("A", [100, 101, 99], "h") + "\n" + sd("B", [90, 91, 89], "h") + "\n"
        ra, rb = ab.switch_runs(out)
        self.assertEqual((len(ra), len(rb)), (3, 3))
        rows = ab.summarize(ra, rb)
        self.assertEqual(rows[0]["n_a"], 3)
        self.assertEqual(ab.exit_code(rows), 0)

    def test_plain_parse_ignores_sided_rows(self):
        self.assertEqual(ab.parse_rows(json.dumps({"case": "c", "op": "u", "ms": [1], "side": "A"})), {})


class Bounds(unittest.TestCase):
    def test_ids_are_ascii_digits_only(self):
        self.assertTrue(ab.valid_id("55928"))
        for bad in ["\u00b2", "12a", "", "../1", "1 2", "\u0663"]:
            self.assertFalse(ab.valid_id(bad), bad)

    def test_pairs_and_timeout_bounds(self):
        ab.check_bounds(5, 1800)
        for pairs, timeout in [(0, 10), (-1, 10), (3, 0), (50, 1800)]:
            with self.assertRaises(SystemExit):
                ab.check_bounds(pairs, timeout)

    def test_the_bound_covers_all_cases_of_the_in_process_mode(self):
        # #2529 item 2: in switch mode every case is its own process with timeout * 2 * pairs, so several cases need the sum to fit
        ab.check_bounds(5, 1800, 1)
        with self.assertRaises(SystemExit):
            ab.check_bounds(5, 1800, 2)
        ab.check_bounds(5, 600, 3)       # 18000 s
        with self.assertRaises(SystemExit):
            ab.check_bounds(5, 600, 4)   # 24000 s
        with self.assertRaises(SystemExit):
            ab.check_bounds(5, 10, 0)

    def test_run_refuses_a_switch_run_whose_cases_do_not_fit_before_starting_a_process(self):
        a = ab.argparse.Namespace(pairs=5, timeout=1800, cases="a,b", switch="x", dll_a="none")
        with self.assertRaises(SystemExit):
            ab.cmd_run(a)     # would otherwise try to start dotnet; check_bounds comes first


if __name__ == "__main__":
    unittest.main()
