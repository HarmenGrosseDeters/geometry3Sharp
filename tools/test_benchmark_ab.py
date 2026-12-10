import json, os, sys, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import benchmark_ab as ab


def row(case, op, ms, h="h1", ok=True):
    return json.dumps({"case": case, "op": op, "ms": ms, "hash": h, "ok": ok})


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

    def test_a_failed_run_fails(self):
        rows = ab.summarize([ab.parse_rows(row("c", "union", [10], ok=False))], [ab.parse_rows(row("c", "union", [10]))])
        self.assertEqual(ab.exit_code(rows), 1)

    def test_a_case_that_only_one_side_ran_is_reported_missing(self):
        rows = ab.summarize(runs([100]), [])
        self.assertIn("missing", ab.report(rows))


if __name__ == "__main__":
    unittest.main()
