#!/usr/bin/env python3
"""Tests of tools/net48_split.py (the full net48 suite in jobs split by measured time) and of its use in the workflows."""

import json
import os
import re
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import net48_split as s  # noqa: E402

ROOT = s.ROOT


def selects(filter_text, name):
    """whether dotnet test runs the test `name` with a filter of leg_filter (compares ignoring case)"""
    tail = "&" + s.ci_scope.NET48_FILTER_TAIL
    if filter_text == s.ci_scope.NET48_FILTER_TAIL:
        return True
    body = filter_text[:-len(tail)]
    low = name.lower()
    terms = re.findall(r"FullyQualifiedName(!?~)([^()|&]+)", body)
    ops = {op for op, _ in terms}
    assert len(ops) == 1, ops
    if ops == {"~"}:
        assert "&" not in body
        return any(t.lower() in low for _, t in terms)
    assert "|" not in body
    return all(t.lower() not in low for _, t in terms)


class Split(unittest.TestCase):
    def check_exactly_once(self, names, bins, extra=()):
        filters = [s.leg_filter(bins, i) for i in range(len(bins))]
        for name in list(names) + list(extra):
            full = f"geometry3Sharp.Tests.{name}.Method"
            self.assertEqual(1, sum(selects(f, full) for f in filters), name)

    def test_every_class_of_the_project_runs_in_exactly_one_job(self):
        names = s.classes()
        self.assertGreater(len(names), 500)
        bins = s.split(names, s.load_times())
        self.assertEqual(sorted(names), sorted(n for b in bins for n in b))
        # a class that the script does not find, and a nested class
        self.check_exactly_once(names, bins, extra=("NotYetWrittenTests", names[0] + "+NestedTests"))

    def test_a_new_class_without_a_time_is_packed(self):
        bins = s.split(["ATests", "NewTests"], {"ATests": 100})
        self.assertIn("NewTests", [n for b in bins for n in b])

    def test_the_number_of_jobs_follows_the_total_and_the_jobs_are_even(self):
        names = [f"C{i}Tests" for i in range(400)]
        times = {n: 100 for n in names}
        bins = s.split(names, times)
        self.assertEqual(5, len(bins))       # 40,000 s over 9,000 per job
        self.assertTrue(all(len(b) == 80 for b in bins))
        self.assertEqual(1, len(s.split(names[:3], times)))
        self.assertEqual(s.MAX_LEGS, len(s.split(names, {n: 1000 for n in names})))
        self.check_exactly_once(names, bins)

    def test_one_job_runs_everything_but_nightly(self):
        self.assertEqual("Category!=Nightly", s.leg_filter([["ATests"]], 0))

    def test_today_no_job_is_planned_above_the_target(self):
        bins = s.split(s.classes(), s.load_times())
        times = s.load_times()
        for b in bins:
            self.assertLess(sum(times.get(n, s.DEFAULT) for n in b), s.TARGET * 1.1)

    def test_the_settings_file_carries_the_filter(self):
        import xml.etree.ElementTree as ET
        text = "(FullyQualifiedName!~.ATests.&FullyQualifiedName!~+ATests.)&Category!=Nightly"
        self.assertEqual(text, ET.fromstring(s.settings(text).split("\n", 1)[1]).find("RunConfiguration/TestCaseFilter").text)

    def test_a_job_that_runs_no_test_fails(self):
        import xml.etree.ElementTree as ET
        root = ET.fromstring(s.settings("Category!=Nightly").split("\n", 1)[1])
        self.assertEqual("true", root.find("RunConfiguration/TreatNoTestsAsError").text)

    def test_the_legs_are_named_like_the_checks(self):
        legs = s.legs([["A"], ["B"], ["C"]])
        self.assertEqual(["netstandard", "netstandard-2", "netstandard-3"], [x["name"] for x in legs])
        self.assertEqual(["1/3", "2/3", "3/3"], [x["shard"] for x in legs])
        self.assertEqual([True, False, False], [x["first"] for x in legs])


class Report(unittest.TestCase):
    def calls(self, result, open_issues):
        calls = []

        def api(args, data=None):
            calls.append((args, data))
            return open_issues if data is None else {}

        s.report("o/r", result, "URL", "abc", api=api)
        return calls[1:]

    def test_a_failed_or_unfinished_run_opens_an_issue(self):
        for result in ("failure", "cancelled", "skipped", ""):
            (args, data), = self.calls(result, [])
            self.assertEqual(["repos/o/r/issues"], args, result)
            self.assertEqual(s.ISSUE_TITLE, data["title"])
            self.assertEqual(["net48-daily"], data["labels"])

    def test_a_second_bad_day_comments_on_the_open_issue(self):
        (args, _), = self.calls("cancelled", [{"number": 5, "title": s.ISSUE_TITLE}])
        self.assertEqual(["repos/o/r/issues/5/comments"], args)

    def test_a_green_run_closes_it_and_opens_nothing(self):
        calls = self.calls("success", [{"number": 5, "title": s.ISSUE_TITLE}])
        self.assertEqual(("repos/o/r/issues/5", {"state": "closed"}), (calls[-1][0][0], calls[-1][1]))
        self.assertEqual([], self.calls("success", []))


class Workflow(unittest.TestCase):
    def test_the_nightly_runs_the_split_and_reports_every_bad_end(self):
        with open(os.path.join(ROOT, ".github", "workflows", "nightly.yml"), encoding="utf-8") as f:
            text = f.read()
        self.assertIn("include: ${{ fromJSON(needs.net48-plan.outputs.legs) }}", text)
        self.assertIn('python tools/net48_split.py settings --leg "${{ matrix.shard }}" > shard.runsettings', text)
        report = text.split("\n  net48-report:\n")[1].split("\n  # ")[0]
        self.assertIn("needs: [guard, net48-plan, net48]", report)
        self.assertIn("if: ${{ always() && needs.guard.outputs.run == 'true'", report)
        self.assertNotIn("needs.net48.result ==", report)      # no result is left out
        self.assertIn("issues: write", report)

    def test_the_times_table_names_no_job_of_its_own(self):
        with open(s.TIMES, encoding="utf-8") as f:
            times = json.load(f)
        self.assertGreater(len(times), 200)
        self.assertLess(max(times.values()), s.TARGET)


if __name__ == "__main__":
    unittest.main()
