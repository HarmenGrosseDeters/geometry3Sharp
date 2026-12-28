"""Unit tests of tools/time_rule_rerun.py (python3 -m unittest discover -s tools -p 'test_time_rule_rerun.py')."""

import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import time_rule_rerun as tr  # noqa: E402


def trx(path, results):
    ns = "http://microsoft.com/schemas/VisualStudio/TeamTest/2010"
    defs = "".join(f'<UnitTest id="{i}" name="{n}"><TestMethod className="{n.split("(")[0].rsplit(".", 1)[0]}" name="m"/></UnitTest>'
                   for i, (n, _) in enumerate(results))
    rows = "".join(f'<UnitTestResult testId="{i}" testName="{n}" duration="00:00:01" outcome="{o}"/>' for i, (n, o) in enumerate(results))
    with open(path, "w", encoding="utf-8") as f:
        f.write(f'<TestRun xmlns="{ns}"><TestDefinitions>{defs}</TestDefinitions><Results>{rows}</Results></TestRun>')


class Rerun(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.now = 0.0
        self.ran = []
        self.timeouts = []

    def run_all(self, methods, pending, budget=1000, stop=1200, seconds=400, outcome=lambda m: "Passed"):
        def run(chunk, results, number, timeout):
            self.ran.append(list(chunk))
            self.timeouts.append(timeout)
            self.now += seconds
            done = [(m, outcome(m)) for m in chunk if outcome(m) is not None]
            if done:
                trx(os.path.join(results, f"flagged-{number}.trx"), done)
        with tempfile.TemporaryDirectory() as results:
            self.now = 0.0
            return tr.rerun(methods, pending, results, budget, stop, run=run, clock=lambda: self.now)

    def test_no_chunk_starts_after_the_budget_and_each_gets_the_rest_of_the_time(self):
        methods = {f"N.C.m{i}": 600.0 for i in range(5)}          # one chunk each
        left = self.run_all(methods, {}, budget=800, stop=1000)
        self.assertEqual([["N.C.m0"], ["N.C.m1"]], self.ran)
        self.assertEqual([1000, 600], self.timeouts)
        self.assertEqual({"N.C.m2": (1, 0), "N.C.m3": (1, 0), "N.C.m4": (1, 0)}, left)

    def test_the_next_run_starts_with_what_was_left_and_every_method_gets_its_turn(self):
        methods = {f"N.C.m{i}": 600.0 + i for i in range(4)}
        first = self.run_all(methods, {}, budget=800)
        self.assertEqual({"N.C.m1": (1, 0), "N.C.m0": (1, 0)}, first)
        self.ran = []
        self.now = 0
        self.run_all(methods, first, budget=800)
        self.assertEqual([["N.C.m1"], ["N.C.m0"]], self.ran)

    def test_a_method_that_fails_once_gets_its_turn_again_when_the_work_takes_several_runs(self):
        methods = {f"N.C.m{i:02}": 600.0 for i in range(30)}           # one chunk each, 10 per run
        pending, seen = {}, []
        for number in range(8):
            self.ran = []
            pending = self.run_all(methods, pending, budget=1000, seconds=100,
                                   outcome=lambda m: "Failed" if m == "N.C.m00" and number == 0 else "Passed")
            seen.append([m for c in self.ran for m in c])
        self.assertIn("N.C.m00", seen[0])
        self.assertTrue(any("N.C.m00" in run for run in seen[1:5]), seen)
        self.assertEqual(0, pending.get("N.C.m00", (0, 0))[1])          # measured: no start without a result is left

    def test_a_method_without_a_result_runs_alone_and_the_others_keep_their_turn(self):
        methods = {"N.C.hangs": 90.0, "N.C.a": 60.0, "N.C.b": 60.0}
        left = self.run_all(methods, {}, budget=100, outcome=lambda m: None)
        self.assertEqual({m: (0, 1) for m in methods}, left)
        self.ran = []
        self.run_all(methods, {"N.C.hangs": (0, 1)}, budget=10000)
        self.assertEqual([["N.C.a", "N.C.b"], ["N.C.hangs"]], self.ran)

    def test_only_what_was_never_started_is_not_judged(self):
        self.assertEqual(["N.C.new"], tr.never_started({"N.C.new": (2, 0), "N.C.fails": (0, 1), "N.C.failed_before": (3, 2)}))

    def test_a_method_with_a_failed_row_is_not_measured(self):
        def run(chunk, results, number, timeout):
            trx(os.path.join(results, f"flagged-{number}.trx"), [("N.C.m(x: 1)", "Passed"), ("N.C.m(x: 2)", "Failed")])
        with tempfile.TemporaryDirectory() as results:
            self.assertEqual({"N.C.m": (0, 1)}, tr.rerun({"N.C.m": 10.0}, {}, results, 100, 200, run=run, clock=lambda: 0))

    def test_chunks_hold_about_three_minutes(self):
        methods = {f"N.C.m{i}": 90.0 for i in range(13)}           # 30 s alone each
        self.assertEqual([6, 6, 1], [len(c) for c in tr.chunks(tr.order(methods, {}), methods)])

    def test_flagged_methods_and_the_pending_file(self):
        rows = [("N.C.m(x: 1)", 6.0, "Passed", False), ("N.C.m(x: 2)", 7.0, "Passed", False), ("N.C.fast", 1.0, "Passed", False),
                ("N.C.done", 9.0, "Passed", False)]
        self.assertEqual({"N.C.m": 13.0}, tr.flagged_methods(rows, [("N.C.done", 2.0, "Passed", False)], 5.0))
        path = os.path.join(self.dir.name, "p.txt")
        with open(path, "w") as f:
            f.write("2 1 N.C.m\ndamaged\nx 1 N.C.n\n")
        self.assertEqual({"N.C.m": (2, 1)}, tr.read_pending(path))
        self.assertEqual({}, tr.read_pending(path + ".none"))


if __name__ == "__main__":
    unittest.main()
