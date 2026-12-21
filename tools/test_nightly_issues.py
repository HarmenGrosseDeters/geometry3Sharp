import json
import os
import tempfile
import unittest
from unittest import mock

import nightly_issues as n

T = "geometry3Sharp.Tests.PipelineFuzzerTests.Nightly_LongChainsOfTheDay"
M = """nightly long base seed 1040000 (GenerateLong 1..2; repeat with G3_FUZZ_NIGHTLY_BASE=1040000): 2 new failing long chains of 30:
seed 1041554: pipeline fuzzer: step 8 (MiteredOffset): status: Outward: Failed: result vertex distance (0.7112*d) is below offset distance bound (0.9*d)
  shrunk profile 7 50 | Remesh 426230 (step 2 (MiteredOffset): x)
seed 1041606: pipeline fuzzer: step 24 (MiteredOffset): status: Outward: Failed: result vertex distance (0.8947*d) is below offset distance bound (0.9*d)"""


def trx(path, results):
    body = "".join('<UnitTestResult testName="%s" outcome="%s"><Output><ErrorInfo><Message>%s</Message></ErrorInfo></Output></UnitTestResult>'
                   % (name, "Passed" if msg is None else "Failed", msg or "") for name, msg in results)
    with open(path, "w", encoding="utf-8") as f:
        f.write('<TestRun xmlns="http://microsoft.com/schemas/VisualStudio/TeamTest/2010"><Results>%s</Results></TestRun>' % body)


class Failures(unittest.TestCase):
    def test_one_class_for_the_same_defect_on_two_seeds(self):
        f = n.failures_of({T: M})
        self.assertEqual([x["seed"] for x in f], [1041554, 1041606])
        self.assertEqual({x["base"] for x in f}, {1040000})
        self.assertEqual(f[0]["class"], f[1]["class"])
        self.assertIn("(MiteredOffset)", f[0]["class"])

    def test_header_is_not_a_seed_and_a_prefixed_seed_is(self):
        f = n.failures_of({"a.B.Nightly_X": "ToleranceBandBoolean nightly base 1036000: 1 failure(s):\ntolerance seed 1036215 A|B (scaled 1000): band mesh unclean: degenerate triangles (T2)"})
        self.assertEqual([(x["seed"], x["base"]) for x in f], [(1036215, 1036000)])

    def test_a_failure_without_a_seed_is_kept(self):
        f = n.failures_of({"a.B.Nightly_Y": "Assert.True() Failure"})
        self.assertEqual((f[0]["seed"], f[0]["class"]), (None, "Nightly_Y: Assert.True() Failure"))

    def test_different_operations_are_different_classes(self):
        self.assertNotEqual(n.signature("pipeline fuzzer: step 1 (Smooth): x"), n.signature("pipeline fuzzer: step 1 (Reduce): x"))


class Replay(unittest.TestCase):
    def test_plan_is_capped_and_skips_bad_entries(self):
        known = [{"test": "a.T", "base": 1, "seed": i} for i in range(50)] + [{"test": "a; rm", "base": 1, "seed": 1}]
        plan = n.replay_plan([{"test": "a.T", "base": 2, "seed": 7}, {"test": "a.T", "base": 2, "seed": None}], known)
        self.assertEqual(sum(len(s) for t in plan.values() for s in t.values()), n.MAX_SEEDS)
        self.assertEqual(plan[2], {"a.T": {7}})
        self.assertNotIn("a; rm", plan[1])

    def test_outcome_per_seed(self):
        with tempfile.TemporaryDirectory() as d:
            old = os.getcwd()
            os.chdir(d)
            try:
                os.mkdir("replay-results")
                seen = {}

                def run(cmd, env, check):
                    seen.update(env)
                    trx("replay-results/replay-0.trx", [(T, "base seed 5:\nseed 1: boom")])
                out = n.run_replay({5: {T: {1, 2}, "a.NotRun": {3}}}, run)
            finally:
                os.chdir(old)
        self.assertEqual(out, {(T, 5, 1): "fails", (T, 5, 2): "passes"})
        self.assertEqual((seen["G3_NIGHTLY_REPLAY"], seen["G3_FUZZ_NIGHTLY_BASE"], seen["G3_METAMORPHIC_NIGHTLY_BASE"]), ("1,2,3", "5", "5"))


class Decide(unittest.TestCase):
    def setUp(self):
        self.f = n.failures_of({T: M})
        self.both = {(T, 1040000, 1041554): "fails", (T, 1040000, 1041606): "fails"}

    def test_new_class_is_filed_once_with_both_seeds(self):
        a = n.decide(self.f, self.both, [], "abc", "u")
        self.assertEqual([x[0] for x in a], ["create"])
        self.assertEqual(len(n.recorded_seeds([a[0][2]])), 2)

    def test_a_seed_that_does_not_fail_again_is_not_filed(self):
        self.assertEqual(n.decide(self.f, {}, [], "abc", "u"), [])

    def test_only_new_seeds_go_to_an_existing_issue(self):
        body = n.marker(self.f[0]["class"]) + n.seed_marker(self.f[0])
        a = n.decide(self.f, self.both, [{"number": 3, "body": body, "seeds": n.recorded_seeds([body])}], "abc", "u")
        self.assertEqual([(x[0], x[1]) for x in a], [("comment", 3)])
        self.assertIn("1041606", a[0][2])
        self.assertNotIn("1041554", a[0][2])

    def test_issue_closes_only_when_every_seed_passes(self):
        issue = {"number": 4, "body": "x", "seeds": [{"test": T, "base": 1, "seed": 1}, {"test": T, "base": 1, "seed": 2}]}
        self.assertEqual(n.decide([], {(T, 1, 1): "passes"}, [issue], "abc", "u"), [])
        self.assertEqual([x[0] for x in n.decide([], {(T, 1, 1): "passes", (T, 1, 2): "passes"}, [issue], "abc", "u")], ["close"])
        self.assertEqual(n.decide([], {}, [dict(issue, seeds=[])], "abc", "u"), [])

    def test_only_the_bots_own_issues_and_comments_carry_seeds(self):
        def api(args, payload=None):
            if args[2].endswith("/issues"):
                return [{"number": 1, "body": "<!-- nightly-seed: a.T 1 1 -->", "user": {"login": n.BOT}},
                        {"number": 2, "body": "<!-- nightly-seed: a.T 1 9 -->", "user": {"login": "someone"}}]
            return [{"body": "<!-- nightly-seed: a.T 1 2 -->", "user": {"login": n.BOT}},
                    {"body": "<!-- nightly-seed: a.T 1 3 -->", "user": {"login": "someone"}}]
        self.assertEqual([s["seed"] for i in n.open_issues("o/r", api) for s in i["seeds"]], [1, 2])

    def test_collect_without_results_files_the_run(self):
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, "f.json")
            n.main(["x", "collect", os.path.join(d, "none.trx"), out])
            f = n.load(out, [])
        self.assertEqual([x[0] for x in n.decide(f, {}, [], "abc", "u")], ["create"])


if __name__ == "__main__":
    unittest.main()
