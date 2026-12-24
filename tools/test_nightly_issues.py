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

    def test_failure_lines_are_sanitized(self):
        for message in ("seed 1: cannot read /home/runner/work/a/b.obj", "cannot read /home/runner/work/a/b.obj"):
            f = n.failures_of({"a.B.Nightly_Y": message})
            self.assertNotIn("runner", f[0]["line"] + f[0]["class"], message)

    def test_a_failure_without_a_seed_is_kept(self):
        f = n.failures_of({"a.B.Nightly_Y": "Assert.True() Failure"})
        self.assertEqual((f[0]["seed"], f[0]["class"]), (None, "Nightly_Y: Assert.True() Failure"))

    def test_different_operations_are_different_classes(self):
        self.assertNotEqual(n.signature("pipeline fuzzer: step 1 (Smooth): x"), n.signature("pipeline fuzzer: step 1 (Reduce): x"))


def replayed(d, plan, message, noted):
    """run_replay in the directory d with a stub for dotnet: every run writes the message and notes the given cases"""
    old = os.getcwd()
    os.chdir(d)
    try:
        os.mkdir("replay-results")
        seen, saved = [], []

        def run(cmd, env, check):
            i = len(seen)
            seen.append(env)
            trx("replay-results/replay-%d.trx" % i, [(T, message)])
            with open(env["G3_NIGHTLY_REPLAY_RAN"], "w", encoding="utf-8") as f:
                f.write("\n".join("Nightly_LongChainsOfTheDay %d" % s for s in noted))
        out = n.run_replay(plan, run, lambda r: saved.append(dict(r)))
    finally:
        os.chdir(old)
    return out, seen, saved


class Replay(unittest.TestCase):
    def test_tonight_first_and_an_issue_whole_or_not_at_all(self):
        issue = lambda b: [{"test": "a.T", "base": b, "seed": i} for i in range(n.MAX_PER_ISSUE)]
        tonight = [{"test": "a.T", "base": 99, "seed": i} for i in range(50)] + [{"test": "a.T", "base": 99, "seed": None}]
        plan = n.replay_plan(tonight, [issue(b) for b in range(1, 9)], day=6)
        self.assertEqual(list(plan)[0], (99, "a.T"))
        self.assertEqual(len(plan[(99, "a.T")]), n.MAX_TONIGHT)
        self.assertEqual([b for b, _ in list(plan)[1:]], [7, 8, 1, 2])
        self.assertTrue(all(len(plan[k]) == n.MAX_PER_ISSUE for k in list(plan)[1:]))

    def test_a_bad_test_name_is_not_run(self):
        self.assertEqual(n.replay_plan([{"test": "a|b", "base": 1, "seed": 1}], [[{"test": "a; rm", "base": 1, "seed": 1}]]), {})

    def test_outcome_per_seed_only_for_cases_that_ran(self):
        with tempfile.TemporaryDirectory() as d:
            out, seen, saved = replayed(d, {(5, T): {1, 2, 3}}, "base seed 5:\nseed 1: boom", [1, 2])
        self.assertEqual(out, {(T, 5, 1): "fails", (T, 5, 2): "passes"})
        env = seen[0]
        self.assertEqual((env["G3_NIGHTLY_REPLAY"], env["G3_FUZZ_NIGHTLY_BASE"], env["G3_METAMORPHIC_NIGHTLY_BASE"]), ("1,2,3", "5", "5"))
        self.assertEqual(saved[-1], out)

    def test_saved_after_each_run(self):
        with tempfile.TemporaryDirectory() as d:
            saved = replayed(d, {(5, T): {1}, (6, T): {2}}, None, [1, 2])[2]
        self.assertEqual([len(s) for s in saved], [1, 2])

    def test_a_test_that_fails_without_a_seed_passes_nothing(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(replayed(d, {(5, T): {1}}, "Assert.True() Failure", [1])[0], {})


class Decide(unittest.TestCase):
    def setUp(self):
        self.f = n.failures_of({T: M})
        self.both = {(T, 1040000, 1041554): "fails", (T, 1040000, 1041606): "fails"}

    def test_new_class_is_filed_once_with_both_seeds(self):
        a = n.decide(self.f, self.both, [], "abc", "u")
        self.assertEqual([x[0] for x in a], ["create"])
        self.assertEqual(len(n.recorded_seeds([a[0][2]])), 2)

    def test_a_seed_that_passes_on_replay_is_not_filed(self):
        self.assertEqual(n.decide(self.f, {k: "passes" for k in self.both}, [], "abc", "u"), [])

    def test_a_seed_that_was_not_replayed_is_filed_as_such(self):
        a = n.decide(self.f, {}, [], "abc", "u")
        self.assertIn("not replayed", a[0][2])
        self.assertNotIn("failed again", a[0][2])
        self.assertTrue(a[0][2].endswith(n.FOOTER))

    def test_a_failure_without_a_seed_names_no_seed(self):
        a = n.decide(n.failures_of({"a.B.Nightly_Y": "Assert.True() Failure"}), {}, [], "abc", "u")
        self.assertIn("- on abc, not replayed:", a[0][2])
        self.assertNotIn("None", a[0][2])
        self.assertNotIn("seed", a[0][2])

    def test_two_lines_of_one_seed_are_one_entry(self):
        a = n.decide([self.f[0], dict(self.f[0])], self.both, [], "abc", "u")
        self.assertEqual(len(n.recorded_seeds([a[0][2]])), 1)

    def test_only_five_new_issues_and_one_summary(self):
        many = [dict(self.f[0], **{"class": "c%d" % i}) for i in range(9)]
        a = n.decide(many, {}, [], "abc", "u")
        self.assertEqual(len(a), n.MAX_NEW + 1)
        self.assertEqual(a[-1][1], "Nightly: many failure classes")

    def test_a_class_closed_as_not_planned_stays_closed(self):
        body = n.marker(self.f[0]["class"])
        closed = {"number": 5, "body": body, "seeds": [], "state": "closed", "reason": "not_planned"}
        self.assertEqual(n.decide(self.f, self.both, [closed], "abc", "u"), [])
        done = dict(closed, reason="completed")
        self.assertEqual([x[0] for x in n.decide(self.f, self.both, [done], "abc", "u")], ["create"])

    def test_an_issue_takes_no_more_than_five_seeds(self):
        body = n.marker(self.f[0]["class"])
        seeds = [{"test": T, "base": 1, "seed": i} for i in range(n.MAX_PER_ISSUE)]
        self.assertEqual(n.decide(self.f, self.both, [{"number": 3, "body": body, "seeds": seeds}], "abc", "u"), [])

    def test_an_issue_that_failed_tonight_is_not_closed(self):
        body = n.marker(self.f[0]["class"])
        issue = {"number": 3, "body": body, "seeds": [{"test": T, "base": 1, "seed": 1}]}
        a = n.decide(self.f, {**self.both, (T, 1, 1): "passes"}, [issue], "abc", "u")
        self.assertNotIn("close", [x[0] for x in a])

    def test_paths_and_coordinates_do_not_reach_an_issue(self):
        line = n.sanitize("bad file /home/runner/work/x/y.obj at (1.234567891, -2.5) 0.7112*d A|B (n/a)")
        self.assertEqual(line, "bad file <path> at (1.23, -2.5) 0.7112*d A|B (n/a)")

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
                return [{"state": "open", "number": 1, "body": "<!-- nightly-seed: a.T 1 1 -->", "user": {"login": n.BOT}},
                        {"state": "open", "number": 2, "body": "<!-- nightly-seed: a.T 1 9 -->", "user": {"login": "someone"}}]
            return [{"body": "<!-- nightly-seed: a.T 1 2 -->", "user": {"login": n.BOT}},
                    {"body": "<!-- nightly-seed: a.T 1 3 -->", "user": {"login": "someone"}}]
        self.assertEqual([s["seed"] for i in n.list_issues("o/r", api) for s in i["seeds"]], [1, 2])

    def test_collect_files_a_run_that_did_not_finish(self):
        with tempfile.TemporaryDirectory() as d:
            out, part, ok = (os.path.join(d, x) for x in ("f.json", "part.trx", "ok.trx"))
            with open(part, "w", encoding="utf-8") as f:
                f.write("<TestRun><Results>")
            trx(ok, [(T, None)])
            for args in ([os.path.join(d, "none.trx"), out], [part, out], [ok, out, "failure"]):
                n.main(["x", "collect"] + args)
                self.assertEqual([x[0] for x in n.decide(n.load(out, []), {}, [], "abc", "u")], ["create"], args)
            n.main(["x", "collect", ok, out, "success"])
            self.assertEqual(n.load(out, None), [])

if __name__ == "__main__":
    unittest.main()
