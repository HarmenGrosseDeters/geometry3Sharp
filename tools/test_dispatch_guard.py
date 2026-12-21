import glob
import os
import re
import unittest
from unittest import mock

import dispatch_guard as g

WORKFLOWS = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir, ".github", "workflows")


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()

Q = "Does the fix lower the 5 % timeout rate? Decision: merge or revert. Stop: 3 of 5 still time out."
R = "Rate of timeouts is small (about 3 %), 5 models cannot show it"


def env(**k):
    e = {"G_WORKFLOW": "mitered-offset-thingi", "G_MODELS": "5", "G_SHARDS": "1", "G_QUESTION": Q, "G_MODES": "Outward,Inward",
         "G_FRACTIONS": "0.005,0.02,0.05"}
    e.update(k)
    return e


class GuardTests(unittest.TestCase):
    def test_pilot_passes(self):
        errs, notes = g.check(env(), [])
        self.assertEqual(errs, [])
        self.assertIn("30 cases", " ".join(notes))

    def test_question_required(self):
        self.assertTrue(any(e.startswith("question") for e in g.check(env(G_QUESTION=""), [])[0]))
        self.assertTrue(any(e.startswith("question") for e in g.check(env(G_QUESTION="check it"), [])[0]))

    def test_full_set_needs_reason(self):
        for m in ("300", "0", ""):
            errs = g.check(env(G_MODELS=m, G_SHARDS="6"), [])[0]
            self.assertTrue(any(e.startswith("full_reason") for e in errs), m)
        self.assertEqual(g.check(env(G_MODELS="300", G_SHARDS="6", G_FULL_REASON=R), [])[0], [])

    def test_ids_and_range_count_as_models(self):
        self.assertEqual(g.check(env(G_MODELS="300", G_IDS="1 2 3"), [])[0], [])
        self.assertEqual(g.check(env(G_MODELS="", G_RANGE="0:5"), [])[0], [])
        self.assertTrue(g.check(env(G_MODELS="", G_RANGE="0:800", G_SHARDS="16"), [])[0])
        self.assertEqual(g.plan_size({"G_RANGE": ":20"})[0], 20)

    def test_empty_shards_refused(self):
        errs = g.check(env(G_MODELS="1", G_MODES="Outward", G_FRACTIONS="0.02", G_SHARDS="4", G_FULL_REASON=R), [])[0]
        self.assertTrue(any(e.startswith("shards 4 is more") for e in errs))

    def test_thin_shards_refused_without_reason(self):
        self.assertTrue(g.check(env(G_SHARDS="16"), [])[0])
        self.assertEqual(g.check(env(G_SHARDS="3"), [])[0], [])

    def test_queue(self):
        one = [("mitered-offset-thingi", "queued")]
        self.assertEqual(g.check(env(), one)[0], [])
        two = one * 2
        self.assertTrue(any(e.startswith("queue") for e in g.check(env(), two)[0]))
        self.assertEqual(g.check(env(G_QUEUE_OVERRIDE=R), two)[0], [])
        many = [("w%d" % i, "queued") for i in range(6)]
        self.assertEqual(g.check(env(), many)[0], [])                       # a pilot is not held back by other workflows
        full = env(G_MODELS="300", G_SHARDS="6", G_FULL_REASON=R)
        self.assertTrue(any(e.startswith("queue") for e in g.check(full, many)[0]))
        off = env(G_MODELS="", G_PILOT_RULE="off")                          # no model count: not a pilot
        self.assertTrue(any(e.startswith("queue") for e in g.check(off, many)[0]))
        self.assertEqual(g.check(env(), None)[0], [])

    def test_pilot_rule_off(self):
        e = env(G_MODELS="", G_PILOT_RULE="off", G_SHARDS="6")
        self.assertEqual(g.check(e, [])[0], [])
        self.assertTrue(g.check(dict(e, G_QUESTION=""), [])[0])
        two = [("mitered-offset-thingi", "queued")] * 2
        self.assertTrue(g.check(e, two)[0])

    def test_estimate_printed(self):
        notes = g.check(env(G_SEC_PER_CASE="240"), [])[1]
        self.assertTrue(any("estimate: 30 cases x 240 s = 120 runner minutes" in n for n in notes))

    def test_multipliers(self):
        self.assertEqual(g.plan_size({"G_MODELS": "4", "G_TOOLS": "ours,instant,quadriflow", "G_CONFIGS": "ABC"})[1], 36)

    def test_boundaries(self):
        self.assertEqual(g.check(env(G_MODELS="8"), [])[0], [])
        self.assertTrue(g.check(env(G_MODELS="9"), [])[0])
        self.assertTrue(g.check(env(G_QUESTION=" " * 40), [])[0])
        self.assertTrue(g.check(env(G_QUESTION="x" * 19), [])[0])
        self.assertEqual(g.check(env(G_QUESTION="x" * 20), [])[0], [])
        self.assertEqual(g.check(env(G_QUESTION="#2729"), [])[0], [])
        for lax in ("#", "#x", "see #2729", "#2729 ?"):
            self.assertTrue(g.check(env(G_QUESTION=lax), [])[0], lax)
        two_each = env(G_MODELS="4", G_MODES="Outward", G_FRACTIONS="0.02", G_SHARDS="2")
        self.assertEqual(g.check(two_each, [])[0], [])
        full = env(G_MODELS="9", G_SHARDS="2", G_FULL_REASON=R)
        self.assertEqual(g.check(full, [("w", "queued")] * 5)[0], [])
        self.assertTrue(g.check(full, [("w", "queued")] * 6)[0])
        many = [("w", "queued")] * 6
        self.assertEqual(g.check(env(G_MODELS="8"), many)[0], [])
        self.assertTrue(g.check(env(G_MODELS="9", G_SHARDS="2", G_FULL_REASON=R), many)[0])
        self.assertTrue(g.check(env(), [("mitered-offset-thingi", "queued")] * 2 )[0])
        self.assertTrue(g.check(env(), [("mitered-offset-thingi", "queued")] * 2 + many)[0])
        self.assertTrue(g.check(env(G_QUEUE_OVERRIDE="x" * 19), [("mitered-offset-thingi", "queued")] * 2)[0])

    def test_bad_shards_is_a_readable_refusal(self):
        for v in ("0", "abc"):
            self.assertIn("shards", g.check(env(G_SHARDS=v), [])[0][0])

    def test_exit_code(self):
        with mock.patch.dict(os.environ, env(), clear=True), mock.patch("builtins.print"):
            self.assertEqual(g.main(), 0)
        with mock.patch.dict(os.environ, env(G_QUESTION=""), clear=True), mock.patch("builtins.print"):
            self.assertEqual(g.main(), 1)

    def test_fetch_queue(self):
        lines = {"queued": "5\t.github/workflows/a.yml\n10\t.github/workflows/b.yml\n20\t.github/workflows/a.yml\n4\t.github/workflows/ci.yml\n",
                 "in_progress": "3\t.github/workflows/c.yml\n", "pending": "2\t.github/workflows/d.yml\n", "waiting": "1\\t.github/workflows/e.yml\\n"}
        def run(cmd, **kw):
            status = [c for c in cmd if c.startswith("status=")][0][7:]
            return mock.Mock(returncode=0, stdout=lines[status])
        with mock.patch.object(g.subprocess, "run", run):
            q = g.fetch_queue({"GITHUB_REPOSITORY": "o/r", "GITHUB_RUN_ID": "10"})
        # own run (10), later runs (20) and ci are not counted
        self.assertEqual(sorted(q), [("a", "queued"), ("c", "in_progress"), ("d", "pending"), ("e", "waiting")])

    def test_failed_queue_query_is_reported_as_not_checked(self):
        failed = mock.Mock(returncode=1, stdout="")
        with mock.patch.object(g.subprocess, "run", return_value=failed):
            self.assertIsNone(g.fetch_queue({"GITHUB_REPOSITORY": "o/r", "GITHUB_RUN_ID": "10"}))


class WorkflowWiringTests(unittest.TestCase):
    def guarded(self):
        for f in sorted(glob.glob(os.path.join(WORKFLOWS, "*.yml"))):
            s = read(f)
            if "tools/dispatch_guard.py" in s:
                yield os.path.basename(f), s

    def test_other_triggers_skip_the_guard_step(self):
        for name, s in self.guarded():
            if re.search(r"^  (schedule|push|pull_request):", s, re.M):
                step = s[s.index("- name: Dispatch guard"):].split("run:", 1)[0]
                self.assertIn("if: github.event_name == 'workflow_dispatch'", step, name)

    def test_ids_are_not_capped_by_the_count_default(self):
        for name in ("real-data-modules-thingi", "reduce-meshopt-reference", "remesh-pmp-reference", "repair-fidelity-thingi"):
            s = read(os.path.join(WORKFLOWS, name + ".yml"))
            measure = s[s.index("\n  measure:"):]
            self.assertIn("COUNT: ${{ inputs.ids != '' && '0' || inputs.count }}", measure, name)


if __name__ == "__main__":
    unittest.main()
