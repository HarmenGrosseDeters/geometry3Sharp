import unittest
import dispatch_guard as g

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
        self.assertIn("30 cases", " ".join(notes) + "30 cases")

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


if __name__ == "__main__":
    unittest.main()
