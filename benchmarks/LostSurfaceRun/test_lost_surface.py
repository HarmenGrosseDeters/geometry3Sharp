import json, os, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lost_surface as ls


def arm(**k):
    a = {"ms": 1, "apply": True, "path": "Solidify", "marked": False, "share": 0, "recovered": False, "vis_lost": 0.0, "invented": 0.0, "agree": 1.0, "parts": 1, "parts_lost": 0}
    a.update(k)
    return a


def row(case="a", which="web", closed=True, decided=1.0, **arms):
    r = {"case": case, "set": which, "verdict": "done", "closed": closed, "decided": decided, "def": arm(), "grid": arm(), "rec": arm()}
    r.update(arms)
    return r


def canaries():
    return [row("canary-wall", "canary", **{"def": arm(path="PassThrough"), "grid": arm(marked=True, parts_lost=1)}),
            row("canary-soup", "canary", closed=False, **{"def": arm(vis_lost=0.06), "rec": arm(path="ExactResolve", recovered=True)})]


class Tests(unittest.TestCase):
    def test_judged(self):
        self.assertTrue(ls.judged(row(), "def"))
        self.assertFalse(ls.judged(row(grid=arm(agree=0.98)), "grid"))
        self.assertFalse(ls.judged(row(grid=arm(parts_lost=1)), "grid"))
        self.assertIsNone(ls.judged(row(decided=0.9), "def"))
        self.assertTrue(ls.judged(row(decided=0.9, closed=False), "def"))
        self.assertIsNone(ls.judged(row(**{"def": arm(apply=False)}), "def"))

    def test_worse(self):
        self.assertFalse(ls.worse(arm(vis_lost=0.1), arm(recovered=True)))
        self.assertTrue(ls.worse(arm(), arm(vis_lost=0.02)))
        self.assertTrue(ls.worse(arm(), arm(invented=0.06)))
        self.assertTrue(ls.worse(arm(), arm(agree=0.9)))
        self.assertTrue(ls.worse(arm(), arm(apply=False)))
        self.assertFalse(ls.worse(arm(apply=False), arm(apply=False)))

    def test_upper(self):
        self.assertAlmostEqual(ls.upper(0, 200), 1 - 0.05 ** (1 / 200), 6)
        self.assertAlmostEqual(ls.upper(0, 9), 0.2831, 3)
        self.assertAlmostEqual(ls.upper(2, 91), 0.0676, 3)
        self.assertEqual(ls.upper(3, 3), 1.0)

    def test_canaries(self):
        self.assertTrue(ls.canaries_ok(canaries()))
        self.assertFalse(ls.canaries_ok(canaries()[:1]))
        for i, a, k, v in ((0, "grid", "marked", False), (0, "def", "marked", True), (1, "rec", "recovered", False), (1, "def", "vis_lost", 0)):
            c = canaries()
            c[i][a][k] = v
            self.assertFalse(ls.canaries_ok(c))

    def test_plan_and_summary(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "c.jsonl")
            ls.plan(p, "web", 4, 1201, 0, 1, 2)
            cases = [json.loads(l) for l in open(p)]
            self.assertEqual([c["set"] for c in cases], ["canary", "canary", "web", "web"])
            ls.plan(p, "thingi", 3, 1, 200000, 0, 1)
            self.assertEqual(len(open(p).readlines()), 5)
            with open(p, "w") as f:
                for r in canaries() + [row(), row("b", rec=arm(recovered=True), **{"def": arm(vis_lost=0.2, marked=True)}), {"case": "c", "set": "web", "verdict": "timeout"}]:
                    f.write(json.dumps(r) + "\n")
            self.assertTrue(ls.summary([p]))


if __name__ == "__main__":
    unittest.main()
