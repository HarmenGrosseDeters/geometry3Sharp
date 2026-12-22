import contextlib, io, json, os, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lost_surface as ls


def arm(**k):
    a = {"ms": 1, "apply": True, "path": "Solidify", "marked": False, "share": 0, "vis_lost": 0.0, "vis_lost_out": 0.0, "invented": 0.0, "agree": 1.0, "parts": 1, "parts_lost": 0}
    a.update(k)
    return a


def row(case="a", which="web", closed=True, decided=1.0, **arms):
    r = {"case": case, "id": case, "n": 0, "of": 1, "set": which, "verdict": "done", "closed": closed, "decided": decided, "def": arm(), "grid": arm()}
    r.update(arms)
    return r


def canaries():
    return [row("canary-wall", "canary", **{"def": arm(path="PassThrough"), "grid": arm(marked=True, parts_lost=1)}),
            row("canary-soup", "canary", closed=False, **{"def": arm(vis_lost=0.06)}),
            row("canary-tube", "canary", **{"def": arm(marked=True, share=0.507, vis_lost=0.4, vis_lost_out=0.4)}),
            row("canary-part", "canary", closed=False, **{"def": arm(path="Planted", vis_lost_out=0.006, parts_lost=1, **ls.PLANTED)})]


class Tests(unittest.TestCase):
    def test_judged(self):
        self.assertTrue(ls.judged(row(), "def"))
        self.assertFalse(ls.judged(row(grid=arm(agree=0.98)), "grid"))
        self.assertFalse(ls.judged(row(grid=arm(parts_lost=1)), "grid"))
        self.assertIsNone(ls.judged(row(decided=0.9), "def"))
        self.assertTrue(ls.judged(row(decided=0.9, closed=False), "def"))
        self.assertIsNone(ls.judged(row(**{"def": arm(apply=False)}), "def"))

    def test_upper(self):
        self.assertAlmostEqual(ls.upper(0, 200), 1 - 0.05 ** (1 / 200), 6)
        self.assertAlmostEqual(ls.upper(0, 9), 0.2831, 3)
        self.assertAlmostEqual(ls.upper(2, 91), 0.0676, 3)
        self.assertEqual(ls.upper(3, 3), 1.0)

    def test_canaries(self):
        self.assertTrue(ls.canaries_ok(canaries()))
        self.assertFalse(ls.canaries_ok(canaries()[:1]))
        for i, a, k, v in ((0, "grid", "marked", False), (0, "def", "marked", True), (1, "def", "marked", True), (1, "def", "vis_lost", 0),
                           (1, "def", "vis_lost_out", 0.03), (2, "def", "marked", False), (2, "def", "share", 0.2), (2, "def", "vis_lost_out", 0),
                           (3, "def", "parts_lost", 0), (3, "def", "parts", 0),
                           (3, "def", "beside_sheet", "0 of 0, 0"), (3, "def", "beside_sheet_kept", "1 of 1, 0"), (3, "def", "tiny", "0 of 0, 0"), (3, "def", "hollow_kept", "1 of 2, 0"), (3, "def", "far_apart", "0 open"), (3, "def", "left_out", "1 judged, 0 thin, 2 hollow, 1 joined"), (3, "def", "hollow_open", "1 of 1, 0"), (3, "def", "left_40", "0 of 1, 0"), (3, "def", "left_60", "1 of 1, 0")):
            c = canaries()
            c[i][a][k] = v
            self.assertFalse(ls.canaries_ok(c))
            self.assertFalse(ls.canaries_ok(c + canaries()))     # (a wrong part is not hidden by a right one)
            self.assertFalse(ls.canaries_ok(canaries() + c))

    def test_plan_and_summary(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "c.jsonl")
            ls.plan(p, "web", 4, 1201, 0, 1, 2)
            cases = [json.loads(l) for l in open(p)]
            self.assertEqual([c["set"] for c in cases], ["canary"] * 4 + ["web", "web"])
            ls.plan(p, "thingi", 3, 1, 200000, 0, 1)
            self.assertEqual(len(open(p).readlines()), 7)
            ls.plan(p, "both", 3, 1201, 200000, 0, 1)
            cases = [json.loads(l) for l in open(p)]
            self.assertEqual([c["set"] for c in cases], ["canary"] * 4 + ["thingi", "web"] * 3)
            self.assertEqual([c["id"] for c in cases[:4]], ls.CANARIES)
            with open(p, "w") as f:
                for r in canaries() + [row(), row("b", **{"def": arm(vis_lost=0.2, marked=True)}), {"case": "c", "id": "c", "n": 0, "of": 1, "set": "web", "verdict": "timeout"}]:
                    f.write(json.dumps(r) + "\n")
            self.assertTrue(ls.summary([p]))

    def test_losses_not_marked(self):
        rows = [row("quiet", **{"def": arm(vis_lost=0.2, vis_lost_out=0.2)}), row("told", **{"def": arm(vis_lost_out=0.2, marked=True)}), row("covered", **{"def": arm(vis_lost=0.2)}),
                row("part", **{"def": arm(parts_lost=1, open_lost=1, parts_thin=2)}), row("small", **{"def": arm(parts_lost=1, marked=True, vis_lost_out=None)}), row("false", **{"def": arm(marked=True, vis_lost_out=0.005)}), row("near", **{"def": arm(vis_lost_out=0.015)}), row("refused", **{"def": arm(apply=False, vis_lost_out=0.2)})]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "r.jsonl")
            with open(p, "w") as f:
                f.writelines(json.dumps(r) + "\n" for r in canaries() + rows)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                ls.summary([p])
        self.assertIn("all marked successful results: 3, with nothing gone: 1", out.getvalue())
        self.assertIn("lost surface or a part: 4, not marked: 2 (1 of them lost at most 1 %", out.getvalue())
        self.assertIn("at most 1 % of the visible surface: 1 ['small']", out.getvalue())
        self.assertIn("lost an open part: 1, not marked: 1", out.getvalue())
        self.assertIn("not judged: 2 thin-walled shells, 0 flat", out.getvalue())
        self.assertIn("left out or judged together: 1 of 8, of these with nothing gone by the judge: 0", out.getvalue())
        self.assertEqual([l.split()[3] for l in out.getvalue().splitlines() if l.startswith("- not marked")], ["quiet", "part", "near"])
        self.assertIn("surface gone: 1, not marked: 1", out.getvalue())

    def test_missing_rows_are_no_verdict(self):
        rows = [row(f"m{n}") for n in range(70)]
        for n, r in enumerate(rows):
            r["n"], r["of"] = n, 72
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "r.jsonl")
            for keep, ok in ((rows, False), (rows + [dict(row(), n=70, of=72), dict(row(), n=71, of=72)], True)):
                with open(p, "w") as f:
                    f.writelines(json.dumps(r) + "\n" for r in canaries() + keep)
                out = io.StringIO()
                with contextlib.redirect_stdout(out):
                    self.assertEqual(ls.summary([p]), ok)
                self.assertEqual("INCOMPLETE" in out.getvalue(), not ok)

    def test_a_web_file_that_cannot_be_read_is_not_fetched(self):
        c = {"case": "w", "id": "w", "path": "w.glb", "set": "web", "n": 0, "of": 1}
        old, sleep = ls.urllib.request.urlopen, ls.time.sleep
        try:
            ls.time.sleep = lambda s: None
            for error in (ls.urllib.error.URLError("planted"), TimeoutError(), ls.http.client.IncompleteRead(b"")):
                def fail(*a, **k): raise error
                ls.urllib.request.urlopen = fail
                with tempfile.TemporaryDirectory() as d:
                    p = os.path.join(d, "c.jsonl")
                    with open(p, "w") as f:
                        f.write(json.dumps(c) + "\n")
                    ls.fetch(d, p)
                    self.assertEqual(ls.measure(c, d, 1, "")["verdict"], "not fetched")
        finally:
            ls.urllib.request.urlopen, ls.time.sleep = old, sleep

    def test_nothing_gone(self):
        self.assertTrue(ls.nothing_gone(row(**{"def": arm(agree=0.5, vis_lost_out=0.01)})))      # (a wrong volume can keep the surface)
        self.assertFalse(ls.nothing_gone(row(**{"def": arm(vis_lost_out=0.011)})))
        self.assertFalse(ls.nothing_gone(row(**{"def": arm(parts_lost=1)})))
        self.assertFalse(ls.nothing_gone(row(**{"def": arm(apply=False)})))

    def test_files_of_trials_are_left_out(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "c.jsonl")
            ls.plan(p, "both", 60, 1201, 200000, 0, 1)
            cases = [json.loads(l) for l in open(p)][len(ls.CANARIES):]
        self.assertEqual((len(cases), len({c["id"] for c in cases})), (120, 120))
        self.assertFalse(ls.USED & {c["case"] for c in cases})
        self.assertEqual(len(ls.USED), 16)
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "t.jsonl")
            ls.plan(p, "both", 2, 1201, 200000, 0, 1, True)
            trial = [json.loads(l)["case"] for l in open(p)][len(ls.CANARIES):]
        self.assertEqual(len(trial), 4)
        self.assertLessEqual(set(trial), ls.USED)

    def test_jobs(self):
        self.assertEqual([ls.jobs_for(c, m) for c, m in ((28, 40), (28, 9), (28, 0), (4, 16), (12, 64), (64, 25))], [6, 2, 1, 1, 2, 7])
        self.assertGreater(ls.free_memory_gb(), 0)

    def test_first_60_in_the_order_of_the_list(self):
        rows = [row(f"m{n}", **{"def": arm(marked=n >= 60)}) for n in range(70)]
        for n, r in enumerate(rows):
            r["n"], r["of"] = n, 70
        with tempfile.TemporaryDirectory() as d:
            parts = [os.path.join(d, f"{i}.jsonl") for i in range(2)]
            for i, p in enumerate(parts):
                with open(p, "w") as f:
                    f.writelines(json.dumps(r) + "\n" for r in canaries() + rows[i::2])
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertTrue(ls.summary(parts[::-1]))
            self.assertIn("first 60 results with nothing gone: 0 marked, at most 4.9%", out.getvalue())


if __name__ == "__main__":
    unittest.main()
