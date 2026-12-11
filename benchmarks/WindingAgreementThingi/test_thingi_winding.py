# python3 benchmarks/WindingAgreementThingi/test_thingi_winding.py: the planning and the summary of thingi_winding.py (no network, no dotnet)
import contextlib, io, json, os, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import thingi_winding as t

class Plan(unittest.TestCase):
    def cases(self, **kw):
        a = dict(sets=["clean", "selfint"], count=20, max_tris=100000, min_tris=12, points=100, shard=0, shards=1)
        a.update(kw)
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            t.plan(os.path.join(d, "c.jsonl"), **a)
            return t.load_cases(os.path.join(d, "c.jsonl"))

    def test_prefix_does_not_depend_on_count(self):
        ids = lambda cs: [c["case"] for c in cs if c["set"] == "selfint"]
        self.assertEqual(ids(self.cases(count=10)), ids(self.cases(count=20))[:10])

    def test_both_sets_and_unique_cases(self):
        cs = self.cases(count=5)
        self.assertEqual(len(cs), 10)
        self.assertEqual(len({c["case"] for c in cs}), 10)

    def test_shards_partition_the_models(self):
        whole = {c["case"] for c in self.cases()}
        parts = [{c["case"] for c in self.cases(shard=i, shards=3)} for i in range(3)]
        self.assertEqual(set().union(*parts), whole)
        self.assertEqual(sum(len(p) for p in parts), len(whole))

    def test_max_tris_is_respected(self):
        self.assertTrue(all(c["tris"] <= 500 for c in self.cases(max_tris=500)))

class Summary(unittest.TestCase):
    def rows(self):
        b = lambda beta, cls, bin, n, mis, clear: {"cls": cls, "beta": beta, "bin": bin, "n": n, "mis": mis, "clear": clear, "max_err": 0.05}
        return [
            {"case": "clean-1", "set": "clean", "id": "1", "tris": 100, "closed": True, "verdict": "ok", "exact_ms": 5, "fast_ms": 2,
             "bins": [b(1.5, "near", 0, 100, 3, 2), b(1.5, "near", 5, 100, 0, 0)], "worst": [{"cls": "near", "dist": 1e-6, "exact": 1.0, "fast": 0.4, "beta": 1.5}]},
            {"case": "selfint-2", "set": "selfint", "id": "2", "tris": 100, "closed": False, "verdict": "timeout"},
        ]

    def run_summary(self, paths):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            t.summary(paths)
        return buf.getvalue()

    def test_rates_and_missing_cases(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "r.jsonl")
            with open(p, "w") as f:
                f.write("".join(json.dumps(r) + "\n" for r in self.rows()))
            out = self.run_summary([p])
        self.assertIn("| 1.5 | near | <1e-5 | 100 | 3 | 3.000 | 2 | 2.000 | 1 | 0.05 |", out)
        self.assertIn("| selfint | 2 | 100 | timeout |", out)

    def test_rows_are_read_from_a_job_log(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "job.log")
            with open(p, "w") as f:
                f.write("noise\n" + "".join("2026-12-11T10:00:00.000Z row| " + json.dumps(r) + "\n" for r in self.rows()) + "row| {broken\n")
            self.assertEqual(len(t.load_rows([p])), 2)

if __name__ == "__main__":
    unittest.main()
