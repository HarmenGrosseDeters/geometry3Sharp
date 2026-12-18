# python3 benchmarks/RealDataModulesThingi/test_thingi_modules.py: the planning and the summary of thingi_modules.py (no network, no dotnet)
import contextlib, io, json, os, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import thingi_modules as t

class Plan(unittest.TestCase):
    def cases(self, **kw):
        a = dict(modules=list(t.MODULES), count=0, max_tris=t.DEFAULT_MAX_TRIS, shard=0, shards=1)
        a.update(kw)
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            t.plan(os.path.join(d, "c.jsonl"), **a)
            return t.load_cases(os.path.join(d, "c.jsonl"))

    def test_prefix_does_not_depend_on_count(self):
        ids = lambda cs: [c["id"] for c in cs if c["module"] == "tpms"]
        self.assertEqual(ids(self.cases(count=10)), ids(self.cases(count=25))[:len(ids(self.cases(count=10)))])

    def test_default_modules_exclude_the_second_set(self):
        self.assertEqual(t.DEFAULT_MODULES, ("geodesic", "arap", "biharmonic", "holefill", "tpms"))
        for m in ("remesh", "contour", "slice2d"):
            self.assertIn(m, t.MODULES); self.assertNotIn(m, t.DEFAULT_MODULES); self.assertIn(m, t.METRICS); self.assertIn(m, t.MODULE_CAP)

    def test_every_module_has_metrics_and_a_cap(self):
        # (a module without METRICS fails the summary job with a KeyError after the whole measure run, #3010)
        for m in t.MODULES:
            self.assertIn(m, t.METRICS, m); self.assertIn(m, t.MODULE_CAP, m)

    def test_module_caps(self):
        for c in self.cases():
            self.assertLessEqual(c["tris"], t.MODULE_CAP[c["module"]])
            self.assertLessEqual(c["tris"], t.DEFAULT_MAX_TRIS)

    def test_ids_in_order_and_unknown_rejected(self):
        k = [i for i, _ in t.tp.read_clean()][:2]
        cs = self.cases(ids=k, modules=["arap"], max_tris=10**9)
        self.assertEqual([c["id"] for c in cs], [x for x in k if x in {c["id"] for c in cs}])
        with self.assertRaises(SystemExit), contextlib.redirect_stdout(io.StringIO()):
            self.cases(ids=["1"])

    def test_shards_partition(self):
        whole = {c["case"] for c in self.cases()}
        parts = [{c["case"] for c in self.cases(shard=i, shards=7)} for i in range(7)]
        self.assertEqual(set().union(*parts), whole)
        self.assertEqual(sum(len(p) for p in parts), len(whole))

class Run(unittest.TestCase):
    def test_deadline_and_missing_model_become_rows(self):
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            c = os.path.join(d, "c.jsonl")
            with open(c, "w") as f:
                f.write(json.dumps({"case": "1-arap", "id": "1", "module": "arap", "tris": 5}) + "\n")
            os.makedirs(os.path.join(d, "meshes"))
            t.run(c, d, os.path.join(d, "late.jsonl"), 10, 5, "none.dll", deadline_s=-1)
            t.run(c, d, os.path.join(d, "miss.jsonl"), 10, 5, "none.dll")
            self.assertEqual(t.load_rows([os.path.join(d, "late.jsonl")])[0]["verdict"], "not run")
            self.assertEqual(t.load_rows([os.path.join(d, "miss.jsonl")])[0]["verdict"], "load-failed")

class Summary(unittest.TestCase):
    def test_counts_classes_and_dedups(self):
        rows = [
            {"case": "1-arap", "id": "1", "module": "arap", "tris_in": 10, "verdict": "defects", "defects": {"not_deterministic": 1.0}, "translation_err_over_diag": 1e-12},
            {"case": "2-arap", "id": "2", "module": "arap", "tris_in": 20, "verdict": "ok", "defects": {}, "translation_err_over_diag": 2e-12},
            {"case": "2-arap", "id": "2", "module": "arap", "tris_in": 20, "verdict": "ok", "defects": {}},
            {"case": "3-tpms", "id": "3", "module": "tpms", "tris_in": 30, "verdict": "refused", "refused": "gyroid_sheet: NotResolved", "defects": {}},
        ]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "r.jsonl")
            with open(p, "w") as f:
                f.write("log prefix row| " + json.dumps(rows[0]) + "\n")
                for r in rows[1:]:
                    f.write(json.dumps(r) + "\n")
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(t.summary([p]), 0)
        s = out.getvalue()
        self.assertIn("3 cases", s)
        self.assertIn("| not_deterministic | 1 | 50.0 % |", s)
        self.assertIn("NotResolved", s)
        self.assertIn("| translation_err_over_diag | 2 |", s)

if __name__ == "__main__":
    unittest.main()
