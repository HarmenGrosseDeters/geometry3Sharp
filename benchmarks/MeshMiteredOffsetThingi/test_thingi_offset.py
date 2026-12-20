# python3 benchmarks/MeshMiteredOffsetThingi/test_thingi_offset.py: the planning and the summary of thingi_offset.py (no network, no dotnet)
import contextlib, io, json, os, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import thingi_offset as t

class Plan(unittest.TestCase):
    def cases(self, **kw):
        a = dict(count=20, max_tris=20000, min_tris=12, fractions=["0.01", "0.05"], modes=["Outward", "Inward"], shard=0, shards=1)
        a.update(kw)
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            t.plan(os.path.join(d, "c.jsonl"), **a)
            return t.load_cases(os.path.join(d, "c.jsonl"))

    def test_prefix_does_not_depend_on_count(self):
        ids = lambda cs: list(dict.fromkeys(c["id"] for c in cs))
        self.assertEqual(ids(self.cases(count=10)), ids(self.cases(count=20))[:10])

    def test_every_mode_and_fraction_per_model(self):
        cs = self.cases(count=5)
        self.assertEqual(len(cs), 5 * 2 * 2)
        self.assertEqual(len({c["case"] for c in cs}), len(cs))

    def test_shards_partition_the_models(self):
        whole = {c["case"] for c in self.cases()}
        parts = [{c["case"] for c in self.cases(shard=i, shards=3)} for i in range(3)]
        self.assertEqual(set().union(*parts), whole)
        self.assertEqual(sum(len(p) for p in parts), len(whole))

    def test_named_ids_replace_the_sample(self):
        cs = self.cases(ids=["137707", "5", "137707"], count=1, max_tris=12)
        self.assertEqual([c["id"] for c in cs], ["137707"] * 4 + ["5"] * 4)

    def test_variants_multiply_the_cases_and_name_the_order(self):
        cs = self.cases(ids=["5"], variants=[("master", 0), ("B", 0), ("B", 1)], modes=["Outward"], fractions=["0.02"])
        self.assertEqual([c["case"] for c in cs], ["5-Outward-0.02-master-p0", "5-Outward-0.02-B-p0", "5-Outward-0.02-B-p1"])
        self.assertEqual([(c["variant"], c["perm"]) for c in cs], [("master", 0), ("B", 0), ("B", 1)])

    def test_max_tris_is_respected(self):
        self.assertTrue(all(c["tris"] <= 500 for c in self.cases(max_tris=500)))

    def test_sample_csv_strata_and_doublesided(self):
        with tempfile.TemporaryDirectory() as d:
            sc = os.path.join(d, "s.csv")
            with open(sc, "w") as f:
                f.write("file_id,path,stratum\n10,raw_meshes/10.stl,clean\n20,raw_meshes/20.stl,open_or_nonmanifold\n20,raw_meshes/20.stl,open_or_nonmanifold\n30,raw_meshes/30.stl,open_or_nonmanifold\n")
            cs = self.cases(count=2, sample_csv=sc, strata=["open_or_nonmanifold"], modes=["DoubleSided"], fractions=["0.01"])
            self.assertEqual([c["id"] for c in cs], ["20", "30"])
            self.assertTrue(all(c["mode"] == "DoubleSided" and c["stratum"] == "open_or_nonmanifold" for c in cs))

class Summary(unittest.TestCase):
    def test_classes_and_rates(self):
        rows = [
            {"case": "1-Outward-0.02", "id": "1", "mode": "Outward", "fraction": 0.02, "tris": 100, "verdict": "ok", "status": "Success", "ms": 10, "canonical": True, "variant": "master", "perm": 0},
            {"case": "2-Outward-0.02", "id": "2", "mode": "Outward", "fraction": 0.02, "tris": 100, "verdict": "oracle-fail", "status": "Success", "ms": 25000, "oracle": "3 violations at 0.91d", "canonical": True, "variant": "master", "perm": 0},
            {"case": "3-Outward-0.02", "id": "3", "mode": "Outward", "fraction": 0.02, "tris": 100, "verdict": "refused", "status": "Failed", "ms": 30, "error": "thin blade 12", "canonical": False, "variant": "master", "perm": 0},
            {"case": "4-Outward-0.02", "id": "4", "mode": "Outward", "fraction": 0.02, "tris": 100, "verdict": "timeout"},
            {"case": "5-Outward-0.02", "id": "5", "mode": "Outward", "fraction": 0.02, "tris": 100, "verdict": "empty", "status": "Empty", "ms": 1, "canonical": True, "variant": "master", "perm": 0},
        ]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "o.jsonl")
            with open(p, "w") as f:
                f.write("".join(json.dumps(r) + "\n" for r in rows + rows[:1]))      # (a duplicate case counts once)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                t.summary([p])
        s = out.getvalue()
        self.assertIn("(5 cases, 5 models)", s)
        self.assertIn("| Outward | 0.02 | 5 | 1 | 1 | 1 | 1 | 1 | 25.0 | 25.0 | 25.0 |", s)    # rates over the 4 cases that are not empty
        self.assertIn("| Outward | 0.02 | 75.0 | 2 | 25000 | 3 | 1 | 1 |", s)                   # non-refused 3/4, >=20s=2 (25000 + timeout), max=25000, canonical counts
        self.assertIn("### Cases >= 20 s", s)
        self.assertIn("oracle-fail / Success / # violations at #d", s)                           # numbers are masked: classes group
        self.assertEqual(s.count("| 1 | 100 |"), 0)                                              # an ok case is not listed

    def test_variant_rows_give_failures_over_the_orders(self):
        def row(v, p, verdict):
            return {"case": f"1-Outward-0.02-{v}-p{p}", "id": "1", "mode": "Outward", "fraction": 0.02, "tris": 10, "variant": v, "perm": p, "verdict": verdict, "status": "Success" if verdict == "ok" else "Failed"}
        rows = [row("master", 0, "refused"), row("master", 1, "ok"), row("master", 2, "refused"), row("B", 0, "ok"), row("B", 1, "ok"), row("B", 2, "refused")]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "o.jsonl")
            with open(p, "w") as f:
                f.write("".join(json.dumps(r) + "\n" for r in rows))
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(t.summary([p]), 0)
        s = out.getvalue()
        self.assertIn("| B | 3 | 2 | 1 | 33.3 |", s)
        self.assertIn("| master | 3 | 1 | 2 | 66.7 |", s)
        self.assertIn("| 1 | Outward | 0.02 | 1/3 | 2/3 |", s)        # B, master (columns sorted by name)

    def test_repair_failed_counted_as_refused(self):
        rows = [
            {"case": "1-Outward-0.02", "id": "1", "mode": "Outward", "fraction": 0.02, "tris": 100, "verdict": "ok", "status": "Success", "ms": 10, "canonical": True, "variant": "master", "perm": 0},
            {"case": "2-Outward-0.02", "id": "2", "mode": "Outward", "fraction": 0.02, "tris": 100, "verdict": "repair-failed", "rep_repair_ms": 22000, "error": "repair failed", "canonical": True, "variant": "master", "perm": 0},
        ]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "o.jsonl")
            with open(p, "w") as f:
                f.write("".join(json.dumps(r) + "\n" for r in rows))
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                t.summary([p])
        s = out.getvalue()
        self.assertIn("| Outward | 0.02 | 2 | 1 | 0 | 0 | 1 | 0 | 0.0 | 50.0 | 0.0 |", s)
        self.assertIn("| Outward | 0.02 | 50.0 | 1 | 10 | 2 | 0 | 0 |", s)
        self.assertNotIn("unknown verdict", s)
        self.assertIn("| 2 | 100 | Outward | 0.02 | repair-failed |  | 22000 |", s)

    def test_extra_bare_flag_parses(self):
        seen = []
        orig_run = t.run
        orig_argv = sys.argv
        try:
            t.run = lambda cases, d, out, timeout, tool, extra_args=(): seen.append(list(extra_args))
            sys.argv = ["thingi_offset.py", "run", "c.jsonl", "d", "o.jsonl", "--extra=--repair-first"]
            t.main()
            sys.argv = ["thingi_offset.py", "run", "c.jsonl", "d", "o.jsonl", "--extra="]
            t.main()
        finally:
            t.run = orig_run
            sys.argv = orig_argv
        self.assertEqual(seen, [["--repair-first"], []])

class Log(unittest.TestCase):
    def test_rows_are_read_from_a_job_log(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "job.log")
            r = {"case": "1-Outward-0.02", "id": "1", "mode": "Outward", "fraction": 0.02, "tris": 5, "verdict": "ok"}
            with open(p, "w") as f:
                f.write("2026-12-11T08:00:00.000Z 1-Outward-0.02 ok Success 1.0s\n2026-12-11T08:00:00.001Z row| " + json.dumps(r) + "\n##[error]Process completed with exit code 143.\n")
            self.assertEqual(t.load_rows([p]), [r])
            with open(p, "a") as f:
                f.write("2026-12-11T08:00:01.000Z row| " + json.dumps(r)[:20])          # (cut in the middle of a row)
            self.assertEqual(t.load_rows([p]), [r])

if __name__ == "__main__":
    unittest.main()
