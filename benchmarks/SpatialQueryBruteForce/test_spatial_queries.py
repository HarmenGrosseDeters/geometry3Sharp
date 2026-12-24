# python3 benchmarks/SpatialQueryBruteForce/test_spatial_queries.py: the planning and the canary check of spatial_queries.py (no network, no dotnet)
import contextlib, io, json, os, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import spatial_queries as s

class Plan(unittest.TestCase):
    def cases(self, **kw):
        a = dict(sets=["clean", "selfint"], count=20, max_tris=300000, queries=200, shard=0, shards=1)
        a.update(kw)
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            s.plan(os.path.join(d, "c.jsonl"), **a)
            return s.load_cases(os.path.join(d, "c.jsonl"))

    def test_canaries_lead_every_shard(self):
        for i in range(3):
            self.assertEqual([c["case"] for c in self.cases(shard=i, shards=3)][:2], list(s.CANARIES))

    def test_shards_partition_the_models(self):
        models = lambda cs: [c["id"] for c in cs if c["set"] != "canary"]
        parts = sum((models(self.cases(shard=i, shards=3)) for i in range(3)), [])
        self.assertEqual(sorted(parts), sorted(models(self.cases())))
        self.assertEqual(len(set(parts)), 40)

    def test_max_tris_is_respected(self):
        self.assertTrue(all(c["tris"] <= 500 for c in self.cases(max_tris=500) if c["set"] != "canary"))

class Canary(unittest.TestCase):
    def rows(self, plain_bad=0, plant_bad=3):
        kinds = lambda bad: {f"k{i}": {"n": 5, "bad": bad} for i in range(s.KINDS)}
        row = lambda case, bad: {"case": case, "set": "canary", "verdict": "ok", "tris": s.CANARY_TRIS, "truncated": False, "kinds": kinds(bad)}
        return [row("canary", plain_bad), row("canary-plant", plant_bad)]

    def test_good_canaries(self):
        self.assertEqual(s.canary_faults(self.rows()), [])

    def test_disagreement_on_the_sphere_is_a_fault(self):
        self.assertEqual(len(s.canary_faults(self.rows(plain_bad=1))), 1)

    def test_damage_not_seen_is_a_fault(self):
        self.assertEqual(len(s.canary_faults(self.rows(plant_bad=0))), 1)

    def test_missing_canary_is_a_fault(self):
        self.assertEqual(len(s.canary_faults(self.rows()[:1])), 1)

if __name__ == "__main__":
    unittest.main()
