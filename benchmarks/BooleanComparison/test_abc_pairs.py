"""Tests of the abc-pairs class: the pair list (determinism, prefixes, the three classes), the job plan, the manifest, the summary and the
pairs end to end on procedural meshes. No ABC file is needed or fetched; the meshes are written here.
The end-to-end tests need the built tool (benchmarks/BooleanComparison/bin/Release/net10.0 or BOOLCMP_TOOL).
Run: python3 -m unittest discover -s benchmarks/BooleanComparison -p 'test_abc_pairs.py' -v
"""
import contextlib, io, json, math, os, shutil, sys, tempfile, unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "data"))
DLL = os.environ.get("BOOLCMP_TOOL", os.path.join(HERE, "bin/Release/net10.0/BooleanComparison.dll"))
os.environ["BOOLCMP_TOOL"] = DLL
import abc_pairs as ap
import thingi_contact as tc
import thingi_pairs as tp
from test_thingi_pairs import write_off, cube, sphere

MODELS = [f"{i:08d}" for i in range(2, 60, 3)]

def quiet(f, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return f(*a, **k)

class PairListTests(unittest.TestCase):
    def test_deterministic_and_a_prefix_per_class(self):
        small = {k: ap.kind_rows(MODELS, k, 10) for k in ap.CLASSES}
        large = {k: ap.kind_rows(MODELS, k, 40) for k in ap.CLASSES}
        for k in ap.CLASSES:
            self.assertEqual(small[k], large[k][:10], k)
            self.assertEqual(small[k], ap.kind_rows(MODELS, k, 10), k)
        # the classes draw from their own streams: the generic rows do not depend on how many contact rows there are
        with tempfile.TemporaryDirectory() as d:
            clean = [(m, 1000) for m in MODELS]
            r1 = ap.generate(clean, os.path.join(d, "a.csv"), {"generic": 5, "contact": 3, "self": 2})
            r2 = ap.generate(clean, os.path.join(d, "b.csv"), {"generic": 5, "contact": 9, "self": 2})
            self.assertEqual([r for r in r1 if r[1] == "generic"], [r for r in r2 if r[1] == "generic"])
            self.assertEqual([r for r in r1 if r[1] == "self"], [r for r in r2 if r[1] == "self"])
            ap.generate(clean, os.path.join(d, "c.csv"), {"generic": 5, "contact": 3, "self": 2})
            with open(os.path.join(d, "a.csv")) as fa, open(os.path.join(d, "c.csv")) as fc:
                self.assertEqual(fa.read(), fc.read())

    def test_generic_rows_pair_two_models_with_a_unit_rotation_and_a_translation_in_the_box(self):
        for r in ap.kind_rows(MODELS, "generic", 200):
            self.assertNotEqual(r[2], r[3])
            q = [float(x) for x in r[8:12]]
            t = [float(x) for x in r[12:15]]
            self.assertAlmostEqual(sum(x * x for x in q), 1.0, places=9)
            self.assertTrue(all(-0.5 <= x < 0.5 for x in t), t)
            self.assertEqual(r[4:8], [""] * 4)

    def test_contact_rows_cover_every_placement_and_copy_a_for_the_same_model_ones(self):
        rows = ap.kind_rows(MODELS, "contact", 300)
        self.assertEqual({r[4] for r in rows}, set(tc.VARIANTS))
        for r in rows:
            self.assertEqual(r[2] == r[3], r[4] in tc.SAME_MODEL, r)
            self.assertIn(r[5], (0, 1, 2))
            self.assertIn(r[6], (1, -1))
            self.assertTrue(0 <= r[7] < tc.PARAMS[r[4]])
        self.assertEqual({(r[5], r[6]) for r in rows}, {(a, s) for a in (0, 1, 2) for s in (1, -1)})

    def test_self_rows_rotate_a_copy_of_a_by_a_small_angle_without_translation(self):
        angles = []
        for r in ap.kind_rows(MODELS, "self", 300):
            self.assertEqual(r[2], r[3])
            q = [float(x) for x in r[8:12]]
            self.assertAlmostEqual(sum(x * x for x in q), 1.0, places=12)
            angles.append(2 * math.acos(min(1.0, q[3])))
            self.assertEqual(r[12:15], ["0", "0", "0"])
        lo, hi = ap.SELF_ANGLE
        self.assertTrue(all(lo * 0.99 <= a <= hi * 1.01 for a in angles), (min(angles), max(angles)))
        # log-uniform: about as many below the geometric middle as above
        mid = math.sqrt(lo * hi)
        below = sum(1 for a in angles if a < mid)
        self.assertTrue(100 <= below <= 200, below)

    def test_too_few_clean_models_in_range_stop_the_generation(self):
        with tempfile.TemporaryDirectory() as d, self.assertRaises(SystemExit):
            ap.generate([("a", 1000), ("b", 10)], os.path.join(d, "p.csv"))

    def test_models_outside_the_triangle_range_are_not_drawn(self):
        with tempfile.TemporaryDirectory() as d:
            rows = ap.generate([("big", 10 ** 6), ("x", 1000), ("y", 2000)], os.path.join(d, "p.csv"), {"generic": 20, "contact": 20, "self": 20})
        self.assertNotIn("big", {m for r in rows for m in r[2:4]})

class PlanAndManifestTests(unittest.TestCase):
    def test_plan_covers_the_list_in_shards(self):
        jobs = ap.plan(160, 75)["include"]
        self.assertEqual([(j["id"], j["lo"], j["hi"]) for j in jobs], [("pairs-0", 0, 75), ("pairs-1", 75, 150), ("pairs-2", 150, 160)])
        self.assertEqual([j["id"] for j in ap.plan(160, 75, "pairs-2")["include"]], ["pairs-2"])
        with self.assertRaises(ValueError):
            ap.plan(160, 75, "pairs-3")
        with self.assertRaises(ValueError):
            ap.plan(160, 0)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            ap.main(["plan", "--count", "10", "--shard", "4"])
        self.assertEqual([j["hi"] for j in json.loads(out.getvalue())["include"]], [4, 8, 10])

    def test_manifest_writes_the_cases_of_the_rows_of_the_shard(self):
        with tempfile.TemporaryDirectory() as d:
            os.makedirs(os.path.join(d, "meshes"))
            for m in MODELS:
                open(os.path.join(d, "meshes", m + ".off"), "w").close()
            quiet(ap.generate, [(m, 1000) for m in MODELS], os.path.join(d, "p.csv"), {"generic": 4, "contact": 4, "self": 4})
            rows = quiet(ap.cmd_manifest, d, os.path.join(d, "p.csv"), os.path.join(d, "c.jsonl"), 3, 9)
            with open(os.path.join(d, "c.jsonl")) as f:
                cases = [json.loads(l) for l in f]
        self.assertEqual(len(rows), 6)
        self.assertEqual([c["class"] for c in cases], ["abc-pairs-generic"] + ["abc-pairs-contact"] * 4 + ["abc-pairs-self"])
        g, c, s = cases[0], cases[1], cases[5]
        self.assertEqual(len(g["thingi_pair"]), 9)
        self.assertTrue(g["thingi_pair"][0].endswith(".off"))
        self.assertEqual(len(c["thingi_contact"]), 6)
        self.assertIn(c["thingi_contact"][2], tc.VARIANTS)
        self.assertTrue(c["name"].startswith("c0000_" + c["thingi_contact"][2] + "_"))
        self.assertEqual(s["thingi_pair"][0], s["thingi_pair"][1])
        self.assertEqual(len({x["name"] for x in cases}), 6)

class SummaryTests(unittest.TestCase):
    def row(self, cls, name, method="ours", reason="", status="ok", removed=None, ie=1e-15, ms=20):
        r = {"class": cls, "file": name, "method": method, "ie_error": ie, "diff_error": 0.0}
        for op in ap.OPS:
            r.update({f"{op}_status": status, f"{op}_clean_reason": reason, f"{op}_ms": ms, f"{op}_tris": 10})
            if removed is not None:
                r[f"{op}_removed_components"] = removed
        return r

    def run_summary(self, rows, cmd=None):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "r.jsonl")
            with open(path, "w") as f:
                f.writelines(json.dumps(x) + "\n" for x in rows)
                f.write('{"class": "abc-pairs-generic", "fi')         # a line cut off by a cancelled job
            out = io.StringIO()
            (cmd or ap.cmd_summary)([path], out)
        return out.getvalue()

    def test_lines_per_class_and_contact_placement_and_method(self):
        rows = [self.row("abc-pairs-generic", "g0000_a+b", removed=0), self.row("abc-pairs-generic", "g0001_c+d", reason="not closed", ie=3e-6, removed=2),
                self.row("abc-pairs-generic", "g0000_a+b", method="manifold"),
                self.row("abc-pairs-contact", "c0000_face-contact_a+b", removed=0), self.row("abc-pairs-contact", "c0001_ulp-shift-few_a+a", reason="empty", removed=1),
                self.row("abc-pairs-self", "s0000_a+a", status="timeout"),
                {"class": "abc-pairs-contact", "file": "c0002_mirror_e+e", "method": "export", "error": "RuntimeError('inexact transform: B')"},
                {"class": "thingi-pairs", "file": "p0000", "method": "ours"}]
        out = self.run_summary(rows)
        lines = [l.split("|") for l in out.splitlines() if l.startswith("| abc")]
        names = [(c[1].strip(), c[2].strip()) for c in lines]
        self.assertEqual(names, [("abc-pairs-generic", "manifold"), ("abc-pairs-generic", "ours"), ("abc-pairs-contact face-contact", "ours"),
                                 ("abc-pairs-contact ulp-shift-few", "ours"), ("abc-pairs-self", "ours")])
        g = lines[1]
        self.assertEqual([x.strip() for x in g[3:9]], ["2", "6", "6", "0", "0", "3"])
        self.assertIn("not closed 3", g[11])
        self.assertEqual(g[12].strip(), "3.00e-06")
        self.assertEqual(g[16].strip(), "6")                          # removed components of ours: 2 per operation of g0001
        self.assertEqual(lines[0][16].strip(), "–")
        u = lines[3]
        self.assertEqual(u[10].strip(), "3")                          # empty, but the rounding removed components: not "really empty"
        self.assertEqual(lines[4][7].strip(), "3")                    # the timeouts
        self.assertIn("abc-pairs-contact: inexact transform (1)", out)
        self.assertNotIn("thingi-pairs", out)

    def test_a_resumed_case_counts_once(self):
        rows = [self.row("abc-pairs-self", "s0000_a+a", status="timeout"), self.row("abc-pairs-self", "s0000_a+a")]
        line = [l.split("|") for l in self.run_summary(rows).splitlines() if l.startswith("| abc")][0]
        self.assertEqual([x.strip() for x in line[3:9]], ["1", "3", "3", "0", "0", "3"])

    def test_rows_are_compact_log_lines_with_the_fields_of_the_summary(self):
        rows = [self.row("abc-pairs-generic", "g0000_a+b", removed=1),
                {"class": "abc-pairs-contact", "file": "c0002_mirror_e+e", "method": "export", "error": "x" * 500}]
        lines = self.run_summary(rows, ap.cmd_rows).splitlines()
        self.assertEqual(len(lines), 2)
        self.assertTrue(all(l.startswith("ABCPAIR {") for l in lines))
        first = json.loads(lines[0][8:])
        self.assertEqual(first["union_removed_components"], 1)
        self.assertNotIn("input", first)
        self.assertEqual(len(json.loads(lines[1][8:])["error"]), 200)

@unittest.skipUnless(os.path.exists(DLL), "build benchmarks/BooleanComparison first")
class PairEndToEndTests(unittest.TestCase):
    """one pair of each class on procedural meshes, run by compare.py: placed, evaluated, clean"""
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp(prefix="abc_pairs_test_")
        os.makedirs(os.path.join(cls.tmp, "meshes"))
        write_off(os.path.join(cls.tmp, "meshes", "00000001.off"), *cube(-0.375, 0.375))
        write_off(os.path.join(cls.tmp, "meshes", "00000002.off"), *cube(0, 0.5))
        write_off(os.path.join(cls.tmp, "meshes", "00000003.off"), *sphere(0.5, 8))

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def run_rows(self, rows):
        import compare
        out = []
        for r in rows:
            row = dict(zip(ap.HEADER, [str(x) for x in r]))
            out += compare.process(ap.case(self.tmp, row), ["ours"], 120)
        return out

    def test_one_pair_of_each_class_is_placed_and_its_results_are_clean(self):
        rows = [["g0000", "generic", "00000001", "00000003", "", "", "", "", "0.1", "0.2", "0.3", "0.9", "0.1", "-0.2", "0.05"],
                ["c0000", "contact", "00000001", "00000002", "face-contact", 2, 1, 0] + [""] * 7,
                ["c0001", "contact", "00000001", "00000001", "mirror", 0, -1, 1] + [""] * 7,
                ["s0000", "self", "00000003", "00000003", "", "", "", ""] + [repr(x) for x in ap.small_rotation(tp.SplitMix64(5))] + ["0", "0", "0"]]
        results = self.run_rows(rows)
        self.assertEqual([r["method"] for r in results], ["ours"] * 4, results)
        self.assertEqual([r["class"] for r in results], ["abc-pairs-generic", "abc-pairs-contact", "abc-pairs-contact", "abc-pairs-self"])
        for r in results:
            for op in ap.OPS:
                self.assertEqual(r[f"{op}_status"], "ok", r)
                self.assertIn(r[f"{op}_clean_reason"], ("", "empty"), r)
                self.assertIsNotNone(ap.removed(r, op), r)
            # (the class tolerance of thingi-pairs: the self copy's nearly coincident surfaces leave a few 1e-9 of rounding drift)
            self.assertLess(max(r["ie_error"], r["diff_error"]), tp.TOL, r)
        # the face contact of two cubes: the union's volume is the sum, the intersection is empty
        c = results[1]
        self.assertEqual(c["intersection_clean_reason"], "empty")
        out = io.StringIO()
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "r.jsonl")
            with open(p, "w") as f:
                f.writelines(json.dumps(x) + "\n" for x in results)
            ap.cmd_summary([p], out)
        self.assertEqual(len([l for l in out.getvalue().splitlines() if l.startswith("| abc")]), 4)

if __name__ == "__main__":
    unittest.main()
