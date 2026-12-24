"""Tests of the thingi-pairs class: the generator (determinism, ranges, the committed lists) and the oracle (NotCleanReason,
volume identities) on procedural pairs with known volumes. No mesh files: the meshes are written here.
The integration tests need the built tool (benchmarks/BooleanComparison/bin/Release/net10.0 or BOOLCMP_TOOL).
Run: python3 -m unittest discover -s benchmarks/BooleanComparison -p 'test_thingi_pairs.py' -v
"""
import json, math, os, shutil, subprocess, sys, tempfile, unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "data"))
DLL = os.environ.get("BOOLCMP_TOOL", os.path.join(HERE, "bin/Release/net10.0/BooleanComparison.dll"))
os.environ["BOOLCMP_TOOL"] = DLL
import thingi_pairs as tp
import analyze

def read(path):
    with open(path, "rb") as f:
        return f.read()

class FetchRetryTests(unittest.TestCase):
    """Downloads survive a Hugging Face 429 (local server, no network): Retry-After is honoured, the file list is retried too,
    a 404 is not retried, the token is read from HF_TOKEN only if set."""

    def serve(self, plan):
        import http.server, threading
        seen = {"n": 0, "auth": []}
        class H(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                seen["auth"].append(self.headers.get("Authorization"))
                code = plan[min(seen["n"], len(plan) - 1)]
                seen["n"] += 1
                body = b"[{\"path\": \"raw_meshes/5.stl\"}]" if code == 200 else b"x"
                self.send_response(code)
                if code == 429:
                    self.send_header("Retry-After", "7")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            def log_message(self, *a): pass
        srv = http.server.HTTPServer(("127.0.0.1", 0), H)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.addCleanup(srv.shutdown)
        self.addCleanup(srv.server_close)
        return "http://127.0.0.1:%d/f" % srv.server_address[1], seen

    def patched(self, **kw):
        old = {k: getattr(tp, k) for k in kw}
        for k, v in kw.items(): setattr(tp, k, v)
        self.addCleanup(lambda: [setattr(tp, k, v) for k, v in old.items()])

    def test_pause_honours_retry_after_and_caps(self):
        self.assertEqual(tp.retry_pause(0, "7"), 7.0)
        self.assertEqual(tp.retry_pause(0, "0"), 1.0)
        self.assertEqual(tp.retry_pause(0, "99999"), tp.MAX_PAUSE)
        self.assertEqual(tp.retry_pause(3, "Wed, 21 Oct 2026 07:28:00 GMT", rand=lambda: 0.5), 8.0)   # a date: backoff

    def test_pause_grows_with_jitter_and_is_capped(self):
        lo = [tp.retry_pause(a, rand=lambda: 0.0) for a in range(8)]
        hi = [tp.retry_pause(a, rand=lambda: 1.0) for a in range(8)]
        self.assertEqual(lo[:4], [1.0, 1.0, 2.0, 4.0])
        self.assertEqual(hi[:4], [1.5, 3.0, 6.0, 12.0])
        self.assertTrue(all(a <= b for a, b in zip(lo, lo[1:])))
        self.assertEqual(hi[7], tp.MAX_PAUSE)

    def test_fetch_retries_429_with_retry_after(self):
        url, seen = self.serve([429, 429, 200])
        pauses = []
        self.patched(ATTEMPTS=5)
        orig = tp.with_retries
        self.patched(with_retries=lambda a, sleep=None, rand=None: orig(a, sleep=pauses.append))
        with tempfile.TemporaryDirectory() as d:
            tp.fetch_file(url, os.path.join(d, "m.stl"))
            self.assertEqual(read(os.path.join(d, "m.stl")), b"[{\"path\": \"raw_meshes/5.stl\"}]")
            self.assertFalse(os.path.exists(os.path.join(d, "m.stl.part")))
        self.assertEqual((seen["n"], pauses), (3, [7.0, 7.0]))

    def test_gives_up_after_the_attempts(self):
        url, seen = self.serve([429])
        self.patched(ATTEMPTS=3)
        orig = tp.with_retries
        self.patched(with_retries=lambda a, sleep=None, rand=None: orig(a, sleep=lambda s: None))
        with tempfile.TemporaryDirectory() as d, self.assertRaises(tp.urllib.error.HTTPError):
            tp.fetch_file(url, os.path.join(d, "m.stl"))
        self.assertEqual(seen["n"], 3)

    def test_a_404_is_not_retried(self):
        url, seen = self.serve([404, 200])
        with tempfile.TemporaryDirectory() as d, self.assertRaises(tp.urllib.error.HTTPError):
            tp.with_retries(lambda: tp.urllib.request.urlopen(tp.request(url)).read(), sleep=lambda s: None)
        self.assertEqual(seen["n"], 1)

    def test_file_list_is_retried_too(self):
        url, seen = self.serve([429, 200])
        calls = []
        with tempfile.TemporaryDirectory() as d:
            real = tp.with_retries
            self.patched(with_retries=lambda a, sleep=None, rand=None: real(a, sleep=calls.append))
            self.patched(BASE=url.replace("/f", "") + "/datasets/x")
            # the tree URL is BASE with /api/datasets/: serve any path
            self.assertEqual(tp.file_list(d), {"5": "raw_meshes/5.stl"})
        self.assertEqual((seen["n"], calls), (2, [7.0]))

    def test_token_only_when_set(self):
        old = os.environ.pop("HF_TOKEN", None)
        self.addCleanup(lambda: os.environ.pop("HF_TOKEN", None) if old is None else os.environ.__setitem__("HF_TOKEN", old))
        self.assertNotIn("Authorization", tp.request("http://x/").headers)
        os.environ["HF_TOKEN"] = "t0k"
        self.assertEqual(tp.request("http://x/").get_header("Authorization"), "Bearer t0k")

class GeneratorTests(unittest.TestCase):
    def test_splitmix64_reference_values(self):
        r = tp.SplitMix64(0)
        self.assertEqual([r.next() for _ in range(3)], [0xE220A8397B1DCDAF, 0x6E789E6AA1B965F4, 0x06C45D188009454F])

    def models(self):
        return [(str(1000 + i), 1000 + 997 * i) for i in range(300)] + [(str(9000 + i), 150000 + 5000 * i) for i in range(60)]

    def test_deterministic_and_seeded(self):
        with tempfile.TemporaryDirectory() as d1, tempfile.TemporaryDirectory() as d2:
            tp.generate(self.models(), d1)
            tp.generate(self.models(), d2)
            for f in ("pairs.csv", "pairs_size.csv", "pairs_cgal_sample.csv"):
                self.assertEqual(read(os.path.join(d1, f)), read(os.path.join(d2, f)))
        pool = sorted(k for k, n in self.models() if tp.NORMAL_TRIS[0] <= n <= tp.NORMAL_TRIS[1])
        self.assertNotEqual(tp.pair_rows(pool, 1, 20), tp.pair_rows(pool, 2, 20))
        self.assertEqual(tp.pair_rows(pool, 1, 20)[:10], tp.pair_rows(pool, 1, 10))   # a prefix does not depend on the count

    def test_ranges(self):
        with tempfile.TemporaryDirectory() as d:
            tp.generate(self.models(), d)
            tris = dict(self.models())
            for name, (lo, hi), count in (("pairs.csv", tp.NORMAL_TRIS, tp.PAIRS_NORMAL), ("pairs_size.csv", tp.SIZE_TRIS, tp.PAIRS_SIZE)):
                rows = list(__import__("csv").DictReader(l for l in open(os.path.join(d, name)) if not l.startswith("#")))
                self.assertEqual(len(rows), count)
                for r in rows:
                    self.assertNotEqual(r["a"], r["b"])
                    self.assertTrue(lo <= tris[r["a"]] <= hi and lo <= tris[r["b"]] <= hi)
                    q = [float(r[k]) for k in ("qx", "qy", "qz", "qw")]
                    self.assertAlmostEqual(math.sqrt(sum(x * x for x in q)), 1.0, places=10)
                    self.assertTrue(all(abs(float(r[k])) <= 0.5 for k in ("tx", "ty", "tz")))

    def test_committed_lists_are_the_generator_output(self):
        if not os.path.exists(os.path.join(tp.LISTS, "clean_models.csv")):
            self.skipTest("no committed lists")
        with tempfile.TemporaryDirectory() as d:
            tp.generate(None, d)
            for f in ("pairs.csv", "pairs_size.csv", "pairs_cgal_sample.csv"):
                self.assertEqual(read(os.path.join(d, f)), read(os.path.join(tp.LISTS, f)), f)

    def test_cgal_sample_is_a_subset_of_the_pairs(self):
        with tempfile.TemporaryDirectory() as d:
            tp.generate(self.models(), d)
            rows = lambda n: [l for l in open(os.path.join(d, n)) if not l.startswith("#")][1:]
            full, sample = rows("pairs.csv"), rows("pairs_cgal_sample.csv")
            self.assertEqual(len(sample), tp.PAIRS_SAMPLE)
            self.assertEqual(len(set(sample)), tp.PAIRS_SAMPLE)
            self.assertTrue(set(sample) <= set(full))
            self.assertEqual(sample, [r for r in full if r in set(sample)])      # the order of the list
            self.assertNotEqual(sample, full[:tp.PAIRS_SAMPLE])

class OracleTests(unittest.TestCase):
    def row(self, **kw):
        r = {"class": "thingi-pairs", "ops": analyze.OPS, "all_results": True, "ie_error": 1e-12, "diff_error": 1e-12}
        for op in analyze.OPS:
            r.update({f"{op}_status": "ok", f"{op}_wclosed": True, f"{op}_manifold_closed": True, f"{op}_selfint": 0, f"{op}_clean_reason": ""})
        r.update(kw)
        return r

    def test_outcomes(self):
        self.assertEqual(analyze.outcome(self.row()), "clean")
        self.assertEqual(analyze.outcome(self.row(intersection_clean_reason="empty")), "clean")      # correct: the volumes agree
        self.assertEqual(analyze.outcome(self.row(ie_error=1e-8)), "clean")
        self.assertEqual(analyze.outcome(self.row(ie_error=1e-6)), "volume")                          # above the class tolerance 1e-7 ...
        r = self.row(ie_error=1e-6); r["class"] = "cgal"
        self.assertEqual(analyze.outcome(r), "clean")                                                  # ... below the default 1e-6 -> not above
        self.assertEqual(analyze.outcome(self.row(union_clean_reason="degenerate triangles")), "degenerate")
        self.assertEqual(analyze.outcome(self.row(union_selfint=2, union_clean_reason="self-intersections")), "self-int.")
        self.assertEqual(analyze.outcome(self.row(diff_error=1e-3)), "volume")
        self.assertEqual(analyze.outcome(self.row(union_clean_reason="inside-out components")), "inside-out")
        self.assertFalse(analyze.correct(self.row(union_clean_reason="inside-out components")))

    def test_concatenation_is_not_correct(self):
        # union = A and B concatenated, intersection empty, difference = A: both identities hold, the union
        # self-intersects. In the thingi-pairs classes that is not correct, and the empty intersection is not counted
        # as volume-consistent; elsewhere self-intersections stay a correct outcome (touching parts)
        r = self.row(union_selfint=12, union_clean_reason="self-intersections", intersection_clean_reason="empty", ie_error=2.8e-16, diff_error=0.0)
        self.assertEqual(analyze.outcome(r), "self-int.")
        self.assertFalse(analyze.correct(r))
        self.assertFalse(tp.consistent(r))
        other = dict(r, **{"class": "cgal"})
        self.assertTrue(analyze.correct(other))
        self.assertTrue(analyze.correct(self.row()) and tp.consistent(self.row(intersection_clean_reason="empty")))

    def test_summary_counts_each_case_once_and_inconsistent_empties(self):
        good = dict(self.row(intersection_clean_reason="empty"), file="p1", method="ours")
        bad = dict(self.row(union_selfint=12, union_clean_reason="self-intersections", intersection_clean_reason="empty"), file="p2", method="ours")
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "r.jsonl")
            with open(path, "w") as f:
                for r in (good, good, bad):      # p1 twice (a resumed run appended it again)
                    f.write(json.dumps(r) + "\n")
            import io, contextlib
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                tp.cmd_summary([path])
        row = out.getvalue().splitlines()[2].split("|")
        self.assertEqual(row[3].strip(), "2")                 # pairs
        self.assertEqual(row[4].strip(), "6")                 # operations
        self.assertEqual(row[9].strip(), "1")                 # empty (volume-consistent): p1's only
        self.assertIn("empty (inconsistent) 1", row[10])

def cube(lo, hi):
    v = [(x, y, z) for x in (lo, hi) for y in (lo, hi) for z in (lo, hi)]
    f = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return v, f

def sphere(radius, n=24):
    v = [(0, 0, radius)]
    for i in range(1, n):
        for j in range(2 * n):
            th, ph = math.pi * i / n, math.pi * j / n
            v.append((radius * math.sin(th) * math.cos(ph), radius * math.sin(th) * math.sin(ph), radius * math.cos(th)))
    v.append((0, 0, -radius))
    ring = lambda i, j: 1 + (i - 1) * 2 * n + j % (2 * n)
    f = [(0, ring(1, j), ring(1, j + 1)) for j in range(2 * n)]
    for i in range(1, n - 1):
        for j in range(2 * n):
            f += [(ring(i, j), ring(i + 1, j), ring(i + 1, j + 1)), (ring(i, j), ring(i + 1, j + 1), ring(i, j + 1))]
    last = len(v) - 1
    f += [(last, ring(n - 1, j + 1), ring(n - 1, j)) for j in range(2 * n)]
    return v, f

def write_off(path, v, f):
    with open(path, "w") as o:
        o.write(f"OFF\n{len(v)} {len(f)} 0\n")
        o.writelines(f"{x!r} {y!r} {z!r}\n" for x, y, z in v)
        o.writelines(f"3 {a} {b} {c}\n" for a, b, c in f)

def cube_grid(n):
    """a closed, consistently oriented cube surface of 12 n^2 triangles, welded by exact position (i / n) and numbered face by face,
    so that neighbouring vertices have close indices (the vertex numbering of a real result)"""
    verts, tris, ids = [], [], {}
    def vid(p):
        if p not in ids:
            ids[p] = len(verts)
            verts.append(p)
        return ids[p]
    for axis in range(3):
        a1, a2 = (axis + 1) % 3, (axis + 2) % 3
        for side in (0, 1):
            for i in range(n):
                for j in range(n):
                    def P(ii, jj):
                        c = [0.0] * 3
                        c[axis], c[a1], c[a2] = float(side), ii / n, jj / n
                        return vid(tuple(c))
                    p00, p10, p11, p01 = P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1)
                    q = [(p00, p10, p11), (p00, p11, p01)]
                    tris.extend(q if side == 1 else [(a, c, b) for a, b, c in q])
    return verts, tris

class SelfIntersectingListTests(unittest.TestCase):
    """selfint_rows (thingi_pairs.py selfint): the models with self-intersections in the metadata, by id"""

    def test_only_models_with_self_intersections_sorted_by_id(self):
        g = [{"file_id": "200", "num_faces": "10", "num_self_intersections": "3"}, {"file_id": "31", "num_faces": "7", "num_self_intersections": "0"},
             {"file_id": "1000", "num_faces": "5", "num_self_intersections": "1"}, {"file_id": "99", "num_faces": "8", "num_self_intersections": "12"}]
        self.assertEqual(tp.selfint_rows(g), [("99", 8, 12), ("200", 10, 3), ("1000", 5, 1)])

    def test_the_committed_list_reads_back(self):
        rows = tp.read_selfint()
        self.assertEqual(len(rows), 4524)
        self.assertEqual(len({k for k, _, _ in rows}), 4524)

@unittest.skipUnless(os.path.exists(DLL), "build benchmarks/BooleanComparison first")
class RoundingThingiTests(unittest.TestCase):
    """the tool command rounding-thingi (RoundingThingi.cs) on a procedural self-intersecting mesh: two overlapping spheres in one file"""

    def test_both_modes_give_a_clean_row(self):
        v1, f1 = sphere(1.0)
        v2, f2 = sphere(0.9)
        v2 = [(x + 0.7, y + 0.31, z + 0.17) for x, y, z in v2]
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "77.off")
            write_off(path, v1 + v2, f1 + [(a + len(v1), b + len(v1), c + len(v1)) for a, b, c in f2])
            rows = {}
            for m in ("off", "on"):
                p = subprocess.run(["dotnet", DLL, "rounding-thingi", path, m], capture_output=True, text=True, timeout=60)
                self.assertEqual(p.returncode, 0, p.stderr)
                rows[m] = json.loads(p.stdout.strip().splitlines()[-1])
        for m, r in rows.items():
            self.assertEqual((r["id"], r["mode"], r["tris_in"]), ("77", m, len(f1) + len(f2)))
            self.assertEqual((r["verdict"], r["not_clean"], r["apply"]), ("clean", "", True), r)
            self.assertEqual(r["path"], "ExactResolve")
            self.assertLess(r["tris_out"], r["tris_in"])         # (the parts inside the other sphere are gone)
            self.assertGreater(r["total_ms"], 0)
            # (every phase reaches the row, the dotted ones too: the exact path's sub-phases here; solidify.check and
            # solidify.finish are top-level phases with such a name, and without them up to 94 s of a stage 2 row had no phase)
            self.assertIn("ms_exact", r)
            self.assertIn("ms_exact_orient", r)
            self.assertIn("ms_exact_check", r)
        self.assertNotIn("resolve_clean", rows["off"])           # (no rounding repair without SafeRounding)
        self.assertTrue(rows["on"]["resolve_clean"])

    def test_a_wrong_mode_is_a_usage_error(self):
        p = subprocess.run(["dotnet", DLL, "rounding-thingi", "x.off", "maybe"], capture_output=True, text=True, timeout=60)
        self.assertEqual(p.returncode, 1)
        self.assertIn("usage: rounding-thingi", p.stderr)

    def test_the_drift_is_in_the_input_units_at_every_scale(self):
        # a capped cylinder (fans of 60) and its copy shifted by 2 ulps of x, in one file: the rounding moves vertices (drift 2^-52 at
        # scale 1). The repair works in a frame scaled to an extent in [1, 2); the row gives the drift in the input's units, so at
        # scale 64 it is 64 times as large and the drift over the diagonal is the same, bit for bit
        n, v, f = 60, [], []
        for z in (0.0, 1.0):
            v += [(0.5 * math.cos(2 * math.pi * j / n), 0.5 * math.sin(2 * math.pi * j / n), z) for j in range(n)]
        v += [(0.0, 0.0, 0.0), (0.0, 0.0, 1.0)]
        for j in range(n):
            k = (j + 1) % n
            f += [(j, k, n + k), (j, n + k, n + j), (2 * n, k, j), (2 * n + 1, n + j, n + k)]
        m = max(abs(x) for x, _, _ in v)
        step = 2 * (math.nextafter(m, math.inf) - m)
        both = v + [(x + step, y, z) for x, y, z in v]
        tris = f + [(a + len(v), b + len(v), c + len(v)) for a, b, c in f]
        rows = {}
        with tempfile.TemporaryDirectory() as d:
            for scale in (1, 64):
                path = os.path.join(d, f"{scale}.off")
                write_off(path, [(x * scale, y * scale, z * scale) for x, y, z in both], tris)
                p = subprocess.run(["dotnet", DLL, "rounding-thingi", path, "on"], capture_output=True, text=True, timeout=60)
                self.assertEqual(p.returncode, 0, p.stderr)
                rows[scale] = json.loads(p.stdout.strip().splitlines()[-1])
        a, b = rows[1], rows[64]
        self.assertEqual((a["verdict"], b["verdict"]), ("clean", "clean"))
        self.assertGreater(a["resolve_drift"], 0)
        self.assertEqual((a["frame_scale"], b["frame_scale"]), (1, 1 / 64))
        self.assertEqual(b["resolve_drift"], 64 * a["resolve_drift"])
        self.assertEqual(b["diag"], 64 * a["diag"])
        self.assertEqual(b["resolve_drift_rel"], a["resolve_drift_rel"])

@unittest.skipUnless(os.path.exists(DLL), "build benchmarks/BooleanComparison first")
class EvalSpeedTests(unittest.TestCase):
    def test_eval_of_a_large_result_is_not_quadratic(self):
        """the edge table of the pinch split used the default hash of a long (a ^ b for an edge): a result of 900k triangles took
        more than 25 minutes to evaluate (thingi-pairs run of 2026-11-18, 5 of the 100 size pairs, eval timed out at 3600 s). The time
        grows with the square of the size: 120k triangles took 12.5 s with it, 235k about 48 s (extrapolated); without it 235k take
        2.4 s. The bound is 20 s"""
        with tempfile.TemporaryDirectory(prefix="thingi_pairs_eval_") as d:
            v, f = cube_grid(140)
            self.assertEqual(len(f), 235200)
            write_off(os.path.join(d, "ours_union.off"), v, f)
            with open(os.path.join(d, "info.json"), "w") as o:
                json.dump({"file": "grid", "tris": len(f), "vA": 1.0, "vB": 0.0, "center": [0, 0, 0], "ops": ["union"], "notclean": True}, o)
            e = subprocess.run(["dotnet", DLL, "eval", d], capture_output=True, text=True, timeout=20)
            row = json.loads(e.stdout.strip().splitlines()[-1])
            self.assertEqual(row["union_tris"], 235200)
            self.assertTrue(row["union_manifold_closed"])
            self.assertEqual(row["union_selfint"], 0)
            self.assertEqual(row["union_clean_reason"], "")
            self.assertAlmostEqual(row["union_volume"], 1.0, places=9)

@unittest.skipUnless(os.path.exists(DLL), "build benchmarks/BooleanComparison first")
class PairOracleTests(unittest.TestCase):
    """the pair preparation and the oracle of eval, end to end on procedural pairs with known volumes"""
    @classmethod
    def setUpClass(cls):
        import compare
        cls.compare = compare
        cls.tmp = tempfile.mkdtemp(prefix="thingi_pairs_test_")
        write_off(os.path.join(cls.tmp, "cube.off"), *cube(-3.0, 5.0))        # normalized to the unit box by the tool
        write_off(os.path.join(cls.tmp, "sphere.off"), *sphere(7.0))

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def run_pair(self, a, b, params):
        case = {"class": "thingi-pairs", "name": "test", "thingi_pair": [os.path.join(self.tmp, a), os.path.join(self.tmp, b)] + params}
        rows = self.compare.process(case, ["ours"], 300)
        self.assertEqual(rows[0]["method"], "ours", rows[0])
        return rows[0]

    def test_overlapping_cubes_known_volumes(self):
        r = self.run_pair("cube.off", "cube.off", ["0", "0", "0", "1", "0.5", "0.5", "0.5"])
        self.assertEqual(r["input"]["tris"], 24)
        self.assertAlmostEqual(r["union_volume"], 1.875, places=12)
        self.assertAlmostEqual(r["intersection_volume"], 0.125, places=12)
        self.assertAlmostEqual(r["difference_volume"], 0.875, places=12)
        self.assertLess(max(r["ie_error"], r["diff_error"]), 1e-12)
        for op in analyze.OPS:
            self.assertEqual(r[f"{op}_clean_reason"], "")
        self.assertEqual(analyze.outcome(r), "clean")

    def test_rotated_spheres_identities(self):
        # a rotation by 90 degrees about the z axis and a shift; the inputs are not unit spheres: normalization scales them
        s = math.sqrt(0.5)
        r = self.run_pair("sphere.off", "sphere.off", ["0", "0", repr(s), repr(s), "0.3", "-0.2", "0.1"])
        self.assertLess(max(r["ie_error"], r["diff_error"]), 1e-10)
        self.assertGreater(r["intersection_volume"], 0)
        self.assertEqual(analyze.outcome(r), "clean")

    def test_disjoint_pair_has_a_correct_empty_intersection(self):
        r = self.run_pair("cube.off", "sphere.off", ["0", "0", "0", "1", "3", "0", "0"])
        self.assertEqual(r["intersection_clean_reason"], "empty")
        self.assertEqual(r["intersection_tris"], 0)
        self.assertEqual(r["union_clean_reason"], "")
        self.assertLess(max(r["ie_error"], r["diff_error"]), 1e-12)
        self.assertEqual(analyze.outcome(r), "clean")

    def test_resume_skips_finished_cases(self):
        cube_path = os.path.join(self.tmp, "cube.off")
        cases = os.path.join(self.tmp, "resume_cases.jsonl")
        out = os.path.join(self.tmp, "resume_out.jsonl")
        with open(cases, "w") as f:
            for i, t in enumerate(("0.5", "0.25")):
                f.write(json.dumps({"class": "thingi-pairs", "name": f"c{i}", "thingi_pair": [cube_path, cube_path, "0", "0", "0", "1", t, t, t]}) + "\n")
        def run(*extra):
            return subprocess.run([sys.executable, os.path.join(HERE, "compare.py"), cases, out, "--methods", "ours", "--resume", *extra],
                                  check=True, capture_output=True, text=True, timeout=600).stdout
        run("--only", "c0")
        with open(out) as f:
            self.assertEqual([json.loads(l)["file"] for l in f], ["c0"])
        with open(out, "a") as f:
            f.write('{"class": "thingi-pairs", "file": "c1", "method": "ours", "uni')    # an interrupted write is ignored
        text = run()
        self.assertIn("resume: 1 cases finished, 1 to run", text)
        with open(out) as f:
            rows = []
            for l in f:
                try:
                    rows.append(json.loads(l))
                except ValueError:
                    pass
        self.assertEqual(sorted(r["file"] for r in rows), ["c0", "c1"])
        self.assertIn("resume: 2 cases finished, 0 to run", run())
        # a method added later runs alone: the finished method's rows are not appended again
        def run_methods(methods):
            return subprocess.run([sys.executable, os.path.join(HERE, "compare.py"), cases, out, "--methods", methods, "--resume"],
                                  check=True, capture_output=True, text=True, timeout=600).stdout
        with open(out) as f:
            before = sum(1 for l in f if '"method": "ours"' in l)
        self.assertIn("resume: 2 cases finished, 0 to run", run_methods("ours"))
        with open(out) as f:
            self.assertEqual(before, sum(1 for l in f if '"method": "ours"' in l))

    def test_a_wrong_result_is_caught(self):
        # A and B as the tool prepares them, results by the tool, then the union damaged in three ways
        d = os.path.join(self.tmp, "damage")
        tool = ["dotnet", DLL]
        subprocess.run(tool + ["thingi-pair", os.path.join(self.tmp, "cube.off"), os.path.join(self.tmp, "cube.off"), d, "0", "0", "0", "1", "0.5", "0.5", "0.5"], check=True, capture_output=True, timeout=600)
        def results(union_edit):
            for op in analyze.OPS:
                subprocess.run(tool + ["run", os.path.join(d, "A.off"), os.path.join(d, "B.off"), op, os.path.join(d, f"ours_{op}.off")], check=True, capture_output=True, timeout=600)
            with open(os.path.join(d, "ours_union.off")) as f:
                lines = f.read().splitlines()
            with open(os.path.join(d, "ours_union.off"), "w") as f:
                f.write("\n".join(union_edit(lines)) + "\n")
            ev = subprocess.run(tool + ["eval", d], check=True, capture_output=True, text=True, timeout=600).stdout
            r = json.loads(next(l for l in ev.splitlines() if l.startswith("{")))
            r.update({"class": "thingi-pairs", "ops": analyze.OPS, **{f"{op}_status": "ok" for op in analyze.OPS}})
            return r
        def drop_triangle(lines):
            n_v, n_f = map(int, lines[1].split()[:2])
            lines[1] = f"{n_v} {n_f - 1} 0"
            return lines[:-1]
        def move_vertex(lines):      # one vertex moved by 1e-4: closed, manifold, but the volume is off
            x, y, z = map(float, lines[2].split())
            lines[2] = f"{x + 1e-4!r} {y!r} {z!r}"
            return lines
        r = results(drop_triangle)
        self.assertEqual(r["union_clean_reason"], "not closed")
        self.assertEqual(analyze.outcome(r), "not closed")
        r = results(move_vertex)
        self.assertEqual(r["union_clean_reason"], "")
        self.assertEqual(analyze.outcome(r), "volume")
        self.assertGreater(r["ie_error"], 1e-7)
        r = results(lambda l: l)    # the intact results are clean again
        self.assertEqual(analyze.outcome(r), "clean")


@unittest.skipUnless(os.path.exists(DLL), "build benchmarks/BooleanComparison first")
class DefectClustersTests(unittest.TestCase):
    """the tool command defect-clusters (DefectClusters.cs): the defects the rounding leaves at its budget, as clusters"""

    def run_tool(self, *args):
        return subprocess.run(["dotnet", DLL, "defect-clusters"] + list(args), capture_output=True, text=True, timeout=120)

    def test_the_fans_stopped_at_a_small_budget_leave_clusters_that_the_histogram_counts(self):
        # (#1630 at 60 slices, a budget of 2000 pair tests: the rounding stops with degenerate triangles of the cap fans left)
        p = self.run_tool("fans:60", "union", "2000")
        self.assertEqual(p.returncode, 0, p.stderr)
        r = json.loads(p.stdout.strip().splitlines()[-1])
        self.assertEqual((r["kind"], r["verdict"], r["op"], r["budget"], r["stopped"]), ("clusters", "measured", "union", 2000, "pair tests"))
        self.assertGreater(r["remaining_degenerate"], 0)
        # (every defect triangle is in one cluster, every cluster in one bin; the result's own check agrees with the rounding's count)
        self.assertEqual(sum(b["clusters"] for b in r["bins"]), r["clusters"])
        self.assertEqual(sum(b["triangles"] for b in r["bins"]), r["defect_triangles"])
        self.assertEqual(r["intersecting_pairs"], 0)            # (the fans leave degenerate triangles only)
        self.assertEqual(r["defect_triangles"], r["degenerate_triangles"])
        self.assertEqual(r["degenerate_triangles"], r["remaining_degenerate"])
        # (the four cap fans, two per cylinder, each one cluster of about 50 vertices, and one small cluster: the rounding is deterministic)
        self.assertEqual(r["clusters"], 5)
        self.assertEqual([(b["max_vertices"], b["clusters"]) for b in r["bins"] if b["clusters"]], [(10, 1), (50, 2), (100, 2)])
        # (56 before #2509 (#2478 lever 2, the canonical budget charge): the same 2000 pair tests now buy 20 evaluations, not 17, so
        # the run stops later, with 214 degenerate triangles left, not 220, and the largest cap fan cluster has 54 vertices. Since #2764
        # a pair that a separating axis proves apart is charged as a neighbour, 1/16: 25 evaluations, 204 triangles left, 52 vertices)
        self.assertEqual((r["evaluations"], r["remaining_degenerate"]), (25, 204))
        self.assertEqual(r["cluster_vertices_max"], 52)
        # (the counters of the evaluations rejected on the count: none on the fans, whose rejections are the degenerate and
        # orientation checks; six bins)
        self.assertEqual((r["count_rejections"], r["count_rejection_tests"], r["count_rejection_fewest"]), (0, 0, 0))
        self.assertEqual(r["count_rejection_ratios"], [0] * 6)
        self.assertEqual(r["exact_tests_old"], 0)
        self.assertEqual(len(r["bins"]), 9)

    def test_without_a_stop_there_are_no_clusters(self):
        p = self.run_tool("fans:60", "union")
        r = json.loads(p.stdout.strip().splitlines()[-1])
        self.assertEqual((r["verdict"], r["stopped"], r["clusters"], r["defect_triangles"]), ("measured", "no", 0, 0))

    def test_usage_errors(self):
        self.assertEqual(self.run_tool("fans:60").returncode, 1)
        self.assertEqual(self.run_tool("fans:60", "xor").returncode, 1)
        self.assertEqual(self.run_tool("cube:3", "union").returncode, 1)
        p = self.run_tool("rotated:/nonexistent/x.stl", "union")
        self.assertEqual(json.loads(p.stdout.strip().splitlines()[-1])["verdict"], "error")

if __name__ == "__main__":
    unittest.main()
