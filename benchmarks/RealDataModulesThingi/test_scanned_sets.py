# python3 benchmarks/RealDataModulesThingi/test_scanned_sets.py: planning, licence filter, canary, zip extraction and summary of scanned_sets.py (no network, no dotnet)
import contextlib, io, json, os, re, subprocess, sys, tempfile, unittest, zipfile
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scanned_sets as s
s_mod = s

def meta(**kw):
    m = {"license": "by", "faceCount": 5000, "animationCount": 0}
    m.update(kw)
    return m

H = lambda n: f"{n:032x}"
META = {"a1": meta(), "a2": meta(license="cc0"), "a3": meta(license="by-nc"), "a4": meta(license="by-sa"), "a5": meta(license="by-nc-sa"), "a6": meta(animationCount=3),
        "a7": meta(faceCount=999), "a8": meta(faceCount=50001), "a9": meta(), "b1": meta(faceCount=50000), "b2": meta(license=None)}
META = {H(int(re.sub("[^0-9]", "", k)) + (100 if k[0] == "b" else 0)): v for k, v in META.items()}      # (names a1 .. b2 become 32 hex digits: a1 -> ...01, b1 -> ...65)
PATHS = {k: f"glbs/000-000/{k}.glb" for k in META if k != H(9)}      # (a9 has no path)
PATHS[H(200)] = "glbs/000-000/../../evil.glb"; META[H(200)] = meta()      # (a path that is not a glb of the dataset)
META["../x"] = meta(); PATHS["../x"] = f"glbs/000-000/{H(1)}.glb"      # (a uid that would be a path as a file name, with a path that is fine)

class Select(unittest.TestCase):
    def test_only_by_and_cc0_in_range_without_animation_with_a_path(self):
        sel = s.select_objaverse(META, PATHS, 1000, 50000)
        self.assertEqual(sorted(sel), [H(1), H(2), H(101)])      # (not a3 .. a9, b2, the path with .., the id that is not 32 hex digits)
        self.assertEqual(sel[H(1)], (f"glbs/000-000/{H(1)}.glb", 5000))

class Plan(unittest.TestCase):
    def cases(self, dataset="objaverse", **kw):
        a = dict(dataset=dataset, modules=["repair"], count=0, meta_shard="000-000", min_faces=1000, max_faces=50000, shard=0, shards=1, meta=META, paths=PATHS, names=["Tea Pot.v2", "Box_1", "Mug"])
        a.update(kw)
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            s.plan(os.path.join(d, "c.jsonl"), **a)
            with open(os.path.join(d, "c.jsonl")) as f:
                return [json.loads(l) for l in f]

    def real(self, cs):
        return [c for c in cs if c["id"] != s.CANARY]

    def test_licence_of_every_planned_object_is_free(self):
        for c in self.real(self.cases()):
            self.assertIn(c["license"], ("by", "cc0"))

    def test_canary_only_in_shard_0_and_first(self):
        self.assertEqual(self.cases(shards=2)[0]["id"], s.CANARY)
        self.assertEqual([c["id"] for c in self.cases(shard=1, shards=2) if c["id"] == s.CANARY], [])

    def test_shards_partition_the_cases(self):
        whole = sorted(c["case"] for c in self.real(self.cases()))
        parts = sorted(c["case"] for k in range(2) for c in self.real(self.cases(shard=k, shards=2)))
        self.assertEqual(whole, parts)

    def test_count_is_a_prefix_of_the_seeded_order(self):
        self.assertEqual([c["id"] for c in self.real(self.cases(count=2))], [c["id"] for c in self.real(self.cases())][:2])

    def test_unusable_id_is_rejected(self):
        with self.assertRaises(SystemExit), contextlib.redirect_stdout(io.StringIO()):
            self.cases(ids=[H(3)])

    def test_gso_ids_are_file_name_safe_and_keep_the_name(self):
        cs = self.real(self.cases("gso"))
        self.assertEqual(sorted(c["name"] for c in cs), ["Box_1", "Mug", "Tea Pot.v2"])
        for c in cs:
            self.assertRegex(c["id"], r"^[A-Za-z0-9_-]+$")

    def test_seeded_order_is_fixed(self):
        self.assertEqual(s.seeded(["x", "y", "z", "w"]), s.seeded(["w", "z", "y", "x"]))

class AllShards(unittest.TestCase):
    def test_the_committed_list_spans_the_shards_and_holds_only_usable_objects(self):
        meta, paths = s.web_list()
        sel = s.select_objaverse(meta, paths, 100, 1000000)
        self.assertEqual(len(sel), len(meta))      # (free licence, a valid id and path, faces in range)
        self.assertGreaterEqual(len(meta), 6000)
        self.assertEqual({p.split("/")[1] for p in paths.values()}, set(s.ALL_SHARDS))

    def test_all_plans_from_the_list_without_a_download(self):
        old, s.read_json = s.read_json, lambda url: self.fail(f"downloads {url}")
        try:
            with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
                cases = s.plan(os.path.join(d, "c.jsonl"), "objaverse", ["repair"], 100, "all", 1000, 50000, 0, 1)
        finally:
            s.read_json = old
        real = [c for c in cases if c["id"] != s.CANARY]
        self.assertEqual(len(real), 100)
        self.assertGreater(len({c["path"].split("/")[1] for c in real}), 40)

    def test_one_shard_is_read_from_its_metadata(self):
        seen = []
        old, s.read_json = s.read_json, lambda url: seen.append(url.rsplit("/", 1)[1]) or {}
        try:
            s.objaverse_source("000-007")
        finally:
            s.read_json = old
        self.assertEqual(seen, ["000-007.json.gz", "object-paths.json.gz"])

    def test_the_command_line_draws_from_all_shards_by_default(self):
        seen = []
        old, s.plan = s.plan, lambda out, dataset, modules, count, meta_shard, *a, **k: seen.append(meta_shard)
        try:
            s.main(["plan", "c.jsonl", "--dataset", "objaverse"])
            s.main(["plan", "c.jsonl", "--dataset", "objaverse", "--meta-shard", "000-000"])
        finally:
            s.plan = old
        self.assertEqual(seen, ["all", "000-000"])

class ListColumnsAndEndToEnd(unittest.TestCase):
    def e2e(self):
        sys.path.insert(0, os.path.join(s.tm.ROOT, "benchmarks", "EndToEndBoolean"))
        import end_to_end
        return end_to_end

    def test_licence_and_faces_come_from_the_columns_of_the_list(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "l.csv")
            with open(p, "w") as f:
                f.write(f"uid,shard,license,faces\n{H(1)},000-005,by-nc,5000\n{H(2)},000-006,cc0,70\n")
            meta, paths = s.web_list(p)
        self.assertEqual((meta[H(1)], meta[H(2)]), ({"license": "by-nc", "faceCount": 5000}, {"license": "cc0", "faceCount": 70}))
        self.assertEqual(paths[H(2)], f"glbs/000-006/{H(2)}.glb")

    def test_a_longer_list_keeps_the_sample(self):
        def ids(n):
            with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
                meta = {H(i): {"license": "by", "faceCount": 5000} for i in range(n)}
                paths = {k: f"glbs/000-000/{k}.glb" for k in meta}
                return [c["id"] for c in s.plan(os.path.join(d, "c.jsonl"), "objaverse", ["repair"], 10, "all", 1000, 50000, 1, 2, meta=meta, paths=paths)]
        self.assertEqual(ids(50), ids(80))

    def test_objaverse_is_the_one_shard_and_objaverse_all_the_list(self):
        e, seen = self.e2e(), []
        def source(meta_shard):
            seen.append(meta_shard)
            return {H(1): meta()}, {H(1): f"glbs/000-000/{H(1)}.glb"}
        old, s.objaverse_source = s.objaverse_source, source
        try:
            e.web_models("objaverse", 50000)
            e.web_models("objaverse-all", 50000)
        finally:
            s.objaverse_source = old
        self.assertEqual(seen, ["000-077", "all"])

    def test_both_web_sources_are_fetched_from_objaverse(self):
        e, urls = self.e2e(), []
        old, s.download = s.download, lambda url, path: urls.append(url)
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                e.fetch_web("d", [{"source": src, "a": H(1), "b": H(2), "get": [f"glbs/000-000/{H(1)}.glb", f"glbs/000-000/{H(2)}.glb"]} for src in ("objaverse", "objaverse-all")])
        finally:
            s.download = old
        self.assertEqual(sorted(urls), [f"{s.HF}/glbs/000-000/{H(1)}.glb", f"{s.HF}/glbs/000-000/{H(2)}.glb"])

    def test_the_web_sample_workflow_is_manual_and_requires_the_canary(self):
        with open(os.path.join(s.tm.ROOT, ".github", "workflows", "real-data-web-sample.yml")) as f:
            t = f.read()
        self.assertNotIn("schedule:", t)
        self.assertIn("--meta-shard all", t)
        self.assertIn("scanned_sets.py summary --require-canary", t)
        self.assertIn("G_WORKFLOW: real-data-web-sample", t)

class Canary(unittest.TestCase):
    def test_two_closed_overlapping_boxes_with_union_volume_1_5(self):
        v, f = [], []
        for l in s.canary_obj().splitlines():
            p = l.split()
            (v if p[0] == "v" else f).append([float(x) for x in p[1:]] if p[0] == "v" else [int(x) - 1 for x in p[1:]])
        self.assertEqual((len(v), len(f)), (16, 24))
        vol = [0.0, 0.0]
        for a, b, c in f:
            A, B, C = v[a], v[b], v[c]
            vol[a // 8] += (A[0] * (B[1] * C[2] - B[2] * C[1]) - A[1] * (B[0] * C[2] - B[2] * C[0]) + A[2] * (B[0] * C[1] - B[1] * C[0])) / 6
        self.assertAlmostEqual(vol[0], 1.0); self.assertAlmostEqual(vol[1], 1.0)   # (outward oriented, each volume 1; the x extent of the union is 1.5, the section 1)
        xs = sorted({p[0] for p in v}); self.assertEqual(xs, [0.0, 0.5, 1.0, 1.5])

    def test_canary_judged_by_volume_and_verdict(self):
        row = lambda **kw: dict({"id": s.CANARY, "verdict": "ok", "vol_out": 1.5}, **kw)
        self.assertTrue(s.canary_ok([row()]))
        self.assertFalse(s.canary_ok([row(vol_out=1.4)]))
        self.assertFalse(s.canary_ok([row(verdict="defects")]))
        self.assertFalse(s.canary_ok([row(vol_out="nan")]))
        self.assertIsNone(s.canary_ok([{"id": "x"}]))

    def test_summary_fails_on_a_wrong_canary(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "r.jsonl")
            with open(p, "w") as f:
                f.write(json.dumps({"case": "c-repair", "id": s.CANARY, "module": "repair", "verdict": "ok", "vol_out": 2.0}) + "\n")
                f.write(json.dumps({"case": "a-repair", "id": "a", "module": "repair", "verdict": "refused", "tris_in": 5}) + "\n")
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(s.summary([p]), 2)
            self.assertIn("FAIL", out.getvalue())
            self.assertIn("1 cases, 1 refused or failed", out.getvalue())      # (the canary is not counted among the objects)

class Gate(unittest.TestCase):
    def rows(self, d, canary):
        p = os.path.join(d, "r.jsonl")
        with open(p, "w") as f:
            if canary:
                f.write(json.dumps({"case": "c-repair", "id": s.CANARY, "module": "repair", "verdict": "ok", "vol_out": 1.5}) + "\n")
            f.write(json.dumps({"case": "a-repair", "id": "a", "module": "repair", "verdict": "ok", "tris_in": 5}) + "\n")
        return p

    def test_missing_canary_fails_only_when_required(self):
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()) as out:
            p = self.rows(d, False)
            self.assertEqual(s.summary([p]), 0)
            self.assertEqual(s.summary([p], require_canary=True), 2)
            self.assertIn("MISSING", out.getvalue())
            self.assertEqual(s.summary([self.rows(d, True)], require_canary=True), 0)

    def test_workflow_requires_the_canary(self):
        with open(os.path.join(s.tm.ROOT, ".github", "workflows", "real-data-scanned-sets.yml")) as f:
            self.assertIn("scanned_sets.py summary --require-canary", f.read())

    def test_summary_counts_inputs_without_the_self_intersection_flag(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "r.jsonl")
            with open(p, "w") as f:
                f.write(json.dumps({"case": "c-repair", "id": s.CANARY, "module": "repair", "verdict": "ok", "vol_out": 1.5}) + "\n")
                for i, flag in enumerate((True, False, False)):
                    f.write(json.dumps({"case": f"a{i}-repair", "id": f"a{i}", "module": "repair", "verdict": "ok", "tris_in": 5, "si_checked": flag}) + "\n")
            with contextlib.redirect_stdout(io.StringIO()) as out:
                s.summary([p])
            self.assertIn("2 inputs without the self-intersection flag", out.getvalue())

class Compare(unittest.TestCase):
    def write(self, d, name, rows):
        p = os.path.join(d, name)
        with open(p, "w") as f:
            for case, verdict, extra in rows:
                f.write(json.dumps(dict({"case": case, "id": case.split("-")[0], "module": "repair", "verdict": verdict}, **extra)) + "\n")
        return p

    def test_changes_between_two_weeks(self):
        with tempfile.TemporaryDirectory() as d:
            prev = self.write(d, "p.jsonl", [("a-repair", "ok", {}), ("b-repair", "refused", {}), ("c-repair", "ok", {"apply_s": 25.0}), ("d-repair", "refused", {}), ("only_prev-repair", "ok", {}), (s.CANARY + "-repair", "ok", {})])
            cur = self.write(d, "c.jsonl", [("a-repair", "defects", {"defects": {"apply_true_not_clean": 1}}), ("b-repair", "ok", {}), ("c-repair", "ok", {"apply_s": 3.0}), ("d-repair", "refused", {}), ("only_cur-repair", "refused", {})])
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(s.compare([prev], [cur]), 0)
            t = out.getvalue()
            self.assertIn("4 cases in both", t)
            self.assertIn("| failure-like (refused, defects, exceptions, timeouts) | 2 | 2 | +0 |", t)
            self.assertIn("| apply_true_not_clean | 0 | 1 | +1 |", t)
            self.assertIn("| repair over 20 s | 1 | 0 | -1 |", t)
            self.assertIn("new failure-like cases: 1: a-repair", t)
            self.assertIn("no longer failure-like: 1: b-repair", t)

    def test_a_row_without_a_case_is_skipped(self):
        with tempfile.TemporaryDirectory() as d:
            rows = [("a-repair", "ok", {})]
            prev = self.write(d, "p.jsonl", rows); cur = self.write(d, "c.jsonl", rows)
            for p in (prev, cur):
                with open(p, "a") as f:
                    f.write(json.dumps({"id": "x", "module": "repair", "verdict": "refused"}) + "\n")
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(s.compare([prev], [cur]), 0)
            self.assertIn("1 cases in both", out.getvalue())

    def test_the_compare_step_stops_on_errors_and_handles_an_empty_glob(self):
        t = Workflow.text(self)
        step = t[t.index("Against the previous scheduled run"):]
        self.assertIn("set -o pipefail", step)
        self.assertIn("shopt -s nullglob", step)

    def test_no_common_cases_is_said_not_hidden(self):
        with tempfile.TemporaryDirectory() as d:
            prev = self.write(d, "p.jsonl", [("a-repair", "ok", {})]); cur = self.write(d, "c.jsonl", [("z-repair", "ok", {})])
            with contextlib.redirect_stdout(io.StringIO()) as out:
                s.compare([prev], [cur])
            self.assertIn("no common cases", out.getvalue())

class Workflow(unittest.TestCase):
    def text(self):
        with open(os.path.join(s.tm.ROOT, ".github", "workflows", "real-data-scanned-sets.yml")) as f:
            return f.read()

    def test_every_input_used_has_a_default_for_the_scheduled_run(self):
        # a scheduled run has no inputs: `inputs.x` alone would be empty (and `inputs.ref` would check out nothing)
        # (a step that runs for a manual dispatch only, the dispatch guard, may read the inputs as they are)
        import re
        steps = re.split(r"(?m)^(?=      - )", self.text())
        scheduled = "".join(b for b in steps if not re.search(r"(?m)^        if: github\.event_name == 'workflow_dispatch'", b))
        for m in re.finditer(r"\$\{\{ ([^}]*inputs\.(\w+)[^}]*) \}\}", scheduled):
            expr, name = m.group(1), m.group(2)
            self.assertTrue("||" in expr or name == "compare_previous" or "== 'gso'" in expr, expr)

    def test_weekly_schedule_and_read_only_permissions(self):
        t = self.text()
        self.assertIn("cron: '0 3 * * 0'", t)
        self.assertIn("contents: read", t)
        self.assertIn("actions: read", t)
        self.assertNotIn("contents: write", t)
        self.assertNotIn("secrets.", t)

class WeeklyDraw(unittest.TestCase):
    def text(self):
        return Workflow.text(self)

    def test_the_scheduled_run_draws_from_all_shards(self):
        t = self.text()
        self.assertEqual(t.count("META_SHARD: ${{ inputs.meta_shard || 'all' }}"), 2)
        self.assertNotIn("|| '000-000'", t)

    def test_the_plan_step_accepts_all_and_one_shard(self):
        t = self.text()
        script = t[t.index("python3 - <<'PY'\n") + len("python3 - <<'PY'\n"):t.index("\n          PY\n")]
        script = "\n".join(l[10:] for l in script.split("\n"))
        env = {"DATASET": "objaverse", "MODULES": "repair", "COUNT": "400", "MAX_FACES": "50000", "SHARDS": "32", "TIMEOUT_S": "300", "BUDGET_S": "60"}
        with tempfile.TemporaryDirectory() as d:
            for shard, ok in (("all", True), ("000-000", True), ("alle", False), ("", False)):
                r = subprocess.run([sys.executable, "-c", script], env=dict(os.environ, META_SHARD=shard, GITHUB_OUTPUT=os.path.join(d, "o"), **env), capture_output=True, timeout=600)
                self.assertEqual(r.returncode == 0, ok, (shard, r.stderr))

class Caps(unittest.TestCase):
    def test_zip_member_over_the_cap_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            zp = os.path.join(d, "m.zip")
            with zipfile.ZipFile(zp, "w") as z:
                z.writestr("meshes/model.obj", "v 0 0 0\n" * 100)
            old, s.MAX_MODEL = s.MAX_MODEL, 100
            try:
                with zipfile.ZipFile(zp) as z, self.assertRaises(ValueError):
                    s.extract_model(z, os.path.join(d, "x.obj"))
            finally:
                s.MAX_MODEL = old
            self.assertFalse(os.path.exists(os.path.join(d, "x.obj")))

    def test_download_over_the_cap_is_refused_and_leaves_no_file(self):
        with tempfile.TemporaryDirectory() as d:
            src = os.path.join(d, "src.bin")
            with open(src, "wb") as f:
                f.write(b"x" * 5000)
            url = "file://" + src
            with self.assertRaises(ValueError):
                s.download(url, os.path.join(d, "o", "a.bin"), cap=4999)
            self.assertEqual(os.listdir(os.path.join(d, "o")), ["a.bin.part"])      # (the partial file is never taken for a model: only the final name is read)
            s.download(url, os.path.join(d, "o", "b.bin"), cap=5000)
            self.assertTrue(os.path.exists(os.path.join(d, "o", "b.bin")))

    def test_listing_page_cap(self):
        old = s.read_json
        s.read_json = lambda url: [{"name": "m" + url[-3:]}]
        try:
            with self.assertRaises(SystemExit):
                s.gso_names()
        finally:
            s.read_json = old

    def test_a_404_past_the_last_page_ends_the_listing_but_not_on_the_first(self):
        import urllib.error
        def fake(first_fails):
            def f(url):
                page = int(url.rsplit("=", 1)[1])
                if page == 1 and first_fails or page > 2:
                    raise urllib.error.HTTPError(url, 404, "Page not found", {}, io.BytesIO(b"{}"))
                return [{"name": f"m{page}"}]
            return f
        old = s_mod.read_json
        try:
            s_mod.read_json = fake(False)
            self.assertEqual(s_mod.gso_names(), ["m1", "m2"])
            s_mod.read_json = fake(True)
            with self.assertRaises(urllib.error.HTTPError):
                s_mod.gso_names()
        finally:
            s_mod.read_json = old

class Zip(unittest.TestCase):
    def test_model_obj_is_extracted_by_name_not_by_path(self):
        with tempfile.TemporaryDirectory() as d:
            zp = os.path.join(d, "m.zip")
            with zipfile.ZipFile(zp, "w") as z:
                z.writestr("../evil.txt", "x"); z.writestr("model.sdf", "<sdf/>"); z.writestr("meshes/model.obj", "v 0 0 0\n"); z.writestr("materials/textures/texture.png", "p")
            dest = os.path.join(d, "out", "meshes", "m.obj")
            with zipfile.ZipFile(zp) as z:
                s.extract_model(z, dest)
            with open(dest) as f: self.assertEqual(f.read(), "v 0 0 0\n")
            self.assertEqual(sorted(os.listdir(os.path.join(d, "out"))), ["meshes"])
            self.assertFalse(os.path.exists(os.path.join(os.path.dirname(d), "evil.txt")))

    def test_zip_without_a_mesh_is_an_error(self):
        with tempfile.TemporaryDirectory() as d:
            zp = os.path.join(d, "m.zip")
            with zipfile.ZipFile(zp, "w") as z:
                z.writestr("model.sdf", "<sdf/>")
            with zipfile.ZipFile(zp) as z, self.assertRaises(ValueError):
                s.extract_model(z, os.path.join(d, "x.obj"))

class Misc(unittest.TestCase):
    def test_fetch_refuses_a_directory_inside_the_repository(self):
        with self.assertRaises(SystemExit):
            s.fetch(os.path.join(s.tm.ROOT, "tmp_scanned_data"), "unused")

    def test_wilson_interval(self):
        lo, hi = s.wilson(6, 60)
        self.assertAlmostEqual(lo, 0.0467, places=3); self.assertAlmostEqual(hi, 0.2015, places=3)
        self.assertTrue(math_nan(s.wilson(0, 0)[0]))

def math_nan(x):
    return x != x

if __name__ == "__main__":
    unittest.main()
