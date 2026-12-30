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

    def test_spikes_are_listed_and_do_not_change_the_verdict(self):
        rows = [{"case": f"{i}-Outward-0.02", "id": str(i), "mode": "Outward", "fraction": 0.02, "tris": 100, "verdict": "ok", "status": "Success", "ms": 10, "spike": x} for i, x in ((1, 0), (2, 3.75))]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "o.jsonl")
            with open(p, "w") as f:
                f.write("".join(json.dumps(r) + "\n" for r in rows))
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                t.summary([p])
        s = out.getvalue()
        self.assertIn("1 of 2 clean results have a vertex", s)
        self.assertIn("| 2 | 100 | Outward | 0.02 | 3.75 |", s)
        self.assertNotIn("| 1 | 100 | Outward | 0.02 | 0 |", s)
        self.assertIn("| Outward | 0.02 | 2 | 2 | 0 | 0 | 0 | 0 |", s)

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

class RuntimeSetup(unittest.TestCase):
    def test_pack_models_partitions_and_balances_by_cost(self):
        pool = [str(i) for i in range(1, 13)]
        cost = {k: float(100 if k in ("1", "2") else 10) for k in pool}
        parts = t.pack_models(pool, cost, 3)
        self.assertEqual(sorted(sum(parts, [])), sorted(pool))
        self.assertEqual(parts, t.pack_models(pool, cost, 3))            # deterministic
        loads = [sum(cost[k] for k in p) for p in parts]
        self.assertLessEqual(max(loads) - min(loads), 100)
        self.assertNotEqual(parts[0].count("1") + parts[0].count("2"), 2)  # the two heavy models are not together
        self.assertEqual([x for x in parts[0] if x in pool], sorted(parts[0], key=pool.index))   # the order of the pool is kept in a shard

    def test_pack_models_takes_the_heaviest_first(self):
        pool = [str(i) for i in range(1, 13)]
        cost = {k: float(i + 1) for i, k in enumerate(pool)}      # 2 .. 13 in pool order: only longest-first reaches the even split (30 each)
        loads = [sum(cost[k] for k in p) for p in t.pack_models(pool, cost, 3)]
        self.assertEqual(max(loads), min(loads))

    def test_pack_models_unknown_model_counts_as_the_median_and_no_cost_is_round_robin(self):
        pool = ["1", "2", "3", "4"]
        self.assertEqual(sorted(sum(t.pack_models(pool, {"1": 5.0, "2": 7.0}, 2), [])), pool)
        self.assertEqual(t.pack_models(pool, {}, 2), [["1", "3"], ["2", "4"]])

    def test_plan_with_cost_csv_partitions_the_models(self):
        with tempfile.TemporaryDirectory() as d:
            csvp = os.path.join(d, "c.csv")
            ids = [c["id"] for c in Plan().cases(count=12)]
            models = list(dict.fromkeys(ids))
            with open(csvp, "w") as f:
                f.write("id,seconds\n" + "".join(f"{k},{(i + 1) * 3}\n" for i, k in enumerate(models)))
            seen = []
            for sh in range(3):
                with contextlib.redirect_stdout(io.StringIO()):
                    t.plan(os.path.join(d, "x.jsonl"), 12, 20000, 12, ["0.01"], ["Outward"], sh, 3, cost_csv=csvp)
                seen += [c["id"] for c in t.load_cases(os.path.join(d, "x.jsonl"))]
            self.assertEqual(sorted(seen), sorted(models))

    def test_the_plan_command_passes_cost_csv_to_the_packing(self):
        """the command line (as the workflow calls it) must reach pack_models: a plan that ignores --cost-csv would give round robin"""
        models = list(dict.fromkeys(c["id"] for c in Plan().cases(count=12)))
        with tempfile.TemporaryDirectory() as d:
            csvp = os.path.join(d, "c.csv")
            with open(csvp, "w") as f:
                f.write("id,seconds\n" + "".join(f"{k},{1000 if i == 0 else 1}\n" for i, k in enumerate(models)))
            got = {}
            for sh in range(2):
                argv = ["thingi_offset.py", "plan", os.path.join(d, "x.jsonl"), "--count", "12", "--fractions", "0.02", "--modes", "Outward",
                        "--shard", str(sh), "--shards", "2", "--cost-csv", csvp]
                from unittest import mock
                with mock.patch.object(sys, "argv", argv), contextlib.redirect_stdout(io.StringIO()):
                    t.main()
                got[sh] = list(dict.fromkeys(c["id"] for c in t.load_cases(os.path.join(d, "x.jsonl"))))
            self.assertEqual(got[0], [models[0]])                       # the heavy model alone
            self.assertEqual(sorted(got[1]), sorted(models[1:]))        # (round robin would give 6 and 6)

    def run_cases(self, early_stop, outcomes):
        """runs a 2-case plan (variants p50 and p90 of one model) with the process replaced by the given outcomes: "timeout" or a verdict"""
        import subprocess
        from unittest import mock
        calls = []
        def fake(cmd, **kw):
            calls.append(cmd)
            o = outcomes[len(calls) - 1]
            if o == "timeout":
                raise subprocess.TimeoutExpired(cmd, 1)
            return mock.Mock(returncode=0, stdout=json.dumps({"verdict": o, "tris": 12}) + "\n", stderr="")
        with tempfile.TemporaryDirectory() as d:
            cp, out = os.path.join(d, "c.jsonl"), os.path.join(d, "o.jsonl")
            with contextlib.redirect_stdout(io.StringIO()):
                t.plan(cp, 1, 20000, 12, ["0.02"], ["Outward"], 0, 1, variants=[("master", 50), ("master", 90), ("master", 91)])
                with mock.patch.object(t.subprocess, "run", fake), mock.patch.object(t, "mesh_path", lambda d, i: "m"):
                    t.run(cp, d, out, 5, "tool.dll", (), early_stop)
            with open(out) as f:
                return [json.loads(l) for l in f], len(calls)

    def test_early_stop_skips_the_other_frames_of_a_case_whose_original_frame_timed_out(self):
        rows, calls = self.run_cases(True, ["timeout"])
        self.assertEqual(calls, 1)
        self.assertEqual([r["verdict"] for r in rows], ["timeout", t.SKIPPED, t.SKIPPED])
        self.assertTrue(all(r["wall_s"] == 0 for r in rows[1:]))

    def test_early_stop_off_runs_every_frame(self):
        rows, calls = self.run_cases(False, ["timeout", "ok", "ok"])
        self.assertEqual((calls, [r["verdict"] for r in rows]), (3, ["timeout", "ok", "ok"]))

    def test_early_stop_keeps_running_when_the_original_frame_is_fine(self):
        rows, calls = self.run_cases(True, ["ok", "timeout", "ok"])
        self.assertEqual((calls, [r["verdict"] for r in rows]), (3, ["ok", "timeout", "ok"]))

    def test_skipped_rows_are_not_counted_in_the_summary(self):
        rows = [{"case": "5-Outward-0.02-master-p50", "id": "5", "mode": "Outward", "fraction": "0.02", "variant": "master", "perm": 50, "verdict": "timeout", "tris": 12},
                {"case": "5-Outward-0.02-master-p90", "id": "5", "mode": "Outward", "fraction": "0.02", "variant": "master", "perm": 90, "verdict": t.SKIPPED, "tris": 12}]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "r.jsonl")
            with open(p, "w") as f:
                f.write("".join(json.dumps(r) + "\n" for r in rows))
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                t.summary([p])
        text = buf.getvalue()
        self.assertIn("1 rows were skipped", text)
        self.assertIn("| master | 1 | 0 | 1 |", text)      # one run in the variant table, not two

class Compare(unittest.TestCase):
    def rows(self, d, name, ids, verdicts):
        p = os.path.join(d, name)
        with open(p, "w") as f:
            for i in ids:
                for perm, v in zip((50, 90, 91), verdicts[i]):
                    f.write(json.dumps({"case": f"{i}-Outward-0.02-master-p{perm}", "id": i, "mode": "Outward", "fraction": "0.02", "variant": "master", "perm": perm,
                                        "verdict": v, "tris": 12}) + "\n")
        return p

    def run_compare(self, a, b):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            code = t.compare([a], [b])
        return code, buf.getvalue()

    def test_compare_refuses_runs_on_different_models(self):
        with tempfile.TemporaryDirectory() as d:
            v = {"1": ["ok", "ok", "ok"], "2": ["ok", "ok", "ok"], "3": ["ok", "ok", "ok"]}
            a = self.rows(d, "a.jsonl", ["1", "2"], v)
            b = self.rows(d, "b.jsonl", ["1", "3"], v)
            code, text = self.run_compare(a, b)
            self.assertEqual(code, 2)
            self.assertIn("REFUSED", text)
            self.assertNotIn("comparable", text)       # no numbers

    def test_compare_refuses_runs_with_different_variants(self):
        with tempfile.TemporaryDirectory() as d:
            a = self.rows(d, "a.jsonl", ["1"], {"1": ["ok", "ok", "ok"]})
            b = self.rows(d, "b.jsonl", ["1"], {"1": ["ok", "ok"]})        # one order less
            self.assertEqual(self.run_compare(a, b)[0], 2)

    def test_compare_counts_flips_and_original_changes_on_the_same_cases(self):
        with tempfile.TemporaryDirectory() as d:
            a = self.rows(d, "a.jsonl", ["1", "2"], {"1": ["ok", "refused", "ok"], "2": ["ok", "ok", "ok"]})
            b = self.rows(d, "b.jsonl", ["1", "2"], {"1": ["ok", "ok", "ok"], "2": ["refused", "refused", "refused"]})
            code, text = self.run_compare(a, b)
            self.assertEqual(code, 0)
            self.assertIn("run 1: 2 cases, 2 comparable, 1 cases with a class flip, flips per order {90: 1}", text)
            self.assertIn("run 2: 2 cases, 2 comparable, 0 cases with a class flip", text)
            self.assertIn("('ok', 'refused'): 1", text)

    def test_plan_writes_its_inputs_and_models_next_to_the_cases(self):
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            t.plan(os.path.join(d, "c.jsonl"), 5, 20000, 12, ["0.02"], ["Outward"], 0, 1)
            with open(os.path.join(d, "c.jsonl.meta.json")) as f:
                meta = json.load(f)
            self.assertEqual((meta["count"], meta["max_tris"], meta["shards"]), (5, 20000, 1))
            self.assertEqual(len(meta["models"]), 5)

if __name__ == "__main__":
    unittest.main()
