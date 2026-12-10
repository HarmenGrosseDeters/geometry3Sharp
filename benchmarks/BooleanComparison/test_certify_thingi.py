"""Tests of data/certify_thingi.py (the driver of `certify thingi` and `region-compare thingi`): the plan with contact variants, the run with a faked tool
(the stderr tail of a failing case in its row and in the log, the exit code), the region summary (verdict counts, the exact fields, the exit code).
No mesh files and no tool: subprocess.run is replaced. Run: python3 -m unittest discover -s benchmarks/BooleanComparison -p 'test_certify_thingi.py' -v
"""
import contextlib, io, json, os, subprocess, sys, tempfile, unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "data"))
import certify_thingi as ct

def rows_file(rows):
    f = tempfile.NamedTemporaryFile("w", suffix=".jsonl", delete=False)
    f.write("".join(json.dumps(r) + "\n" for r in rows))
    f.close()
    return f.name

SAME = {"case": "fuzz-a-1", "op": "union", "verdict": "same", "t_off_ms": 10, "t_on_ms": 5, "tris": 100}
DIFF = {"case": "fuzz-slab-52", "op": "pred-only-second", "verdict": "surface differs", "message": "the exact difference has 6 triangles",
        "exact": "equal", "exact_tris": "12/12", "min_edge": 2.27e-13, "round_res": 4.44e-16, "repair_tol": 1.14e-13, "t_off_ms": 3, "t_on_ms": 2, "tris": 24}

def summary(rows):
    out = io.StringIO()
    path = rows_file(rows)
    try:
        with contextlib.redirect_stdout(out):
            code = ct.summary_region([path])
    finally:
        os.unlink(path)
    return code, out.getvalue()

class SummaryTests(unittest.TestCase):
    def test_same_and_not_compared_are_green(self):
        code, text = summary([SAME, dict(SAME, verdict="not compared (not clean)")])
        self.assertEqual(code, 0)
        self.assertIn("not compared (not clean)", text)

    def test_a_difference_is_red_and_prints_the_exact_fields(self):
        code, text = summary([SAME, DIFF])
        self.assertEqual(code, 1)
        self.assertIn("exact column of the differing rows", text)
        self.assertIn("equal 1", text)
        self.assertIn("fuzz-slab-52 pred-only-second surface differs", text)
        self.assertIn("min edge 2.27e-13, rounding resolution 4.44e-16, repair tolerance 1.14e-13", text)

    def test_error_timeout_and_process_failed_are_red_and_show_the_stderr_tail(self):
        for verdict in ("error", "timeout", "process failed"):
            code, text = summary([SAME, {"case": "contact-0001-mirror", "verdict": verdict, "message": "boom", "stderr_tail": "line1\nline2"}])
            self.assertEqual(code, 1, verdict)
            self.assertIn("contact-0001-mirror - " + verdict + ": boom", text)
            self.assertIn("stderr| line2", text)

    def test_snapped_contact_cases_are_counted(self):
        code, text = summary([SAME, dict(SAME, case="contact-0002-face-contact", snapped=2.0 ** -46, inexact_before="translation not exact"),
                              dict(SAME, case="contact-0002-face-contact", op="intersection", snapped=2.0 ** -46, inexact_before="translation not exact")])
        self.assertEqual(code, 0)
        self.assertIn("placed after a snap of both meshes to 2^-46 (no exact placement before; the planar faces keep their contact): 1", text)

    def test_no_rows_is_red(self):
        self.assertEqual(summary([])[0], 1)

class PlanTests(unittest.TestCase):
    def plan(self, variants):
        d = tempfile.mkdtemp()
        out = os.path.join(d, "cases.jsonl")
        with contextlib.redirect_stdout(io.StringIO()):
            ct.plan(out, 0, 0, 3, 1 << 30, variants)
        with open(out) as f:
            return [json.loads(l) for l in f if l.strip()]

    def test_the_variants_filter_the_contact_cases(self):
        everything = self.plan(None)
        only = self.plan(["ulp-shift"])
        self.assertGreater(len(everything), len(only))
        self.assertTrue(only)
        self.assertTrue(all(c["case"].endswith("-ulp-shift") for c in only))
        self.assertEqual(self.plan(["no-such-variant"]), [])

class RunTests(unittest.TestCase):
    def run_cases(self, fake):
        d = tempfile.mkdtemp()
        os.makedirs(os.path.join(d, "meshes"))
        open(os.path.join(d, "meshes", "1.stl"), "w").close()
        cases = os.path.join(d, "cases.jsonl")
        with open(cases, "w") as f:
            f.write(json.dumps({"case": "self-1", "args": ["self", "1"], "ids": ["1"]}) + "\n")
        out = os.path.join(d, "rows.jsonl")
        log = io.StringIO()
        real = subprocess.run
        subprocess.run = fake
        try:
            with contextlib.redirect_stdout(log), contextlib.redirect_stderr(io.StringIO()):
                code = ct.run(cases, d, out, 5, "tool.dll", "region-compare")
        finally:
            subprocess.run = real
        with open(out) as f:
            return code, [json.loads(l) for l in f if l.strip()], log.getvalue()

    def test_a_failing_process_keeps_the_last_stderr_lines_in_its_row_and_the_log(self):
        noise = "\n".join("line %d" % i for i in range(50))
        code, rows, log = self.run_cases(lambda *a, **k: subprocess.CompletedProcess(a, 1, stdout="", stderr=noise))
        self.assertEqual(code, 1)
        self.assertEqual(rows[-1]["verdict"], "process failed")
        tail = rows[-1]["stderr_tail"].splitlines()
        self.assertEqual(len(tail), ct.STDERR_LINES)
        self.assertEqual(tail[-1], "line 49")
        self.assertIn("stderr| line 49", log)
        self.assertNotIn("stderr| line 10", log)

    def test_an_error_row_of_the_tool_is_red_and_printed_with_its_message(self):
        row = json.dumps({"kind": "self", "verdict": "error", "message": "inexact transform: x"})
        code, rows, log = self.run_cases(lambda *a, **k: subprocess.CompletedProcess(a, 0, stdout=row + "\n", stderr="warning: something\n"))
        self.assertEqual(code, 1)
        self.assertEqual(rows[0]["stderr_tail"], "warning: something")
        self.assertIn("error: inexact transform: x", log)

    def test_same_rows_are_green_and_carry_no_tail(self):
        row = json.dumps({"op": "union", "verdict": "same"})
        code, rows, log = self.run_cases(lambda *a, **k: subprocess.CompletedProcess(a, 0, stdout=row + "\n", stderr="noise\n"))
        self.assertEqual(code, 0)
        self.assertNotIn("stderr_tail", rows[0])

    def test_a_timeout_keeps_the_tail(self):
        def fake(*a, **k):
            raise subprocess.TimeoutExpired(a, 5, output=b"", stderr=b"a\nb\n")
        code, rows, log = self.run_cases(fake)
        self.assertEqual(code, 1)
        self.assertEqual(rows[-1]["verdict"], "timeout")
        self.assertEqual(rows[-1]["stderr_tail"], "a\nb")

class TailTests(unittest.TestCase):
    def test_tail(self):
        self.assertEqual(ct.stderr_tail(None), "")
        self.assertEqual(ct.stderr_tail(b"x\ny"), "x\ny")
        self.assertEqual(ct.stderr_tail("\n".join(map(str, range(100)))).splitlines()[0], "80")


class DefectClusterCases(unittest.TestCase):
    """the defect-clusters cases: planned by name only (--only-case clusters-<id>-<op>[-<budget>]), run with the rotated copy, summarized"""

    def plan_names(self, names):
        d = tempfile.mkdtemp()
        out = os.path.join(d, "cases.jsonl")
        with contextlib.redirect_stdout(io.StringIO()):
            ct.plan(out, 0, 0, 0, 1 << 40, None, names)
        return ct.load_cases(out)

    def test_a_name_plans_its_case_and_only_that(self):
        cases = self.plan_names(["clusters-42327-union", "clusters-42327-difference-5000000"])
        self.assertEqual([c["case"] for c in cases], ["clusters-42327-union", "clusters-42327-difference-5000000"])
        self.assertEqual(cases[0]["args"], ["clusters", "42327", "union"])
        self.assertEqual(cases[1]["args"], ["clusters", "42327", "difference", "5000000"])
        self.assertEqual([c["ids"] for c in cases], [["42327"], ["42327"]])

    def test_a_malformed_name_is_an_error(self):
        for bad in ("clusters-42327", "clusters-x-union", "clusters-42327-xor", "clusters-42327-union-5e6", "clusters-1-union-2-3"):
            with self.assertRaises(ValueError):
                self.plan_names([bad])
        self.assertIsNone(ct.clusters_case("round-1-on"))

    def test_the_run_calls_defect_clusters_on_the_rotated_copy_and_prints_the_row(self):
        d = tempfile.mkdtemp()
        os.makedirs(os.path.join(d, "meshes"))
        open(os.path.join(d, "meshes", "42327.stl"), "w").close()
        cases = os.path.join(d, "cases.jsonl")
        with open(cases, "w") as f:
            f.write(json.dumps(ct.clusters_case("clusters-42327-union-5000000")) + "\n")
        seen = []
        row = {"kind": "clusters", "verdict": "measured"}
        def fake(cmd, **kw):
            seen.append(cmd)
            return subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(row) + "\n", stderr="noise\n")
        real = subprocess.run
        subprocess.run = fake
        log = io.StringIO()
        try:
            with contextlib.redirect_stdout(log):
                ct.run(cases, d, os.path.join(d, "rows.jsonl"), 10, "tool.dll", extra=["ops=union"])
        finally:
            subprocess.run = real
        mesh = os.path.join(d, "meshes", "42327.stl")
        self.assertEqual(seen, [["dotnet", "tool.dll", "defect-clusters", "rotated:" + mesh, "union", "5000000"]])
        self.assertIn(ct.ROW_PREFIX + json.dumps(dict(row, case="clusters-42327-union-5000000"), separators=(",", ":"))[:40], log.getvalue())
        self.assertNotIn("stderr_tail", ct.load_rows([os.path.join(d, "rows.jsonl")])[0])

    def test_the_summary_prints_the_cluster_table_apart(self):
        bins = [{"max_vertices": m, "clusters": c, "triangles": 3 * c} for m, c in zip([3, 5, 10, 15, 20, 50, 100, 1000, -1], [0, 2, 5, 1, 0, 0, 0, 0, 1])]
        r = {"case": "clusters-42327-union", "kind": "clusters", "verdict": "measured", "stopped": "pair tests", "evaluations": 15099,
             "pair_tests": 13005500, "exact_tests": 11917628, "remaining_intersections": 104186, "remaining_degenerate": 849, "clusters": 9,
             "bins": bins, "cluster_vertices_median": 7, "cluster_vertices_p90": 12, "cluster_vertices_max": 4000, "rounding_ms": 5414,
             "count_rejections": 1000, "count_rejection_tests": 1201000, "count_rejection_fewest": 9000, "count_rejection_ratios": [10, 0, 0, 0, 90, 900]}
        out = io.StringIO()
        path = rows_file([r, {"case": "clusters-1-difference", "verdict": "timeout"}, {"case": "self-5", "op": "union", "verdict": "certified"}])
        try:
            with contextlib.redirect_stdout(out):
                ct.summary([path])
        finally:
            os.unlink(path)
        text = out.getvalue()
        self.assertIn("| clusters-42327-union | measured | pair tests | 15,099 | 13,005,500 / 11,917,628 | 104,186 / 849 | 9 | 0 / 2 / 5 / 1 / 0 / 0 / 0 / 0 / 1 | 7 / 12 / 4000 | 5,414 |", text)
        self.assertIn("| clusters-1-difference | timeout", text)
        # (the bound of 4a: (1,201,000 - 9,000) of 11,917,628 exact tests)
        self.assertIn("| clusters-42327-union | 1,000 | 1,201,000 | 9,000 | 10.0 % | 10 / 0 / 0 / 0 / 90 / 900 |", text)
        self.assertIn("| self | 1 | 1 |", text)

if __name__ == "__main__":
    unittest.main()


class OnlyCaseAndExtraArgs(unittest.TestCase):
    """--only-case of plan and --extra of run (#1712, the follow-up dispatch of the mirror union): the defaults keep today's behaviour"""

    def plan_cases(self, **kw):
        d = tempfile.mkdtemp()
        out = os.path.join(d, "cases.jsonl")
        with contextlib.redirect_stdout(io.StringIO()):
            ct.plan(out, 0, 0, 3, 20000, ["mirror", "ulp-shift"], **kw)
        return [c["case"] for c in ct.load_cases(out)]

    def test_without_only_case_all_cases_are_planned(self):
        self.assertEqual(len(self.plan_cases()), 6)

    def test_only_case_keeps_exactly_those(self):
        self.assertEqual(self.plan_cases(only=["contact-0001-mirror"]), ["contact-0001-mirror"])
        self.assertEqual(sorted(self.plan_cases(only=["contact-0001-mirror", "contact-0000-ulp-shift"])), ["contact-0000-ulp-shift", "contact-0001-mirror"])

    def test_an_unknown_case_is_an_error_not_an_empty_plan(self):
        with self.assertRaises(SystemExit):
            self.plan_cases(only=["contact-0001-mirrr"])

    def fake_run(self, extra=None):
        d = tempfile.mkdtemp()
        os.makedirs(os.path.join(d, "meshes"))
        open(os.path.join(d, "meshes", "7.stl"), "w").close()
        cases = os.path.join(d, "cases.jsonl")
        with open(cases, "w") as f:
            f.write(json.dumps({"case": "contact-0001-mirror", "args": ["contact", "7", "7", "mirror", "0", "1", "0"], "ids": ["7"]}) + "\n")
        seen = []
        def fake(cmd, **kw):
            seen.append(cmd)
            row = {"verdict": "uncovered", "op": "union", "uncovered": 12, "pieces": 3, "t_check_ms": 99.5}
            return subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(row) + "\n", stderr="union C5: 5 ms")
        real = subprocess.run
        subprocess.run = fake
        out = io.StringIO()
        try:
            with contextlib.redirect_stdout(out):
                if extra is None: ct.run(cases, d, os.path.join(d, "rows.jsonl"), 10, "tool.dll")
                else: ct.run(cases, d, os.path.join(d, "rows.jsonl"), 10, "tool.dll", extra=extra)
        finally:
            subprocess.run = real
        return seen[0], out.getvalue()

    def test_run_without_extra_passes_nothing_more(self):
        cmd, _ = self.fake_run()
        self.assertEqual(cmd[-1], "0")                       # the last argument of the case: nothing appended
        self.assertEqual(cmd[2:5], ["certify", "thingi", "contact"])

    def test_extra_arguments_are_appended_after_the_case_arguments(self):
        cmd, text = self.fake_run(extra="ops=union clauses split=5".split())
        self.assertEqual(cmd[-3:], ["ops=union", "clauses", "split=5"])
        self.assertIn("[uncovered 12, pieces 3, checker 99.5 ms]", text)

    def test_the_uncovered_triangles_of_a_row_are_printed_one_per_line(self):
        tri = {"clause": "C5 (result against result before rounding)", "index": 7, "area": 1.5e-9, "corners": [[0, 0, 0], [1, 0, 0], [0, 1, 0]], "nearest": []}
        d = tempfile.mkdtemp()
        os.makedirs(os.path.join(d, "meshes")); open(os.path.join(d, "meshes", "7.stl"), "w").close()
        cases = os.path.join(d, "cases.jsonl")
        with open(cases, "w") as f:
            f.write(json.dumps({"case": "c", "args": ["contact", "7", "7", "mirror", "0", "1", "0"], "ids": ["7"]}) + "\n")
        def fake(cmd, **kw):
            row = {"verdict": "uncovered", "op": "union", "uncovered": 2, "pieces": 3, "t_check_ms": 1.0, "uncovered_triangles": [tri, dict(tri, index=8)]}
            return subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(row) + "\n", stderr="")
        real = subprocess.run; subprocess.run = fake; out = io.StringIO()
        try:
            with contextlib.redirect_stdout(out):
                ct.run(cases, d, os.path.join(d, "rows.jsonl"), 10, "tool.dll", extra=["dump-uncovered"])
        finally:
            subprocess.run = real
        lines = [l for l in out.getvalue().splitlines() if l.strip().startswith("uncovered|")]
        self.assertEqual(len(lines), 2)
        self.assertEqual(json.loads(lines[1].split("uncovered| ", 1)[1])["index"], 8)       # the counts of the row are in the log (the artifact cannot be read from every environment)


class RoundingComparison(unittest.TestCase):
    """--rounding of plan, the rounding-thingi cases of run and their summary (the comparison with Valque and Lazard 2025)"""

    def plan_cases(self, n, max_tris=1 << 40, **kw):
        d = tempfile.mkdtemp()
        out = os.path.join(d, "cases.jsonl")
        with contextlib.redirect_stdout(io.StringIO()):
            ct.plan(out, kw.get("n_self", 0), 0, 0, max_tris, None, None, n)
        return ct.load_cases(out)

    def test_two_cases_per_model_off_then_on_from_the_committed_list(self):
        cases = self.plan_cases(5)
        self.assertEqual(len(cases), 10)
        si = {k: n for k, n, _ in ct.tp.read_selfint()}
        for off, on in zip(cases[::2], cases[1::2]):
            k = off["ids"][0]
            self.assertEqual((off["case"], on["case"]), (f"round-{k}-off", f"round-{k}-on"))
            self.assertEqual((off["args"], on["args"]), (["rounding", k, "off"], ["rounding", k, "on"]))
            self.assertEqual(off["tris"], si[k])

    def test_the_order_is_seeded_and_a_prefix_does_not_depend_on_the_count(self):
        a, b = self.plan_cases(40), self.plan_cases(10)
        self.assertEqual([c["case"] for c in a[:20]], [c["case"] for c in b])
        ids = [c["ids"][0] for c in a[::2]]
        self.assertEqual(len(set(ids)), 40)
        self.assertNotEqual(ids, sorted(ids, key=int))       # (shuffled, not the list's order)
        self.assertEqual(ids, ct.seeded([k for k, _, _ in ct.tp.read_selfint()], ct.SEED_ROUNDING)[:40])

    def test_max_tris_bounds_the_models(self):
        cases = self.plan_cases(50, max_tris=5000)
        self.assertEqual(len(cases), 100)
        self.assertTrue(all(c["tris"] <= 5000 for c in cases))

    def test_the_self_unions_keep_their_order(self):
        # (seeded() replaced the inline shuffle of the self-unions: the same cases as before)
        tris = {k: n for k, n in ct.tp.read_clean()}
        pool = sorted((k for k in tris if tris[k] <= 20000), key=int)
        rng = ct.tp.SplitMix64(ct.SEED)
        for i in range(len(pool) - 1, 0, -1):
            j = rng.below(i + 1)
            pool[i], pool[j] = pool[j], pool[i]
        cases = self.plan_cases(0, max_tris=20000, n_self=25)
        self.assertEqual([c["case"] for c in cases], [f"self-{k}" for k in pool[:25]])

    def test_the_committed_list_is_the_metadata_set(self):
        rows = ct.tp.read_selfint()
        self.assertEqual(len(rows), 4524)                    # (Valque and Lazard 2025: 4524 self-intersecting models)
        self.assertTrue(all(c > 0 and n > 0 for _, n, c in rows))
        self.assertEqual([k for k, _, _ in rows], sorted((k for k, _, _ in rows), key=int))

    def run_rounding(self, fake, extra=("ops=union",)):
        d = tempfile.mkdtemp()
        os.makedirs(os.path.join(d, "meshes"))
        open(os.path.join(d, "meshes", "34783.stl"), "w").close()
        cases = os.path.join(d, "cases.jsonl")
        with open(cases, "w") as f:
            for m in ("off", "on"):
                f.write(json.dumps({"case": f"round-34783-{m}", "args": ["rounding", "34783", m], "ids": ["34783"]}) + "\n")
        seen = []
        def wrap(cmd, **kw):
            seen.append(cmd)
            return fake(cmd, **kw)
        real = subprocess.run
        subprocess.run = wrap
        log = io.StringIO()
        try:
            with contextlib.redirect_stdout(log):
                code = ct.run(cases, d, os.path.join(d, "rows.jsonl"), 10, "tool.dll", extra=list(extra))
        finally:
            subprocess.run = real
        with open(os.path.join(d, "rows.jsonl")) as f:
            return code, seen, [json.loads(l) for l in f if l.strip()], log.getvalue(), d

    def test_run_calls_rounding_thingi_with_the_mesh_and_the_mode_and_no_extra_arguments(self):
        row = {"kind": "rounding", "verdict": "clean"}
        code, seen, rows, log, d = self.run_rounding(lambda cmd, **kw: subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(row) + "\n", stderr="noise\n"))
        self.assertEqual(code, 0)
        mesh = os.path.join(d, "meshes", "34783.stl")
        self.assertEqual(seen, [["dotnet", "tool.dll", "rounding-thingi", mesh, "off"], ["dotnet", "tool.dll", "rounding-thingi", mesh, "on"]])
        self.assertEqual([r["case"] for r in rows], ["round-34783-off", "round-34783-on"])
        self.assertTrue(all("stderr_tail" not in r for r in rows))   # (a finished repair needs no tail)

    def test_run_forwards_localized_replay_only_to_rounding_thingi(self):
        row = {"kind": "rounding", "verdict": "clean"}
        code, seen, rows, log, d = self.run_rounding(
            lambda cmd, **kw: subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(row) + "\n", stderr=""),
            extra=("ops=union", "localized-replay"))
        self.assertEqual(code, 0)
        mesh = os.path.join(d, "meshes", "34783.stl")
        self.assertEqual(seen, [
            ["dotnet", "tool.dll", "rounding-thingi", mesh, "off", "localized-replay"],
            ["dotnet", "tool.dll", "rounding-thingi", mesh, "on", "localized-replay"],
        ])

    def test_run_forwards_refine_proto_flags_to_rounding_thingi(self):
        row = {"kind": "rounding", "verdict": "clean"}
        for flag in ("refine-proto", "keep-local", "keep-local-k1", "k1", "keep-local-after-grow", "keep-local-after-grow-proto"):
            code, seen, rows, log, d = self.run_rounding(
                lambda cmd, **kw: subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(row) + "\n", stderr=""),
                extra=("ops=union", flag))
            self.assertEqual(code, 0)
            mesh = os.path.join(d, "meshes", "34783.stl")
            self.assertEqual(seen, [
                ["dotnet", "tool.dll", "rounding-thingi", mesh, "off", flag],
                ["dotnet", "tool.dll", "rounding-thingi", mesh, "on", flag],
            ])

    def test_an_exception_row_keeps_the_tail_and_is_printed(self):
        row = {"kind": "rounding", "verdict": "exception", "message": "InvalidOperationException: x"}
        code, seen, rows, log, d = self.run_rounding(lambda cmd, **kw: subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(row) + "\n", stderr="trace\n"))
        self.assertEqual(rows[0]["stderr_tail"], "trace")
        self.assertIn("exception: InvalidOperationException: x", log)

    def summary_text(self, rows):
        out = io.StringIO()
        path = rows_file(rows)
        try:
            with contextlib.redirect_stdout(out):
                ct.summary([path])
        finally:
            os.unlink(path)
        return out.getvalue()

    def rows(self):
        base = {"kind": "rounding", "apply": True, "path": "ExactResolve", "exact_reason": "", "tris_in": 100, "tris_out": 90}
        return [
            dict(base, case="round-1-off", verdict="clean", not_clean="", total_ms=100, ms_exact_resolve=40),
            dict(base, case="round-1-on", verdict="clean", not_clean="", total_ms=120, ms_exact_resolve=70, resolve_clean=True, resolve_drift_rel=1e-9, resolve_removed_tris=0),
            dict(base, case="round-2-off", verdict="not clean", not_clean="self-intersections", total_ms=300, ms_exact_resolve=200),
            dict(base, case="round-2-on", verdict="clean", not_clean="", total_ms=200, ms_exact_resolve=100, resolve_clean=True, separated_clean=False,
                 resolve_drift_rel=2e-8, separated_drift_rel=3e-8, resolve_removed_tris=4, separated_removed_tris=2),
            dict(base, case="round-3-off", verdict="clean", not_clean="", total_ms=50, ms_exact_resolve=10),
            {"case": "round-3-on", "verdict": "timeout", "timeout_s": 10},
        ]

    def test_the_summary_counts_per_mode_and_pairs_the_verdicts(self):
        text = self.summary_text(self.rows())
        self.assertIn("| off | 3 | 2 | 1 | 0 | 0 | 0 | 0 | 0 |", text)
        self.assertIn("| on | 3 | 2 | 0 | 0 | 0 | 0 | 1 | 0 |", text)
        self.assertIn("| not clean | clean | 1 |", text)
        self.assertIn("| clean | timeout | 1 |", text)
        self.assertIn("| clean | clean | 1 |", text)
        self.assertIn("clean with SafeRounding off, not with it on: 3", text)
        self.assertIn("self-intersections 1", text)
        # on: model 2's last round is the separated one (not clean), model 1's the resolve's (clean); the drift is the larger of the two
        self.assertIn("| 1 of 2 | 1 | 3e-08 |", text)
        self.assertIn("| 1, 6 |", text)
        self.assertIn("over 2 models: median -35 ms", text)      # (the deltas -100 and 30: the mean of the two middle values)

    def test_rows_of_a_second_extra_argument_set_count_once(self):
        self.assertIn("| off | 3 | 2 | 1 | 0 | 0 | 0 | 0 | 0 |", self.summary_text(self.rows() + self.rows()))

    def test_the_rounding_columns_count_the_exact_resolve_results_only_and_skip_nan(self):
        rows = self.rows()
        rows[3] = dict(rows[3], path="Solidify")                 # (model 2 on: its rounding is that of a result not used)
        rows[1] = dict(rows[1], resolve_drift_rel="NaN")
        text = self.summary_text(rows)
        self.assertIn("| 1 of 1 | 0 | nan |", text)
        self.assertIn("| 0, 0 |", text)

    def failed_rows(self):
        base = {"kind": "rounding", "apply": False, "not_clean": "", "exact_reason": "x"}
        return [
            dict(base, case="round-7-off", verdict="failed", path="Repair", reason="nesting ambiguous: inner shells taken as cavities", total_ms=900),
            dict(base, case="round-7-on", verdict="failed", path="Repair", reason="nesting ambiguous: inner shells taken as cavities", total_ms=950),
            dict(base, case="round-8-off", verdict="failed", path="Solidify", reason="scale disparity: a part of the input is lost", total_ms=30000,
                 tris_in=500, ms_repair=1000, ms_exact=2000, ms_exact_resolve=1500, ms_solidify=5000, ms_solidify_grid=4000, ms_solidify_check=21000),
            dict(base, case="round-8-on", verdict="clean", path="ExactResolve", reason="", apply=True, total_ms=25000, tris_in=500, ms_exact=24000),
        ]

    def test_the_failures_are_listed_with_their_reason_not_only_the_result_check(self):
        # (the result of an Apply() that returns false can be clean: the reason is the repair's, NotCleanReason is empty)
        text = self.summary_text(self.failed_rows())
        self.assertIn("- round-7-off failed [Repair]: nesting ambiguous: inner shells taken as cavities; result: -; exact resolve: x", text)
        self.assertIn("| Repair | nesting ambiguous | 1 | 1 |", text)
        self.assertIn("| Solidify | scale disparity | 1 | 0 |", text)

    def test_the_cases_above_20_s_name_their_largest_top_level_phase(self):
        text = self.summary_text(self.failed_rows())
        self.assertIn("above 20 s (the rule's limit for one input), off 1, on 1", text)
        # (solidify.check is a top-level phase with a dotted name; solidify.grid is a sub-phase of solidify and not counted again)
        self.assertIn("- round-8-off 30000 ms, 500 triangles, Solidify, solidify_check 21000 ms", text)
        self.assertIn("- round-8-on 25000 ms, 500 triangles, ExactResolve, exact 24000 ms", text)
        self.assertLess(text.index("round-8-off 30000"), text.index("round-8-on 25000"))
        self.assertNotIn("round-7-off 900", text)

    def test_the_time_no_phase_covers(self):
        ph = ct.phases({"total_ms": 100, "ms_repair": 10, "ms_exact": 30, "ms_exact_resolve": 20, "ms_wrap": 5, "ms_wrap_fill": 4, "ms_solidify_finish": 7})
        self.assertEqual(ph, {"repair": 10, "exact": 30, "wrap": 5, "wrap_fill": 4, "solidify_finish": 7, "other": 44})

    def test_the_wrap_phases_are_top_level_and_the_solidify_own_are_not(self):
        # (a row of the #2427 re-run, 101952 off: end_phase restarts one timer, so wrap.simplify follows wrap and is not inside it; the
        # solidify's own phases are inside solidify)
        row = {"total_ms": 31888, "ms_exact": 491, "ms_exact_resolve": 250, "ms_solidify": 2083, "ms_solidify_contour": 2040,
               "ms_solidify_contour_octree": 793, "ms_solidify_check": 120, "ms_wrap": 17048, "ms_wrap_simplify": 11807, "ms_wrap_quality": 200}
        ph = ct.phases(row)
        self.assertEqual(set(ph), {"exact", "solidify", "solidify_check", "wrap", "wrap_simplify", "wrap_quality", "other"})
        self.assertEqual(ph["other"], 31888 - (491 + 2083 + 120 + 17048 + 11807 + 200))
        self.assertEqual(ct.head("scale disparity: x; y"), "scale disparity")
        self.assertEqual(ct.head(""), "(empty)")

    def test_the_summary_of_mixed_rows_prints_both_tables(self):
        text = self.summary_text(self.rows() + [{"case": "self-5", "op": "union", "verdict": "certified"}])
        self.assertIn("SafeRounding off and on", text)
        self.assertIn("| class | operations | certified", text)
        self.assertIn("| self | 1 | 1 |", text)


class RoundingShardsAndLogRows(unittest.TestCase):
    """--rounding N@OFFSET (shards of one sample) and the rows in the job log ("row| <json>"), read back by summary"""

    def cases(self, spec):
        d = tempfile.mkdtemp()
        out = os.path.join(d, "cases.jsonl")
        with contextlib.redirect_stdout(io.StringIO()):
            ct.plan(out, 0, 0, 0, 1 << 40, None, None, *ct.rounding_slice(spec))
        return [c["case"] for c in ct.load_cases(out)]

    def test_the_slice_syntax(self):
        self.assertEqual(ct.rounding_slice("300"), (300, 0))
        self.assertEqual(ct.rounding_slice("1500@3000"), (1500, 3000))
        self.assertEqual(ct.rounding_slice(0), (0, 0))
        for bad in ("-1", "5@-2", "x", "5@y"):
            with self.assertRaises(ValueError):
                ct.rounding_slice(bad)

    def test_shards_are_the_whole_sample_in_order_without_overlap(self):
        whole = self.cases("90")
        self.assertEqual(self.cases("30@0") + self.cases("30@30") + self.cases("30@60"), whole)
        self.assertEqual(self.cases("30"), self.cases("30@0"))
        self.assertEqual(len(self.cases("10@4520")), 2 * 4)          # (the last shard takes what is left: 4524 models)

    def test_the_run_prints_each_rounding_row_into_the_log_and_summary_reads_it_back_from_logs(self):
        d = tempfile.mkdtemp()
        os.makedirs(os.path.join(d, "meshes"))
        logs = []
        for shard, ids in enumerate((["11", "12"], ["13"])):
            for k in ids:
                open(os.path.join(d, "meshes", k + ".stl"), "w").close()
            cases = os.path.join(d, f"cases{shard}.jsonl")
            with open(cases, "w") as f:
                for k in ids:
                    for m in ("off", "on"):
                        f.write(json.dumps({"case": f"round-{k}-{m}", "args": ["rounding", k, m], "ids": [k]}) + "\n")
            def fake(cmd, **kw):
                row = {"kind": "rounding", "id": os.path.basename(cmd[3]).split(".")[0], "mode": cmd[4], "verdict": "clean", "not_clean": "",
                       "path": "ExactResolve", "total_ms": 7, "ms_exact_resolve": 3}
                return subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(row) + "\n", stderr="")
            real = subprocess.run
            subprocess.run = fake
            log = io.StringIO()
            try:
                with contextlib.redirect_stdout(log):
                    ct.run(cases, d, os.path.join(d, f"rows{shard}.jsonl"), 10, "tool.dll")
            finally:
                subprocess.run = real
            lines = [l for l in log.getvalue().splitlines() if l.startswith(ct.ROW_PREFIX)]
            self.assertEqual(len(lines), 2 * len(ids))
            # (as a GitHub job log has them: a timestamp before every line, and other lines between)
            path = os.path.join(d, f"job{shard}.log")
            with open(path, "w") as f:
                f.write("".join(f"2026-12-08T10:53:25.4353364Z {l}\n" for l in log.getvalue().splitlines()) + "2026-12-08T10:53:26Z ##[group]Report\n")
            logs.append(path)
        rows = ct.load_rows(logs)
        self.assertEqual(sorted(r["case"] for r in rows), sorted(f"round-{k}-{m}" for k in ("11", "12", "13") for m in ("off", "on")))
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            ct.summary(logs)
        self.assertIn("| off | 3 | 3 | 0 |", out.getvalue())
        self.assertIn("| clean | clean | 3 |", out.getvalue())

    def test_certify_cases_print_no_row_lines(self):
        d = tempfile.mkdtemp()
        os.makedirs(os.path.join(d, "meshes")); open(os.path.join(d, "meshes", "1.stl"), "w").close()
        cases = os.path.join(d, "cases.jsonl")
        with open(cases, "w") as f:
            f.write(json.dumps({"case": "self-1", "args": ["self", "1"], "ids": ["1"]}) + "\n")
        real = subprocess.run
        subprocess.run = lambda cmd, **kw: subprocess.CompletedProcess(cmd, 0, stdout=json.dumps({"op": "union", "verdict": "certified"}) + "\n", stderr="")
        log = io.StringIO()
        try:
            with contextlib.redirect_stdout(log):
                ct.run(cases, d, os.path.join(d, "rows.jsonl"), 10, "tool.dll")
        finally:
            subprocess.run = real
        self.assertNotIn(ct.ROW_PREFIX, log.getvalue())
