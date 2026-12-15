# python3 benchmarks/RepairFidelityThingi/test_thingi_fidelity.py: the planning and the summary of thingi_fidelity.py (no network, no dotnet)
import contextlib, io, json, os, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import thingi_fidelity as t

class Plan(unittest.TestCase):
    def cases(self, **kw):
        a = dict(count=0, max_tris=t.MAX_TRIS, mode="on", shard=0, shards=1)
        a.update(kw)
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            t.plan(os.path.join(d, "c.jsonl"), **a)
            return t.load_cases(os.path.join(d, "c.jsonl"))

    def test_prefix_does_not_depend_on_count(self):
        ids = lambda cs: [c["id"] for c in cs]
        self.assertEqual(ids(self.cases(count=10)), ids(self.cases(count=25))[:10])

    def test_all_models_up_to_one_million(self):
        cs = self.cases()
        self.assertEqual(len(cs), 4476)
        self.assertTrue(all(c["tris"] <= 1000000 for c in cs))

    def test_ids_select_exactly_those_models_in_order(self):
        cs = self.cases(ids=["45561", "37989"], shards=1)
        self.assertEqual([c["id"] for c in cs], ["45561", "37989"])
        with self.assertRaises(SystemExit), contextlib.redirect_stdout(io.StringIO()):
            self.cases(ids=["1"])

    def test_shards_partition(self):
        whole = {c["case"] for c in self.cases()}
        parts = [{c["case"] for c in self.cases(shard=i, shards=7)} for i in range(7)]
        self.assertEqual(set().union(*parts), whole)
        self.assertEqual(sum(len(p) for p in parts), len(whole))

class TimeoutRow(unittest.TestCase):
    # a case that times out has no row from the tool: the driver writes one and adds what the tool's stderr markers say (#2818)
    def run_timeout(self, stderr):
        import subprocess
        from unittest import mock
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            cases, out = os.path.join(d, "c.jsonl"), os.path.join(d, "r.jsonl")
            with open(cases, "w") as f:
                f.write(json.dumps({"case": "1-on", "id": "1", "mode": "on", "tris": 10}) + "\n")
            with open(os.path.join(d, "1.stl"), "w") as f:
                f.write("x")
            def boom(*a, **k):
                raise subprocess.TimeoutExpired(a[0], 1, stderr=stderr)
            with mock.patch.object(t.subprocess, "run", boom), mock.patch.object(t, "mesh_path", lambda dd, k: os.path.join(dd, "1.stl")):
                t.run(cases, d, out, 1, 10, "tool")
            return t.load_rows([out])[0]

    def test_marker_after_apply_and_last_measure_stage(self):
        r = self.run_timeout(b"apply_done ms=37769 ok=True path=ExactResolve\nmeasure_stage start t_ms=0\nmeasure_stage fidelity_metrics t_ms=1234\n")
        self.assertEqual((r["verdict"], r["apply_done"], r["apply_done_ms"]), ("timeout", True, 37769))
        self.assertEqual((r["last_measure_stage"], r["last_measure_stage_ms"]), ("fidelity_metrics", 1234))

    def test_no_marker_means_apply_did_not_finish(self):
        r = self.run_timeout(None)
        self.assertEqual((r["verdict"], r["apply_done"]), ("timeout", False))
        self.assertNotIn("last_measure_stage", r)

class Summary(unittest.TestCase):
    def rows(self):
        base = {"verdict": "clean", "path": "ExactResolve", "tris_in": 100, "tris_out": 120, "apply_ms": 5, "fm_ok": True, "hd_ok": True}
        r = []
        for i, vc in enumerate((0.0, 0.002, -0.2)):
            r.append(dict(base, case=f"{i}-on", id=str(i), vol_change=vc, vol_missing=0.0, vol_extra=0.0, vol_iou=1.0, hd_res_in=1e-6,
                          outer_max_in_res="NaN", max_in_res=0.0, chamfer=0.0, outer_vol_change=0.0))
        r.append({"case": "9-on", "id": "9", "verdict": "failed", "tris_in": 5, "path": "None", "reason": "x"})
        return r

    def test_log_lines_and_outliers(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "log.txt")
            with open(p, "w") as f:
                for r in self.rows():
                    f.write("2026-12-11T10:00:00Z row| " + json.dumps(r) + "\n")
                f.write("noise line\n")
                f.write("2026-12-11T10:00:01Z row| " + json.dumps(self.rows()[0]) + "\n")   # a duplicate case counts once
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                t.summary([p])
        s = out.getvalue()
        self.assertIn("(4 cases)", s)
        self.assertIn("failed 1", s)
        # one of three above 0.001 and 0.01 and 0.05 differently: 0.002 > 0.001; 0.2 > all three
        self.assertRegex(s, r"\| volume change vs the reference solid[^\n]*\| 2 \(66\.7 %\) \| 1 \(33\.3 %\) \| 1 \(33\.3 %\) \|")
        self.assertIn("| 2 | 100 | 120 | ExactResolve | 2.000e-01 |", s)

class External(unittest.TestCase):
    def test_external_section_pairs_with_ours(self):
        base = {"fm_ok": True, "hd_ok": True, "open_edges_in": 0, "path": "Repair", "tris_in": 10, "tris_out": 10,
                "wn_matrix": [0, 0, 0, 0, 0, 100, 0, 0, 0, 0, 100, 0, 0, 0, 0, 0], "vol_iou": 1.0, "hd_res_in": 1e-7}
        worse = dict(base, wn_matrix=[0, 0, 0, 0, 0, 100, 0, 0, 0, 100, 0, 0, 0, 0, 0, 0], vol_iou=0.5)   # the external result lost the one-layer space
        rows = [dict(base, case="1-on", id="1", verdict="clean"), dict(worse, case="1-on-meshfix", id="1", verdict="clean", tool="meshfix"),
                {"case": "2-on-meshfix", "id": "2", "verdict": "tool failed", "tool": "meshfix"}]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "r.jsonl")
            with open(p, "w") as f:
                for r in rows: f.write(json.dumps(r) + "\n")
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                t.summary([p])
        s = out.getvalue()
        self.assertIn("## meshfix on the same models (2 cases)", s)
        self.assertIn("tool failed 1", s)
        self.assertIn("winding number 1 - IoU: ours closer 1, meshfix closer 0, equal 0", s)
        self.assertIn("volume IoU (higher is closer): ours closer 1", s)

class Nesting(unittest.TestCase):
    def test_classes(self):
        c = t.nest_class
        self.assertEqual(c({"verdict": "failed", "reason": "nesting ambiguous: inner shells taken as cavities"}), "refused")
        base = {"verdict": "clean", "closed_pos_parts_in": 0, "closed_neg_parts_in": 2, "inside_out_parts_out": 1}
        self.assertEqual(c(base), "inward_cavity")
        self.assertEqual(c(dict(base, closed_pos_parts_in=1)), "mixed_cavity")
        self.assertIsNone(c(dict(base, inside_out_parts_out=0)))
        self.assertEqual(c(dict(base, inside_out_parts_out=0, flipped_by_nesting=1)), "outward_union")
        self.assertIsNone(c({"verdict": "failed", "reason": "scale disparity"}))
        self.assertIsNone(c({"verdict": "clean"}))     # (rows of an older run have no part counts)

    def test_summary_counts_them(self):
        rows = [{"case": "1-on", "id": "1", "verdict": "failed", "reason": "nesting ambiguous: x", "tris_in": 5},
                {"case": "2-on", "id": "2", "verdict": "clean", "closed_pos_parts_in": 0, "closed_neg_parts_in": 3, "inside_out_parts_out": 2, "tris_in": 5, "fm_ok": True},
                {"case": "3-on", "id": "3", "verdict": "clean", "closed_pos_parts_in": 0, "closed_neg_parts_in": 2, "inside_out_parts_out": 1, "tris_in": 5, "fm_ok": True}]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "r.jsonl")
            with open(p, "w") as f:
                for r in rows: f.write(json.dumps(r) + "\n")
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                t.summary([p])
        s = out.getvalue()
        self.assertIn("silently read as a cavity (#2609) | 2 | 2, 3 |", s)
        self.assertIn("refused (\"nesting ambiguous\") | 1 | 1 |", s)

class Winding(unittest.TestCase):
    def test_derived_shares(self):
        m = [0] * 16
        m[2 * 4 + 2] = 60      # input one layer, result one layer
        m[2 * 4 + 1] = 20      # input one layer, result outside (lost)
        m[1 * 4 + 2] = 20      # input outside, result one layer (added)
        m[1 * 4 + 1] = 100
        d = t.wn_derived({"wn_matrix": m})
        self.assertAlmostEqual(d["wn_lost"], 20 / 80)
        self.assertAlmostEqual(d["wn_added"], 20 / 80)
        self.assertAlmostEqual(d["wn_1miou"], 1 - 60 / 100)

    def test_inside_out_input_counts_as_occupied(self):
        m = [0] * 16
        m[0 * 4 + 2] = 50      # input inside-out, result one layer: kept
        self.assertEqual(t.wn_derived({"wn_matrix": m})["wn_lost"], 0)

    def test_no_matrix(self):
        self.assertIsNone(t.wn_derived({}))
        self.assertIsNone(t.wn_derived({"wn_matrix": [0] * 16}))

if __name__ == "__main__":
    unittest.main()
