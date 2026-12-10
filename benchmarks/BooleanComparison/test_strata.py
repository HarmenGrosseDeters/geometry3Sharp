"""Tests of the strata of the stratified boolean benchmark (data/strata.py): the stratum of each axis from the features at its thresholds,
the outcome tiers, the Wilson interval, the shifted geometric mean, the report (coverage header, tiers, shared-subset timing) and the
features of a manifest without a boolean (needs the built tool).
Run: python3 -m unittest discover -s benchmarks/BooleanComparison -p 'test_strata.py' -v
"""
import io, json, math, os, sys, tempfile, unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "data"))
DLL = os.environ.get("BOOLCMP_TOOL", os.path.join(HERE, "bin/Release/net10.0/BooleanComparison.dll"))
os.environ["BOOLCMP_TOOL"] = DLL
import strata as S
from test_thingi_pairs import write_off, cube

BASE = {"tris_a": 2000, "tris_b": 3000, "reason_a": "", "reason_b": "", "components_a": 1, "components_b": 1, "boxes_overlap": True,
        "candidate_pairs": 500, "candidates_per_tri_mean": 3.0, "candidates_per_tri_max": 12, "overlap_fraction": 0.3, "coplanar_pairs": 0,
        "near_coincident_pairs": 0, "max_valence_overlap": 8, "largest_coplanar_patch_overlap": 4, "max_cluster_cell_overlap": 1,
        "aspect_p99": 20.0, "min_angle_deg": 5.0, "center_over_diag": 0.1, "diag_ratio": 1.2, "full_mantissa": 0.1, "boundary_edges": 0,
        "boundary_vertices_overlap": 0, "candidates_per_tri_p99": 9, "overlap_tris": 1500, "aspect_p99_overlap": 20.0, "min_angle_deg_overlap": 5.0}
# the model table (model id -> model features): the precision of the models before the placement
MODELS = {"1": {"full_mantissa": 0.0}, "2": {"full_mantissa": 0.1}, "7": {"full_mantissa": 0.0}, "9": {"full_mantissa": 0.0}}

def row(cls="thingi-pairs", file="p0000_1+2", method="ours", features=None, **kw):
    r = {"class": cls, "file": file, "method": method, "input": {"features": dict(BASE, **(features or {}))}, "ie_error": 0.0, "diff_error": 0.0}
    for op in S.OPS:
        r.update({f"{op}_status": "ok", f"{op}_clean_reason": "", f"{op}_ms": 100, f"{op}_manifold_closed": True, f"{op}_selfint": 0})
    r.update(kw)
    return r

class AxisTests(unittest.TestCase):
    def axis(self, a, models=MODELS, **f):
        return S.strata(row(features=f), None, models)[a]

    def test_the_base_pair_is_the_ordinary_stratum_of_every_axis(self):
        self.assertEqual(S.strata(row(), None, MODELS), {"scale": "small", "validity": "clean-manifold", "contact": "generic-transverse", "density": "moderate",
                                           "combinatorial": "normal", "rounding": "well-shaped", "coordinates": "unit-origin", "operation": "binary"})

    def test_scale_at_its_thresholds(self):
        self.assertEqual(self.axis("scale", tris_a=4999, tris_b=5000), "small")
        self.assertEqual(self.axis("scale", tris_a=5000, tris_b=5000), "medium")
        self.assertEqual(self.axis("scale", tris_a=50000, tris_b=50000), "large")
        self.assertEqual(self.axis("scale", tris_a=100, tris_b=5000), "asymmetric")       # ratio 50
        self.assertEqual(self.axis("scale", tris_a=101, tris_b=5000), "small")            # ratio 49.5

    def test_validity_from_the_reasons_the_boundaries_and_the_components(self):
        self.assertEqual(self.axis("validity", reason_b="self-intersections"), "self-intersecting")
        self.assertEqual(self.axis("validity", reason_a="not closed", boundary_edges=6, boundary_vertices_overlap=0), "open-far")
        self.assertEqual(self.axis("validity", reason_a="not closed", boundary_edges=6, boundary_vertices_overlap=2), "open-crossed")
        self.assertEqual(self.axis("validity", reason_a="bowties"), "non-manifold-degenerate")
        self.assertEqual(self.axis("validity", components_b=3), "multi-component")

    def test_contact_from_the_placement_before_the_features(self):
        r = row(cls="thingi-contact", file="ulp-shift_p0003_1+1", features={"coplanar_pairs": 5})
        self.assertEqual(S.strata(r)["contact"], "near-coincident")
        r = row(cls="abc-pairs-contact", file="c0001_face-contact_7+9")
        self.assertEqual(S.strata(r)["contact"], "exact-coplanar")
        self.assertEqual(self.axis("contact", coplanar_pairs=1), "exact-coplanar")
        self.assertEqual(self.axis("contact", near_coincident_pairs=1), "near-coincident")
        self.assertEqual(self.axis("contact", candidate_pairs=0), "disjoint-contained")
        self.assertEqual(self.axis("contact", boxes_overlap=False), "disjoint-contained")

    def test_density_at_its_thresholds(self):
        self.assertEqual(self.axis("density", overlap_fraction=0.009, candidates_per_tri_mean=1.9), "sparse")
        self.assertEqual(self.axis("density", overlap_fraction=0.01, candidates_per_tri_mean=1.9), "moderate")
        self.assertEqual(self.axis("density", candidates_per_tri_mean=8.1), "dense-local")
        self.assertEqual(self.axis("density", candidates_per_tri_max=51), "dense-local")
        # (owner 2026-12-09) face amplification on the p99 of the candidates per triangle, not the maximum;
        # (coordinator 2026-12-09) above 1000
        self.assertEqual(self.axis("density", candidates_per_tri_p99=1001, candidates_per_tri_max=5000), "face-amplified")
        self.assertEqual(self.axis("density", candidates_per_tri_p99=1000, candidates_per_tri_max=5000), "dense-local")
        self.assertEqual(self.axis("density", candidates_per_tri_p99=101, candidates_per_tri_max=40), "moderate")
        self.assertEqual(self.axis("density", candidates_per_tri_p99=None), "unknown")      # a row measured before the p99

    def test_combinatorial_rounding_and_coordinates_at_their_thresholds(self):
        self.assertEqual(self.axis("combinatorial", max_valence_overlap=256), "high-valence-hub")
        # (owner 2026-12-09) the planar patch relative to the overlap's triangles: more than 100 and at least a fifth of them
        self.assertEqual(self.axis("combinatorial", largest_coplanar_patch_overlap=300, overlap_tris=1500), "large-planar-patch")
        self.assertEqual(self.axis("combinatorial", largest_coplanar_patch_overlap=299, overlap_tris=1500), "normal")
        self.assertEqual(self.axis("combinatorial", largest_coplanar_patch_overlap=100, overlap_tris=200), "normal")
        # (without overlap_tris: the share of the overlap times the sizes, 0.3 x 5000)
        self.assertEqual(self.axis("combinatorial", largest_coplanar_patch_overlap=300, overlap_tris=None), "large-planar-patch")
        self.assertEqual(self.axis("rounding", max_cluster_cell_overlap=16), "micro-cluster-prone")
        # (owner 2026-12-09) slivers count inside the overlap box only
        self.assertEqual(self.axis("rounding", aspect_p99_overlap=1001.0), "sliver-rich")
        self.assertEqual(self.axis("rounding", aspect_p99_overlap=1000.0), "well-shaped")
        # (coordinator 2026-12-09) the smallest angle (one triangle) no longer makes a pair sliver-rich
        self.assertEqual(self.axis("rounding", min_angle_deg_overlap=0.001), "well-shaped")
        self.assertEqual(self.axis("rounding", aspect_p99=1e9, min_angle_deg=0.0), "well-shaped")      # a sliver outside the overlap
        self.assertEqual(self.axis("rounding", aspect_p99_overlap=None), "unknown")
        self.assertEqual(self.axis("coordinates", center_over_diag=1001.0), "far-from-origin")
        self.assertEqual(self.axis("coordinates", diag_ratio=1000.0), "scale-mismatch")
        # (owner 2026-12-09) full mantissa from the models before the placement, not the placed coordinates
        self.assertEqual(self.axis("coordinates", full_mantissa=1.0), "unit-origin")
        self.assertEqual(self.axis("coordinates", models=dict(MODELS, **{"2": {"full_mantissa": 0.6}})), "full-mantissa")
        self.assertEqual(self.axis("coordinates", models={}), "unknown")
        self.assertEqual(self.axis("coordinates", models={}, center_over_diag=1001.0), "far-from-origin")

    def test_a_row_without_a_new_feature_takes_it_from_the_table(self):
        old = {k: v for k, v in BASE.items() if k != "candidates_per_tri_p99"}
        r = row(features=None)
        r["input"]["features"] = old
        self.assertEqual(S.strata(r, None, MODELS)["density"], "unknown")
        table = {("thingi-pairs", "p0000_1+2"): {"candidates_per_tri_p99": 1500, "candidates_per_tri_mean": 1.0}}
        s = S.strata(r, table, MODELS)
        self.assertEqual(s["density"], "face-amplified")               # the p99 of the table
        self.assertEqual(S.features_of(r, table)["candidates_per_tri_mean"], 3.0)     # the row's own value wins

    def test_model_ids_from_the_input_or_the_file_name(self):
        self.assertEqual(S.model_ids({"file": "p0000_12+34", "input": {}}), ("12", "34"))
        self.assertEqual(S.model_ids({"file": "g0001_x_y_z+u_v", "input": {"a": "x_y_z", "b": "u_v"}}), ("x_y_z", "u_v"))

    def test_without_features_the_row_decides_only_what_it_knows(self):
        r = {"class": "abc-chained", "file": "ucd_p0000_a+b+c", "method": "ours", "step": 1, "input": {"trisA": 400, "trisB": 600}}
        s = S.strata(r)
        self.assertEqual((s["scale"], s["operation"]), ("small", "short-chain"))
        for a in ("validity", "contact", "density", "combinatorial", "rounding", "coordinates"):
            self.assertEqual(s[a], "unknown", a)
        # a feature table by (class, file) fills them
        s = S.strata(r, {("abc-chained", "ucd_p0000_a+b+c"): BASE})
        self.assertEqual(s["density"], "moderate")

    def test_the_procedural_chains_take_their_operation_stratum_from_the_class_depth(self):
        for depth, want in ((5, "short-chain"), (25, "deep-chain"), (100, "deep-chain")):
            r = {"class": f"strata-proc-chain-{depth}", "file": f"chain_d{depth}", "method": "ours", "input": {}}
            self.assertEqual(S.strata(r)["operation"], want, depth)
        r = {"class": "strata-proc-nary-27", "file": "nary_k27", "method": "ours", "input": {}}
        self.assertEqual(S.strata(r)["operation"], "n-ary")
        self.assertEqual(S.strata({"class": "strata-proc-hub", "file": "x", "method": "ours", "input": {}})["operation"], "binary")

class TierAndStatisticsTests(unittest.TestCase):
    def test_a_sequence_row_is_judged_on_its_final_result(self):
        ok = {"final_status": "ok", "final_wclosed": True, "final_manifold_closed": True, "final_selfint": 0, "final_degenerate": 0,
              "final_zero_area": 0, "final_pinch_edges": 0, "final_pinch_vertices": 0, "final_unpaired_edges": 0, "expected_error": 1e-15}
        self.assertEqual(S.tier(ok, "final"), "clean")
        self.assertEqual(S.tier(dict(ok, final_selfint=2), "final"), "broken")
        self.assertEqual(S.tier(dict(ok, final_manifold_closed=False), "final"), "broken")
        self.assertEqual(S.tier(dict(ok, expected_error=1e-3), "final"), "broken")
        self.assertEqual(S.tier(dict(ok, final_status="timeout"), "final"), "failed")
        for flag, bad in (("final_wclosed", False), ("final_manifold_closed", False), ("final_selfint", 1), ("final_degenerate", 1),
                          ("final_zero_area", 1), ("final_unpaired_edges", 1)):
            self.assertEqual(S.tier(dict(ok, **{flag: bad}), "final"), "broken", flag)
        # a pinch is correct and clean, as in the binary rows (owner 2026-11-17)
        self.assertEqual(S.tier(dict(ok, final_pinch_edges=2, final_pinch_vertices=1), "final"), "clean")

    def test_the_report_counts_the_chain_rows_in_their_operation_stratum(self):
        row = {"class": "strata-proc-chain-25", "file": "chain_d25", "method": "ours", "final_status": "ok", "final_wclosed": True,
               "final_manifold_closed": True, "final_selfint": 0, "final_degenerate": 0, "final_zero_area": 0, "final_pinch_edges": 0,
               "final_pinch_vertices": 0, "final_unpaired_edges": 0, "final_ms": 5, "expected_error": 0, "input": {}}
        out = io.StringIO()
        S.report([row], out=out)
        # (the worst-stratum line needs 3 accepted operations of the reference: three chain rows put the stratum there)
        rows = [dict(row, file=f"chain_d{i}") for i in range(3)]
        out3 = io.StringIO()
        S.report(rows, out=out3)
        self.assertIn("Worst stratum for ours: ", out3.getvalue())
        self.assertRegex(out.getvalue(), r"\| operation \| deep-chain \| ours \| 1 \| 1 \| 0 \| 0 \| 1 \|")
    def test_tiers(self):
        self.assertEqual(S.tier(row(), "union"), "clean")
        self.assertEqual(S.tier(row(union_status="rejected"), "union"), "rejected")
        self.assertEqual(S.tier(row(union_status="timeout"), "union"), "failed")
        self.assertEqual(S.tier(row(union_clean_reason="empty"), "union"), "clean")
        # (owner 2026-12-09) emptied by the thin-solid rule: its own tier, neither clean nor broken
        self.assertEqual(S.tier(row(union_clean_reason="empty", union_removed_components=2), "union"), "emptied")
        self.assertEqual(S.tier(row(union_clean_reason="empty", union_removed_components=2, ie_error=1e-3), "union"), "emptied")
        self.assertEqual(S.tier(row(union_clean_reason="empty", ie_error=1e-3), "union"), "broken")
        self.assertEqual(S.tier(row(union_clean_reason="degenerate triangles"), "union"), "degenerate-only")
        self.assertEqual(S.tier(row(union_clean_reason="degenerate triangles", union_selfint=2), "union"), "broken")
        self.assertEqual(S.tier(row(union_clean_reason="degenerate triangles", diff_error=1e-6), "union"), "broken")
        self.assertEqual(S.tier(row(union_clean_reason="not closed"), "union"), "broken")
        # pinched: correct, touching itself only at an edge or a vertex (analyze.py, owner 2026-11-17), clean if the identities hold
        self.assertEqual(S.tier(row(union_clean_reason="pinches"), "union"), "clean")
        self.assertEqual(S.tier(row(union_clean_reason="pinches", ie_error=1e-5), "union"), "broken")

    def test_wilson_and_shifted_geomean(self):
        lo, hi = S.wilson(90, 90)
        self.assertAlmostEqual(hi, 1.0)
        self.assertGreater(lo, 0.95)                         # 0 of 90 bad: the defect rate is below about 4 % at 95 %
        lo, hi = S.wilson(5, 10)
        self.assertAlmostEqual(lo + hi, 1.0)                 # symmetric about 1/2
        self.assertTrue(math.isnan(S.wilson(0, 0)[0]))
        self.assertAlmostEqual(S.shifted_geomean([0, 0, 0]), 0.0)
        self.assertAlmostEqual(S.shifted_geomean([90.0]), 90.0)
        self.assertAlmostEqual(S.shifted_geomean([0.0, 30.0]), math.sqrt(10 * 40) - 10)

class ReportTests(unittest.TestCase):
    def report(self, rows, **kw):
        out = io.StringIO()
        S.report(rows, out=out, **kw)
        return out.getvalue()

    def test_coverage_counts_strata_under_sampled_empty_and_unknown(self):
        rows = [row(file=f"p{i:04d}_1+2") for i in range(3)] + [row(file="p0100_1+2", features={"max_valence_overlap": 300})]
        rows.append({"class": "abc-chained", "file": "x", "method": "ours", "step": 0, "input": {"trisA": 10, "trisB": 10}})
        out = self.report(rows, min_n=3)
        comb = [l for l in out.splitlines() if l.startswith("| combinatorial |")][0].split("|")
        self.assertEqual(comb[2].strip(), "2 / 3")
        self.assertIn("normal 3", comb[3])
        self.assertEqual(comb[4].strip(), "high-valence-hub")        # 1 < min_n
        self.assertEqual(comb[5].strip(), "large-planar-patch")
        self.assertEqual(comb[6].strip(), "1")                       # the chain row without features
        self.assertIn("2-way coverage:", out)
        self.assertIn("combinatorial=large-planar-patch x", out)     # a blind spot listed

    def test_outcomes_per_stratum_and_the_worst_stratum(self):
        rows = [row(file=f"p{i:04d}_1+2") for i in range(4)]
        rows += [row(file=f"h{i:04d}_1+2", features={"max_valence_overlap": 300}, union_clean_reason="not closed",
                     intersection_clean_reason="degenerate triangles") for i in range(2)]
        out = self.report(rows)
        self.assertIn("Worst stratum for ours: combinatorial = high-valence-hub: clean 33.3 %", out)
        hub = [l.split("|") for l in out.splitlines() if l.startswith("| combinatorial | high-valence-hub | ours |")][0]
        # cases, operations, rejected, failed, clean, degenerate-only, emptied by rule, broken
        self.assertEqual([x.strip() for x in hub[4:12]], ["2", "6", "0", "0", "2", "2", "0", "2"])

    def test_the_pinched_and_the_emptied_by_rule(self):
        rows = [row(file="p0_1+2", union_clean_reason="pinches"),
                row(file="p1_1+2", difference_clean_reason="empty", difference_removed_components=3)]
        out = self.report(rows)
        line = [l.split("|") for l in out.splitlines() if l.startswith("| scale | small | ours |") and "%" in l][0]
        # clean 5 (the pinched one among them), degenerate-only 0, emptied by rule 1, broken 0
        self.assertEqual([x.strip() for x in line[8:12]], ["5", "0", "1", "0"])
        self.assertEqual(line[12].strip(), "57-100 %")                             # 5 of 5 (Wilson): the emptied one is not in the base
        self.assertEqual(line[16].strip(), "1")                                    # pinched among the clean
        self.assertIn("Worst stratum for ours: scale = small: clean 100.0 %", out)

    def test_timing_only_on_the_operations_every_method_solved(self):
        rows = []
        for i in range(3):
            rows.append(row(file=f"p{i}_1+2", union_ms=100, intersection_ms=100, difference_ms=100))
            rows.append(row(file=f"p{i}_1+2", method="manifold", union_ms=50, intersection_ms=50, difference_ms=50,
                            difference_status="timeout" if i == 0 else "ok"))
        out = self.report(rows, timeout=10)
        line = [l.split("|") for l in out.splitlines() if l.startswith("| scale | small | manifold |") and "/" in l][0]
        self.assertEqual(line[4].strip(), "8 / 9")                    # the timed-out difference leaves the shared subset
        self.assertEqual(line[11].strip(), "0.50")                    # ratio median manifold / ours
        self.assertAlmostEqual(float(line[14]), (8 * 0.05 + 2 * 10) / 9, places=1)    # PAR-2: the timeout counts 2 x 10 s

@unittest.skipUnless(os.path.exists(DLL), "build benchmarks/BooleanComparison first")
class FeaturesCommandTests(unittest.TestCase):
    def test_features_of_a_manifest_without_a_boolean_and_the_resume(self):
        with tempfile.TemporaryDirectory() as d:
            write_off(os.path.join(d, "1.off"), *cube(-0.375, 0.375))
            write_off(os.path.join(d, "2.off"), *cube(0, 0.5))
            cases = os.path.join(d, "cases.jsonl")
            with open(cases, "w") as f:
                f.write(json.dumps({"class": "thingi-contact", "name": "face-contact_p0000_1+2",
                                    "thingi_contact": [os.path.join(d, "1.off"), os.path.join(d, "2.off"), "face-contact", "2", "1", "0"]}) + "\n")
                f.write(json.dumps({"class": "thingi-pairs", "name": "p0000_1+2",
                                    "thingi_pair": [os.path.join(d, "1.off"), os.path.join(d, "2.off"), "0", "0", "0", "1", "0.1", "0", "0"]}) + "\n")
                f.write(json.dumps({"class": "thingi-pairs", "name": "p0001_1+missing",
                                    "thingi_pair": [os.path.join(d, "1.off"), os.path.join(d, "nope.off"), "0", "0", "0", "1", "0", "0", "0"]}) + "\n")
            out = os.path.join(d, "f.jsonl")
            S.main(["features", cases, out])
            S.main(["features", cases, out])            # resumes: nothing appended
            with open(out) as f:
                lines = [json.loads(l) for l in f]
        self.assertEqual([x["file"] for x in lines], ["face-contact_p0000_1+2", "p0000_1+2", "p0001_1+missing"])
        self.assertGreater(lines[0]["features"]["coplanar_pairs"], 0)
        self.assertGreater(lines[1]["features"]["candidate_pairs"], 0)
        self.assertIn("error", lines[2]["features"])

if __name__ == "__main__":
    unittest.main()
