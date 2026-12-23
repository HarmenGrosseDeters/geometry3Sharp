"""Tests of the procedural families of the stratified boolean benchmark (BooleanComparison synth-strata, data/strata_families.py): the
smallest point of each family lands in its target strata by its own features; one boolean per family checks the oracle (the analytic volumes
of the cluster point, ours_closed refusing an open input); and the check fails a generator that misplaces the refined patch or the hole.
The full knob range runs on a runner (.github/workflows/strata-families.yml). Needs the built tool.
Run: python3 -m unittest discover -s benchmarks/BooleanComparison -p 'test_strata_families.py' -v
"""
import contextlib, io, json, os, shutil, subprocess, sys, tempfile, unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "data"))
DLL = os.environ.get("BOOLCMP_TOOL", os.path.join(HERE, "bin/Release/net10.0/BooleanComparison.dll"))
os.environ["BOOLCMP_TOOL"] = DLL
import strata_families as F

def read_off(path):
    with open(path) as f:
        lines = [l for l in f.read().splitlines() if l.strip()]
    nv, nt = (int(x) for x in lines[1].split()[:2])
    v = [tuple(float(x) for x in l.split()[:3]) for l in lines[2:2 + nv]]
    t = [tuple(int(x) for x in l.split()[1:4]) for l in lines[2 + nv:2 + nv + nt]]
    return v, t

def write_off(path, v, t):
    with open(path, "w") as f:
        f.write(f"OFF\n{len(v)} {len(t)} 0\n")
        f.writelines(f"{x!r} {y!r} {z!r}\n" for x, y, z in v)
        f.writelines(f"3 {a} {b} {c}\n" for a, b, c in t)

@unittest.skipUnless(os.path.exists(DLL), "build benchmarks/BooleanComparison first")
class FamilyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = tempfile.mkdtemp(prefix="strata_families_test_")
        subprocess.run(["dotnet", DLL, "synth-strata", cls.root, "--smallest"], check=True, capture_output=True, timeout=600)
        with open(os.path.join(cls.root, "cases.jsonl")) as f:
            cls.cases = {c["name"]: c for c in (json.loads(l) for l in f if l.strip())}

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.root, ignore_errors=True)

    def test_the_smallest_points_land_in_their_target_strata(self):
        self.assertEqual(sorted(self.cases), ["chain_d5", "cluster_k8_s2e-6", "coord_far_o1e8", "coord_mismatch_r1e3", "dirty_open_h3_crossed", "dirty_open_h3_far", "dirty_self_exact", "dirty_self_near", "hub_v512_box", "nary_k8"])
        out = io.StringIO()
        self.assertEqual(F.check(self.root, out), 0, out.getvalue())
        self.assertEqual({c["class"] for c in self.cases.values()}, {"strata-proc-cluster", "strata-proc-hub", "strata-proc-dirty", "strata-proc-coord", "strata-proc-chain-5", "strata-proc-nary-8"})
        self.assertEqual(self.cases["hub_v512_box"]["target"], {"combinatorial": "high-valence-hub", "scale": "asymmetric"})

    def test_the_knob_moves_the_feature_of_the_stratum(self):
        f = {n: F.features(c["case"]) for n, c in self.cases.items() if "case" in c}
        self.assertGreaterEqual(f["cluster_k8_s2e-6"]["max_cluster_cell_overlap"], 16)
        self.assertEqual(f["hub_v512_box"]["max_valence_overlap"], 512)
        self.assertEqual(f["dirty_open_h3_far"]["boundary_vertices_overlap"], 0)
        self.assertEqual(f["dirty_open_h3_crossed"]["boundary_vertices_overlap"], 3)
        self.assertGreater(f["coord_far_o1e8"]["center_over_diag"], 1e7)            # offset 1e8 / 1.5
        self.assertLess(f["coord_mismatch_r1e3"]["center_over_diag"], 1)           # the mismatch point is at the origin
        self.assertAlmostEqual(f["coord_mismatch_r1e3"]["diag_ratio"], 1e3, delta=1)

    def run_case(self, name, methods):
        import compare
        return {r["method"]: r for r in compare.process(self.cases[name], methods, 120)}

    def test_the_cluster_point_is_clean_with_the_analytic_volumes(self):
        import strata as S
        r = self.run_case("cluster_k8_s2e-6", ["ours"])["ours"]
        self.assertEqual([S.tier(r, op) for op in S.OPS], ["clean"] * 3)
        self.assertLess(r["expected_error"], 1e-9)                    # the analytic volumes of the two boxes

    def test_the_hub_point_is_clean(self):
        import strata as S
        h = self.run_case("hub_v512_box", ["ours"])["ours"]
        self.assertEqual([S.tier(h, op) for op in S.OPS], ["clean"] * 3)
        self.assertLess(max(h["ie_error"], h["diff_error"]), 1e-9)

    def test_the_coord_points_are_clean_with_the_analytic_volumes(self):
        import strata as S
        for name in ("coord_far_o1e8", "coord_mismatch_r1e3"):
            r = self.run_case(name, ["ours"])["ours"]
            self.assertEqual([S.tier(r, op) for op in S.OPS], ["clean"] * 3, name)
            self.assertLess(r["expected_error"], 1e-9, name)

    def test_the_chain_point_runs_every_boolean_and_matches_the_analytic_volume(self):
        r = self.run_case("chain_d5", ["ours"])["ours"]
        self.assertEqual(r["final_status"], "ok")
        self.assertLess(r["expected_error"], 1e-9)
        request = json.load(open(os.path.join(self.cases["chain_d5"]["sequence"], "request.json")))
        ops = request["runs"][0]["operations"]
        self.assertEqual(sum(o["op"].startswith("boolean-") for o in ops), 5)         # the depth is the number of booleans
        self.assertEqual(sorted({o["op"] for o in ops}), ["boolean-difference", "boolean-union", "load-mesh"])

    def test_the_nary_point_unites_eight_operands_into_the_analytic_cube(self):
        r = self.run_case("nary_k8", ["ours"])["ours"]
        self.assertEqual(r["final_status"], "ok")
        self.assertLess(r["expected_error"], 1e-9)
        ops = json.load(open(os.path.join(self.cases["nary_k8"]["sequence"], "request.json")))["runs"][0]["operations"]
        self.assertEqual(sum(o["op"] == "load-mesh" for o in ops), 8)
        self.assertEqual(sum(o["op"] == "boolean-union" for o in ops), 7)
        self.assertEqual(len(ops), 15)

    def test_ours_nary_runs_the_union_chain_as_one_pass_with_the_same_volume(self):
        rows = self.run_case("nary_k8", ["ours", "ours_nary"])
        self.assertEqual(sorted(rows), ["ours", "ours_nary"])
        self.assertEqual(rows["ours_nary"]["final_status"], "ok")
        self.assertEqual((rows["ours_nary"]["final_passes"], rows["ours"]["final_passes"]), (1, 7))
        self.assertLess(rows["ours_nary"]["expected_error"], 1e-9)
        self.assertTrue(rows["ours_nary"]["final_manifold_closed"] and rows["ours_nary"]["final_selfint"] == 0 and rows["ours_nary"]["final_unpaired_edges"] == 0)

    def test_obb_nary_puts_the_one_pass_time_on_the_last_operation_and_refuses_other_requests(self):
        d = self.cases["nary_k8"]["sequence"]
        request = json.load(open(os.path.join(d, "request.json")))
        for o in request["runs"][0]["operations"]:
            if o["op"] == "load-mesh":
                o["path"] = os.path.join(d, o["path"])
        def obb(req, *flags):
            rq, rs = os.path.join(self.root, "rq.json"), os.path.join(self.root, "rs.json")
            json.dump(req, open(rq, "w"))
            subprocess.run(["dotnet", DLL, "obb", "--request", rq, "--result", rs, *flags], capture_output=True, timeout=600)
            return json.load(open(rs))["runs"][0]
        chain = obb(request)
        one = obb(request, "--nary")
        self.assertEqual((chain["status"], one["status"]), ("success", "success"))
        unions = [o for o in one["ops"] if "operation_ms" in o]
        self.assertEqual(len(unions), 7)
        self.assertTrue(all(o["operation_ms"] == 0.0 for o in unions[:-1]) and unions[-1]["operation_ms"] > 0.0)   # one pass
        self.assertTrue(all(o["operation_ms"] > 0.0 for o in (x for x in chain["ops"] if "operation_ms" in x)))      # the chain: 7 passes
        request["runs"][0]["operations"][-1]["op"] = "boolean-difference"                                            # not a plain union chain
        self.assertEqual(obb(request, "--nary")["status"], "unsupported")
        request["runs"][0]["operations"][-1]["op"] = "boolean-union"
        ops = request["runs"][0]["operations"]
        def refused(mutate):
            r = json.loads(json.dumps(request)); mutate(r["runs"][0]["operations"])
            self.assertEqual(obb(r, "--nary")["status"], "unsupported")
        unions = [i for i, o in enumerate(ops) if o["op"] == "boolean-union"]
        loads = [i for i, o in enumerate(ops) if o["op"] == "load-mesh"]
        refused(lambda o: o[unions[1]].update(args=[loads[0], loads[5]]))             # a tree: the first operand is a load, not the previous union
        refused(lambda o: o[unions[2]].update(args=[unions[0], o[unions[2]]["args"][1]]))   # a link to an earlier union, not the previous one
        refused(lambda o: o[unions[1]].update(args=[unions[0], loads[2]]) or o[unions[2]].update(args=[unions[1], loads[2]]))   # a load used twice, another unused
        refused(lambda o: o[unions[1]].update(args=[unions[0], 99]))                  # an argument out of range
        refused(lambda o: o[unions[1]].update(args=[unions[0], unions[1]]))           # an operand that is not an earlier operation
        refused(lambda o: o[unions[1]].update(args=[unions[0]]))                      # one operand
        refused(lambda o: o[loads[0]].pop("op"))                                      # malformed

    def test_ours_nary_is_only_a_method_of_the_union_chains(self):
        # (a chain with differences, and a pair case, have no n-ary form: the method is left out, not a failing row)
        self.assertEqual(sorted(self.run_case("chain_d5", ["ours", "ours_nary"])), ["ours"])
        self.assertEqual(sorted(self.run_case("hub_v512_box", ["ours", "ours_nary"])), ["ours"])

    def test_a_sequence_case_runs_with_the_default_method_list_of_the_workflow(self):
        # (ours_closed has no sequence form; before, the whole case died on a ValueError and no row of a chain reached the report)
        rows = self.run_case("chain_d5", ["ours", "ours_closed"])
        self.assertEqual(sorted(rows), ["ours"])
        self.assertEqual(rows["ours"]["final_status"], "ok")
        self.assertNotIn("error", rows["ours"])

    def test_ours_closed_refuses_an_open_input_and_ours_computes_it(self):
        import compare
        d = self.cases["dirty_open_h3_crossed"]["case"]
        self.assertEqual(compare.run_one("ours_closed", "union", d, 120)["status"], "rejected")   # the library default
        self.assertEqual(compare.run_one("ours", "union", d, 120)["status"], "ok")               # AllowOpenMeshes, as the benchmark runs ours

    def test_the_check_fails_a_misplaced_patch_and_a_swapped_hole(self):
        # the refined patch out of the overlap: B moved away from the patch's corner (the overlap box no longer holds it)
        c = dict(self.cases["cluster_k8_s2e-6"])
        d = tempfile.mkdtemp(prefix="strata_mutant_", dir=self.root)
        shutil.copy(os.path.join(c["case"], "A.off"), d)
        v, t = read_off(os.path.join(c["case"], "B.off"))
        write_off(os.path.join(d, "B.off"), [(x + 0.4, y + 0.4, z) for x, y, z in v], t)
        c["case"] = d
        self.assertFalse(F.check_case(c)[0])
        # the hole far where crossed is meant
        # the far point moved to the origin (no longer far), the mismatch box scaled to the same size as its partner, and a chain filed
        # under the wrong depth
        c = dict(self.cases["coord_far_o1e8"])
        d = tempfile.mkdtemp(prefix="strata_mutant_", dir=self.root)
        for n in ("A.off", "B.off"):
            v, t = read_off(os.path.join(c["case"], n))
            write_off(os.path.join(d, n), [(x - 1e8, y - 1e8, z - 1e8) for x, y, z in v], t)
        c["case"] = d
        self.assertFalse(F.check_case(c)[0])
        c = dict(self.cases["coord_mismatch_r1e3"])
        d = tempfile.mkdtemp(prefix="strata_mutant_", dir=self.root)
        shutil.copy(os.path.join(c["case"], "B.off"), d)
        v, t = read_off(os.path.join(c["case"], "A.off"))
        write_off(os.path.join(d, "A.off"), [(x / 100, y / 100, z / 100) for x, y, z in v], t)    # the ratio falls to 10
        c["case"] = d
        self.assertFalse(F.check_case(c)[0])
        self.assertTrue(F.check_case(self.cases["chain_d5"])[0])
        self.assertTrue(F.check_case(self.cases["nary_k8"])[0])
        self.assertFalse(F.check_case(dict(self.cases["nary_k8"], **{"class": "strata-proc-chain-5"}))[0])      # filed as a chain
        self.assertFalse(F.check_case(dict(self.cases["chain_d5"], **{"class": "strata-proc-chain-25"}))[0])
        far = dict(self.cases["dirty_open_h3_far"], target=self.cases["dirty_open_h3_crossed"]["target"])
        self.assertFalse(F.check_case(far)[0])

if __name__ == "__main__":
    unittest.main()
