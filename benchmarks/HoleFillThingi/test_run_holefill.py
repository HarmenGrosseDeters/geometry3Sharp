#!/usr/bin/env python3
"""Unit and verdict-path tests for HoleFillThingi (#3423, G2). Pure Python stdlib."""

import json
import math
import os
import subprocess
import tempfile
import time
import unittest
from unittest import mock

import benchmarks.HoleFillThingi.run_holefill as hf


class HoleFillUnitTests(unittest.TestCase):
    def _base_judge(self, **overrides):
        j = {
            "all_finite": True,
            "valid_indices": True,
            "expect_closed": True,
            "holed_boundary_edges": 4,
            "out_boundary_edges": 0,
            "out_non_manifold_edges": 0,
            "out_orientation_mismatches": 0,
            "out_bowtie_vertices": 0,
            "out_duplicate_vertex_tris": 0,
            "holed_non_manifold_edges": 0,
            "holed_bowtie_vertices": 0,
            "holed_orientation_mismatches": 0,
            "target_loop_edges": 4,
            "target_loop_edges_closed": 4,
            "target_loop_closed": True,
            "rollback_exact_match": False,
            "missing_holed_tris": 0,
            "new_tris": 2,
            "si_pairs": 0,
            "degen_zero_area": 0,
            "sliver_tris": 0,
            "d_model": 1.732,
            "d_hole": 1.414,
            "fill_area": 1.0,
            "rem_area": 1.0,
            "area_ratio": 1.0,
            "hd_hole": 0.01,
            "hd_model": 0.008,
            "vol_orig": 1.0,
            "vol_out": 1.0,
            "vol_delta_hole": 0.0,
            "vol_rel_err": 0.0,
            "max_seam_dihedral_deg": 90.0,
            "max_unprovoked_seam_dihedral_deg": 90.0,
            "max_inner_dihedral_deg": 0.0,
            "min_fill_angle_deg": 45.0,
        }
        j.update(overrides)
        return j

    def _base_driver(self, **overrides):
        d = {
            "loop_found": True,
            "ok": True,
            "filler": "liepa",
            "surroundings_remeshed": False,
            "used_fill": "",
            "failure_reason": "",
        }
        d.update(overrides)
        return d

    def test_verdict_classifier_all_branches_and_fail_closed(self):
        # Right path
        v, _ = hf.classify_holefill_verdict("liepa", self._base_driver(), self._base_judge())
        self.assertEqual(v, "right")

        # Unknown filler / malformed payload / missing loop -> not_judged
        self.assertEqual(hf.classify_holefill_verdict("bogus", self._base_driver(), self._base_judge())[0], "not_judged")
        self.assertEqual(hf.classify_holefill_verdict("liepa", None, self._base_judge())[0], "not_judged")
        self.assertEqual(hf.classify_holefill_verdict("liepa", self._base_driver(loop_found=False), self._base_judge())[0], "not_judged")
        self.assertEqual(hf.classify_holefill_verdict("liepa", self._base_driver(ok="yes"), self._base_judge())[0], "not_judged")

        # Apply() == False: clean rollback -> refused; broken rollback -> wrong_topology
        self.assertEqual(
            hf.classify_holefill_verdict("liepa", self._base_driver(ok=False, failure_reason="too big"),
                                         self._base_judge(rollback_exact_match=True))[0],
            "refused",
        )
        self.assertEqual(
            hf.classify_holefill_verdict("liepa", self._base_driver(ok=False),
                                         self._base_judge(rollback_exact_match=False, missing_holed_tris=1))[0],
            "wrong_topology",
        )
        self.assertEqual(
            hf.classify_holefill_verdict("liepa", self._base_driver(ok=False),
                                         self._base_judge(rollback_exact_match=True, all_finite=False))[0],
            "wrong_topology",
        )

        # Topology failures on ok=True
        for kw in [
            {"all_finite": False},
            {"valid_indices": False},
            {"out_duplicate_vertex_tris": 1},
            {"new_tris": 0},
            {"out_boundary_edges": 2},
            {"out_non_manifold_edges": 1},
            {"out_orientation_mismatches": 1},
            {"out_bowtie_vertices": 1},
            {"missing_holed_tris": 2},  # liepa must keep surroundings intact
        ]:
            v, _ = hf.classify_holefill_verdict("liepa", self._base_driver(), self._base_judge(**kw))
            self.assertEqual(v, "wrong_topology", f"failed for {kw}")

        # MinimalHoleFill, LiepaHoleFill, SmoothedHoleFill(RF), BiharmonicHoleFill MUST NOT alter surroundings
        for fl_keep in ("minimal", "liepa", "smoothed_rf", "biharmonic"):
            self.assertEqual(
                hf.classify_holefill_verdict(fl_keep, self._base_driver(surroundings_remeshed=False),
                                             self._base_judge(missing_holed_tris=1))[0],
                "wrong_topology",
                f"{fl_keep} must reject missing_holed_tris > 0",
            )
            self.assertEqual(
                hf.classify_holefill_verdict(fl_keep, self._base_driver(surroundings_remeshed=True),
                                             self._base_judge(missing_holed_tris=1))[0],
                "wrong_topology",
                f"{fl_keep} must reject missing_holed_tris > 0 even if surroundings_remeshed=True",
            )

        # SmoothedHoleFill and AutoHoleFill MAY alter surroundings only when SurroundingsRemeshed=True
        for fl_opt, used in (("smoothed", ""), ("auto", "minimal"), ("auto", "liepa"), ("auto", "smoothed")):
            self.assertEqual(
                hf.classify_holefill_verdict(fl_opt, self._base_driver(surroundings_remeshed=False, used_fill=used),
                                             self._base_judge(missing_holed_tris=2))[0],
                "wrong_topology",
                f"{fl_opt} (used={used}) must reject missing_holed_tris > 0 when surroundings_remeshed=False",
            )
        self.assertEqual(
            hf.classify_holefill_verdict("smoothed", self._base_driver(surroundings_remeshed=True),
                                         self._base_judge(missing_holed_tris=2))[0],
            "right",
        )
        self.assertEqual(
            hf.classify_holefill_verdict("auto", self._base_driver(surroundings_remeshed=True, used_fill="smoothed"),
                                         self._base_judge(missing_holed_tris=2))[0],
            "right",
        )

        # Natural stress (expect_closed=False): target loop must close cleanly
        nat_ok = self._base_judge(expect_closed=False, holed_boundary_edges=10, out_boundary_edges=6, target_loop_edges=4)
        self.assertEqual(hf.classify_holefill_verdict("liepa", self._base_driver(), nat_ok, False, False)[0], "right")
        nat_open = dict(nat_ok, out_boundary_edges=8, target_loop_closed=False)
        self.assertEqual(hf.classify_holefill_verdict("liepa", self._base_driver(), nat_open, False, False)[0], "wrong_topology")

        # Exact self-intersection & degenerate zero-area
        self.assertEqual(hf.classify_holefill_verdict("minimal", self._base_driver(), self._base_judge(si_pairs=1))[0], "wrong_self_intersection")
        self.assertEqual(hf.classify_holefill_verdict("minimal", self._base_driver(), self._base_judge(degen_zero_area=1))[0], "wrong_degenerate")

        # Shape failures
        for kw in [
            {"fill_area": 0.0},
            {"hd_hole": 0.51},
            {"area_ratio": 4.01},
            {"area_ratio": 0.09},
            {"vol_orig": 1.0, "vol_out": -0.5},
            {"max_unprovoked_seam_dihedral_deg": 175.5},
        ]:
            v, _ = hf.classify_holefill_verdict("biharmonic", self._base_driver(), self._base_judge(**kw))
            self.assertEqual(v, "wrong_shape", f"failed for {kw}")

        # Non-finite shape metric -> not_judged
        self.assertEqual(hf.classify_holefill_verdict("liepa", self._base_driver(), self._base_judge(hd_hole=None))[0], "not_judged")
        self.assertEqual(hf.classify_holefill_verdict("liepa", self._base_driver(), self._base_judge(area_ratio=float("nan")))[0], "not_judged")

    def test_g3hf_roundtrip_and_hole_punching_disk_invariant(self):
        v, f = hf.make_unit_icosphere(subdiv=2)
        with tempfile.TemporaryDirectory() as tmp:
            p = os.path.join(tmp, "ico.g3hf")
            hf.write_g3hf(p, v, f)
            v2, f2 = hf.read_g3hf(p)
            self.assertEqual(v, v2)
            self.assertEqual(f, f2)
        punched = hf.punch_single_loop_hole(v, f, target_tris=20, seed=12345)
        self.assertIsNotNone(punched)
        self.assertEqual(punched["removed_count"] + len(punched["holed_tris"]), len(f))
        loops, total_be, has_bowtie = hf.extract_simple_boundary_loops(punched["holed_tris"])
        self.assertEqual(len(loops), 1)
        self.assertFalse(has_bowtie)
        self.assertEqual(total_be, len(loops[0]))

    def test_timeout_base_exception_and_time_limit(self):
        self.assertFalse(issubclass(hf._CaseTimeout, Exception))
        self.assertTrue(issubclass(hf._CaseTimeout, BaseException))
        with self.assertRaises(hf._CaseTimeout):
            with hf._time_limit(0.05):
                try:
                    time.sleep(2.0)
                except Exception:
                    self.fail("_CaseTimeout must not be caught by except Exception")

    def test_provenance_dedup_dirty_guard_and_wilson(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = os.path.join(tmp, "rows.jsonl")
            base_prov = {k: "abc123" for k in hf._PROVENANCE_KEYS}
            r1 = dict(base_prov, idx=0, filler="liepa", verdict="right")
            r2 = dict(base_prov, idx=1, filler="liepa", verdict="refused")
            with open(p, "w", encoding="utf-8") as f:
                f.write(json.dumps(r1) + "\n")
                f.write(json.dumps(r2) + "\n")
            rows, prov = hf._dedup_jsonl(p, lambda r: (r["idx"], r["filler"]))
            self.assertEqual(len(rows), 2)
            self.assertEqual(prov["library_dll_sha256"], "abc123")

            # Mixed dll hash must fail
            r3 = dict(base_prov, library_dll_sha256="deadbeef", idx=2, filler="liepa", verdict="right")
            with open(p, "a", encoding="utf-8") as f:
                f.write(json.dumps(r3) + "\n")
            with self.assertRaises(RuntimeError):
                hf._dedup_jsonl(p, lambda r: (r["idx"], r["filler"]))

            # Missing/empty provenance key must fail
            p2 = os.path.join(tmp, "missing.jsonl")
            r_bad = dict(base_prov, harness_sha256="", idx=0, filler="liepa", verdict="right")
            with open(p2, "w", encoding="utf-8") as f:
                f.write(json.dumps(r_bad) + "\n")
            with self.assertRaises(RuntimeError):
                hf._dedup_jsonl(p2, lambda r: (r["idx"], r["filler"]))

        # is_git_dirty fails closed on git error
        with mock.patch.object(subprocess, "check_output", side_effect=OSError("no git")):
            self.assertTrue(hf.is_git_dirty())

        # Wilson interval sanity
        lo, hi = hf.wilson(90, 100)
        self.assertTrue(0.82 < lo < 0.84 and 0.94 < hi < 0.96)
        self.assertEqual(hf.wilson(0, 0), (0.0, 0.0))

    def test_sanitize_and_cli_allow_abbrev_false(self):
        self.assertEqual(hf.sanitize_text("err at /home/alice/mesh.stl ok"), "err at <path> ok")
        self.assertEqual(hf.sanitize_text(r"bad C:\Users\bob\a.obj here"), "bad <path> here")
        parser = hf.build_parser()
        # --help formatting must never crash on unescaped % characters
        help_text = parser.format_help()
        self.assertIn("95% Wilson", help_text)
        with self.assertRaises(SystemExit):
            parser.parse_args(["run", "--data", "x", "--split", "pilot"])
        ns = parser.parse_args(["summary", "--data-dir", "d", "--splits", "main"])
        self.assertEqual(ns.splits, ["main"])

    def test_verdict_fail_closed_on_missing_keys_and_resume_provenance_mismatch(self):
        # Missing loop_found or missing required judge_res keys must fail closed to not_judged
        self.assertEqual(
            hf.classify_holefill_verdict("liepa", {"ok": True}, self._base_judge())[0],
            "not_judged",
        )
        for drop_key in (
            "all_finite", "valid_indices", "out_boundary_edges", "si_pairs",
            "degen_zero_area", "missing_holed_tris", "out_non_manifold_edges",
            "fill_area", "max_unprovoked_seam_dihedral_deg",
        ):
            j = self._base_judge()
            del j[drop_key]
            self.assertEqual(
                hf.classify_holefill_verdict("liepa", self._base_driver(), j)[0],
                "not_judged",
                f"expected not_judged when {drop_key} is missing",
            )
        # Missing rollback_exact_match on ok=False -> not_judged
        j_fail = self._base_judge()
        del j_fail["rollback_exact_match"]
        self.assertEqual(
            hf.classify_holefill_verdict("liepa", self._base_driver(ok=False), j_fail)[0],
            "not_judged",
        )

        # cmd_run must refuse resuming into a log whose provenance differs from current provenance
        with tempfile.TemporaryDirectory() as tmp:
            plan_path = os.path.join(tmp, "models_plan.csv")
            with open(plan_path, "w", encoding="utf-8") as f:
                f.write("idx,split,id,file,meta_faces,meta_boundary_edges,hole_stratum,target_hole_tris\n")
                f.write("0,pilot,1,raw_meshes/1.stl,100,0,small,20\n")
            log_path = os.path.join(tmp, "holefill_pilot.jsonl")
            old_prov = {k: "old111" for k in hf._PROVENANCE_KEYS}
            new_prov = dict(old_prov, harness_sha256="new222")
            with open(log_path, "w", encoding="utf-8") as f:
                f.write(json.dumps(dict(old_prov, idx=0, filler="minimal", verdict="right")) + "\n")
            ns = hf.build_parser().parse_args(
                ["run", "--data-dir", tmp, "--split", "pilot", "--skip-selfcheck", "--allow-dirty"]
            )
            with mock.patch.object(hf, "collect_provenance", return_value=new_prov):
                with self.assertRaises(SystemExit):
                    hf.cmd_run(ns)

            # _load_raw_file_map supports both 1-column and 2-column TSV formats
            tsv = os.path.join(tmp, "raw_files.tsv")
            with open(tsv, "w", encoding="utf-8") as f:
                f.write("raw_meshes/100026.stl\n200001\traw_meshes/200001.obj\n")
            fmap = hf._load_raw_file_map(tsv)
            self.assertEqual(fmap, {"100026": "raw_meshes/100026.stl", "200001": "raw_meshes/200001.obj"})

    def test_thingi_tree_pagination_and_count_guard(self):
        # _parse_next_link handles RFC 5988 headers with single or multiple relations
        self.assertEqual(
            hf._parse_next_link('<https://example.test/p2?cursor=abc>; rel="next"'),
            "https://example.test/p2?cursor=abc",
        )
        self.assertEqual(
            hf._parse_next_link('<https://example.test/p1>; rel="prev", <https://example.test/p3>; rel="next"'),
            "https://example.test/p3",
        )
        self.assertIsNone(hf._parse_next_link('<https://example.test/p1>; rel="prev"'))
        self.assertIsNone(hf._parse_next_link(None))

        class _FakeResp:
            def __init__(self, payload, link=None):
                self._payload = json.dumps(payload).encode("utf-8")
                self.headers = {"Link": link} if link else {}

            def read(self):
                return self._payload

            def __enter__(self):
                return self

            def __exit__(self, *args):
                return False

        pages = {
            "https://example.test/p1": _FakeResp(
                [{"path": "raw_meshes/10.stl"}, {"path": "raw_meshes/20.obj"}],
                '<https://example.test/p2>; rel="next"',
            ),
            "https://example.test/p2": _FakeResp(
                [{"path": "raw_meshes/30.stl"}, {"path": "raw_meshes/README.txt"}],
                None,
            ),
        }

        def fake_urlopen(req, timeout=60):
            return pages[req.full_url]

        with mock.patch.object(hf.urllib.request, "urlopen", side_effect=fake_urlopen):
            fmap = hf._fetch_thingi_raw_files("https://example.test/p1", expected_count=3)
            self.assertEqual(fmap, {"10": "raw_meshes/10.stl", "20": "raw_meshes/20.obj", "30": "raw_meshes/30.stl"})
            # Must fail if total entry count does not match expected_count
            with self.assertRaises(RuntimeError):
                hf._fetch_thingi_raw_files("https://example.test/p1", expected_count=4)

        # Pagination cycle must fail closed
        cycle_resp = lambda req, timeout=60: _FakeResp(
            [{"path": "raw_meshes/10.stl"}], '<https://example.test/p1>; rel="next"'
        )
        with mock.patch.object(hf.urllib.request, "urlopen", side_effect=cycle_resp):
            with self.assertRaises(RuntimeError):
                hf._fetch_thingi_raw_files("https://example.test/p1", expected_count=2)

        # cmd_plan must fail if cached raw_files.tsv is truncated (< 10,000 entries)
        with tempfile.TemporaryDirectory() as tmp:
            with open(os.path.join(tmp, "geometry_data.csv"), "w", encoding="utf-8") as f:
                f.write("file_id,num_faces\n10,500\n")
            with open(os.path.join(tmp, "raw_files.tsv"), "w", encoding="utf-8") as f:
                f.write("10\traw_meshes/10.stl\n")
            ns = hf.build_parser().parse_args(["plan", "--data-dir", tmp])
            with self.assertRaises(RuntimeError):
                hf.cmd_plan(ns)

    @unittest.skipUnless(
        os.path.exists(hf.JUDGE_BIN) and os.path.exists(hf.DRIVER_DLL),
        "judge_holefill or HoleFillThingi.dll not built",
    )
    def test_full_selfcheck_canary_and_13_planted_errors(self):
        self.assertEqual(hf.run_selfcheck(verbose=False), [])


if __name__ == "__main__":
    unittest.main()
