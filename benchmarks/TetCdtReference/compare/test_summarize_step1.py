#!/usr/bin/env python3
"""Unit test of the gate arithmetic of summarize_step1.py (review of PR 2877, finding 1). Run: python3 -I test_summarize_step1.py"""
import os, sys, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import summarize_step1 as S

def row(i, status, verify="ok"):
    r = [i, status, "5", "6", "9", "0", "0", "0", "0", verify, "", "1", "1", "2", "3", "0", ""]
    return r

CAN = {"canary_cube": row("canary_cube", "OK"), "canary_sphere": row("canary_sphere", "OK"), "canary_cross": row("canary_cross", "NOT_PLC", "")}

def run(statuses, ids=None, can=CAN):
    rows = {str(i): row(str(i), s) for i, s in enumerate(statuses)}
    return S.evaluate(rows, ids if ids is not None else list(rows), can)

class Gate(unittest.TestCase):
    def test_met(self):
        r = run(["OK"] * 20 + ["SKIP_BIG"] * 5 + ["NOT_PLC"] * 2)
        self.assertEqual(r["gate"], "MET"); self.assertEqual(r["invalid"], [])
    def test_mass_failure_is_not_met(self):   # the old arithmetic printed MET here: 12 OK of 12 counted, 60 crashes ignored
        r = run(["OK"] * 12 + ["ERROR_rc1"] * 60)
        self.assertNotEqual(r["gate"], "MET"); self.assertTrue(r["invalid"])
    def test_not_reached_and_missing_are_counted(self):
        r = run(["OK"] * 30 + ["NOT_REACHED"] * 10 + ["MISSING_MESH"] * 10)
        self.assertEqual(r["denominator"], 50); self.assertTrue(r["invalid"]); self.assertNotEqual(r["gate"], "MET")
    def test_timeouts_and_capped_count_against(self):
        r = run(["OK"] * 8 + ["TIMEOUT"] * 2 + ["CAPPED"] * 2)
        self.assertEqual(r["gate"].split(" ")[0], "NOT")
    def test_stage_timeouts_count_against(self):
        r = run(["OK"] * 5 + ["TIMEOUT_SEG"] * 4 + ["TIMEOUT_CAVITY"] * 2)
        self.assertEqual(r["denominator"], 11); self.assertTrue(r["gate"].startswith("NOT MET"))
    def test_small_denominator_is_not_evaluable(self):
        r = run(["OK"] * 3 + ["SKIP_BIG"] * 50)
        self.assertTrue(r["gate"].startswith("NOT EVALUABLE"))
    def test_missing_ids_invalid(self):
        r = run(["OK"] * 20, ids=[str(i) for i in range(25)])
        self.assertTrue(any("without a row" in x for x in r["invalid"]))
    def test_wrong_canary_invalid(self):
        bad = dict(CAN); bad["canary_cube"] = row("canary_cube", "FAIL_FACETS")
        self.assertTrue(run(["OK"] * 20, can=bad)["invalid"])
        self.assertTrue(run(["OK"] * 20, can={})["invalid"])
    def test_verify_fail_counts_as_finished(self):
        r = run(["OK"] * 17 + ["VERIFY_FAIL"] * 3)
        self.assertEqual(r["gate"], "MET")

class WorkflowHeader(unittest.TestCase):
    def test_workflow_header_matches_meshrun_header(self):
        import re
        here = os.path.dirname(os.path.abspath(__file__))
        with open(os.path.join(here, "..", "MeshRun.cs"), encoding="utf-8") as f:
            meshrun = f.read()
        with open(os.path.join(here, "..", "..", "..", ".github", "workflows", "tet-cdt-step1.yml"), encoding="utf-8") as f:
            wf = f.read()
        m_cs = re.search(r'public const string Header = "([^"]+)";', meshrun)
        self.assertIsNotNone(m_cs, "MeshRun.Header not found")
        expected = m_cs.group(1)
        self.assertEqual(len(expected.split(",")), 24)
        self.assertIn('{ echo "' + expected + '";', wf)
        self.assertIn("cat out/SUMMARY.md", wf)

if __name__ == "__main__":
    unittest.main()
