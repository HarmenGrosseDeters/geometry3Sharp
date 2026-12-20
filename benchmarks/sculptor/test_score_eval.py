#!/usr/bin/env python3
"""Unit tests verifying score_eval.py fails closed on every pre-registered gate."""
import json
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SCORER = os.path.join(HERE, "score_eval.py")
PROMPTS = os.path.join(HERE, "prompts.json")


def make_fixture(td):
    with open(PROMPTS, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    items = [{
        "id": "canary", "status": "ok", "render_exists": True, "clean": True, "all_exact": True,
        "band_certified_ops": 0, "genus": 1, "volume": 7609.819355967736,
        "tessellated_expected_volume": 7609.819355967744, "op_count": 1, "tool_calls": 5, "triangles": 144,
    }]
    judge = []
    key_map = {}
    idx = 1
    for p in cfg["prompts"]:
        items.append({
            "id": p["id"], "status": "ok", "render_exists": True, "clean": True, "all_exact": True,
            "band_certified_ops": 0, "genus": 0, "volume": 100.0, "op_count": 4, "tool_calls": 6, "triangles": 100,
        })
        aid = f"item_{idx:02d}"
        idx += 1
        judge.append({"item_id": aid, "score": 5, "note": "ok"})
        key_map[aid] = {"true_id": p["id"], "kind": "prompt"}
    for d in cfg["decoys"]:
        aid = f"item_{idx:02d}"
        idx += 1
        judge.append({"item_id": aid, "score": 1, "note": "decoy"})
        key_map[aid] = {"true_id": d["id"], "kind": "decoy"}
    return {"items": items}, judge, key_map


def run_scorer(td, builder, judge, key_map):
    bp, jp, kp = os.path.join(td, "b.json"), os.path.join(td, "j.json"), os.path.join(td, "k.json")
    for path, obj in ((bp, builder), (jp, judge), (kp, key_map)):
        with open(path, "w", encoding="utf-8") as f:
            json.dump(obj, f)
    return subprocess.run([sys.executable, SCORER, PROMPTS, bp, jp, kp], capture_output=True, text=True)


class ScoreEvalTests(unittest.TestCase):
    def test_valid_passes_exit_0(self):
        with tempfile.TemporaryDirectory() as td:
            b, j, k = make_fixture(td)
            p = run_scorer(td, b, j, k)
            self.assertEqual(p.returncode, 0, p.stderr)
            s = json.loads(p.stdout)
            self.assertTrue(s["overall_pass"])
            self.assertTrue(s["canary"]["pass"])

    def test_canary_band_certified_or_tess_mismatch_fails(self):
        with tempfile.TemporaryDirectory() as td:
            b, j, k = make_fixture(td)
            b["items"][0]["band_certified_ops"] = 1
            p = run_scorer(td, b, j, k)
            self.assertEqual(p.returncode, 1)
            self.assertFalse(json.loads(p.stdout)["canary"]["pass"])

            b, j, k = make_fixture(td)
            b["items"][0]["tessellated_expected_volume"] = 7610.0
            p = run_scorer(td, b, j, k)
            self.assertEqual(p.returncode, 1)
            self.assertFalse(json.loads(p.stdout)["canary"]["pass"])

    def test_budget_exceeded_fails(self):
        with tempfile.TemporaryDirectory() as td:
            b, j, k = make_fixture(td)
            b["items"][1]["op_count"] = 21
            b["items"][2]["tool_calls"] = 31
            p = run_scorer(td, b, j, k)
            self.assertEqual(p.returncode, 1)
            s = json.loads(p.stdout)
            self.assertEqual(s["failures_by_cause"].get("op_budget_exceeded"), 1)
            self.assertEqual(s["failures_by_cause"].get("tool_call_budget_exceeded"), 1)

    def test_decoy_fooled_judge_fails(self):
        with tempfile.TemporaryDirectory() as td:
            b, j, k = make_fixture(td)
            j[-1]["score"] = 5
            p = run_scorer(td, b, j, k)
            self.assertEqual(p.returncode, 1)
            self.assertFalse(json.loads(p.stdout)["decoys"][-1]["ok"])

    def test_unknown_duplicate_missing_item_id_exit_2(self):
        with tempfile.TemporaryDirectory() as td:
            b, j, k = make_fixture(td)
            j_dup = list(j) + [dict(j[0])]
            self.assertEqual(run_scorer(td, b, j_dup, k).returncode, 2)

            j_unk = list(j) + [{"item_id": "item_99", "score": 5, "note": "x"}]
            self.assertEqual(run_scorer(td, b, j_unk, k).returncode, 2)

            j_miss = j[:-1]
            self.assertEqual(run_scorer(td, b, j_miss, k).returncode, 2)


if __name__ == "__main__":
    unittest.main()
