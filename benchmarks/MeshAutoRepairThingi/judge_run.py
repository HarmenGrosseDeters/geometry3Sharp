#!/usr/bin/env python3
"""The run of #3248 that gives the judge of open files its verdicts: today's repair and the trial with two answers on 100 random web files (branch only, not for merging).

Uses random_rates.py with another list, two modes and more time. A row holds ids, counts, shares, times, verdicts and a hash of the result, no geometry: the pictures for the
reviewers are made elsewhere from a result that is computed again, and the hash shows that it is the same.
  judge_run.py plan cases.jsonl [first count shard shards]
  judge_run.py run  cases.jsonl rows.jsonl DATA_DIR
  judge_run.py summary FILES JOBS rows*.jsonl
"""
import csv
import hashlib
import json
import os
import sys
from collections import Counter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import random_rates as rr

HERE = os.path.dirname(os.path.abspath(__file__))
rr.REPAIR_TIMEOUT_S = 240.0
rr.MODES = ["robust", "two"]
plain, plain_classify = rr.repair_and_judge, rr.classify


def measured(src, mode, td):
    row = plain(src, mode, td)
    out = os.path.join(td, f"out_{mode}.g3ar")
    if os.path.exists(out):
        with open(out, "rb") as f:
            row["sha"] = hashlib.sha256(f.read()).hexdigest()[:16]
        row["open"] = rr.ra._run_subprocess_json([rr.ra.JUDGE_BIN, "--open", src, out], rr.JUDGE_TIMEOUT_S)[0]
    return row


def counted(src, mode, td, first=[True]):
    """only counts double layers (#4680); the first call is the canary of the run and is repaired and judged as ever"""
    if first.pop() if first else False:
        return plain(src, mode, td)
    j, wall, late, crashed, _ = rr.ra._run_subprocess_json([os.path.join(os.path.dirname(rr.ra.JUDGE_BIN), "double_layers"), src], rr.JUDGE_TIMEOUT_S)
    ok = bool(j) and not late and not crashed
    return {"mode": "layers", "verdict": "counted" if ok else "not_counted", "ms": round(wall), "vis_samples": 1, "layers": j if ok else None}


LAYERS = os.environ.get("WHAT_JUDGE", "layers") == "layers"
if LAYERS:
    rr.MODES = ["layers"]
rr.repair_and_judge = counted if LAYERS else measured
rr.classify = lambda mode, drv, j, **kw: plain_classify("robust", drv, j, **kw)     # (both ways are judged alike)

if __name__ == "__main__":
    if sys.argv[1] == "plan":
        first, count, shard, shards = map(int, sys.argv[3:7])
        with open(os.path.join(HERE, "judge_100.csv"), newline="", encoding="utf-8") as f:
            rows = [{"idx": i, "source": "web", "id": r["uid"], "path": f"glbs/{r['shard']}/{r['uid']}.glb"} for i, r in enumerate(csv.DictReader(f))]
        with open(sys.argv[2], "w") as w:
            for r in rows[first:first + count][shard::shards]:
                w.write(json.dumps(r) + "\n")
    elif sys.argv[1] == "summary":
        rows = [json.loads(x) for f in sys.argv[4:] for x in open(f)]
        ids = {r["id"] for r in rows if r["id"] != rr.CANARY}
        for m in ["load", *rr.MODES]:
            c = Counter(r["verdict"] for r in rows if r["mode"] == m and r["id"] != rr.CANARY)
            print(m, sum(r["ms"] for r in rows if r["mode"] == m and "ms" in r and r["id"] != rr.CANARY) // 1000, "s", dict(c))
        good = sum(rr.canary_ok(r) for r in rows if r["id"] == rr.CANARY)
        print(f"{len(ids)} of {sys.argv[2]} files, canary right in {good} of {sys.argv[3]} jobs")
        sys.exit(len(ids) != int(sys.argv[2]) or good != int(sys.argv[3]))
    else:
        sys.exit(rr.run(sys.argv[2], sys.argv[3], sys.argv[4], rr.MODES))
