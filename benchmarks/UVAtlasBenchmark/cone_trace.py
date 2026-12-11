#!/usr/bin/env python3
"""Early stop of the cone placement (Auto): from the cone_attempts of an `atlas` run, which attempts a rule
"after K cones, stop if the largest |log scale factor| is above F * 0.2" would cut, and which of them were accepted (flips).

    python3 cone_trace.py results/auto.jsonl [--max-scale 0.2]
"""
import json, sys, argparse

def attempts(paths):
    for p in paths:
        for line in open(p):
            r = json.loads(line)
            for a in r.get("cone_attempts", []):
                yield r.get("name") or r.get("mesh") or r.get("file"), a

def stops(a, k, limit):
    return any(c == k and u > limit for c, u in a["trace"])

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--max-scale", type=float, default=0.2)
    args = ap.parse_args()
    att = list(attempts(args.files))
    acc = [x for x in att if x[1]["accepted"]]
    rej = [x for x in att if not x[1]["accepted"]]
    print(f"{len(att)} cone attempts, {len(acc)} accepted, {len(rej)} discarded, discarded time {sum(a['ms'] for _, a in rej)/1000:.1f} s of {sum(a['ms'] for _, a in att)/1000:.1f} s")
    if acc:
        print("accepted: cones max %d, largest max|u| at cone 8/16/32: %s" % (
            max(a["cones"] for _, a in acc),
            [max([u for _, a in acc for c, u in a["trace"] if c == k] or [0]) for k in (8, 16, 32)]))
    print("rule (K, F)   flips  cut-discarded  saved s (estimate: ms * (1 - K/cones))")
    for k in (4, 8, 12, 16, 24, 32):
        for f in (2, 4, 8, 16, 32):
            lim = f * args.max_scale
            flips = [n for n, a in acc if stops(a, k, lim)]
            cut = [a for _, a in rej if stops(a, k, lim)]
            saved = sum(a["ms"] * max(0.0, 1 - k / max(a["trace"][-1][0] if a["trace"] else k, k)) for a in cut)
            print(f"  K={k:<3} F={f:<3} {len(flips):5d}  {len(cut):6d}/{len(rej):<6d} {saved/1000:8.1f}   {' '.join(map(str, flips[:5]))}")

main()
