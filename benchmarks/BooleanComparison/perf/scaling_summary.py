#!/usr/bin/env python3
"""Per-phase scaling summary of the boolean-scaling workflow: rows.jsonl (one `profile` row per process, key `threads` 1 or N), N as argument.

For each (pair, op) the rows of one thread count are reduced to their median per phase; the phases are then summed over the pairs. Output: per phase the
1-thread and N-thread sums, the speedup, the serial fraction s of Amdahl's law (s = (1/S - 1/N) / (1 - 1/N), 1 = no speedup, 0 = linear), the share of the
N-thread total, and the hash check (a result must not depend on the thread count). Top-level phases and the sub-phases with a name containing a dot or
`simplify` are listed apart; the total is the sum of the top-level phases.
"""
import json, statistics, sys

TOP = ["input", "setup", "intersections", "merge", "triangulation", "classification", "assembly", "rounding"]


def load(path):
    rows = []
    for l in open(path):
        if l.startswith("{"):
            j = json.loads(l)
            if j.get("ok", True) and "phases_ms" in j:
                rows.append(j)
    return rows


def main(path, n):
    rows = load(path)
    groups = {}
    for r in rows:
        groups.setdefault((r["pair"], r["op"], r["threads"]), []).append(r)
    keys = sorted({(p, o) for p, o, _ in groups})
    used = [(p, o) for p, o in keys if (p, o, 1) in groups and (p, o, n) in groups]
    out = [f"pairs x ops with both thread counts: {len(used)} of {len(keys)}; threads 1 and {n}", ""]
    bad = []
    for p, o in used:
        hs = {r.get("hash", "").strip() for t in (1, n) for r in groups[(p, o, t)]}
        if len(hs) != 1:
            bad.append(f"{p} {o}")
    out.append(f"result hash equal across thread counts and repeats: {'yes' if not bad else 'NO: ' + ', '.join(bad[:10])}")
    out.append("")
    names = set()
    for p, o in used:
        for t in (1, n):
            for r in groups[(p, o, t)]:
                names.update(r["phases_ms"].keys())
    def total(t, name):
        s = 0.0
        for p, o in used:
            vals = [r["phases_ms"].get(name, 0) for r in groups[(p, o, t)]]
            s += statistics.median(vals)
        return s
    def line(name):
        a, b = total(1, name), total(n, name)
        sp = a / b if b > 0 else float("nan")
        s = (1 / sp - 1 / n) / (1 - 1 / n) if sp == sp and sp > 0 else float("nan")
        return a, b, sp, s
    t1 = sum(total(1, k) for k in TOP); tn = sum(total(n, k) for k in TOP)
    out.append("| phase | 1 thread ms | N threads ms | speedup | s (serial fraction) | share of the N-thread total |")
    out.append("|---|---:|---:|---:|---:|---:|")
    for k in TOP:
        a, b, sp, s = line(k)
        out.append(f"| {k} | {a:.0f} | {b:.0f} | {sp:.2f} | {s:.2f} | {100 * b / tn:.1f} % |")
    out.append(f"| **total (sum of the top-level phases)** | {t1:.0f} | {tn:.0f} | {t1 / tn:.2f} | {((tn / t1) - 1 / n) / (1 - 1 / n):.2f} | 100 % |")
    out.append("")
    out.append("Sub-phases (inside the top-level phases; microsecond keys `*_us` are divided by 1000):")
    out.append("")
    out.append("| sub-phase | 1 thread ms | N threads ms | speedup | s | share of the N-thread total |")
    out.append("|---|---:|---:|---:|---:|---:|")
    subs = sorted(k for k in names if k not in TOP)
    rowsout = []
    for k in subs:
        scale = 1000.0 if k.endswith("_us") else 1.0
        a, b, sp, s = line(k)
        a, b = a / scale, b / scale
        if b >= 0.01 * tn or a >= 0.01 * t1:
            rowsout.append((b, f"| {k} | {a:.0f} | {b:.0f} | {sp:.2f} | {s:.2f} | {100 * b / tn:.1f} % |"))
    for _, l in sorted(rowsout, reverse=True):
        out.append(l)
    print("\n".join(out))


if __name__ == "__main__":
    main(sys.argv[1], int(sys.argv[2]))
