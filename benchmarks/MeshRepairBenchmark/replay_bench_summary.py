#!/usr/bin/env python3
"""Summarize --replay-bench JSONL rows for #2429 (solidify Pass 2) and #2226 (wrappipe)."""
import json
import sys


def load_rows(paths):
    rows = []
    for p in paths:
        with open(p, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if line.startswith("{"):
                    rows.append(json.loads(line))
    return rows


def fmt_ms(v):
    if v is None or v < 0:
        return "-"
    return f"{v / 1000.0:.2f} s"


def fmt_pct(base, new):
    if base is None or new is None or base <= 0:
        return "-"
    return f"{(new - base) / base * 100.0:+.1f}%"


def fmt_dev(r):
    lo = r.get("dev_lo_rel")
    hi = r.get("dev_hi_rel")
    if hi is None:
        return "-"
    conv = "" if r.get("dev_converged", True) else " (unconv)"
    if lo is not None and lo == 0:
        return f"0 .. {hi:.2e}{conv}"
    return f"{lo:.2e} .. {hi:.2e}{conv}"


def main(argv):
    rows = load_rows(argv[1:])
    solid = [r for r in rows if r.get("mode") == "solidify"]
    wrap = [r for r in rows if r.get("mode") == "wrappipe"]

    if solid:
        print("### #2429 Solidify Pass-2 models (`WindingContouring.UseLocalizedReplay`)")
        print()
        print("| Model | SafeRound | Base total | Replay total | Delta | Base reduce | Replay reduce | Reduce delta | Init->Final SI | Rounds | Marked verts | Fallback | NotClean | Deviation (sym HD / diag) |")
        print("|---|---|---:|---:|---:|---:|---:|---:|---|---:|---:|---|---|---|")
        bt_sum = rt_sum = br_sum = rr_sum = 0
        def sort_key(x):
            stem = x["file"].split(".")[0]
            return (0, int(stem)) if stem.isdigit() else (1, stem)
        for r in sorted(solid, key=sort_key):
            mid = r["file"].split(".")[0]
            sr = "on" if r.get("safe_rounding", True) else "off"
            bt, rt = r.get("base_total_ms", -1), r.get("replay_total_ms", -1)
            br, rr = r.get("base_reduce_ms", -1), r.get("replay_reduce_ms", -1)
            if bt > 0 and rt > 0:
                bt_sum += bt; rt_sum += rt
            if br > 0 and rr > 0:
                br_sum += br; rr_sum += rr
            si = f"{r.get('replay_init_si', '-')}->{r.get('replay_final_si', '-')}"
            mv = r.get("replay_marked_verts", 0)
            tv = r.get("replay_total_verts", 0)
            mv_s = f"{mv}/{tv} ({100.0 * mv / tv:.2f}%)" if tv > 0 else str(mv)
            nc = r.get("replay_not_clean", "")
            nc_s = "`clean`" if nc == "" else f"`{nc}`"
            print(f"| `{mid}` | {sr} | {fmt_ms(bt)} | {fmt_ms(rt)} | {fmt_pct(bt, rt)} | {fmt_ms(br)} | {fmt_ms(rr)} | {fmt_pct(br, rr)} | {si} | {r.get('replay_rounds', '-')} | {mv_s} | {r.get('replay_fallback', '-')} | {nc_s} | {fmt_dev(r)} |")
        print(f"| **Sum ({len(solid)})** | | **{fmt_ms(bt_sum)}** | **{fmt_ms(rt_sum)}** | **{fmt_pct(bt_sum, rt_sum)}** | **{fmt_ms(br_sum)}** | **{fmt_ms(rr_sum)}** | **{fmt_pct(br_sum, rr_sum)}** | | | | | | |")
        print()

    if wrap:
        print("### #2226 Alpha-Wrap models (`MeshRobustRepair.UseLocalizedReplay`)")
        print()
        print("| Model | Raw tris | Wrap | Base pipe | Replay pipe | Pipe delta | Base reduce | Replay reduce | Reduce delta | Init->Final SI | Rounds | Fallback | NotClean | Deviation (sym HD / diag) |")
        print("|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---|---|---|")
        bp_sum = rp_sum = br_sum = rr_sum = 0
        for r in sorted(wrap, key=lambda x: -(x.get("base_pipe_ms") or 0)):
            mid = r["file"].split(".")[0]
            bp, rp = r.get("base_pipe_ms", -1), r.get("replay_pipe_ms", -1)
            br, rr = r.get("base_reduce_ms", -1), r.get("replay_reduce_ms", -1)
            if bp > 0 and rp > 0:
                bp_sum += bp; rp_sum += rp
            if br > 0 and rr > 0:
                br_sum += br; rr_sum += rr
            si = f"{r.get('replay_init_si', '-')}->{r.get('replay_final_si', '-')}"
            nc = r.get("replay_not_clean", "")
            nc_s = "`clean`" if nc == "" else f"`{nc}`"
            print(f"| `{mid}` | {r.get('raw_tris', 0):,} | {fmt_ms(r.get('wrap_ms'))} | {fmt_ms(bp)} | {fmt_ms(rp)} | {fmt_pct(bp, rp)} | {fmt_ms(br)} | {fmt_ms(rr)} | {fmt_pct(br, rr)} | {si} | {r.get('replay_rounds', '-')} | {r.get('replay_fallback', '-')} | {nc_s} | {fmt_dev(r)} |")
        print(f"| **Sum ({len(wrap)})** | | | **{fmt_ms(bp_sum)}** | **{fmt_ms(rp_sum)}** | **{fmt_pct(bp_sum, rp_sum)}** | **{fmt_ms(br_sum)}** | **{fmt_ms(rr_sum)}** | **{fmt_pct(br_sum, rr_sum)}** | | | | | |")
        print()


if __name__ == "__main__":
    main(sys.argv)
