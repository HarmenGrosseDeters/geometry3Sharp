#!/usr/bin/env python3
"""Web-model UV failure diagnosis, PR isolation, xatlas comparison, and dotnet-trace profiling (#4727).

Downloads specified permissive Objaverse .glb models from demos/PrintPrep/data/web_random_order.csv
at run time into --work (outside the repository), never commits or uploads meshes/atlases/traces,
and deletes each model's files right after processing it.
"""
import argparse
import csv
import json
import os
import subprocess
import sys
import time
import urllib.error
import urllib.request
from collections import Counter

HF_BASE = "https://huggingface.co/datasets/allenai/objaverse/resolve/main/"
MAX_DOWNLOAD_BYTES = 300 * 1024 * 1024


def last_json(text):
    for line in reversed(text.splitlines()):
        line = line.strip()
        if line.startswith("{"):
            try:
                return json.loads(line)
            except ValueError:
                pass
    return None


def run_cmd(cmd, timeout):
    t0 = time.monotonic()
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return p.returncode, p.stdout, p.stderr, (time.monotonic() - t0) * 1000.0
    except subprocess.TimeoutExpired as e:
        out = e.stdout.decode("utf-8", "replace") if isinstance(e.stdout, bytes) else (e.stdout or "")
        err = e.stderr.decode("utf-8", "replace") if isinstance(e.stderr, bytes) else (e.stderr or "")
        return None, out, err, (time.monotonic() - t0) * 1000.0


def load_model_specs(csv_path, models_arg):
    with open(csv_path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    specs = []
    for raw in models_arg.split(","):
        tok = raw.strip()
        if not tok:
            continue
        if tok.isdigit():
            idx = int(tok)
            if 2800 <= idx <= 2999:
                raise SystemExit(f"Refusing reserved index {idx}")
            if not (0 <= idx < len(rows)):
                raise SystemExit(f"Row index out of range: {idx}")
            r = rows[idx]
        else:
            matches = [(i, r) for i, r in enumerate(rows) if r["file_id"].startswith(tok)]
            if len(matches) != 1:
                raise SystemExit(f"Model token '{tok}' matched {len(matches)} rows")
            idx, r = matches[0]
            if 2800 <= idx <= 2999:
                raise SystemExit(f"Refusing reserved index {idx}")
        if r["stratum"] not in ("web-by", "web-cc0"):
            raise SystemExit(f"Refusing non-permissive row {idx}: {r['stratum']}")
        specs.append({"idx": idx, "id": r["file_id"], "stratum": r["stratum"], "path": r["path"]})
    return specs


def fetch_glb(spec, dest_path):
    url = HF_BASE + spec["path"]
    last_err = None
    for attempt in range(3):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "g3-uv-diag"})
            with urllib.request.urlopen(req, timeout=120) as resp:
                cl = resp.headers.get("Content-Length")
                if cl and int(cl) > MAX_DOWNLOAD_BYTES:
                    raise ValueError(f"file too large: {cl} bytes")
                data = resp.read(MAX_DOWNLOAD_BYTES + 1)
                if len(data) > MAX_DOWNLOAD_BYTES:
                    raise ValueError("stream exceeded max bytes")
            with open(dest_path, "wb") as wf:
                wf.write(data)
            return len(data), None
        except (urllib.error.URLError, TimeoutError, ValueError, OSError) as e:
            last_err = str(e)
            time.sleep(2 * (attempt + 1))
    return 0, last_err


def rm_quiet(*paths):
    for p in paths:
        if p and os.path.exists(p):
            try:
                os.remove(p)
            except OSError:
                pass


def run_diagnose(dll, glb, timeout_s):
    outer = timeout_s + 60
    rc, out, err, wall_ms = run_cmd(
        ["dotnet", dll, "web-diagnose", glb, "-", "--timeout", str(timeout_s)],
        timeout=outer,
    )
    row = last_json(out)
    if row is None:
        return {
            "status": "timeout_outer" if rc is None else f"crash_{rc}",
            "failing_step": "timeout" if rc is None else "crash",
            "ms": wall_ms,
            "error": (err or out)[-300:],
            "usable": False,
        }
    return row


def run_xatlas(xatlas_bin, eval_dll, welded_obj, xa_obj, res, pad, timeout_s):
    rm_quiet(xa_obj)
    rc, out, err, wall_ms = run_cmd(
        [xatlas_bin, welded_obj, xa_obj, "--res", str(res), "--pad", str(pad)],
        timeout=timeout_s,
    )
    prod = last_json(out)
    if prod is None:
        return {
            "status": "timeout" if rc is None else f"crash_{rc}",
            "ms": wall_ms,
            "error": (err or out)[-300:],
            "usable": False,
        }
    res_obj = dict(prod)
    if prod.get("status") == "ok" and os.path.exists(xa_obj):
        erc, eout, eerr, _ = run_cmd(
            [
                "dotnet", eval_dll, "evaluate", welded_obj, xa_obj,
                "--tool", "xatlas", "--ms", repr(float(prod.get("ms", wall_ms))), "--status", "ok",
            ],
            timeout=max(timeout_s, 300),
        )
        ev = last_json(eout) if erc == 0 else None
        if ev is not None:
            for k in (
                "status", "charts", "coverage", "overlap_pairs", "inverted",
                "degenerate_uv", "mean_conformal", "max_conformal", "mean_area",
                "max_area", "seam_rel", "gap_min_px", "density_spread",
                "atlas_topo", "error", "degenerate_input",
            ):
                if k in ev:
                    res_obj["eval_" + k] = ev[k]
            ov = ev.get("overlap_pairs")
            inv = ev.get("inverted")
            cov = ev.get("coverage")
            res_obj["usable"] = (
                ev.get("status") in ("Success", "ok")
                and (ov == 0)
                and (inv == 0)
                and (cov is not None and cov >= 0.10)
            )
        else:
            res_obj["eval_error"] = (eerr or eout)[-300:]
            res_obj["usable"] = False
    else:
        res_obj["usable"] = False
    return res_obj


def classify_frame(name):
    if "SplitAlongEdges" in name or "triangleComponents" in name or "EdgeExponent" in name:
        return "preprocess_bowtie"
    if "UVOverlap" in name or "ExactPredicates" in name or "IsDiscs" in name or "StoredOverlap" in name:
        return "checks"
    if "UVPacker" in name or "UVOutlinePacker" in name or "trySplitLongCharts" in name or "assemble(" in name or ".assemble" in name:
        return "packing"
    if "flattenCones" in name or "ConeFlattening" in name or "DiscreteMetric" in name:
        return "cones"
    if "MeshDiscCut" in name or "MeshChartSegmentation" in name or "firstSegmentation" in name or "splitCharts" in name or "SegmentAhead" in name:
        return "cutting_charts"
    if ("LSCMParameterization" in name or "BFFParameterization" in name or "SLIMParameterization" in name
            or "TutteEmbedding" in name or "flattenDisc" in name or "makeInjective" in name
            or "ParameterizationDistortion" in name or "SparseMatrix" in name or "Cholesky" in name
            or "ConjugateGradient" in name or "LinearSolver" in name or "LeastSquares" in name
            or "SpectralConformal" in name):
        return "flattening"
    return None


def _unit_to_ms(unit):
    return {
        "nanoseconds": 1e-6,
        "microseconds": 1e-3,
        "milliseconds": 1.0,
        "seconds": 1e3,
        "none": 1.0,
    }.get((unit or "milliseconds").lower(), 1.0)


def analyze_speedscope(path, wall_ms):
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    frames = [fr.get("name", "") for fr in data.get("shared", {}).get("frames", [])]
    bucket_weights = Counter()
    total_uv_weight = 0.0
    total_all_weight = 0.0
    leaf_in_bucket = {}
    chain_in_bucket = {}
    profile_types = Counter()
    num_events = 0

    def attribute(stack, w):
        nonlocal total_uv_weight, total_all_weight
        if not stack or w <= 0:
            return
        total_all_weight += w
        names = [frames[i] for i in stack if 0 <= i < len(frames)]
        # Skip blocking wait stacks (e.g. main thread waiting on SegmentAhead / Parallel.For worker).
        tail = names[-6:]
        if any(
            ("Monitor.Wait" in nm or "ManualResetEventSlim.Wait" in nm
             or "SpinThenBlockingWait" in nm or "Task.InternalWaitCore" in nm
             or "SemaphoreSlim.Wait" in nm or "Thread.Sleep" in nm)
            for nm in tail
        ):
            return
        uv_idx = -1
        for i, nm in enumerate(names):
            if ("UVAtlasGenerator" in nm or "MeshChartSegmentation" in nm or "MeshDiscCut" in nm
                    or "UVPacker" in nm or "UVOutlinePacker" in nm or "ConeFlattening" in nm):
                uv_idx = i
                break
        if uv_idx < 0:
            return
        on_cones = any("flattenCones" in nm or "ConeFlattening" in nm for nm in names)
        bucket = None
        for nm in reversed(names[uv_idx:]):
            b = classify_frame(nm)
            if b is not None:
                if b == "flattening" and on_cones:
                    bucket = "cones"
                else:
                    bucket = b
                break
        if bucket is None:
            bucket = "other_or_gc"
        bucket_weights[bucket] += w
        total_uv_weight += w

        skip_leaf = ("UNMANAGED_CODE_TIME", "MISSING_SYMBOLS", "CPU_TIME")
        leaf = names[-1]
        for nm in reversed(names[uv_idx:]):
            if nm and not any(nm.startswith(p) for p in skip_leaf):
                leaf = nm
                break
        leaf_in_bucket.setdefault(bucket, Counter())[leaf] += w

        short_chain = [nm for nm in names[uv_idx:] if nm and not any(nm.startswith(p) for p in skip_leaf)][-4:]
        ck = " -> ".join(c.split("(")[0].split("!")[-1] for c in short_chain)
        chain_in_bucket.setdefault(bucket, Counter())[ck] += w

    profiles = data.get("profiles", [])
    for prof in profiles:
        ptype = prof.get("type", "unknown")
        profile_types[ptype] += 1
        scale = _unit_to_ms(prof.get("unit", "milliseconds"))
        if ptype == "evented":
            events = prof.get("events") or []
            num_events += len(events)
            stack = []
            prev_t = None
            for ev in events:
                t = float(ev.get("at", 0.0)) * scale
                if prev_t is not None and stack and t > prev_t:
                    attribute(stack, t - prev_t)
                et = ev.get("type")
                if et == "O":
                    stack.append(ev.get("frame", -1))
                elif et == "C" and stack:
                    stack.pop()
                prev_t = t
        elif ptype == "sampled":
            samples = prof.get("samples") or []
            weights = prof.get("weights") or [1.0] * len(samples)
            num_events += len(samples)
            for stack, w in zip(samples, weights):
                attribute(stack, float(w) * scale)

    steps = {}
    for b, w in bucket_weights.most_common():
        frac = (w / total_uv_weight) if total_uv_weight > 0 else 0.0
        steps[b] = {
            "cpu_ms": round(w, 2),
            "pct": round(100.0 * frac, 2),
            "est_wall_ms": round(wall_ms * frac, 1) if wall_ms is not None else None,
        }
    slowest = max(bucket_weights, key=lambda k: bucket_weights[k]) if bucket_weights else None
    top_leaves = []
    top_chains = []
    if slowest:
        sw = bucket_weights[slowest]
        for nm, w in leaf_in_bucket.get(slowest, Counter()).most_common(12):
            top_leaves.append({"frame": nm[:160], "pct_of_step": round(100.0 * w / sw, 2), "pct_of_total": round(100.0 * w / total_uv_weight, 2)})
        for ck, w in chain_in_bucket.get(slowest, Counter()).most_common(8):
            top_chains.append({"chain": ck[:260], "pct_of_step": round(100.0 * w / sw, 2), "pct_of_total": round(100.0 * w / total_uv_weight, 2)})
    return {
        "profile_types": dict(profile_types),
        "num_profiles": len(profiles),
        "num_events": num_events,
        "total_all_weight": round(total_all_weight, 2),
        "total_uv_weight": round(total_uv_weight, 2),
        "steps": steps,
        "slowest_step": slowest,
        "top_leaves": top_leaves,
        "top_chains": top_chains,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", required=True, choices=["compare", "isolate", "profile"])
    ap.add_argument("--csv", default="demos/PrintPrep/data/web_random_order.csv")
    ap.add_argument("--models", required=True)
    ap.add_argument("--shard", type=int, default=0)
    ap.add_argument("--shards", type=int, default=1)
    ap.add_argument("--branch-dll", required=True)
    ap.add_argument("--master-dll", default="")
    ap.add_argument("--pr-dlls", default="", help="Comma list name=path for isolate mode")
    ap.add_argument("--xatlas", default="")
    ap.add_argument("--run-xatlas", action="store_true")
    ap.add_argument("--xatlas-res", type=int, default=1024)
    ap.add_argument("--xatlas-pad", type=int, default=5)
    ap.add_argument("--timeout-s", type=int, default=120)
    ap.add_argument("--xatlas-timeout-s", type=int, default=600)
    ap.add_argument("--dotnet-trace", default="")
    ap.add_argument("--work", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    os.makedirs(args.work, exist_ok=True)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)

    all_specs = load_model_specs(args.csv, args.models)
    my_specs = [s for i, s in enumerate(all_specs) if (i % args.shards) == args.shard]
    print(f"Shard {args.shard}/{args.shards}: {len(my_specs)} models: {[s['idx'] for s in my_specs]}", flush=True)

    pr_list = []
    if args.mode == "isolate" and args.pr_dlls:
        for item in args.pr_dlls.split(","):
            if "=" in item:
                k, v = item.split("=", 1)
                pr_list.append((k.strip(), v.strip()))

    with open(args.out, "w", encoding="utf-8") as wf:
        for spec in my_specs:
            tag = f"{spec['idx']:04d}_{spec['id'][:8]}"
            glb = os.path.join(args.work, f"{tag}.glb")
            welded_obj = os.path.join(args.work, f"{tag}_welded.obj")
            xa_obj = os.path.join(args.work, f"{tag}_xatlas.obj")
            trace_base = os.path.join(args.work, f"trace_{tag}")
            trace_net = trace_base + ".nettrace"
            trace_ss = trace_base + ".speedscope.json"
            row = {
                "idx": spec["idx"],
                "id": spec["id"],
                "tag": tag,
                "stratum": spec["stratum"],
                "mode": args.mode,
                "timeout_s": args.timeout_s,
            }
            try:
                fbytes, ferr = fetch_glb(spec, glb)
                row["file_bytes"] = fbytes
                if ferr:
                    row["fetch_error"] = ferr
                    wf.write(json.dumps(row) + "\n")
                    wf.flush()
                    print(f"[{tag}] FETCH_FAIL: {ferr}", flush=True)
                    continue

                if args.mode == "compare":
                    rc, out, err, _ = run_cmd(["dotnet", args.branch_dll, "web-to-obj", glb, welded_obj], timeout=180)
                    topo = last_json(out) if rc == 0 else None
                    row["topo"] = topo or {"status": "failed", "error": (err or out)[-300:]}
                    if args.master_dll:
                        print(f"[{tag}] master...", flush=True)
                        row["master"] = run_diagnose(args.master_dll, glb, args.timeout_s)
                    print(f"[{tag}] branch...", flush=True)
                    row["branch"] = run_diagnose(args.branch_dll, glb, args.timeout_s)
                    if args.run_xatlas and args.xatlas and topo and topo.get("status") == "ok" and os.path.exists(welded_obj):
                        print(f"[{tag}] xatlas...", flush=True)
                        row["xatlas"] = run_xatlas(
                            args.xatlas, args.branch_dll, welded_obj, xa_obj,
                            args.xatlas_res, args.xatlas_pad, args.xatlas_timeout_s,
                        )
                    print(
                        f"[{tag}] DONE master={row.get('master',{}).get('status')}/{row.get('master',{}).get('failing_step')}"
                        f" branch={row.get('branch',{}).get('status')}/{row.get('branch',{}).get('failing_step')}"
                        f" xatlas={row.get('xatlas',{}).get('status')}",
                        flush=True,
                    )

                elif args.mode == "isolate":
                    res = {}
                    for name, dll in pr_list:
                        print(f"[{tag}] {name}...", flush=True)
                        res[name] = run_diagnose(dll, glb, args.timeout_s)
                    row["isolate"] = res
                    print(f"[{tag}] ISOLATE " + " ".join(f"{k}={v.get('status')}" for k, v in res.items()), flush=True)

                elif args.mode == "profile":
                    diag_json = os.path.join(args.work, f"diag_{tag}.json")
                    rm_quiet(diag_json)
                    print(f"[{tag}] profiling with dotnet-trace (timeout {args.timeout_s}s)...", flush=True)
                    cmd = [
                        args.dotnet_trace, "collect",
                        "--providers", "Microsoft-DotNETCore-SampleProfiler",
                        "--buffersize", "256",
                        "--output", trace_net,
                        "--",
                        "dotnet", args.branch_dll, "web-diagnose", glb, "-",
                        "--timeout", str(args.timeout_s),
                        "--out-json", diag_json,
                    ]
                    rc, out, err, wall_ms = run_cmd(cmd, timeout=args.timeout_s + 180)
                    diag = None
                    if os.path.exists(diag_json):
                        try:
                            with open(diag_json, encoding="utf-8") as df:
                                diag = json.loads(df.read().strip())
                        except Exception:
                            diag = None
                    if diag is None:
                        diag = last_json(out)
                    row["branch"] = diag or {"status": f"trace_exit_{rc}", "ms": wall_ms, "error": (err or out)[-400:]}
                    rm_quiet(diag_json)
                    if os.path.exists(trace_net):
                        crc, cout, cerr, _ = run_cmd(
                            [args.dotnet_trace, "convert", "--format", "Speedscope", "--output", trace_base, trace_net],
                            timeout=180,
                        )
                        cand = trace_ss if os.path.exists(trace_ss) else (trace_base + ".speedscope.json")
                        if crc == 0 and os.path.exists(cand):
                            row["profile"] = analyze_speedscope(cand, row["branch"].get("ms", wall_ms))
                            print(f"[{tag}] PROFILE slowest={row['profile'].get('slowest_step')} steps={row['profile'].get('steps')}", flush=True)
                        else:
                            row["profile_error"] = f"convert_rc={crc} {(cerr or cout)[-300:]}"
                            print(f"[{tag}] PROFILE_CONVERT_FAIL: {row['profile_error']}", flush=True)
                    else:
                        row["profile_error"] = f"no_nettrace rc={rc} {(err or out)[-300:]}"
                        print(f"[{tag}] NO_NETTRACE: {row['profile_error']}", flush=True)
            finally:
                rm_quiet(glb, welded_obj, xa_obj, trace_net, trace_ss, os.path.join(args.work, f"diag_{tag}.json"))

            wf.write(json.dumps(row) + "\n")
            wf.flush()


if __name__ == "__main__":
    main()
