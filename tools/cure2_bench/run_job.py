#!/usr/bin/env python3
"""Runner for #4570 Cure 2 four-variant A/B GitHub Actions jobs.

Variants: cure1, cap128, cap512, lpt_c (using gParallel.ForRangeLargestFirst).
Never commits meshes or emits local filesystem paths in JSON/Markdown outputs.
Downloads required Thingi10K STLs into a temp cache and deletes them unconditionally on exit.
"""
import argparse
import json
import os
import shutil
import statistics
import subprocess
import sys
import time
import urllib.request
from collections import defaultdict
from pathlib import Path

THINGI_URL = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/2d5d3b2f3cd3711028ad75b12788c13b25559ec6/raw_meshes/{id}.stl"
VARIANTS = ["cure1", "cap128", "cap512", "lpt_c"]


def read_cpu_info():
    model = "unknown"
    mhz = []
    try:
        for line in Path("/proc/cpuinfo").read_text(encoding="utf-8").splitlines():
            if line.startswith("model name") and model == "unknown":
                model = line.split(":", 1)[1].strip()
            elif line.startswith("cpu MHz"):
                mhz.append(float(line.split(":", 1)[1].strip()))
    except Exception:
        pass
    mem_gb = -1.0
    try:
        for line in Path("/proc/meminfo").read_text(encoding="utf-8").splitlines():
            if line.startswith("MemTotal:"):
                mem_gb = int(line.split()[1]) / (1024.0 * 1024.0)
                break
    except Exception:
        pass
    return model, (f"{min(mhz):.1f}/{sum(mhz)/len(mhz):.1f}/{max(mhz):.1f}" if mhz else "n/a"), mem_gb


def load_manifest(path: Path):
    bools, sweeps, stresses = [], [], []
    for raw in path.read_text(encoding="utf-8").splitlines():
        if not raw.strip() or raw.startswith("#"):
            continue
        p = raw.split("\t")
        if p[0] == "bool":
            bools.append({"idx": int(p[1]), "idA": p[2], "idB": p[3], "op": p[4], "trisA": int(p[5]), "trisB": int(p[6]), "sum": int(p[7])})
        elif p[0] == "sweep":
            sweeps.append({"id": p[1], "tris": int(p[2])})
        elif p[0] == "stress":
            stresses.append({"id": p[1], "tris": int(p[2])})
    return bools, sweeps, stresses


def fetch_stl(tid: str, cache: Path):
    cache.mkdir(parents=True, exist_ok=True)
    dst = cache / f"{tid}.stl"
    if dst.exists() and dst.stat().st_size > 0:
        return dst
    url = THINGI_URL.format(id=tid)
    part = cache / f"{tid}.stl.part"
    for attempt in range(1, 5):
        try:
            with urllib.request.urlopen(url, timeout=120) as r, open(part, "wb") as f:
                shutil.copyfileobj(r, f)
            if part.stat().st_size == 0:
                raise OSError(f"Empty download for {tid}")
            os.replace(part, dst)
            return dst
        except Exception as e:
            if attempt == 4:
                raise
            print(f"Fetch retry {attempt}/4 for {tid}: {type(e).__name__}", flush=True)
            time.sleep(2 * attempt)
    return dst


def rotated(variants, shift):
    s = shift % len(variants)
    return variants[s:] + variants[:s]


def med(vals):
    return statistics.median(vals) if vals else 0.0


def fmt_spread(vals, digits=2):
    if not vals:
        return "n/a"
    return f"{min(vals):.{digits}f}–{max(vals):.{digits}f}"


def fmt_pct(new, base):
    if base <= 0:
        return "n/a"
    return f"{(new - base) / base * 100:+.1f}%"


def job_spec(job: str, bools, sweeps):
    if job == "76391_t4":
        return {
            "kind": "sweep",
            "model": "76391",
            "threads": 4,
            "variants": VARIANTS,
            "rounds": 3,
            "shift0": 0,
            "ids": ["76391"],
            "timeout": 480,
            "time_guard_s": 22 * 60,
        }
    if job == "66480_t4":
        return {
            "kind": "sweep",
            "model": "66480",
            "threads": 4,
            "variants": VARIANTS,
            "rounds": 3,
            "shift0": 0,
            "ids": ["66480"],
            "timeout": 480,
            "time_guard_s": 22 * 60,
        }
    if job == "bool_t4":
        ids = sorted({b["idA"] for b in bools} | {b["idB"] for b in bools})
        return {
            "kind": "bool-batch",
            "only": "all",
            "threads": 4,
            "variants": VARIANTS,
            "rounds": 5,
            "shift0": 0,
            "ids": ids,
            "timeout": 300,
            "time_guard_s": 24 * 60,
        }
    if job == "sweep_t4":
        return {
            "kind": "sweep-batch",
            "threads": 4,
            "variants": VARIANTS,
            "rounds": 5,
            "shift0": 0,
            "ids": [s["id"] for s in sweeps],
            "timeout": 360,
            "time_guard_s": 24 * 60,
        }
    raise ValueError(f"Unknown job: {job}")


def sanitize_row(d):
    """Strip anything that could contain a filesystem path."""
    if isinstance(d, dict):
        out = {}
        for k, v in d.items():
            if k in ("error", "ex_msg"):
                out[k] = str(v)[:160].replace("/home/", "<path>/").replace("/tmp/", "<tmp>/")
            else:
                out[k] = sanitize_row(v)
        return out
    if isinstance(d, list):
        return [sanitize_row(x) for x in d]
    return d


def run_mem_canary(dll: str, out_dir: Path):
    j0 = out_dir / "mem_canary_0.json"
    j256 = out_dir / "mem_canary_256.json"
    r0 = subprocess.run(["dotnet", dll, "mem-canary", "0", str(j0)], capture_output=True, text=True, timeout=60, check=False)
    r256 = subprocess.run(["dotnet", dll, "mem-canary", "256", str(j256)], capture_output=True, text=True, timeout=60, check=False)
    if r0.returncode != 0 or r256.returncode != 0 or not j0.exists() or not j256.exists():
        raise RuntimeError(f"mem-canary process failed (rc0={r0.returncode}, rc256={r256.returncode})")
    d0 = json.loads(j0.read_text(encoding="utf-8"))
    d256 = json.loads(j256.read_text(encoding="utf-8"))
    delta_hwm = d256["hwm_mb"] - d0["hwm_mb"]
    delta_gc = d256["gc_mb"] - d0["gc_mb"]
    ok = (220.0 <= delta_hwm <= 320.0) and (240.0 <= delta_gc <= 272.0)
    canary = {
        "ok": ok,
        "hwm_0_mb": round(d0["hwm_mb"], 2),
        "hwm_256_mb": round(d256["hwm_mb"], 2),
        "delta_hwm_mb": round(delta_hwm, 2),
        "gc_0_mb": round(d0["gc_mb"], 2),
        "gc_256_mb": round(d256["gc_mb"], 2),
        "delta_gc_mb": round(delta_gc, 2),
    }
    print(f"MEM-CANARY ok={ok} delta_hwm={delta_hwm:.1f}MB ({d0['hwm_mb']:.1f}->{d256['hwm_mb']:.1f}) delta_gc={delta_gc:.1f}MB ({d0['gc_mb']:.1f}->{d256['gc_mb']:.1f})", flush=True)
    return canary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--job", required=True)
    ap.add_argument("--manifest", required=True)
    ap.add_argument("--models-dir", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--dll-cure1", required=True)
    ap.add_argument("--dll-variants", required=True)
    ap.add_argument("--commit-cure1", required=True)
    ap.add_argument("--commit-variants", required=True)
    ap.add_argument("--patch-sha", default="none")
    args = ap.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    models_dir = Path(args.models_dir)
    manifest = Path(args.manifest)
    bools, sweeps, _ = load_manifest(manifest)
    spec = job_spec(args.job, bools, sweeps)

    cpu_model, cpu_mhz, mem_gb = read_cpu_info()
    nproc = os.cpu_count()
    print(f"JOB={args.job} kind={spec['kind']} threads={spec['threads']} rounds={spec['rounds']} variants={spec['variants']}", flush=True)
    print(f"HOST cpu_model={cpu_model!r} nproc={nproc} mhz={cpu_mhz} mem_gb={mem_gb:.2f}", flush=True)
    print(f"COMMITS lib_cure1={args.commit_cure1} bench_variants={args.commit_variants} gparallel_patch_sha={args.patch_sha}", flush=True)

    canary = run_mem_canary(args.dll_cure1, out_dir)
    if not canary["ok"]:
        print(f"FAIL: mem-canary out of expected range: {canary}", flush=True)
        return 1

    results = []
    hashes = defaultdict(set)
    mismatches = []
    completed_rounds = 0
    stopped_early_reason = ""
    t_job0 = time.monotonic()

    try:
        print(f"Fetching {len(spec['ids'])} Thingi10K meshes...", flush=True)
        for tid in spec["ids"]:
            fetch_stl(tid, models_dir)
        print(f"Fetch complete in {time.monotonic() - t_job0:.1f}s", flush=True)

        for r in range(1, spec["rounds"] + 1):
            elapsed = time.monotonic() - t_job0
            if r > 2 and elapsed > spec["time_guard_s"]:
                stopped_early_reason = f"time guard triggered before round {r} ({elapsed:.0f}s > {spec['time_guard_s']}s)"
                print(stopped_early_reason, flush=True)
                break
            order = rotated(spec["variants"], spec["shift0"] + r - 1)
            for cfg in order:
                if cfg == "cure1":
                    dll, commit = args.dll_cure1, args.commit_cure1
                else:
                    dll, commit = args.dll_variants, args.commit_variants

                out_json = out_dir / f"{args.job}_r{r}_{cfg}.json"
                if spec["kind"] == "bool-batch":
                    cmd = ["dotnet", dll, "bool-batch", cfg, str(spec["threads"]), str(r), commit, str(models_dir), str(manifest), spec["only"], str(out_json)]
                elif spec["kind"] == "sweep-batch":
                    cmd = ["dotnet", dll, "sweep-batch", cfg, str(spec["threads"]), str(r), commit, str(models_dir), str(manifest), str(out_json)]
                else:
                    cmd = ["dotnet", dll, "sweep", cfg, str(spec["threads"]), str(r), commit, spec["model"], str(models_dir), str(out_json)]

                env = os.environ.copy()
                env["DOTNET_PROCESSOR_COUNT"] = str(spec["threads"])
                env["G3_LOG_LOOP_THREADS"] = "1"
                print(f"RUN job={args.job} r={r} cfg={cfg} t={spec['threads']} commit={commit[:12]}", flush=True)
                t0 = time.monotonic()
                loop_lines = []
                rc = -1
                try:
                    proc = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=spec["timeout"], check=False)
                    rc = proc.returncode
                    for line in (proc.stdout or "").splitlines():
                        if line.startswith("[LOOP]"):
                            loop_lines.append(line)
                        else:
                            print("  " + line, flush=True)
                    if proc.stderr:
                        for line in proc.stderr.splitlines()[:20]:
                            print("  STDERR: " + line.replace(str(models_dir), "<models>"), flush=True)
                except subprocess.TimeoutExpired:
                    print(f"  TIMEOUT after {spec['timeout']}s", flush=True)
                    rc = -99
                dt = time.monotonic() - t0

                if out_json.exists() and out_json.stat().st_size > 0:
                    data = sanitize_row(json.loads(out_json.read_text(encoding="utf-8")))
                else:
                    data = {
                        "kind": spec["kind"], "cfg": cfg, "commit": commit, "cpu_model": cpu_model,
                        "threads": spec["threads"], "rep": r, "status": f"ExitCode:{rc}",
                        "wall_s": dt, "cpu_s": 0.0, "arr_ms": 0, "isect_ms": 0, "cross_ms": 0,
                        "predict_ms": 0, "triang_ms": 0, "gc_pause_ms": 0, "gc0": 0, "gc1": 0, "gc2": 0,
                        "peak_hwm_mb": -1, "hash": "", "out_tris": 0,
                    }
                data["returncode"] = rc
                data["loop_logs"] = loop_lines
                out_json.write_text(json.dumps(data, indent=2), encoding="utf-8")
                results.append(data)

                if loop_lines:
                    print(f"  Loops >=50ms ({len(loop_lines)}):", flush=True)
                    for ll in loop_lines[:15]:
                        print("    " + ll, flush=True)
                    if len(loop_lines) > 15:
                        print(f"    ... ({len(loop_lines) - 15} more in artifact JSON)", flush=True)

                # Hash check
                if "runs" in data:
                    for x in data["runs"]:
                        key = f"p{x['pair']}" if "pair" in x else f"s{x['id']}"
                        sig = (x.get("status", ""), x.get("out_tris", 0), x.get("hash", ""))
                        hashes[key].add(sig)
                        if len(hashes[key]) > 1:
                            mismatches.append((key, r, cfg, sig))
                else:
                    key = f"s{spec.get('model', '?')}"
                    sig = (data.get("status", ""), data.get("out_tris", 0), data.get("hash", ""))
                    if sig[0] == "Success":
                        hashes[key].add(sig)
                        if len(hashes[key]) > 1:
                            mismatches.append((key, r, cfg, sig))
            completed_rounds = r
    finally:
        if models_dir.exists():
            shutil.rmtree(models_dir, ignore_errors=True)
            print("Deleted downloaded meshes.", flush=True)

    # Build summary markdown (stdout, GITHUB_STEP_SUMMARY, summary.md).
    lines = []
    lines.append(f"## Cure 2 Four-Variant Job: `{args.job}`")
    lines.append(f"- **CPU:** `{cpu_model}` (`{nproc}` vCPUs, `{cpu_mhz}` MHz, `{mem_gb:.2f}` GiB RAM)")
    lines.append(f"- **Checked-out SHAs:** `lib_cure1` = `{args.commit_cure1}`, `bench_variants` = `{args.commit_variants}`, `gparallel_patch_sha` = `{args.patch_sha}`")
    lines.append(f"- **Mem canary (256 MB):** `ok={canary['ok']}`, `delta_hwm={canary['delta_hwm_mb']:.1f} MB` (`{canary['hwm_0_mb']:.1f}->{canary['hwm_256_mb']:.1f}`), `delta_gc={canary['delta_gc_mb']:.1f} MB`")
    lines.append(f"- **Threads:** `{spec['threads']}` | **Rounds completed:** `{completed_rounds}/{spec['rounds']}` | **Bit-identity mismatches:** `{len(mismatches)}`")
    if stopped_early_reason:
        lines.append(f"- **Stopped early:** {stopped_early_reason}")
    if mismatches:
        lines.append(f"- **MISMATCHES:** `{mismatches[:5]}`")

    by_cfg = defaultdict(list)
    if spec["kind"] in ("bool-batch", "sweep-batch"):
        lines.append("")
        lines.append("| r | cfg | wall_s | arr_s | arr% | isect | cross | pred | tri | cpu_s | gc_ms | hwm_MB |")
        lines.append("|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
        for d in results:
            runs = d.get("runs", [])
            w = sum(x["wall_s"] for x in runs)
            a = sum(x["arr_ms"] for x in runs) / 1000.0
            i = sum(x["isect_ms"] for x in runs) / 1000.0
            cr = sum(x["cross_ms"] for x in runs) / 1000.0
            pr = sum(x["predict_ms"] for x in runs) / 1000.0
            tr = sum(x["triang_ms"] for x in runs) / 1000.0
            cp = sum(x["cpu_s"] for x in runs)
            gc = sum(x["gc_pause_ms"] for x in runs)
            hw = d.get("batch_peak_hwm_mb", -1)
            by_cfg[d["cfg"]].append((w, a, i, cr, pr, tr, cp, gc, hw))
            lines.append(f"| {d['rep']} | `{d['cfg']}` | {w:.2f} | {a:.2f} | {(a/w*100 if w>0 else 0):.1f}% | {i:.2f} | {cr:.2f} | {pr:.2f} | {tr:.2f} | {cp:.1f} | {gc:.0f} | {hw:.1f} |")
    else:
        lines.append("")
        lines.append("| r | cfg | status | wall_s | arr_s | isect | cross | pred | tri | c+p+t | cpu_s | gc_ms | gc(0/1/2) | hwm_MB | hash |")
        lines.append("|---:|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---|")
        for d in results:
            w = d.get("wall_s", 0.0)
            a = d.get("arr_ms", 0) / 1000.0
            i = d.get("isect_ms", 0) / 1000.0
            cr = d.get("cross_ms", 0) / 1000.0
            pr = d.get("predict_ms", 0) / 1000.0
            tr = d.get("triang_ms", 0) / 1000.0
            cpt = cr + pr + tr
            cp = d.get("cpu_s", 0.0)
            gc = d.get("gc_pause_ms", 0.0)
            gcs = f"{d.get('gc0',0)}/{d.get('gc1',0)}/{d.get('gc2',0)}"
            hw = d.get("peak_hwm_mb", -1)
            by_cfg[d["cfg"]].append((w, a, i, cr, pr, tr, cp, gc, hw))
            lines.append(f"| {d['rep']} | `{d['cfg']}` | {d.get('status','?')} | {w:.2f} | {a:.2f} | {i:.2f} | {cr:.2f} | {pr:.2f} | {tr:.2f} | {cpt:.2f} | {cp:.1f} | {gc:.0f} | {gcs} | {hw:.1f} | `{d.get('hash','')}` |")

    lines.append("")
    lines.append("### Medians & Spread vs `cure1`")
    lines.append("| cfg | n | wall_s | spread_s | d_wall | arr_s | d_arr | isect | c+p+t | cpu_s | gc_ms | hwm_MB | hwm_spread_MB |")
    lines.append("|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|")
    c1w = med([x[0] for x in by_cfg["cure1"]])
    c1a = med([x[1] for x in by_cfg["cure1"]])
    for cfg in spec["variants"]:
        xs = by_cfg[cfg]
        if not xs:
            continue
        ws = [x[0] for x in xs]
        hws = [x[8] for x in xs]
        w = med(ws)
        a = med([x[1] for x in xs])
        i = med([x[2] for x in xs])
        cpt = med([x[3] + x[4] + x[5] for x in xs])
        cp = med([x[6] for x in xs])
        gc = med([x[7] for x in xs])
        hw = med(hws)
        lines.append(f"| `{cfg}` | {len(xs)} | {w:.2f} | {fmt_spread(ws, 2)} | {fmt_pct(w, c1w)} | {a:.2f} | {fmt_pct(a, c1a)} | {i:.2f} | {cpt:.2f} | {cp:.1f} | {gc:.0f} | {hw:.1f} | {fmt_spread(hws, 1)} |")

    md = "\n".join(lines) + "\n"
    (out_dir / "summary.md").write_text(md, encoding="utf-8")
    (out_dir / "meta.json").write_text(json.dumps({
        "job": args.job,
        "cpu_model": cpu_model,
        "nproc": nproc,
        "cpu_mhz": cpu_mhz,
        "mem_gb": round(mem_gb, 2),
        "commit_cure1": args.commit_cure1,
        "commit_variants": args.commit_variants,
        "patch_sha": args.patch_sha,
        "mem_canary": canary,
        "requested_rounds": spec["rounds"],
        "completed_rounds": completed_rounds,
        "stopped_early_reason": stopped_early_reason,
        "mismatches": len(mismatches),
    }, indent=2), encoding="utf-8")
    print("\n" + md, flush=True)
    summary_file = os.environ.get("GITHUB_STEP_SUMMARY")
    if summary_file:
        with open(summary_file, "a", encoding="utf-8") as sf:
            sf.write(md)

    if mismatches:
        print(f"FAIL: {len(mismatches)} bit-identity mismatches!", flush=True)
        return 1
    if any(d.get("returncode", 0) != 0 or d.get("status", "Success").startswith("Exception:") for d in results):
        print("FAIL: one or more runs failed or threw an exception!", flush=True)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
