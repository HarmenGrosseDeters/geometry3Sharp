#!/usr/bin/env python3
"""Runner for #4570 parallel CellGraph (c65f8ec8) GitHub Actions benchmark suite.

Jobs:
  - sweep_large_4t:      76391 & 366279 at 4t, 3 alternating rounds each
  - sweep_76391_1t:      76391 at 1t, 3 alternating rounds
  - sweep_366279_472136: 366279 at 1t + 472136 at 4t & 1t, 3 alternating rounds each
  - small_and_bools:     6 smaller sweeps + 5 closed-solid booleans at 4t & 1t, 3 alternating rounds each

Thingi10K meshes are downloaded into --models-dir ($RUNNER_TEMP/thingi) at runtime
and deleted unconditionally in a finally block. No meshes or local paths are written
into --out-dir.
"""
import argparse
import json
import os
import re
import shutil
import statistics
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

THINGI_URL = (
    "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/"
    "2d5d3b2f3cd3711028ad75b12788c13b25559ec6/raw_meshes/{id}.stl"
)

SMALL_SWEEPS = ["80086", "43096", "914672", "1458705", "98096", "399564"]

BOOL_PAIRS = [
    ("bool_0", "159696", "178194", "Union"),
    ("bool_1", "264707", "265728", "Difference"),
    ("bool_2", "39445", "44740", "Intersection"),
    ("bool_13", "200074", "236144", "Difference"),
    ("bool_24", "50879", "548864", "Union"),
]

CG_FIELDS = [
    "CellGraphPatches",
    "CellGraphCells",
    "CellGraphAnchorRays",
    "CellGraphChainReused",
    "CellGraphFastCase1",
    "CellGraphFastCase2",
    "CellGraphRadialFallbacks",
]

TIMEOUTS = {
    ("76391", 4): 480,
    ("76391", 1): 720,
    ("366279", 4): 360,
    ("366279", 1): 540,
    ("472136", 4): 180,
    ("472136", 1): 240,
}

PATH_RE = re.compile(r"(/home/runner|/tmp/|/github/workspace)[^\s\"']*")


def sanitize(text: str) -> str:
    return PATH_RE.sub("<path>", text) if text else ""


def read_machine_info():
    info = {
        "cpu_model": "unknown",
        "logical_cpus": os.cpu_count() or 0,
        "threads_per_core": "",
        "cores_per_socket": "",
        "sockets": "",
        "mem_total_gib": -1.0,
    }
    try:
        out = subprocess.check_output(["lscpu"], text=True, timeout=10)
        for line in out.splitlines():
            if ":" not in line:
                continue
            k, v = line.split(":", 1)
            k, v = k.strip(), v.strip()
            if k == "Model name":
                info["cpu_model"] = v
            elif k == "CPU(s)":
                info["logical_cpus"] = int(v)
            elif k == "Thread(s) per core":
                info["threads_per_core"] = v
            elif k == "Core(s) per socket":
                info["cores_per_socket"] = v
            elif k == "Socket(s)":
                info["sockets"] = v
    except Exception:
        pass
    try:
        for line in Path("/proc/meminfo").read_text(encoding="utf-8").splitlines():
            if line.startswith("MemTotal:"):
                info["mem_total_gib"] = round(int(line.split()[1]) / (1024.0 * 1024.0), 2)
                break
    except Exception:
        pass
    return info


def download_model(models_dir: Path, model_id: str) -> Path:
    dest = models_dir / f"{model_id}.stl"
    if dest.exists() and dest.stat().st_size > 0:
        return dest
    url = THINGI_URL.format(id=model_id)
    last_err = None
    for attempt in range(1, 5):
        try:
            print(f"Downloading {model_id}.stl (attempt {attempt})...", flush=True)
            req = urllib.request.Request(url, headers={"User-Agent": "geometry3Sharp-bench/1.0"})
            with urllib.request.urlopen(req, timeout=120) as resp, open(dest, "wb") as f:
                shutil.copyfileobj(resp, f)
            if dest.stat().st_size == 0:
                raise RuntimeError("downloaded empty file")
            print(f"  {model_id}.stl: {dest.stat().st_size / (1024 * 1024):.2f} MiB", flush=True)
            return dest
        except Exception as e:
            last_err = e
            dest.unlink(missing_ok=True)
            time.sleep(2 * attempt)
    raise RuntimeError(f"Failed to download {model_id}.stl: {last_err}")


def fingerprint(rec: dict):
    bs = []
    for b in rec.get("booleans", []):
        cg = b.get("cg", {})
        bs.append((b.get("index"), b.get("used_cell_graph"), tuple(cg.get(k) for k in CG_FIELDS)))
    return (rec.get("ok"), rec.get("status"), rec.get("out_tris"), rec.get("hash"), tuple(bs))


def run_cmd(cmd, model: str, variant: str, threads: int, rnd: int, tmp_json: Path, timeout_s: int):
    tmp_json.unlink(missing_ok=True)
    if threads == 1:
        cmd = ["taskset", "-c", "0"] + cmd
    t0 = time.monotonic()
    try:
        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=timeout_s)
        elapsed_s = time.monotonic() - t0
        out_tail = sanitize("\n".join(p.stdout.strip().splitlines()[-6:]))
        rec = None
        if tmp_json.exists():
            try:
                rec = json.loads(tmp_json.read_text(encoding="utf-8"))
            except Exception:
                rec = None
            tmp_json.unlink(missing_ok=True)
        if p.returncode == 0 and rec is not None:
            if threads == 1 and rec.get("proc_count") != 1:
                raise RuntimeError(f"Expected proc_count=1 with taskset -c 0, got {rec.get('proc_count')}")
            rec["passed"] = True
            rec["failure_kind"] = None
            rec["returncode"] = 0
            print(f"  PASS {out_tail.splitlines()[-1] if out_tail else ''}", flush=True)
            return rec
        kind = "oom" if (p.returncode in (-9, 137) or "OutOfMemoryException" in p.stdout) else f"exit_{p.returncode}"
        print(f"  FAIL ({kind}, {elapsed_s:.1f}s) [{variant}][{model}][{threads}t][r{rnd}]: {out_tail[-240:]}", flush=True)
        return {
            "model": model, "variant": variant, "req_threads": threads, "round": rnd,
            "passed": False, "failure_kind": kind, "returncode": p.returncode, "tail": out_tail[-400:],
        }
    except subprocess.TimeoutExpired:
        tmp_json.unlink(missing_ok=True)
        print(f"  TIMEOUT [{variant}][{model}][{threads}t][r{rnd}]", flush=True)
        return {
            "model": model, "variant": variant, "req_threads": threads, "round": rnd,
            "passed": False, "failure_kind": "timeout", "returncode": -1, "tail": "",
        }


def run_sweep_3rounds(dlls, stl_path: Path, model_id: str, threads: int, tmp_json: Path, runs: list, failures: list):
    timeout_s = TIMEOUTS.get((model_id, threads), 180)
    for rnd, order in enumerate([("base", "speedup"), ("speedup", "base"), ("base", "speedup")]):
        for v in order:
            cmd = ["dotnet", dlls[v], "sweep", v, str(stl_path), model_id, str(threads), str(rnd), str(tmp_json)]
            rec = run_cmd(cmd, model_id, v, threads, rnd, tmp_json, timeout_s)
            runs.append(rec)
            if not rec["passed"]:
                failures.append(f"sweep {model_id} {v} {threads}t r{rnd}: {rec['failure_kind']}")


def run_bool_3rounds(dlls, stl_a: Path, stl_b: Path, op: str, pair_name: str, threads: int, tmp_json: Path, runs: list, failures: list):
    for rnd, order in enumerate([("base", "speedup"), ("speedup", "base"), ("base", "speedup")]):
        for v in order:
            cmd = ["dotnet", dlls[v], "bool", v, str(stl_a), str(stl_b), op, pair_name, str(threads), str(rnd), str(tmp_json)]
            rec = run_cmd(cmd, pair_name, v, threads, rnd, tmp_json, 240)
            runs.append(rec)
            if not rec["passed"]:
                failures.append(f"bool {pair_name} {v} {threads}t r{rnd}: {rec['failure_kind']}")


def summarize_med3(runs):
    groups = {}
    for r in runs:
        if not r.get("passed"):
            continue
        key = (r["kind"], r["model"], r["req_threads"])
        groups.setdefault(key, {"base": [], "speedup": []})[r["variant"]].append(r)

    def stats(lst, k):
        vals = [float(x[k]) for x in lst]
        return {
            "median": round(statistics.median(vals), 2),
            "min": round(min(vals), 2),
            "max": round(max(vals), 2),
            "values": [round(v, 2) for v in vals],
        }

    out = []
    for (kind, model, threads), d in sorted(groups.items(), key=lambda x: (x[0][0], x[0][1], -x[0][2])):
        if not d["base"] or not d["speedup"]:
            continue
        bs = {k: stats(d["base"], k) for k in ("wall_ms", "cpu_ms", "gc_pause_ms", "alloc_mb", "peak_hwm_mb", "cls_ms", "winding_ms", "decisions_ms")}
        ss = {k: stats(d["speedup"], k) for k in ("wall_ms", "cpu_ms", "gc_pause_ms", "alloc_mb", "peak_hwm_mb", "cls_ms", "winding_ms", "decisions_ms")}
        wall_pct = round((ss["wall_ms"]["median"] - bs["wall_ms"]["median"]) / max(1e-9, bs["wall_ms"]["median"]) * 100.0, 2)
        cpu_pct = round((ss["cpu_ms"]["median"] - bs["cpu_ms"]["median"]) / max(1e-9, bs["cpu_ms"]["median"]) * 100.0, 2)
        hwm_delta = round(ss["peak_hwm_mb"]["median"] - bs["peak_hwm_mb"]["median"], 2)
        overlap = not (ss["wall_ms"]["min"] > bs["wall_ms"]["max"] or bs["wall_ms"]["min"] > ss["wall_ms"]["max"])
        out.append({
            "kind": kind, "model": model, "threads": threads,
            "in_tris": d["speedup"][0]["in_tris"],
            "out_tris": d["speedup"][0]["out_tris"],
            "hash": d["speedup"][0]["hash"],
            "op": d["speedup"][0].get("op", ""),
            "base": bs, "speedup": ss,
            "wall_delta_pct": wall_pct,
            "cpu_delta_pct": cpu_pct,
            "hwm_delta_mb": hwm_delta,
            "wall_ranges_overlap": overlap,
        })
    return out


def check_fingerprints(runs):
    mismatches = []
    ref = {}
    for r in runs:
        if not r.get("passed"):
            continue
        m = r["model"]
        fp = fingerprint(r)
        if m not in ref:
            ref[m] = (fp, r["variant"], r["req_threads"], r["round"])
        elif fp != ref[m][0]:
            mismatches.append(
                f"MISMATCH model={m}: ({r['variant']},{r['req_threads']}t,r{r['round']}) hash={r['hash']} tris={r['out_tris']} != ref ({ref[m][1]},{ref[m][2]}t,r{ref[m][3]}) hash={ref[m][0][3]} tris={ref[m][0][2]}"
            )
    return mismatches


def write_markdown(path: Path, data: dict):
    lines = [
        f"# #4570 Parallel CellGraph Runner Job: `{data['job']}`",
        "",
        f"- `base` (PR #4773) SHA: `{data['commit_base']}`",
        f"- `speedup` SHA: `{data['commit_speedup']}`",
        f"- CPU: `{data['machine']['cpu_model']}` ({data['machine']['logical_cpus']} logical CPUs, MemTotal {data['machine']['mem_total_gib']} GiB)",
        f"- Mismatches: **{len(data['mismatches'])}**",
        f"- Unexpected failures: **{len(data['unexpected_failures'])}**",
        "",
    ]
    if data["mismatches"]:
        lines += ["## Mismatches", ""] + [f"- {m}" for m in data["mismatches"]] + [""]
    if data["unexpected_failures"]:
        lines += ["## Unexpected Failures", ""] + [f"- {f}" for f in data["unexpected_failures"]] + [""]
    if data["summaries"]:
        lines += [
            "## Median-of-3 Summary (interleaved)",
            "",
            "| Kind | Model | T | In tris | Out tris | Hash | Base wall ms (range) | Speedup wall ms (range) | Wall Δ | Overlap | Base CPU ms | Speedup CPU ms | CPU Δ | Base HWM MB | Speedup HWM MB | HWM Δ MB | cls ms (B->S) |",
            "|---|---|---:|---:|---:|---|---:|---:|---:|:---:|---:|---:|---:|---:|---:|---:|---:|",
        ]
        for s in data["summaries"]:
            bw = f"{s['base']['wall_ms']['median']:.1f} ({s['base']['wall_ms']['min']:.1f}–{s['base']['wall_ms']['max']:.1f})"
            sw = f"{s['speedup']['wall_ms']['median']:.1f} ({s['speedup']['wall_ms']['min']:.1f}–{s['speedup']['wall_ms']['max']:.1f})"
            lines.append(
                f"| {s['kind']} | {s['model']} | {s['threads']} | {s['in_tris']} | {s['out_tris']} | `{s['hash']}` | {bw} | {sw} | {s['wall_delta_pct']:+.2f}% | {'yes' if s['wall_ranges_overlap'] else 'no'} | {s['base']['cpu_ms']['median']:.1f} | {s['speedup']['cpu_ms']['median']:.1f} | {s['cpu_delta_pct']:+.2f}% | {s['base']['peak_hwm_mb']['median']:.1f} | {s['speedup']['peak_hwm_mb']['median']:.1f} | {s['hwm_delta_mb']:+.1f} | {s['base']['cls_ms']['median']:.0f}->{s['speedup']['cls_ms']['median']:.0f} |"
            )
        lines.append("")
    path.write_text("\n".join(lines), encoding="utf-8")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--job", required=True, choices=["sweep_large_4t", "sweep_76391_1t", "sweep_366279_472136", "small_and_bools"])
    ap.add_argument("--models-dir", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--dll-base", required=True)
    ap.add_argument("--dll-speedup", required=True)
    ap.add_argument("--commit-base", required=True)
    ap.add_argument("--commit-speedup", required=True)
    args = ap.parse_args()

    models_dir = Path(args.models_dir)
    out_dir = Path(args.out_dir)
    models_dir.mkdir(parents=True, exist_ok=True)
    out_dir.mkdir(parents=True, exist_ok=True)
    tmp_json = models_dir / "_tmp_run.json"
    dlls = {"base": args.dll_base, "speedup": args.dll_speedup}
    machine = read_machine_info()

    runs = []
    unexpected_failures = []

    try:
        if args.job == "sweep_large_4t":
            for mid in ("76391", "366279"):
                stl = download_model(models_dir, mid)
                run_sweep_3rounds(dlls, stl, mid, 4, tmp_json, runs, unexpected_failures)
                stl.unlink(missing_ok=True)

        elif args.job == "sweep_76391_1t":
            stl = download_model(models_dir, "76391")
            run_sweep_3rounds(dlls, stl, "76391", 1, tmp_json, runs, unexpected_failures)
            stl.unlink(missing_ok=True)

        elif args.job == "sweep_366279_472136":
            stl36 = download_model(models_dir, "366279")
            run_sweep_3rounds(dlls, stl36, "366279", 1, tmp_json, runs, unexpected_failures)
            stl36.unlink(missing_ok=True)

            stl47 = download_model(models_dir, "472136")
            run_sweep_3rounds(dlls, stl47, "472136", 4, tmp_json, runs, unexpected_failures)
            run_sweep_3rounds(dlls, stl47, "472136", 1, tmp_json, runs, unexpected_failures)
            stl47.unlink(missing_ok=True)

        elif args.job == "small_and_bools":
            for mid in SMALL_SWEEPS:
                stl = download_model(models_dir, mid)
                run_sweep_3rounds(dlls, stl, mid, 4, tmp_json, runs, unexpected_failures)
                run_sweep_3rounds(dlls, stl, mid, 1, tmp_json, runs, unexpected_failures)
                stl.unlink(missing_ok=True)

            for pair_name, id_a, id_b, op in BOOL_PAIRS:
                stl_a = download_model(models_dir, id_a)
                stl_b = download_model(models_dir, id_b)
                run_bool_3rounds(dlls, stl_a, stl_b, op, pair_name, 4, tmp_json, runs, unexpected_failures)
                run_bool_3rounds(dlls, stl_a, stl_b, op, pair_name, 1, tmp_json, runs, unexpected_failures)
                stl_a.unlink(missing_ok=True)
                stl_b.unlink(missing_ok=True)

    finally:
        shutil.rmtree(models_dir, ignore_errors=True)

    mismatches = check_fingerprints(runs)
    summaries = summarize_med3(runs)
    result = {
        "job": args.job,
        "commit_base": args.commit_base,
        "commit_speedup": args.commit_speedup,
        "machine": machine,
        "mismatches": mismatches,
        "unexpected_failures": unexpected_failures,
        "summaries": summaries,
        "runs": runs,
    }
    (out_dir / f"{args.job}.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    write_markdown(out_dir / f"{args.job}.md", result)
    print(f"=== DONE {args.job}: mismatches={len(mismatches)} unexpected_failures={len(unexpected_failures)} ===", flush=True)
    if mismatches or unexpected_failures:
        sys.exit(1)


if __name__ == "__main__":
    main()
