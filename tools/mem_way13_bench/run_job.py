#!/usr/bin/env python3
"""Runner for #4570 Way 1 + Way 3 GitHub Actions benchmark suite.

Jobs:
  - med3_76391_4t:         76391 at 4t, 3 interleaved rounds (master vs new)
  - med3_small_mid_4t:     9 small Thingi10K models (4t + 1t), 472136 & 366279 (4t med-of-3 + 1t),
                           and 472136 DOTNET_GCHeapHardLimit 4t bracket
  - gc_366279_and_76391_1t: 76391 at 1t (master vs new) + 366279 DOTNET_GCHeapHardLimit 4t bracket
  - gc_limit_76391_4t:     76391 DOTNET_GCHeapHardLimit 4t bracket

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

SMALL_MODELS = [
    "80086",
    "51641",
    "48131",
    "43096",
    "214255",
    "914672",
    "98096",
    "1458705",
    "399564",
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

GC_LIMIT_STARTS = {
    ("472136", "master"): 1000,
    ("472136", "new"): 1000,
    ("366279", "master"): 6000,
    ("366279", "new"): 6000,
    ("76391", "master"): 8500,
    ("76391", "new"): 7500,
}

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
    if not text:
        return ""
    return PATH_RE.sub("<path>", text)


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
            if dest.exists():
                dest.unlink()
            time.sleep(2 * attempt)
    raise RuntimeError(f"Failed to download {model_id}.stl: {last_err}")


def fingerprint(rec: dict):
    bools_sig = []
    for b in rec.get("booleans", []):
        cg = b.get("cg", {})
        bools_sig.append((b.get("index"), b.get("used_cell_graph"), tuple(cg.get(k) for k in CG_FIELDS)))
    return (
        rec.get("ok"),
        rec.get("status"),
        rec.get("out_tris"),
        rec.get("hash"),
        tuple(bools_sig),
    )


def run_once(
    dll: str,
    variant: str,
    stl_path: Path,
    model_id: str,
    threads: int,
    rnd: int,
    tmp_json: Path,
    gc_limit_mib=None,
):
    if tmp_json.exists():
        tmp_json.unlink()
    cmd = ["dotnet", dll, variant, str(stl_path), model_id, str(threads), str(rnd), str(tmp_json)]
    if threads == 1:
        cmd = ["taskset", "-c", "0"] + cmd
    env = os.environ.copy()
    if gc_limit_mib is not None:
        env["DOTNET_GCHeapHardLimit"] = format(gc_limit_mib * 1024 * 1024, "x")
    else:
        env.pop("DOTNET_GCHeapHardLimit", None)

    timeout_s = TIMEOUTS.get((model_id, threads), 180)
    t0 = time.monotonic()
    try:
        p = subprocess.run(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            env=env,
            timeout=timeout_s,
        )
        elapsed_s = time.monotonic() - t0
        out_tail = sanitize("\n".join(p.stdout.strip().splitlines()[-8:]))
        rec = None
        if tmp_json.exists():
            try:
                rec = json.loads(tmp_json.read_text(encoding="utf-8"))
            except Exception:
                rec = None
            tmp_json.unlink()
        if p.returncode == 0 and rec is not None:
            if threads == 1 and rec.get("proc_count") != 1:
                raise RuntimeError(
                    f"Expected proc_count=1 with taskset -c 0, got {rec.get('proc_count')}"
                )
            rec["gc_limit_mib"] = gc_limit_mib
            rec["returncode"] = 0
            rec["passed"] = True
            rec["failure_kind"] = None
            rec["wall_s_outer"] = round(elapsed_s, 3)
            print(f"  PASS {out_tail.splitlines()[-1] if out_tail else ''}" + (f" [limit={gc_limit_mib}MiB]" if gc_limit_mib else ""), flush=True)
            return rec
        kind = "oom" if (p.returncode in (-9, 137) or "OutOfMemoryException" in p.stdout or "out of memory" in p.stdout.lower()) else f"exit_{p.returncode}"
        print(f"  FAIL ({kind}, {elapsed_s:.1f}s) [{variant}][{model_id}][{threads}t]" + (f"[limit={gc_limit_mib}MiB]" if gc_limit_mib else "") + f": {out_tail[-240:]}", flush=True)
        return {
            "variant": variant,
            "model": model_id,
            "req_threads": threads,
            "round": rnd,
            "gc_limit_mib": gc_limit_mib,
            "returncode": p.returncode,
            "passed": False,
            "failure_kind": kind,
            "wall_s_outer": round(elapsed_s, 3),
            "tail": out_tail[-400:],
        }
    except subprocess.TimeoutExpired as e:
        elapsed_s = time.monotonic() - t0
        if tmp_json.exists():
            tmp_json.unlink()
        print(f"  TIMEOUT ({elapsed_s:.1f}s) [{variant}][{model_id}][{threads}t]" + (f"[limit={gc_limit_mib}MiB]" if gc_limit_mib else ""), flush=True)
        return {
            "variant": variant,
            "model": model_id,
            "req_threads": threads,
            "round": rnd,
            "gc_limit_mib": gc_limit_mib,
            "returncode": -1,
            "passed": False,
            "failure_kind": "timeout",
            "wall_s_outer": round(elapsed_s, 3),
            "tail": sanitize(str(e.stdout or "")[-400:]) if getattr(e, "stdout", None) else "",
        }


def run_gc_bracket(
    dll: str,
    variant: str,
    stl_path: Path,
    model_id: str,
    tmp_json: Path,
    step_mib: int = 250,
    max_probes: int = 6,
    expected_fp=None,
):
    limit = GC_LIMIT_STARTS[(model_id, variant)]
    probes = []
    highest_fail = None
    lowest_pass = None
    mismatches = []

    print(f"--- GC limit bracket: {model_id} [{variant}] start={limit}MiB step={step_mib}MiB max_probes={max_probes} ---", flush=True)
    for idx in range(max_probes):
        rec = run_once(dll, variant, stl_path, model_id, 4, idx, tmp_json, gc_limit_mib=limit)
        probes.append(rec)
        if rec["passed"]:
            if expected_fp is not None and fingerprint(rec) != expected_fp:
                mismatches.append(f"GC bracket {model_id} {variant} limit={limit}MiB fingerprint mismatch vs ref")
            if lowest_pass is None or limit < lowest_pass:
                lowest_pass = limit
            nxt = limit - step_mib
            if nxt <= 0 or (highest_fail is not None and nxt <= highest_fail):
                break
            limit = nxt
        else:
            if highest_fail is None or limit > highest_fail:
                highest_fail = limit
            nxt = limit + step_mib
            if lowest_pass is not None and nxt >= lowest_pass:
                break
            limit = nxt

    return {
        "model": model_id,
        "variant": variant,
        "step_mib": step_mib,
        "highest_fail_mib": highest_fail,
        "lowest_pass_mib": lowest_pass,
        "bracketed": (highest_fail is not None and lowest_pass is not None and lowest_pass - highest_fail == step_mib),
        "probes": probes,
        "mismatches": mismatches,
    }


def summarize_med3(runs, model_id: str):
    by_v = {"master": [], "new": []}
    for r in runs:
        if r["model"] == model_id and r["req_threads"] == 4 and r.get("gc_limit_mib") is None and r["passed"]:
            by_v[r["variant"]].append(r)
    if not by_v["master"] or not by_v["new"]:
        return None
    def stats(lst, key):
        vals = [float(x[key]) for x in lst]
        return {
            "median": round(statistics.median(vals), 2),
            "min": round(min(vals), 2),
            "max": round(max(vals), 2),
            "values": [round(v, 2) for v in vals],
        }
    ms = {k: stats(by_v["master"], k) for k in ("wall_ms", "cpu_ms", "gc_pause_ms", "alloc_mb", "peak_hwm_mb")}
    ns = {k: stats(by_v["new"], k) for k in ("wall_ms", "cpu_ms", "gc_pause_ms", "alloc_mb", "peak_hwm_mb")}
    wall_pct = round((ns["wall_ms"]["median"] - ms["wall_ms"]["median"]) / ms["wall_ms"]["median"] * 100.0, 2)
    hwm_delta = round(ns["peak_hwm_mb"]["median"] - ms["peak_hwm_mb"]["median"], 2)
    alloc_delta = round(ns["alloc_mb"]["median"] - ms["alloc_mb"]["median"], 2)
    overlap = not (ns["wall_ms"]["min"] > ms["wall_ms"]["max"] or ms["wall_ms"]["min"] > ns["wall_ms"]["max"])
    return {
        "model": model_id,
        "hash": by_v["new"][0]["hash"],
        "out_tris": by_v["new"][0]["out_tris"],
        "rounds": len(by_v["new"]),
        "master": ms,
        "new": ns,
        "wall_delta_pct": wall_pct,
        "wall_ranges_overlap": overlap,
        "hwm_delta_mb": hwm_delta,
        "alloc_delta_mb": alloc_delta,
    }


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
    return mismatches, {m: v[0] for m, v in ref.items()}


def write_markdown(path: Path, data: dict):
    lines = [
        f"# #4570 Way 1 + Way 3 Runner Job: `{data['job']}`",
        "",
        f"- `master` SHA: `{data['commit_master']}`",
        f"- `new` SHA: `{data['commit_new']}`",
        f"- CPU: `{data['machine']['cpu_model']}` ({data['machine']['logical_cpus']} logical CPUs, MemTotal {data['machine']['mem_total_gib']} GiB)",
        f"- Mismatches: **{len(data['mismatches'])}**",
        f"- Unexpected failures: **{len(data['unexpected_failures'])}**",
        "",
    ]
    if data["mismatches"]:
        lines += ["## Mismatches", ""] + [f"- {m}" for m in data["mismatches"]] + [""]
    if data["unexpected_failures"]:
        lines += ["## Unexpected Failures", ""] + [f"- {f}" for f in data["unexpected_failures"]] + [""]
    if data["med3_summaries"]:
        lines += [
            "## Median-of-3 (4t, interleaved)",
            "",
            "| Model | Out tris | Hash | Master wall ms (range) | New wall ms (range) | Wall Δ | Overlap | Master HWM MB | New HWM MB | HWM Δ MB | Alloc Δ MB |",
            "|---:|---:|---|---:|---:|---:|:---:|---:|---:|---:|---:|",
        ]
        for s in data["med3_summaries"]:
            mw = f"{s['master']['wall_ms']['median']:.1f} ({s['master']['wall_ms']['min']:.1f}–{s['master']['wall_ms']['max']:.1f})"
            nw = f"{s['new']['wall_ms']['median']:.1f} ({s['new']['wall_ms']['min']:.1f}–{s['new']['wall_ms']['max']:.1f})"
            lines.append(
                f"| {s['model']} | {s['out_tris']} | `{s['hash']}` | {mw} | {nw} | {s['wall_delta_pct']:+.2f}% | {'yes' if s['wall_ranges_overlap'] else 'no'} | {s['master']['peak_hwm_mb']['median']:.1f} | {s['new']['peak_hwm_mb']['median']:.1f} | {s['hwm_delta_mb']:+.1f} | {s['alloc_delta_mb']:+.1f} |"
            )
        lines.append("")
    if data["runs"]:
        lines += [
            "## All Unconstrained Runs",
            "",
            "| Model | Variant | Threads | Proc | Round | Wall ms | CPU ms | GC pause ms | Alloc MB | HWM MB | Out tris | Hash | Status |",
            "|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|",
        ]
        for r in data["runs"]:
            if not r["passed"]:
                lines.append(f"| {r['model']} | {r['variant']} | {r['req_threads']} | - | {r['round']} | - | - | - | - | - | - | - | FAIL({r['failure_kind']}) |")
            else:
                lines.append(
                    f"| {r['model']} | {r['variant']} | {r['req_threads']} | {r['proc_count']} | {r['round']} | {r['wall_ms']:.1f} | {r['cpu_ms']:.1f} | {r['gc_pause_ms']:.1f} | {r['alloc_mb']:.1f} | {r['peak_hwm_mb']:.1f} | {r['out_tris']} | `{r['hash']}` | {r['status']} |"
                )
        lines.append("")
    if data["gc_brackets"]:
        lines += [
            "## DOTNET_GCHeapHardLimit Brackets (4t, 250 MiB steps)",
            "",
            "| Model | Variant | Highest fail MiB | Lowest pass MiB | Exact? | Probes |",
            "|---:|---|---:|---:|:---:|---|",
        ]
        for b in data["gc_brackets"]:
            ps = ", ".join(
                f"{p['gc_limit_mib']}:{'PASS' if p['passed'] else p['failure_kind']}({p.get('wall_ms', p['wall_s_outer']*1000):.0f}ms)"
                for p in b["probes"]
            )
            lines.append(
                f"| {b['model']} | {b['variant']} | {b['highest_fail_mib']} | {b['lowest_pass_mib']} | {'yes' if b['bracketed'] else 'no'} | {ps} |"
            )
        lines.append("")
    path.write_text("\n".join(lines), encoding="utf-8")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--job", required=True, choices=["med3_76391_4t", "med3_small_mid_4t", "gc_366279_and_76391_1t", "gc_limit_76391_4t"])
    ap.add_argument("--models-dir", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--dll-master", required=True)
    ap.add_argument("--dll-new", required=True)
    ap.add_argument("--commit-master", required=True)
    ap.add_argument("--commit-new", required=True)
    args = ap.parse_args()

    models_dir = Path(args.models_dir)
    out_dir = Path(args.out_dir)
    models_dir.mkdir(parents=True, exist_ok=True)
    out_dir.mkdir(parents=True, exist_ok=True)
    tmp_json = models_dir / "_tmp_run.json"
    dlls = {"master": args.dll_master, "new": args.dll_new}
    machine = read_machine_info()

    runs = []
    med3_summaries = []
    gc_brackets = []
    unexpected_failures = []
    mismatches = []

    try:
        if args.job == "med3_76391_4t":
            stl = download_model(models_dir, "76391")
            for rnd, order in enumerate([("master", "new"), ("new", "master"), ("master", "new")]):
                for v in order:
                    rec = run_once(dlls[v], v, stl, "76391", 4, rnd, tmp_json)
                    runs.append(rec)
                    if not rec["passed"]:
                        unexpected_failures.append(f"76391 {v} 4t r{rnd}: {rec['failure_kind']}")
            ms, _ = check_fingerprints(runs)
            mismatches.extend(ms)
            s = summarize_med3(runs, "76391")
            if s:
                med3_summaries.append(s)

        elif args.job == "med3_small_mid_4t":
            for mid in SMALL_MODELS:
                stl = download_model(models_dir, mid)
                for threads in (4, 1):
                    for v in ("master", "new"):
                        rec = run_once(dlls[v], v, stl, mid, threads, 0, tmp_json)
                        runs.append(rec)
                        if not rec["passed"]:
                            unexpected_failures.append(f"{mid} {v} {threads}t r0: {rec['failure_kind']}")
                stl.unlink(missing_ok=True)

            for mid in ("472136", "366279"):
                stl = download_model(models_dir, mid)
                for rnd, order in enumerate([("master", "new"), ("new", "master"), ("master", "new")]):
                    for v in order:
                        rec = run_once(dlls[v], v, stl, mid, 4, rnd, tmp_json)
                        runs.append(rec)
                        if not rec["passed"]:
                            unexpected_failures.append(f"{mid} {v} 4t r{rnd}: {rec['failure_kind']}")
                for v in ("master", "new"):
                    rec = run_once(dlls[v], v, stl, mid, 1, 0, tmp_json)
                    runs.append(rec)
                    if not rec["passed"]:
                        unexpected_failures.append(f"{mid} {v} 1t r0: {rec['failure_kind']}")
                if mid == "472136":
                    ms_tmp, ref_map = check_fingerprints([r for r in runs if r["model"] == mid])
                    for v in ("master", "new"):
                        b = run_gc_bracket(dlls[v], v, stl, mid, tmp_json, expected_fp=ref_map.get(mid))
                        gc_brackets.append(b)
                        mismatches.extend(b["mismatches"])
                stl.unlink(missing_ok=True)

            ms, _ = check_fingerprints(runs)
            mismatches.extend(ms)
            for mid in ("472136", "366279"):
                s = summarize_med3(runs, mid)
                if s:
                    med3_summaries.append(s)

        elif args.job == "gc_366279_and_76391_1t":
            stl76 = download_model(models_dir, "76391")
            for v in ("master", "new"):
                rec = run_once(dlls[v], v, stl76, "76391", 1, 0, tmp_json)
                runs.append(rec)
                if not rec["passed"]:
                    unexpected_failures.append(f"76391 {v} 1t r0: {rec['failure_kind']}")
                elif rec.get("hash") != "350AC4713EF3D10F":
                    mismatches.append(f"76391 {v} 1t hash {rec.get('hash')} != expected 350AC4713EF3D10F")
            stl76.unlink(missing_ok=True)

            stl36 = download_model(models_dir, "366279")
            for v in ("master", "new"):
                b = run_gc_bracket(dlls[v], v, stl36, "366279", tmp_json)
                gc_brackets.append(b)
                mismatches.extend(b["mismatches"])
            stl36.unlink(missing_ok=True)

            ms, _ = check_fingerprints(runs)
            mismatches.extend(ms)

        elif args.job == "gc_limit_76391_4t":
            stl76 = download_model(models_dir, "76391")
            for v in ("master", "new"):
                b = run_gc_bracket(dlls[v], v, stl76, "76391", tmp_json)
                gc_brackets.append(b)
                mismatches.extend(b["mismatches"])
            # Cross-check passing probes in the brackets share one identical fingerprint
            passing = [p for b in gc_brackets for p in b["probes"] if p.get("passed")]
            ms, _ = check_fingerprints(passing)
            mismatches.extend(ms)
            stl76.unlink(missing_ok=True)

    finally:
        shutil.rmtree(models_dir, ignore_errors=True)

    result = {
        "job": args.job,
        "commit_master": args.commit_master,
        "commit_new": args.commit_new,
        "machine": machine,
        "mismatches": mismatches,
        "unexpected_failures": unexpected_failures,
        "med3_summaries": med3_summaries,
        "runs": runs,
        "gc_brackets": gc_brackets,
    }
    (out_dir / f"{args.job}.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    write_markdown(out_dir / f"{args.job}.md", result)
    print(f"=== DONE {args.job}: mismatches={len(mismatches)} unexpected_failures={len(unexpected_failures)} ===", flush=True)
    if mismatches or unexpected_failures:
        sys.exit(1)


if __name__ == "__main__":
    main()
