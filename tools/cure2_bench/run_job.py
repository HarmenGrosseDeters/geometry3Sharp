#!/usr/bin/env python3
"""Runner for #4570 Cure 2 GitHub Actions benchmark suites.

Active jobs in benchmark-ab.yml (3 total):
  - short8_t4:         cure1 vs cap128 for the 8 slower short cases (10 alternating rounds, 4t)
  - profile_76391_t4:  1 cure1 pass with G3_PROFILE_BUCKETS=1 + G3_LOG_LOOP_THREADS=1
  - profile_66480_t4:  1 cure1 pass with G3_PROFILE_BUCKETS=1 + G3_LOG_LOOP_THREADS=1

Also retains earlier 3-job modes (76391_t4, 66480_t4, sweep_bool_t4).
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
VARIANTS = ["cure1", "cap128"]
SHORT_BOOL_IDXS = [5, 6, 10, 11, 12, 14, 19]
SHORT_SWEEP_IDS = ["1312968"]


def read_core_topology():
    info = {
        "model": "unknown",
        "logical_cpus": os.cpu_count() or 0,
        "real_cores": 0,
        "l1d_groups": [],
        "threads_per_core": "",
        "cores_per_socket": "",
        "sockets": "",
        "hypervisor": "",
    }
    try:
        out = subprocess.check_output(["lscpu"], text=True, timeout=10)
        for line in out.splitlines():
            if ":" not in line:
                continue
            k, v = line.split(":", 1)
            k, v = k.strip(), v.strip()
            if k == "Model name":
                info["model"] = v
            elif k == "CPU(s)":
                info["logical_cpus"] = int(v)
            elif k == "Thread(s) per core":
                info["threads_per_core"] = v
            elif k == "Core(s) per socket":
                info["cores_per_socket"] = v
            elif k == "Socket(s)":
                info["sockets"] = v
            elif k == "Hypervisor vendor":
                info["hypervisor"] = v
    except Exception:
        pass
    try:
        groups = sorted({
            p.read_text(encoding="utf-8").strip()
            for p in Path("/sys/devices/system/cpu").glob("cpu[0-9]*/cache/index0/shared_cpu_list")
        })
        if groups:
            info["l1d_groups"] = groups
            info["real_cores"] = len(groups)
    except Exception:
        pass
    if info["real_cores"] == 0:
        try:
            cps = int(info["cores_per_socket"] or 0)
            socks = int(info["sockets"] or 1)
            if cps > 0:
                info["real_cores"] = cps * socks
        except ValueError:
            pass
    return info


def read_cpu_info():
    topo = read_core_topology()
    model = topo["model"]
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
    return model, (f"{min(mhz):.1f}/{sum(mhz)/len(mhz):.1f}/{max(mhz):.1f}" if mhz else "n/a"), mem_gb, topo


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


def run_cmd(cmd, threads, timeout, models_dir, log_loops=True, profile_buckets=False, bucket_lines=None):
    env = os.environ.copy()
    env["DOTNET_PROCESSOR_COUNT"] = str(threads)
    env["G3_LOG_LOOP_THREADS"] = "1" if log_loops else "0"
    env["G3_PROFILE_BUCKETS"] = "1" if profile_buckets else "0"
    t0 = time.monotonic()
    loop_lines = []
    rc = -1
    try:
        proc = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=timeout, check=False)
        rc = proc.returncode
        for line in (proc.stdout or "").splitlines():
            if line.startswith("[LOOP]"):
                loop_lines.append(line)
            elif line.startswith("[BUCKET]"):
                if bucket_lines is not None:
                    bucket_lines.append(line)
            else:
                print("  " + line, flush=True)
        if proc.stderr:
            for line in proc.stderr.splitlines()[:20]:
                print("  STDERR: " + line.replace(str(models_dir), "<models>"), flush=True)
    except subprocess.TimeoutExpired:
        print(f"  TIMEOUT after {timeout}s", flush=True)
        rc = -99
    return rc, time.monotonic() - t0, loop_lines


def append_batch_table(lines, title, results):
    lines.append("")
    lines.append(f"### {title}")
    lines.append("| r | cfg | wall_s | arr_s | arr% | isect | cross | pred | tri | cpu_s | gc_ms | hwm_MB |")
    lines.append("|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    by_cfg = defaultdict(list)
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
    lines.append("")
    lines.append("| cfg | n | wall_s | spread_s | d_wall | arr_s | d_arr | isect | c+p+t | cpu_s | gc_ms | hwm_MB | hwm_spread_MB |")
    lines.append("|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|")
    c1w = med([x[0] for x in by_cfg["cure1"]])
    c1a = med([x[1] for x in by_cfg["cure1"]])
    for cfg in VARIANTS:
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


def append_per_case_table(lines, title, results, id_field):
    lines.append("")
    lines.append(f"### {title}")
    lines.append("| case | n | cure1_ms (spread) | cap128_ms (spread) | d_wall | arr_c1/c128_ms (d_arr) | isect_c1/c128_ms | c+p+t_c1/c128_ms (d_cpt) | limit +3% |")
    lines.append("|---|---:|---|---|---:|---|---|---|---|")
    by_case = defaultdict(lambda: defaultdict(list))
    order = []
    seen = set()
    for d in results:
        cfg = d["cfg"]
        for x in d.get("runs", []):
            key = f"{'bool' if id_field == 'pair' else 'sweep'}:{x[id_field]}"
            if key not in seen:
                seen.add(key)
                order.append(key)
            by_case[key][cfg].append(x)
    for key in order:
        c1 = by_case[key]["cure1"]
        c2 = by_case[key]["cap128"]
        w1 = [x["wall_s"] * 1000.0 for x in c1]
        w2 = [x["wall_s"] * 1000.0 for x in c2]
        a1 = med([x["arr_ms"] for x in c1])
        a2 = med([x["arr_ms"] for x in c2])
        i1 = med([x["isect_ms"] for x in c1])
        i2 = med([x["isect_ms"] for x in c2])
        t1 = med([x["cross_ms"] + x["predict_ms"] + x["triang_ms"] for x in c1])
        t2 = med([x["cross_ms"] + x["predict_ms"] + x["triang_ms"] for x in c2])
        mw1, mw2 = med(w1), med(w2)
        dw = (mw2 - mw1) / mw1 * 100.0 if mw1 > 0 else 0.0
        flag = "MISS" if dw > 3.0 else "pass"
        lines.append(
            f"| `{key}` | {len(c1)}/{len(c2)} | {mw1:.1f} ({fmt_spread(w1, 1)}) | {mw2:.1f} ({fmt_spread(w2, 1)}) "
            f"| {dw:+.1f}% | {a1:.0f}/{a2:.0f} ({fmt_pct(a2, a1)}) | {i1:.0f}/{i2:.0f} "
            f"| {t1:.0f}/{t2:.0f} ({fmt_pct(t2, t1)}) | {flag} |"
        )


def run_ab_batch(kind, prefix, ids, threads, rounds, timeout, time_guard_s, t_job0, args, models_dir, manifest, out_dir, cpu_model, hashes, mismatches, only_csv="all"):
    results = []
    completed = 0
    reason = ""
    for r in range(1, rounds + 1):
        elapsed = time.monotonic() - t_job0
        if r > 2 and elapsed > time_guard_s:
            reason = f"time guard triggered before {prefix} round {r} ({elapsed:.0f}s > {time_guard_s}s)"
            print(reason, flush=True)
            break
        for cfg in rotated(VARIANTS, r - 1):
            dll, commit = (args.dll_cure1, args.commit_cure1) if cfg == "cure1" else (args.dll_variants, args.commit_variants)
            out_json = out_dir / f"{prefix}_r{r}_{cfg}.json"
            if kind == "bool-batch":
                cmd = ["dotnet", dll, "bool-batch", cfg, str(threads), str(r), commit, str(models_dir), str(manifest), only_csv, str(out_json)]
            elif kind == "sweep-batch":
                cmd = ["dotnet", dll, "sweep-batch", cfg, str(threads), str(r), commit, str(models_dir), str(manifest), only_csv, str(out_json)]
            else:
                cmd = ["dotnet", dll, "sweep", cfg, str(threads), str(r), commit, ids[0], str(models_dir), str(out_json)]
            print(f"RUN {prefix} r={r} cfg={cfg} t={threads} commit={commit[:12]}", flush=True)
            rc, dt, loop_lines = run_cmd(cmd, threads, timeout, models_dir, log_loops=True)
            if out_json.exists() and out_json.stat().st_size > 0:
                data = sanitize_row(json.loads(out_json.read_text(encoding="utf-8")))
            else:
                data = {
                    "kind": kind, "cfg": cfg, "commit": commit, "cpu_model": cpu_model,
                    "threads": threads, "rep": r, "status": f"ExitCode:{rc}",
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
                for ll in loop_lines[:10]:
                    print("    " + ll, flush=True)
            if "runs" in data:
                for x in data["runs"]:
                    key = f"{prefix}:{'p' + str(x['pair']) if 'pair' in x else 's' + str(x['id'])}"
                    sig = (x.get("status", ""), x.get("out_tris", 0), x.get("hash", ""))
                    hashes[key].add(sig)
                    if len(hashes[key]) > 1:
                        mismatches.append((key, r, cfg, sig))
            else:
                key = f"{prefix}:s{ids[0]}"
                sig = (data.get("status", ""), data.get("out_tris", 0), data.get("hash", ""))
                if sig[0] == "Success":
                    hashes[key].add(sig)
                    if len(hashes[key]) > 1:
                        mismatches.append((key, r, cfg, sig))
        completed = r
    return results, completed, reason


def append_par_suite_summary(lines, suite, cfg_data):
    lines.append("")
    lines.append(f"### Parallel Scaling — `{suite}` (6 pairs, pre-loaded, 3 passes after warm-up)")
    lines.append("| cfg | threads | server_gc | wall_ms | cpu_ms | cores | speedup_vs_c1_t1 | lock | gc_ms |")
    lines.append("|---|---:|---|---:|---:|---:|---:|---:|---:|")
    base_t1 = None
    for key in [("cure1", 1), ("cure1", 2), ("cure1", 4), ("cap128", 4)]:
        d = cfg_data.get(key)
        if not d or "pairs" not in d:
            continue
        tw = sum(med([r["wall_us"] for r in p["runs"]]) for p in d["pairs"]) / 1000.0
        tc = sum(med([r["cpu_us"] for r in p["runs"]]) for p in d["pairs"]) / 1000.0
        lk = sum(med([r["lock_contentions"] for r in p["runs"]]) for p in d["pairs"])
        gp = sum(med([r["gc_pause_us"] for r in p["runs"]]) for p in d["pairs"]) / 1000.0
        if key == ("cure1", 1):
            base_t1 = tw
        sp = (base_t1 / tw) if (base_t1 and tw > 0) else 0.0
        lines.append(f"| `{key[0]}` | {key[1]} | {d.get('server_gc', False)} | {tw:.1f} | {tc:.1f} | {(tc/tw if tw>0 else 0):.2f} | {sp:.2f}× | {lk:.0f} | {gp:.1f} |")
    d4 = cfg_data.get(("cure1", 4))
    if d4 and "pairs" in d4:
        all_ph = sorted({
            k[:-9] for p in d4["pairs"] for r in p["runs"] for k in r.get("phases", {})
            if k.endswith("__wall_us")
        })
        rows = []
        for ph in all_ph:
            w = sum(med([r.get("phases", {}).get(ph + "__wall_us", 0) for r in p["runs"]]) for p in d4["pairs"]) / 1000.0
            c = sum(med([r.get("phases", {}).get(ph + "__cpu_us", 0) for r in p["runs"]]) for p in d4["pairs"]) / 1000.0
            lost = max(0.0, w - c / 4.0)
            rows.append((lost, ph, w, c))
        lines.append("")
        lines.append("Top 5 stages by `lost_w4` (`cure1`, 4 threads):")
        lines.append("| stage | wall_ms | cpu_ms | cores | lost_w4_ms |")
        lines.append("|---|---:|---:|---:|---:|")
        for lost, ph, w, c in sorted(rows, reverse=True)[:5]:
            lines.append(f"| `{ph}` | {w:.1f} | {c:.1f} | {(c/w if w>0 else 0):.2f} | {lost:.1f} |")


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

    cpu_model, cpu_mhz, mem_gb, topo = read_cpu_info()
    nproc = topo["logical_cpus"]
    real_cores = topo["real_cores"]
    print(f"JOB={args.job}", flush=True)
    print(f"HOST cpu_model={cpu_model!r} logical_cpus={nproc} real_cores={real_cores} l1d_groups={topo['l1d_groups']} tpc={topo['threads_per_core']} cps={topo['cores_per_socket']} mhz={cpu_mhz} mem_gb={mem_gb:.2f}", flush=True)
    print(f"COMMITS lib_cure1={args.commit_cure1} bench_variants={args.commit_variants} gparallel_patch_sha={args.patch_sha}", flush=True)

    canary = run_mem_canary(args.dll_cure1, out_dir)
    if not canary["ok"]:
        print(f"FAIL: mem-canary out of expected range: {canary}", flush=True)
        return 1

    hashes = defaultdict(set)
    mismatches = []
    all_results = []
    stopped_early_reason = ""
    completed_summary = ""
    t_job0 = time.monotonic()

    if args.job in ("76391_t4", "66480_t4"):
        model = args.job.split("_")[0]
        fetch_ids = [model]
    elif args.job in ("profile_76391_t4", "profile_66480_t4"):
        model = args.job.split("_")[1]
        fetch_ids = [model]
    elif args.job == "sweep_bool_t4":
        fetch_ids = sorted({s["id"] for s in sweeps} | {b["idA"] for b in bools} | {b["idB"] for b in bools})
    elif args.job == "short8_t4":
        s_bools = [b for b in bools if b["idx"] in SHORT_BOOL_IDXS]
        s_sweeps = [s for s in sweeps if s["id"] in SHORT_SWEEP_IDS]
        fetch_ids = sorted({s["id"] for s in s_sweeps} | {b["idA"] for b in s_bools} | {b["idB"] for b in s_bools})
    else:
        raise ValueError(f"Unknown job: {args.job}")

    lines = []
    lines.append(f"## Cure 2 Job: `{args.job}`")
    lines.append(f"- **CPU:** `{cpu_model}` (`{real_cores}` real cores, `{nproc}` logical CPUs, L1d groups `{topo['l1d_groups']}`, `tpc={topo['threads_per_core']}`, `cps={topo['cores_per_socket']}`, `{cpu_mhz}` MHz, `{mem_gb:.2f}` GiB RAM)")
    lines.append(f"- **Checked-out SHAs:** `lib_cure1` = `{args.commit_cure1}`, `bench_variants` = `{args.commit_variants}`, `gparallel_patch_sha` = `{args.patch_sha}`")
    lines.append(f"- **Mem canary (256 MB):** `ok={canary['ok']}`, `delta_hwm={canary['delta_hwm_mb']:.1f} MB` (`{canary['hwm_0_mb']:.1f}->{canary['hwm_256_mb']:.1f}`), `delta_gc={canary['delta_gc_mb']:.1f} MB`")

    try:
        print(f"Fetching {len(fetch_ids)} Thingi10K meshes...", flush=True)
        for tid in fetch_ids:
            fetch_stl(tid, models_dir)
        print(f"Fetch complete in {time.monotonic() - t_job0:.1f}s", flush=True)

        if args.job in ("76391_t4", "66480_t4"):
            model = args.job.split("_")[0]
            results, comp, reason = run_ab_batch("sweep", args.job, [model], 4, 3, 480, 22 * 60, t_job0, args, models_dir, manifest, out_dir, cpu_model, hashes, mismatches)
            all_results.extend(results)
            completed_summary = f"{comp}/3"
            stopped_early_reason = reason
            lines.append(f"- **Threads:** `4` | **Rounds completed:** `{completed_summary}` | **Bit-identity mismatches:** `{len(mismatches)}`")
            if stopped_early_reason:
                lines.append(f"- **Stopped early:** {stopped_early_reason}")
            lines.append("")
            lines.append("| r | cfg | status | wall_s | arr_s | isect | cross | pred | tri | c+p+t | cpu_s | gc_ms | gc(0/1/2) | hwm_MB | hash |")
            lines.append("|---:|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---|")
            by_cfg = defaultdict(list)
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
            for cfg in VARIANTS:
                xs = by_cfg[cfg]
                if not xs:
                    continue
                ws = [x[0] for x in xs]
                hws = [x[8] for x in xs]
                lines.append(f"| `{cfg}` | {len(xs)} | {med(ws):.2f} | {fmt_spread(ws, 2)} | {fmt_pct(med(ws), c1w)} | {med([x[1] for x in xs]):.2f} | {fmt_pct(med([x[1] for x in xs]), c1a)} | {med([x[2] for x in xs]):.2f} | {med([x[3]+x[4]+x[5] for x in xs]):.2f} | {med([x[6] for x in xs]):.1f} | {med([x[7] for x in xs]):.0f} | {med(hws):.1f} | {fmt_spread(hws, 1)} |")

        elif args.job == "sweep_bool_t4":
            sw_res, sw_comp, sw_reason = run_ab_batch("sweep-batch", "sweep_t4", [], 4, 3, 360, 14 * 60, t_job0, args, models_dir, manifest, out_dir, cpu_model, hashes, mismatches)
            bo_res, bo_comp, bo_reason = run_ab_batch("bool-batch", "bool_t4", [], 4, 3, 300, 24 * 60, t_job0, args, models_dir, manifest, out_dir, cpu_model, hashes, mismatches)
            all_results.extend(sw_res)
            all_results.extend(bo_res)
            completed_summary = f"sweep {sw_comp}/3, bool {bo_comp}/3"
            stopped_early_reason = "; ".join(x for x in (sw_reason, bo_reason) if x)
            lines.append(f"- **Threads:** `4` | **Rounds completed:** `{completed_summary}` | **Bit-identity mismatches:** `{len(mismatches)}`")
            if stopped_early_reason:
                lines.append(f"- **Stopped early:** {stopped_early_reason}")
            append_batch_table(lines, "Ordinary Sweeps (10 models, 4 threads)", sw_res)
            append_batch_table(lines, "Ordinary Booleans (30 pairs, 4 threads)", bo_res)

        elif args.job == "short8_t4":
            bool_csv = ",".join(str(x) for x in SHORT_BOOL_IDXS)
            sweep_csv = ",".join(SHORT_SWEEP_IDS)
            bo_res, bo_comp, bo_reason = run_ab_batch("bool-batch", "short_bool_t4", [], 4, 10, 240, 18 * 60, t_job0, args, models_dir, manifest, out_dir, cpu_model, hashes, mismatches, only_csv=bool_csv)
            sw_res, sw_comp, sw_reason = run_ab_batch("sweep-batch", "short_sweep_t4", [], 4, 10, 240, 24 * 60, t_job0, args, models_dir, manifest, out_dir, cpu_model, hashes, mismatches, only_csv=sweep_csv)
            all_results.extend(bo_res)
            all_results.extend(sw_res)
            completed_summary = f"bool {bo_comp}/10, sweep {sw_comp}/10"
            stopped_early_reason = "; ".join(x for x in (bo_reason, sw_reason) if x)
            total_execs = sum(len(d.get("runs", [])) for d in all_results)
            lines.append(f"- **Threads:** `4` | **Rounds completed:** `{completed_summary}` | **Executions:** `{total_execs}` | **Bit-identity mismatches:** `{len(mismatches)}`")
            if stopped_early_reason:
                lines.append(f"- **Stopped early:** {stopped_early_reason}")
            append_per_case_table(lines, "Short Boolean Cases (7 pairs, n=10 alternating)", bo_res, "pair")
            append_per_case_table(lines, "Short Sweep Case (1 model, n=10 alternating)", sw_res, "id")
            append_batch_table(lines, "Batch Totals — 7 Boolean Pairs (4 threads)", bo_res)
            append_batch_table(lines, "Batch Totals — 1 Sweep Model (4 threads)", sw_res)

        elif args.job in ("profile_76391_t4", "profile_66480_t4"):
            model = args.job.split("_")[1]
            out_json = out_dir / f"{args.job}_cure1.json"
            cmd = ["dotnet", args.dll_cure1, "sweep", "cure1", "4", "1", args.commit_cure1, model, str(models_dir), str(out_json)]
            print(f"RUN {args.job} cfg=cure1 t=4 commit={args.commit_cure1[:12]} (G3_PROFILE_BUCKETS=1)", flush=True)
            bucket_lines = []
            rc, dt, loop_lines = run_cmd(cmd, 4, 900, models_dir, log_loops=True, profile_buckets=True, bucket_lines=bucket_lines)
            if out_json.exists() and out_json.stat().st_size > 0:
                data = sanitize_row(json.loads(out_json.read_text(encoding="utf-8")))
            else:
                data = {
                    "kind": "sweep-profile", "cfg": "cure1", "commit": args.commit_cure1, "cpu_model": cpu_model,
                    "threads": 4, "rep": 1, "id": model, "status": f"ExitCode:{rc}",
                    "wall_s": dt, "cpu_s": 0.0, "arr_ms": 0, "phases": {},
                }
            data["returncode"] = rc
            data["loop_logs"] = loop_lines
            data["bucket_logs"] = bucket_lines
            out_json.write_text(json.dumps(data, indent=2), encoding="utf-8")
            all_results.append(data)
            completed_summary = f"1/1 (status={data.get('status','?')})"
            lines.append(f"- **Model:** `{model}` | **Threads:** `4` | **Status:** `{data.get('status','?')}` | **Wall:** `{data.get('wall_s',0):.2f}s` | **CPU:** `{data.get('cpu_s',0):.1f}s` | **Peak HWM:** `{data.get('peak_hwm_mb',-1):.1f} MB` | **Hash:** `{data.get('hash','')}`")
            lines.append(f"- **Bucket lines:** `{len(bucket_lines)}` | **Loop lines (>=50ms):** `{len(loop_lines)}`")
            if data.get("phases"):
                lines.append("")
                lines.append("### Phases (ms, summed across tracked booleans)")
                lines.append("| phase | ms |")
                lines.append("|---|---:|")
                for k, v in sorted(data["phases"].items(), key=lambda kv: -kv[1]):
                    lines.append(f"| `{k}` | {v} |")
            if bucket_lines:
                lines.append("")
                lines.append("### Index Bucket & Guided Chunk Profile (`[BUCKET]`)")
                lines.append("```text")
                lines.extend(bucket_lines)
                lines.append("```")
            if loop_lines:
                lines.append("")
                lines.append("### Per-Thread Loop Logs (`[LOOP]`)")
                lines.append("```text")
                lines.extend(loop_lines)
                lines.append("```")
    finally:
        if models_dir.exists():
            shutil.rmtree(models_dir, ignore_errors=True)
            print("Deleted downloaded meshes.", flush=True)

    if mismatches:
        lines.append(f"\n- **MISMATCHES:** `{mismatches[:5]}`")

    md = "\n".join(lines) + "\n"
    (out_dir / "summary.md").write_text(md, encoding="utf-8")
    (out_dir / "meta.json").write_text(json.dumps({
        "job": args.job,
        "cpu_model": cpu_model,
        "nproc": nproc,
        "real_cores": real_cores,
        "topology": topo,
        "cpu_mhz": cpu_mhz,
        "mem_gb": round(mem_gb, 2),
        "commit_cure1": args.commit_cure1,
        "commit_variants": args.commit_variants,
        "patch_sha": args.patch_sha,
        "mem_canary": canary,
        "completed_summary": completed_summary,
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
    if any(d.get("returncode", 0) != 0 or str(d.get("status", "Success")).startswith("Exception:") for d in all_results):
        print("FAIL: one or more runs failed or threw an exception!", flush=True)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
