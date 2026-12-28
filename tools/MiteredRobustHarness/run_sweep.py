#!/usr/bin/env python3
"""Resumable 2-core supervisor for MeshMiteredOffset robustness sweep (#3134).

Enforces:
  - At most 2 of 4 cores: Worker 0 pinned to core 0 (DOTNET_PROCESSOR_COUNT=1),
    Worker 1 pinned to core 1 (DOTNET_PROCESSOR_COUNT=1).
  - Managed heap cap 5 GiB per worker (DOTNET_GCHeapHardLimit=0x140000000).
  - Graceful --max-wall-seconds (stops dispatching new cases early so run_command never kills mid-case).
  - Resumes automatically from existing rows.jsonl.
  - --retry-timeouts mode: retries 1-core timeout rows once on a single 2-core worker (taskset -c 0,1, 300 s).
"""
import argparse
import csv
import json
import os
import queue
import signal
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "benchmarks", "BooleanComparison", "data"))
import thingi_pairs as tp

MODES = ("Outward", "Inward", "DoubleSided")
FRACTIONS = (0.005, 0.02)
DEFAULT_DLL = os.path.join(HERE, "bin", "Release", "net10.0", "MiteredRobustHarness.dll")


def outside_repo(d):
    d, r = os.path.realpath(d), os.path.realpath(ROOT)
    try:
        return os.path.commonpath([d, r]) != r
    except ValueError:
        return True


def read_sample(path, limit=0):
    rows = []
    with open(path, encoding="utf-8") as f:
        for r in csv.DictReader(l for l in f if not l.startswith("#")):
            rows.append((r["id"].strip(), int(r["tris"])))
            if limit and len(rows) >= limit:
                break
    return rows


def fetch_models(mesh_dir, ids):
    if not outside_repo(mesh_dir):
        sys.exit(f"ERROR: mesh_dir {mesh_dir} is inside repo!")
    os.makedirs(os.path.join(mesh_dir, "meshes"), exist_ok=True)
    have = set()
    for n in os.listdir(os.path.join(mesh_dir, "meshes")):
        have.add(n.split(".")[0])
    need = [k for k in ids if k not in have]
    if not need:
        print(f"All {len(ids)} models already present in {mesh_dir}/meshes", flush=True)
        return
    print(f"Fetching {len(need)} models (already have {len(ids) - len(need)})...", flush=True)
    files = tp.file_list(mesh_dir)
    def dl(k):
        rel = files[k]
        dst = os.path.join(mesh_dir, "meshes", os.path.basename(rel))
        tp.fetch_file(f"{tp.BASE}/resolve/main/{rel}", dst)
    with tp.ThreadPoolExecutor(4) as ex:
        list(ex.map(dl, need))
    print(f"Fetched {len(need)} models.", flush=True)


def mesh_path(mesh_dir, model_id):
    m = os.path.join(mesh_dir, "meshes")
    for n in os.listdir(m):
        if n.split(".")[0] == model_id:
            return os.path.join(m, n)
    raise FileNotFoundError(model_id)


def load_done(out_jsonl):
    done = {}
    if not os.path.exists(out_jsonl):
        return done
    with open(out_jsonl, encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line.startswith("{"):
                continue
            try:
                r = json.loads(line)
                if "case" in r:
                    done[r["case"]] = r
            except ValueError:
                pass
    return done


class PersistentWorker:
    def __init__(self, core_spec, nprocs, dll):
        self.core_spec = core_spec
        self.nprocs = nprocs
        self.dll = dll
        self.proc = None
        self.start()

    def start(self):
        self.kill()
        env = dict(os.environ)
        env["DOTNET_PROCESSOR_COUNT"] = str(self.nprocs)
        env["DOTNET_GCHeapHardLimit"] = "0x140000000"  # 5 GiB managed heap cap
        self.proc = subprocess.Popen(
            ["taskset", "-c", self.core_spec, "dotnet", self.dll, "--worker"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
            env=env,
        )

    def kill(self):
        if self.proc is not None:
            try:
                self.proc.kill()
                self.proc.wait(timeout=5)
            except Exception:
                pass
            self.proc = None

    def run_case(self, req, hard_timeout_s):
        if self.proc is None or self.proc.poll() is not None:
            self.start()
        t0 = time.time()
        try:
            self.proc.stdin.write(json.dumps(req) + "\n")
            self.proc.stdin.flush()
        except Exception:
            self.start()
            return {"case": req["case"], "id": req["id"], "mode": req["mode"], "fraction": req["fraction"],
                    "verdict": "process-failed", "error": "stdin write failed", "wall_s": round(time.time() - t0, 1)}

        res_q = queue.Queue()
        def reader():
            try:
                line = self.proc.stdout.readline()
                res_q.put(line)
            except Exception:
                res_q.put("")

        th = threading.Thread(target=reader, daemon=True)
        th.start()
        try:
            line = res_q.get(timeout=hard_timeout_s)
        except queue.Empty:
            self.start()
            return {"case": req["case"], "id": req["id"], "mode": req["mode"], "fraction": req["fraction"],
                    "verdict": "timeout", "timeout_s": req["timeout_ms"] // 1000, "wall_s": round(time.time() - t0, 1)}

        if not line:
            rc = self.proc.poll()
            self.start()
            return {"case": req["case"], "id": req["id"], "mode": req["mode"], "fraction": req["fraction"],
                    "verdict": "process-failed", "error": f"worker exited rc={rc}", "wall_s": round(time.time() - t0, 1)}
        try:
            r = json.loads(line)
        except ValueError:
            self.start()
            return {"case": req["case"], "id": req["id"], "mode": req["mode"], "fraction": req["fraction"],
                    "verdict": "process-failed", "error": "invalid json from worker", "wall_s": round(time.time() - t0, 1)}
        r["wall_s"] = round(time.time() - t0, 1)
        return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sample", default=os.path.join(HERE, "sample_300_unused.csv"))
    ap.add_argument("--mesh-dir", default="/tmp/thingi10k_g5_mitered")
    ap.add_argument("--out", required=True)
    ap.add_argument("--dll", default=DEFAULT_DLL)
    ap.add_argument("--limit-models", type=int, default=0)
    ap.add_argument("--timeout-s", type=int, default=180)
    ap.add_argument("--max-wall-seconds", type=int, default=360)
    ap.add_argument("--fetch-only", action="store_true")
    ap.add_argument("--retry-timeouts", action="store_true")
    args = ap.parse_args()

    sample = read_sample(args.sample, args.limit_models)
    ids = [k for k, _ in sample]
    if args.fetch_only:
        fetch_models(args.mesh_dir, ids)
        return
    fetch_models(args.mesh_dir, ids)

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    done = load_done(args.out)

    if args.retry_timeouts:
        # Retry any timeout rows once on a single 2-core worker with 300s timeout
        retry_list = []
        for k, tris in sample:
            for m in MODES:
                for f in FRACTIONS:
                    cid = f"{k}-{m}-{f}"
                    r = done.get(cid)
                    if r and r.get("verdict") == "timeout" and not r.get("retried_2core"):
                        retry_list.append((cid, k, tris, m, f))
        print(f"Retrying {len(retry_list)} 1-core timeout cases on 2 cores (300 s)...", flush=True)
        if not retry_list:
            return
        w = PersistentWorker("0,1", 2, args.dll)
        t_start = time.time()
        try:
            for cid, k, tris, m, f in retry_list:
                if args.max_wall_seconds and time.time() - t_start > max(30, args.max_wall_seconds - 180):
                    print("Wall limit approaching, stopping retry chunk cleanly.", flush=True)
                    break
                req = {"case": cid, "id": k, "mesh": mesh_path(args.mesh_dir, k), "mode": m, "fraction": f, "miter_limit": 4.0, "timeout_ms": 300000}
                r = w.run_case(req, 340)
                r["tris"] = r.get("tris", tris)
                r["retried_2core"] = True
                r["timed_out_1core"] = True
                with open(args.out, "a", encoding="utf-8") as wf:
                    wf.write(json.dumps(r) + "\n")
                print(f"[2core-retry] {cid} -> {r.get('verdict')} ({r.get('status','')}) {r.get('wall_s')}s", flush=True)
        finally:
            w.kill()
        return

    cases = []
    for k, tris in sample:
        for m in MODES:
            for f in FRACTIONS:
                cid = f"{k}-{m}-{f}"
                if cid not in done:
                    cases.append((cid, k, tris, m, f))

    total_expected = len(sample) * len(MODES) * len(FRACTIONS)
    print(f"Planned total={total_expected}, already done={total_expected - len(cases)}, remaining={len(cases)}", flush=True)
    if not cases:
        return

    q = queue.Queue()
    for item in cases:
        q.put(item)

    lock = threading.Lock()
    stop_at = time.time() + max(30, args.max_wall_seconds - 90) if args.max_wall_seconds else float("inf")
    completed_this_run = [0]

    def worker_loop(idx, core_spec):
        w = PersistentWorker(core_spec, 1, args.dll)
        try:
            while time.time() < stop_at:
                try:
                    cid, k, tris, m, f = q.get_nowait()
                except queue.Empty:
                    break
                req = {
                    "case": cid,
                    "id": k,
                    "mesh": mesh_path(args.mesh_dir, k),
                    "mode": m,
                    "fraction": f,
                    "miter_limit": 4.0,
                    "timeout_ms": args.timeout_s * 1000,
                }
                r = w.run_case(req, args.timeout_s + 25)
                r["tris"] = r.get("tris", tris)
                with lock:
                    with open(args.out, "a", encoding="utf-8") as wf:
                        wf.write(json.dumps(r) + "\n")
                    completed_this_run[0] += 1
                    n_done = len(done) + completed_this_run[0]
                    tag = f" [!] {r.get('judge_reasons','')[:80]}" if r.get("verdict") == "silent-wrong" else ""
                    print(f"[{n_done}/{total_expected}] w{idx} {cid} {r.get('verdict')} {r.get('status','')} {r.get('wall_s')}s{tag}", flush=True)
        finally:
            w.kill()

    t0 = time.time()
    threads = [
        threading.Thread(target=worker_loop, args=(0, "0")),
        threading.Thread(target=worker_loop, args=(1, "1")),
    ]
    for th in threads:
        th.start()
    for th in threads:
        th.join()

    rem = q.qsize()
    print(f"Chunk done in {time.time() - t0:.1f}s: ran={completed_this_run[0]}, remaining={rem}", flush=True)


if __name__ == "__main__":
    main()
