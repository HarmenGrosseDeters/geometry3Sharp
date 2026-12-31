import csv, json, os, subprocess, sys, time, urllib.request

WEB_BASE = "https://huggingface.co/datasets/allenai/objaverse/resolve/main/"
shard = sys.argv[1]
master_dll = sys.argv[2]
new_dll = sys.argv[3]
data_dir = sys.argv[4]
out_jsonl = sys.argv[5]
os.makedirs(data_dir, exist_ok=True)
os.makedirs(os.path.dirname(out_jsonl), exist_ok=True)

def run_tool(dll, args, timeout=180):
    try:
        p = subprocess.run(["dotnet", dll] + args, capture_output=True, text=True, timeout=timeout)
        lines = [l.strip() for l in p.stdout.splitlines() if l.strip().startswith("{")]
        if lines:
            return json.loads(lines[-1])
        return {"read_ok": False, "err": f"rc={p.returncode} stderr={p.stderr[-200:]}"}
    except subprocess.TimeoutExpired:
        return {"read_ok": True, "status": "Timeout", "time_s": timeout}

def fetch(row_idx, r):
    ext = os.path.splitext(r["path"])[1].lower()
    dest = os.path.join(data_dir, f"{row_idx:04d}_{r['file_id']}{ext}")
    if os.path.exists(dest):
        return dest
    try:
        urllib.request.urlretrieve(WEB_BASE + r["path"], dest + ".part")
        os.replace(dest + ".part", dest)
        return dest
    except Exception:
        if os.path.exists(dest + ".part"):
            os.remove(dest + ".part")
        return None

def safe_unlink(p):
    try:
        if p and os.path.exists(p): os.remove(p)
    except Exception:
        pass

with open("demos/PrintPrep/data/web_random_order.csv", newline="", encoding="utf-8") as f:
    rows = list(csv.DictReader(f))

# Canary on both binaries
for name, dll in [("master", master_dll), ("new", new_dll)]:
    cp = subprocess.run(["dotnet", dll, "canary"], capture_output=True, text=True, timeout=30)
    print(f"[{shard}] canary {name}: {cp.stdout.strip()} rc={cp.returncode}", flush=True)
    if cp.returncode != 0 or "CANARY PASS" not in cp.stdout:
        sys.exit(f"canary failed for {name}")

results = []

def run_pair(row_idx, fid, dest, timeout=240):
    m_res = run_tool(master_dll, ["run", f"{row_idx:04d}_{fid[:8]}", dest], timeout=timeout)
    n_res = run_tool(new_dll, ["run", f"{row_idx:04d}_{fid[:8]}", dest], timeout=timeout)
    rec = {"shard": shard, "row": row_idx, "file_id": fid, "master": m_res, "new": n_res}
    results.append(rec)
    print(json.dumps(rec), flush=True)

if shard in ("fresh_a", "fresh_b"):
    lo, hi, target = (0, 50, 13) if shard == "fresh_a" else (50, 100, 12)
    done = 0
    for idx in range(lo, hi):
        if done >= target:
            break
        r = rows[idx]
        dest = fetch(idx, r)
        if not dest:
            continue
        st = run_tool(new_dll, ["stats", dest], timeout=60)
        if not st.get("ok") or st.get("tris", 0) > 100000:
            safe_unlink(dest)
            continue
        run_pair(idx, r["file_id"], dest, timeout=180)
        safe_unlink(dest)
        done += 1
    print(f"[{shard}] done={done} target={target}", flush=True)

elif shard == "fail_scan":
    # Scan up to 60 readable models in [1800..1999] on master, prioritize Failed / Coverage < 0.02 / Timeout / large last-resort conformal
    flagged = []
    fallback = []
    scanned = 0
    for idx in range(1800, 2000):
        if scanned >= 60 or len(flagged) >= 5:
            break
        r = rows[idx]
        dest = fetch(idx, r)
        if not dest:
            continue
        st = run_tool(new_dll, ["stats", dest], timeout=60)
        if not st.get("ok") or st.get("tris", 0) > 400000:
            safe_unlink(dest)
            continue
        scanned += 1
        m_res = run_tool(master_dll, ["run", f"{idx:04d}_{r['file_id'][:8]}", dest], timeout=120)
        mc_str = str(m_res.get("max_last_resort_conf", "0"))
        mc_val = float("inf") if mc_str == "Inf" else float(mc_str)
        is_bad = (
            m_res.get("status") == "Failed"
            or (m_res.get("read_ok") and m_res.get("status") not in (None, "Timeout") and (m_res.get("coverage", 1.0) < 0.02 or m_res.get("ov", 0) > 0 or m_res.get("inv", 0) > 0 or m_res.get("col", 0) > 0))
            or mc_val > 1e4
        )
        print(f"[fail_scan] row={idx} tris={st.get('tris')} status={m_res.get('status')} cov={m_res.get('coverage')} lr_conf={mc_str} bad={is_bad}", flush=True)
        if is_bad:
            n_res = run_tool(new_dll, ["run", f"{idx:04d}_{r['file_id'][:8]}", dest], timeout=240)
            rec = {"shard": shard, "row": idx, "file_id": r["file_id"], "master": m_res, "new": n_res, "flagged": True}
            results.append(rec)
            flagged.append(rec)
            print(json.dumps(rec), flush=True)
            safe_unlink(dest)
        elif len(fallback) < 5:
            fallback.append((idx, r["file_id"], dest, m_res))
        else:
            safe_unlink(dest)
    need = 5 - len(flagged)
    for idx, fid, dest, m_res in fallback[:max(0, need)]:
        n_res = run_tool(new_dll, ["run", f"{idx:04d}_{fid[:8]}", dest], timeout=240)
        rec = {"shard": shard, "row": idx, "file_id": fid, "master": m_res, "new": n_res, "flagged": False}
        results.append(rec)
        print(json.dumps(rec), flush=True)
    for _, _, dest, _ in fallback:
        safe_unlink(dest)
    print(f"[fail_scan] scanned={scanned} flagged={len(flagged)} total={len(results)}", flush=True)

elif shard == "unseen8_check":
    unseen_rows = [317, 338, 358, 367, 369, 382, 384, 388]
    for idx in unseen_rows:
        r = rows[idx]
        dest = fetch(idx, r)
        if not dest:
            results.append({"shard": shard, "row": idx, "file_id": r["file_id"], "fetch_failed": True})
            continue
        run_pair(idx, r["file_id"], dest, timeout=240)
        safe_unlink(dest)

elif shard in ("fail_large_a", "fail_large_b"):
    lo, hi = (100, 300) if shard == "fail_large_a" else (1800, 2000)
    flagged = []
    scanned = 0
    for idx in range(lo, hi):
        if scanned >= 40 or len(flagged) >= 5:
            break
        r = rows[idx]
        dest = fetch(idx, r)
        if not dest:
            continue
        st = run_tool(new_dll, ["stats", dest], timeout=60)
        tris = st.get("tris", 0)
        if not st.get("ok") or tris <= 100000 or tris > 650000:
            safe_unlink(dest)
            continue
        scanned += 1
        m_res = run_tool(master_dll, ["run", f"{idx:04d}_{r['file_id'][:8]}", dest], timeout=120)
        mc_str = str(m_res.get("max_last_resort_conf", "0"))
        mc_val = float("inf") if mc_str == "Inf" else float(mc_str)
        is_bad = (
            m_res.get("status") == "Failed"
            or (m_res.get("read_ok") and m_res.get("status") not in (None, "Timeout") and (m_res.get("coverage", 1.0) < 0.02 or m_res.get("ov", 0) > 0 or m_res.get("inv", 0) > 0 or m_res.get("col", 0) > 0))
            or mc_val > 1e4
        )
        print(f"[{shard}] row={idx} tris={tris} status={m_res.get('status')} cov={m_res.get('coverage')} lr_conf={mc_str} t={m_res.get('time_s')}s bad={is_bad}", flush=True)
        if is_bad:
            n_res = run_tool(new_dll, ["run", f"{idx:04d}_{r['file_id'][:8]}", dest], timeout=300)
            rec = {"shard": shard, "row": idx, "file_id": r["file_id"], "master": m_res, "new": n_res, "flagged": True}
            results.append(rec)
            flagged.append(rec)
            print(json.dumps(rec), flush=True)
        safe_unlink(dest)
    print(f"[{shard}] scanned={scanned} flagged={len(flagged)}", flush=True)

elif shard == "check_0358":
    for idx, tmo in [(55, 120), (358, 900)]:
        r = rows[idx]
        dest = fetch(idx, r)
        if not dest:
            results.append({"shard": shard, "row": idx, "file_id": r["file_id"], "fetch_failed": True})
            continue
        run_pair(idx, r["file_id"], dest, timeout=tmo)
        safe_unlink(dest)

elif shard in ("fail_hunt_a", "fail_hunt_b", "fail_hunt_c"):
    if shard == "fail_hunt_a":
        pool = list(range(100, 300))
    elif shard == "fail_hunt_b":
        pool = list(range(800, 1100))
    else:
        pool = list(range(1350, 1500)) + list(range(1600, 1700))
    t_start = time.monotonic()
    scanned = 0
    flagged = 0
    for idx in pool:
        if flagged >= 5 or (time.monotonic() - t_start) > 720:
            break
        r = rows[idx]
        dest = fetch(idx, r)
        if not dest:
            continue
        st = run_tool(new_dll, ["stats", dest], timeout=60)
        tris = st.get("tris", 0)
        if not st.get("ok") or tris == 0 or tris > 300000:
            safe_unlink(dest)
            continue
        scanned += 1
        m_res = run_tool(master_dll, ["run", f"{idx:04d}_{r['file_id'][:8]}", dest], timeout=45)
        mc_str = str(m_res.get("max_last_resort_conf", "0"))
        mc_val = float("inf") if mc_str == "Inf" else float(mc_str)
        is_bad = (
            m_res.get("status") == "Failed"
            or (m_res.get("read_ok") and m_res.get("status") not in (None, "Timeout") and (m_res.get("coverage", 1.0) < 0.02 or m_res.get("ov", 0) > 0 or m_res.get("inv", 0) > 0 or m_res.get("col", 0) > 0))
            or mc_val > 1e4
        )
        print(f"[{shard}] row={idx} tris={tris} status={m_res.get('status')} cov={m_res.get('coverage')} lr_conf={mc_str} t={m_res.get('time_s')}s bad={is_bad}", flush=True)
        if is_bad:
            n_res = run_tool(new_dll, ["run", f"{idx:04d}_{r['file_id'][:8]}", dest], timeout=300)
            rec = {"shard": shard, "row": idx, "file_id": r["file_id"], "master": m_res, "new": n_res, "flagged": True}
            results.append(rec)
            flagged += 1
            print(json.dumps(rec), flush=True)
        safe_unlink(dest)
    print(f"[{shard}] scanned={scanned} flagged={flagged}", flush=True)

with open(out_jsonl, "w", encoding="utf-8") as f:
    for rec in results:
        f.write(json.dumps(rec) + "\n")
print(f"REAL-DATA SUMMARY: shard={shard} cases={len(results)}", flush=True)
