#!/usr/bin/env python3
"""Plan, fetch and summary for the scanned-sets workflow (issue #2729): Objaverse (CC-BY and CC0 objects only) and Google Scanned Objects (CC-BY 4.0).

The cases run through the driver of thingi_modules.py (one process per case, one JSON row, no geometry); only the planning and the fetching differ:
  objaverse  allenai/objaverse (huggingface; the licence of every object is in the metadata, only 'by' and 'cc0' are taken), glb files. Default: drawn from the
             committed random list over all 160 metadata shards (objaverse_all_shards.csv); one shard (--meta-shard 000-000) only to repeat an earlier sample
  gso        the models of the Google Research collection on Gazebo Fuel (the primary source), meshes/model.obj of each zip
Every set also gets a canary case (canary-boxes, shard 0): two overlapping unit boxes whose union has volume 1.5; a wrong result makes the run invalid (summary
exit code 2). No mesh is committed or uploaded; the data directory must be outside the repository.
"""
import argparse, csv, gzip, json, math, os, re, sys, time, urllib.error, urllib.parse, urllib.request, zipfile
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import thingi_modules as tm

tp = tm.tp
SEED = 20261213
HF = "https://huggingface.co/datasets/allenai/objaverse/resolve/main"
FUEL = "https://fuel.gazebosim.org/1.0/GoogleResearch/models"
MAX_DOWNLOAD = 300 * 1024 * 1024     # (bytes of one downloaded file; a larger one is refused, not read)
MAX_MODEL = 300 * 1024 * 1024        # (bytes of model.obj in a zip)
MAX_PAGES = 100                      # (pages of 100 names in the Fuel listing; about 11 are expected)
UID = re.compile(r"[0-9a-f]{32}")
OBJAVERSE_PATH = re.compile(r"glbs/[0-9]{3}-[0-9]{3}/[0-9a-f]{32}\.glb")
OBJAVERSE_LICENSES = ("by", "cc0")      # (not by-sa, by-nc, by-nc-sa: only licences without a share-alike or non-commercial term)
SETS = ("objaverse", "gso")
ALL_SHARDS = tuple(f"000-{i:03d}" for i in range(160))      # (every metadata shard of Objaverse 1.0)
WEB_LIST = os.path.join(os.path.dirname(os.path.abspath(__file__)), "objaverse_all_shards.csv")
CANARY = "canary-boxes"
CANARY_VOLUME = 1.5

def read_json(url):
    try:
        with urllib.request.urlopen(url, timeout=120) as r:
            data = r.read()
    except urllib.error.HTTPError as e:      # (say which request failed: a bare 404 does not)
        sys.stderr.write(f"HTTP {e.code} for {url}: {e.read(300)!r}\n")
        raise
    return json.loads(gzip.decompress(data) if url.endswith(".gz") else data)

def seeded(ids, seed=SEED):
    pool = sorted(ids)
    rng = tp.SplitMix64(seed)
    for i in range(len(pool) - 1, 0, -1):
        j = rng.below(i + 1)
        pool[i], pool[j] = pool[j], pool[i]
    return pool

def select_objaverse(meta, paths, min_faces, max_faces):
    """uid -> path of the objects that may be used: licence by or cc0, no animation, faces in range, a path known"""
    out = {}
    for uid, m in meta.items():
        if UID.fullmatch(uid) and OBJAVERSE_PATH.fullmatch(str(paths.get(uid, ""))) and m.get("license") in OBJAVERSE_LICENSES and not m.get("animationCount") and min_faces <= int(m.get("faceCount") or 0) <= max_faces and uid in paths:
            out[uid] = (paths[uid], int(m["faceCount"]))
    return out

def web_list(path=None):
    """the metadata and the paths of the committed random list over all shards (objaverse_all_shards.csv, draw_web_list.py), in the shape select_objaverse reads"""
    meta, paths = {}, {}
    with open(path or WEB_LIST, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            meta[r["uid"]] = {"license": r["license"], "faceCount": int(r["faces"])}
            paths[r["uid"]] = f"glbs/{r['shard']}/{r['uid']}.glb"
    return meta, paths

def objaverse_source(meta_shard):
    """(meta, paths) of one metadata shard, or with "all" of the committed list over all shards"""
    if meta_shard == "all":
        return web_list()
    return read_json(f"{HF}/metadata/{meta_shard}.json.gz"), read_json(f"{HF}/object-paths.json.gz")

def safe_id(s):
    return re.sub(r"[^A-Za-z0-9_-]", "_", s)

def plan(out, dataset, modules, count, meta_shard, min_faces, max_faces, shard, shards, ids=None, meta=None, paths=None, names=None):
    """the cases of this shard; meta/paths/names are only injected by the tests (no network)"""
    cases = []
    if dataset == "objaverse":
        # probe of #3248: web models with more than 200000 crossing pairs, each repaired without and with the budget of pieces
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "piece_budget_ids.csv"), newline="", encoding="utf-8") as f:
            for r in list(csv.DictReader(f))[:count or None]:
                if not UID.fullmatch(r["uid"]) or not OBJAVERSE_PATH.fullmatch(r["path"]):
                    sys.exit("bad row in piece_budget_ids.csv")
                for m in ("repair", "repair_pieces"):
                    cases.append({"case": f"{r['uid']}-{m}", "id": r["uid"], "module": m, "tris": int(r["tris"]), "path": r["path"]})
    elif dataset == "objaverse":
        if meta is None:
            meta, paths = objaverse_source(meta_shard)
        sel = select_objaverse(meta, paths, min_faces, max_faces)
        # (the committed list is in random order already and is read in that order, so a longer list keeps the samples drawn from it)
        pool = ids or ([k for k in meta if k in sel] if meta_shard == "all" else seeded(sel))
        unknown = [k for k in pool if k not in sel]
        if unknown:
            sys.exit(f"ids not usable (licence, size or unknown): {unknown[:5]}")
        pool = pool[:count] if count > 0 else pool
        for k in pool:
            for m in modules:
                cases.append({"case": f"{k}-{m}", "id": k, "module": m, "tris": sel[k][1], "path": sel[k][0], "license": meta[k]["license"]})
    elif dataset == "gso":
        names = names if names is not None else gso_names()
        pool = ids or seeded(names)
        pool = pool[:count] if count > 0 else pool
        for k in pool:
            for m in modules:
                cases.append({"case": f"{safe_id(k)}-{m}", "id": safe_id(k), "module": m, "tris": 0, "name": k})
    else:
        sys.exit("dataset must be objaverse or gso")
    cases = [c for i, c in enumerate(cases) if i // 2 % shards == shard]   # (both arms of a model on one machine)
    if shard == 0:
        cases.insert(0, {"case": f"{CANARY}-repair", "id": CANARY, "module": "repair", "tris": 12})
    with open(out, "w") as w:
        for c in cases:
            w.write(json.dumps(c) + "\n")
    print(len(cases), "cases")
    return cases

def gso_names():
    names, page = [], 1
    while page <= MAX_PAGES:
        try:
            got = read_json(f"{FUEL}?per_page=100&page={page}")
        except urllib.error.HTTPError as e:
            if e.code == 404 and page > 1:      # (a page past the last one)
                got = []
            else:
                raise
        if not got:
            return sorted(set(names))
        names += [m["name"] for m in got]
        page += 1
    sys.exit(f"the Fuel listing has more than {MAX_PAGES} pages: refused")

def canary_obj():
    """two closed unit boxes, the second moved by 0.5 in x (they overlap); the union has the volume 1.5"""
    lines, f = [], []
    for k, dx in enumerate((0.0, 0.5)):
        for z in (0, 1):
            for y in (0, 1):
                for x in (0, 1):
                    lines.append(f"v {x + dx} {y} {z}")
        b = 8 * k
        for q in ((0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)):
            a, b2, c, d = (b + i + 1 for i in q)
            f.append(f"f {a} {b2} {c}\nf {a} {c} {d}")
    return "\n".join(lines + f) + "\n"


def extract_model(zf, dest):
    """meshes/model.obj of a Fuel zip, written to dest (the member is chosen by name, never extracted by its path)"""
    name = next((n for n in zf.namelist() if n.replace("\\", "/").lower().endswith("meshes/model.obj")), None)
    if name is None:
        raise ValueError("no meshes/model.obj in the zip")
    if zf.getinfo(name).file_size > MAX_MODEL:
        raise ValueError("model.obj is larger than the cap")
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    with zf.open(name) as src, open(dest + ".part", "wb") as w:
        left = MAX_MODEL + 1
        while True:
            b = src.read(min(1 << 20, left))
            if not b:
                break
            left -= len(b)
            if left <= 0:
                raise ValueError("model.obj is larger than the cap")   # (the declared size can lie)
            w.write(b)
    os.replace(dest + ".part", dest)

def download(url, path, cap=MAX_DOWNLOAD):
    """a file of at most cap bytes, with retries; a larger one is an error (the models are untrusted input)"""
    if os.path.exists(path):
        return
    os.makedirs(os.path.dirname(path), exist_ok=True)
    for attempt in range(5):
        try:
            with urllib.request.urlopen(url, timeout=120) as r, open(path + ".part", "wb") as w:
                n = 0
                while True:
                    b = r.read(1 << 20)
                    if not b:
                        break
                    n += len(b)
                    if n > cap:
                        raise ValueError("download larger than the cap")
                    w.write(b)
            os.replace(path + ".part", path)
            return
        except ValueError:
            raise
        except OSError:
            if attempt == 4:
                raise
            time.sleep(2 * (attempt + 1))

def fetch(d, cases):
    if not tm.outside_repository(d):
        sys.exit(f"fetch: {d} is inside the repository; use a directory outside it (models are never committed)")
    os.makedirs(os.path.join(d, "meshes"), exist_ok=True)
    cs = tm.load_cases(cases)
    todo = {c["id"]: c for c in cs}
    n = 0
    for k, c in sorted(todo.items()):
        if k == CANARY:
            with open(os.path.join(d, "meshes", CANARY + ".obj"), "w") as w:
                w.write(canary_obj())
        elif "path" in c:        # objaverse
            download(f"{HF}/{c['path']}", os.path.join(d, "meshes", k + ".glb"))
        elif "name" in c:        # gso
            z = os.path.join(d, "zips", k + ".zip")
            download(f"{FUEL}/{urllib.parse.quote(c['name'], safe='')}.zip", z)
            with zipfile.ZipFile(z) as zf:
                extract_model(zf, os.path.join(d, "meshes", k + ".obj"))
            os.remove(z)
        n += 1
    print(n, "models fetched")

def canary_ok(rows):
    r = [x for x in rows if x.get("id") == CANARY]
    if not r:
        return None
    v = tm.num(r[0], "vol_out")
    return v is not None and abs(v - CANARY_VOLUME) < 1e-9 and r[0].get("verdict") == "ok"

def wilson(k, n, z=1.96):
    if n == 0:
        return (float("nan"), float("nan"))
    p = k / n
    den = 1 + z * z / n
    c = p + z * z / (2 * n)
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return ((c - h) / den, (c + h) / den)

def summary(paths, require_canary=False):
    rows = tm.load_rows(paths)
    ok = canary_ok(rows)
    print(f"canary {CANARY}: " + (("MISSING: the run is invalid" if require_canary else "not in the rows (a shard other than 0 only)") if ok is None else "PASS (union volume 1.5)" if ok else "FAIL: the run is invalid"))
    real = [r for r in rows if r.get("id") != CANARY]
    if real:
        seen = {}
        for r in real:
            seen.setdefault(r.get("case"), r)
        rs = list(seen.values())
        for m in sorted({r.get("module") for r in rs}):
            mr = [r for r in rs if r.get("module") == m]
            bad = [r for r in mr if r.get("verdict") in ("refused", "defects", "exception", "timeout", "process failed", "load-failed", "not run")]
            lo, hi = wilson(len(bad), len(mr))
            if m == "repair":
                unchecked = sum(1 for r in mr if r.get("si_checked") is False)
                if unchecked:
                    print(f"\nrepair: {unchecked} inputs without the self-intersection flag in defects_in (too many triangles for the check)")
            print(f"\n{m}: {len(mr)} cases, {len(bad)} refused or failed ({100.0 * len(bad) / len(mr):.1f} %, 95 % Wilson {100 * lo:.1f} to {100 * hi:.1f} %)")
    print()
    import tempfile
    with tempfile.TemporaryDirectory() as td:       # (the table below is about the objects, not the canary)
        f = os.path.join(td, "rows.jsonl")
        with open(f, "w") as w:
            for r in real:
                w.write(json.dumps(r) + "\n")
        tm.summary([f])
    return 0 if ok is True or (ok is None and not require_canary) else 2

FAILURE_LIKE = ("refused", "defects", "exception", "timeout", "process failed", "load-failed", "not run")

def case_rows(paths):
    seen = {}
    for r in tm.load_rows(paths):
        if r.get("case") is not None and r.get("id") != CANARY:      # (a row without a case cannot be matched between two runs)
            seen.setdefault(r.get("case"), r)
    return seen

def compare(prev_paths, cur_paths):
    """the failure-like rows of this run against the previous run of the same sample (same seeded cases): counts, the share over 20 s, the cases that changed"""
    prev, cur = case_rows(prev_paths), case_rows(cur_paths)
    common = sorted(set(prev) & set(cur))
    print(f"## Against the previous run: {len(common)} cases in both (this run {len(cur)}, previous {len(prev)})\n")
    if not common:
        print("no common cases (a different sample or an empty previous run): nothing to compare")
        return 0
    def bad(r): return r.get("verdict") in FAILURE_LIKE
    def slow(r): return (tm.num(r, "apply_s") or 0) > 20
    def line(name, f):
        a, b = sum(1 for k in common if f(prev[k])), sum(1 for k in common if f(cur[k]))
        print(f"| {name} | {a} | {b} | {b - a:+d} |")
    print("| on the common cases | previous | this run | change |\n|---|---|---|---|")
    line("failure-like (refused, defects, exceptions, timeouts)", bad)
    line("refused (Apply() false)", lambda r: r.get("verdict") == "refused")
    line("apply_true_not_clean", lambda r: "apply_true_not_clean" in (r.get("defects") or {}))
    line("repair over 20 s", slow)
    new = [k for k in common if bad(cur[k]) and not bad(prev[k])]
    gone = [k for k in common if bad(prev[k]) and not bad(cur[k])]
    print(f"\nnew failure-like cases: {len(new)}" + (": " + ", ".join(new[:10]) + (" ..." if len(new) > 10 else "") if new else ""))
    print(f"no longer failure-like: {len(gone)}" + (": " + ", ".join(gone[:10]) + (" ..." if len(gone) > 10 else "") if gone else ""))
    return 0

def main(argv=None):
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("out"); p.add_argument("--dataset", required=True, choices=SETS); p.add_argument("--modules", default="repair")
    p.add_argument("--count", type=int, default=0); p.add_argument("--meta-shard", default="all"); p.add_argument("--min-faces", type=int, default=1000)
    p.add_argument("--max-faces", type=int, default=50000); p.add_argument("--shard", type=int, default=0); p.add_argument("--shards", type=int, default=1); p.add_argument("--ids", default="")
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("compare"); p.add_argument("--previous", nargs="+", required=True); p.add_argument("--current", nargs="+", required=True)
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+"); p.add_argument("--require-canary", action="store_true")
    a = ap.parse_args(argv)
    if a.cmd == "plan":
        if not re.fullmatch(r"all|[0-9]{3}-[0-9]{3}", a.meta_shard):
            sys.exit("meta-shard must be all or look like 000-000")
        mods = a.modules.split(",")
        if any(m not in tm.MODULES for m in mods):
            sys.exit("unknown module")
        plan(a.out, a.dataset, mods, a.count, a.meta_shard, a.min_faces, a.max_faces, a.shard, a.shards, [i for i in a.ids.split(",") if i])
    elif a.cmd == "fetch":
        fetch(a.dir, a.cases)
    elif a.cmd == "compare":
        sys.exit(compare(a.previous, a.current))
    else:
        sys.exit(summary(a.paths, a.require_canary))

if __name__ == "__main__":
    main()
