# Multi-material partitions of random solids from Thingi10K, web models or a library of CAD parts (driver of Program.cs, #3982). Nothing of the data is part of the repository: the models are fetched
# at run time into a directory outside it, and the rows hold ids, sizes, counts, verdicts and times only.
#
#   python3 partition.py plan <dir> <cases.jsonl> [--source thingi|web|cad] [--count N] [--first F] [--max-tris T] [--shard I --shards K]
#           the scenes F to F + N - 1 of a SplitMix64 order (scene i does not depend on N), five kinds in turn, the shard I of K; no file is in two scenes
#           web: the committed random list of Objaverse files (CC BY, CC0) in its order, without its last WEB_KEPT_OUT files, which are there to try the reader
#           cad: one STL file of each family of parts in the FreeCAD parts library (CC BY 3.0) at a fixed commit; a file whose folder or FreeCAD model names another licence is left out
#   python3 partition.py fetch <dir> <cases.jsonl>
#   python3 partition.py run <cases.jsonl> <dir> <rows.jsonl> [--timeout S] [--plant]     one process per scene; rows also as "row| {json}"; resumes
#   python3 partition.py summary <rows.jsonl | job.log>... [--expected N]
import argparse, collections, csv, hashlib, json, math, os, re, struct, subprocess, sys, time, zipfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "WindingAgreementThingi"))      # (also under python3 -I)
import thingi_winding as tw
tp = tw.tp

SEED = 20261225
KINDS = ("overlap", "touch", "nested", "parts", "pieces")
FILES = {"overlap": 5, "touch": 4, "nested": 3, "parts": 4, "pieces": 3}      # more than a scene needs: some files are no solids
PARTS = (2, 50)
WEB_FILES = {"overlap": 20, "touch": 14, "nested": 7, "parts": 14, "pieces": 7}      # most web files are no solids
WEB_KEPT_OUT = 60
WEB_SEED = 100000      # (of the first web scene: another place and another rule than the Thingi10K scene of the same number)
TOOL = os.path.join(HERE, "bin", "Release", "net10.0", "PartitionRealData.dll")

def scenes(files, tris, parts, max_tris):
    """the endless order of scenes until the files run out: scene i has the kind i % 5; "parts" takes files with several components, from a list of its own"""
    good = [k for k in files if 0 < tris.get(k, 0) <= max_tris]
    several = [k for k in good if PARTS[0] <= parts.get(k, 1) <= PARTS[1]]
    own = tw.seeded(several, SEED + 1)[:len(several) // 2]
    other = tw.seeded(sorted(set(good) - set(own), key=int), SEED)
    i, pools = 0, {True: iter(own), False: iter(other)}
    while True:
        kind = KINDS[i % len(KINDS)]
        ids = [k for _, k in zip(range(FILES[kind]), pools[kind == "parts"])]
        if len(ids) < FILES[kind]:
            return
        yield {"case": f"{i:04d}-{kind}", "kind": kind, "seed": i, "ids": ids}
        i += 1

CAD_URL, CAD_COMMIT = "https://github.com/FreeCAD/FreeCAD-library.git", "398e28462638aa1ce4d234d187b169a271d557bf"
CAD_FILES = {"overlap": 4, "touch": 3, "nested": 2, "pieces": 2}      # (no "parts": an exported part is one solid)
CAD_SEED = 200000
# folders whose own note names another licence than CC BY, or none that is clear
CAD_OTHER_LICENCE = ("Mechanical Parts/Fasteners/Bolt Clearance Hole Cylinders/", "Mechanical Parts/Mountings/Gantry_plate/", "Medical Parts/Surgical mask strap/", "Medical Parts/01 Biomedical/")

def git(clone, *args):
    return subprocess.run(["git", "-C", clone, *args], capture_output=True, check=True).stdout

def cad_clone(d, url=CAD_URL, commit=CAD_COMMIT):
    """the names of all files of the library; the content of a file is fetched when it is asked for"""
    clone = os.path.join(d, "cad")
    if not os.path.isdir(clone):
        os.makedirs(clone)
        git(clone, "init", "-q")
        git(clone, "remote", "add", "origin", url)
        git(clone, "fetch", "-q", "--depth", "1", "--filter=blob:none", "origin", commit)
        git(clone, "update-ref", "HEAD", "FETCH_HEAD")
    return clone

def cad_id(path):
    return hashlib.sha256(path.encode()).hexdigest()[:16]

SPEAKS = re.compile(r"licen[cs]e|copying|copyright|\(c\)|©|permission|\buse only|\bcc[- ]?(by|0|zero)|creative ?commons|gpl|public domain|non-?commercial|rights reserved", re.I)
FREE = re.compile(r"\bcc[- ]?by\b|creative ?commons[- ]*attribution|\bcc[- ]?(0|zero)\b|public domain", re.I)
OTHER = re.compile(r"gpl|share[- ]?alike|non-?commercial|no-?deriv|by[- ](sa|nc|nd)\b|rights reserved|\bmit\b|\bbsd\b|apache|mozilla|\bmpl\b|\bcern\b|tapr|proprietary|\buse only|permission", re.I)
NOTE = re.compile(r"licen[cs]e|copying|copyright|readme|notice|attribution", re.I)

def licence_fits(text):
    """CC BY, CC0 and public domain fit; any other word about a licence does not"""
    return not SPEAKS.search(text) and not OTHER.search(text) or bool(FREE.search(text)) and not OTHER.search(text)

def model_licence(path):
    """the licence that a FreeCAD model names; "" when it names none, None when the file can't be read"""
    try:
        with zipfile.ZipFile(path) as z, z.open("Document.xml") as f:
            text = f.read(1 << 26)
    except (OSError, KeyError, RuntimeError, zipfile.BadZipFile):
        return None
    m = re.search(rb'<Property name="License"[^>]*>\s*<String value="([^"]*)"', text)
    if m:
        return m.group(1).decode("utf-8", "replace").strip()
    return None if re.search(rb'name="License"', text) else ""      # (named in a form that is not known here)

def checkout(clone, paths):
    """the content of these files, fetched in one go"""
    if paths:
        subprocess.run(["git", "-C", clone, "checkout", "-q", "HEAD", "--pathspec-from-file=-", "--pathspec-file-nul"], input="\0".join(":(literal)" + p for p in paths).encode(), capture_output=True, check=True)

def licensed(clone, chosen, names):
    """The library says CC BY 3.0 for every part. Left out: a file with a note about another licence in its folder or one above, or whose model (the one of the same
    name, else each model of the folder) names another licence or can't be read"""
    notes, models = collections.defaultdict(list), collections.defaultdict(list)
    for p in names:
        folder, (stem, ext) = os.path.dirname(p), os.path.splitext(os.path.basename(p))
        if folder and ext.lower() in ("", ".txt", ".md", ".rst", ".html") and NOTE.search(stem):
            notes[folder].append(p)
        elif ext.lower() == ".fcstd":
            models[folder].append(p)
    beside = {}
    for p in chosen:
        folder, stem = os.path.dirname(p), os.path.splitext(os.path.basename(p))[0].lower()
        same = [m for m in models[folder] if os.path.splitext(os.path.basename(m))[0].lower() == stem]
        above = [folder[:i] for i in range(1, len(folder) + 1) if folder[i:i + 1] in ("", "/")]
        beside[p] = ([n for f in above for n in notes.get(f, ())], same or models[folder])
    checkout(clone, sorted({x for n, m in beside.values() for x in n + m}))
    out, why = [], collections.Counter()
    for p in chosen:
        reason, says = "", []
        for n in beside[p][0]:
            with open(os.path.join(clone, n), "rb") as f:
                if not licence_fits(f.read(1 << 20).decode("utf-8", "replace")):
                    reason = "a note in the folder"
        for m in beside[p][1]:
            v = model_licence(os.path.join(clone, m))
            if v is None:
                reason = reason or "model not readable"
            elif v and (not FREE.search(v) or OTHER.search(v)):
                reason = reason or f"model says {v[:60]!r}"
            else:
                says.append(v)
        if not reason:
            out.append(p)
        why[reason or ("used: model names CC BY, CC0 or public domain" if any(says) else "used: model names no licence" if says else "used: no model beside it")] += 1
    print("licences of the files:", "; ".join(f"{k} {v}" for k, v in sorted(why.items(), key=lambda x: (-x[1], x[0]))))
    return out

def cad_list(clone):
    """one STL file of each family, in an order that only the names give. A family is a folder and a file name without their numbers: the sizes of one screw are one family.
    A file that is there under several names is taken once"""
    blob = {}
    for row in git(clone, "ls-tree", "-r", "-z", "HEAD").decode("utf-8", "surrogateescape").split("\0"):
        head, _, p = row.partition("\t")
        if head.startswith("100") and p.isprintable():      # (no links, no names with control characters)
            blob[p] = head.split()[2]
    fam = collections.defaultdict(list)
    for p in blob:
        if p.lower().endswith(".stl") and not p.startswith(CAD_OTHER_LICENCE):
            folder, name = os.path.split(p)
            fam[re.sub(r"[\d.,xX_ -]+", " ", folder.lower()).strip() + "|" + re.sub(r"[^a-z]+", " ", name[:-4].lower()).strip()].append(p)
    order = lambda s: hashlib.sha256(f"{SEED}|{s}".encode()).hexdigest()
    chosen, seen = [], set()
    for k in sorted(fam, key=order):
        p = min(fam[k], key=order)
        if blob[p] not in seen:
            seen.add(blob[p])
            chosen.append(p)
    print(len(fam), "families of parts,", len(fam) - len(chosen), "left out as the same file under another name")
    return licensed(clone, chosen, sorted(blob))

def cad_scenes(paths, max_tris):
    kinds, pool, i = list(CAD_FILES), iter(paths), 0
    while True:
        kind = kinds[i % len(kinds)]
        files = [cad_id(p) for _, p in zip(range(CAD_FILES[kind]), pool)]
        if len(files) < CAD_FILES[kind]:
            return
        yield {"case": f"cad{i:04d}-{kind}", "kind": kind, "seed": CAD_SEED + i, "ids": files, "source": "cad", "max_tris": max_tris}
        i += 1

def stl_triangles(data):
    if len(data) >= 84 and len(data) == 84 + 50 * struct.unpack_from("<I", data, 80)[0]:
        return struct.unpack_from("<I", data, 80)[0]
    return len(re.findall(rb"endfacet", data, re.I))

def cad_fetch(d, cases, out):
    """the size of a file is known only now: one that is too large (or empty) is taken out of its scene"""
    clone = cad_clone(d)
    path = {cad_id(p): p for p in cad_list(clone)}
    os.makedirs(os.path.join(d, "meshes"), exist_ok=True)
    left_out, empty = 0, 0
    for c in cases:
        for k in list(c["ids"]):
            data = git(clone, "show", "HEAD:" + path[k])
            n = stl_triangles(data)
            if n == 0:
                c["ids"].remove(k)
                empty += 1
            elif n <= c["max_tris"]:
                with open(os.path.join(d, "meshes", k + ".stl"), "wb") as f:
                    f.write(data)
            else:
                c["ids"].remove(k)
                left_out += 1
    with open(out, "w") as w:
        w.writelines(json.dumps(c) + "\n" for c in cases)
    n = sum(len(c["ids"]) for c in cases)
    print(n, "models fetched,", left_out, "left out for their size,", empty, "without a triangle")
    if n < left_out + empty:
        sys.exit("most files can't be used: the source is not what it was")

def web():
    """scanned_sets.py: the list, the paths and the download with a limit"""
    sys.path.insert(0, os.path.join(os.path.dirname(HERE), "RealDataModulesThingi"))
    import scanned_sets
    return scanned_sets

def web_scenes(ids, tris, max_tris):
    """as scenes(), from a list that is in random order already; all kinds take the next files of it, as the number of parts is not known before"""
    pool, i = (k for k in ids[:len(ids) - WEB_KEPT_OUT] if 0 < tris[k] <= max_tris), 0
    while True:
        kind = KINDS[i % len(KINDS)]
        files = [k for _, k in zip(range(WEB_FILES[kind]), pool)]
        if len(files) < WEB_FILES[kind]:
            return
        yield {"case": f"web{i:04d}-{kind}", "kind": kind, "seed": WEB_SEED + i, "ids": files, "source": "web"}
        i += 1

def plan(d, out, first, count, max_tris, shard, shards, source="thingi"):
    if source == "web":
        meta, _ = web().web_list()
        order = web_scenes(list(meta), {k: m["faceCount"] for k, m in meta.items()}, max_tris)
    elif source == "cad":
        order = cad_scenes(cad_list(cad_clone(d)), max_tris)
    else:
        order = thingi_scenes(d, max_tris)
    # (throwaway, #4397: ten scenes that no run has used, and the three whose result the change cures)
    known = (251, 435, 480)
    cases = [c for i, c in zip(range(first + count - len(known)), order) if i >= first or i in known]
    if len(cases) < count:
        sys.exit(f"the files are enough for {first + len(cases)} scenes only")
    with open(out, "w") as w:
        for c in cases[shard::shards]:
            w.write(json.dumps(c) + "\n")
    print(len(cases), "scenes,", len(cases[shard::shards]), "in this shard")

def thingi_scenes(d, max_tris):
    files, meta = tp.file_list(d), os.path.join(d, "geometry_data.csv")
    tp.fetch_file(f"{tp.BASE}/resolve/main/metadata/geometry_data.csv", meta)
    with open(meta) as f:
        rows = list(csv.DictReader(f))
    tris = {r["file_id"]: int(r["num_faces"] or 0) for r in rows}
    parts = {r["file_id"]: int(r["num_connected_components"] or 1) for r in rows}
    return scenes(files, tris, parts, max_tris)

def fetch(d, cases):
    cs = tw.load_cases(cases)
    if any(c.get("source") == "cad" for c in cs):
        return cad_fetch(d, cs, cases)
    ids = sorted({k for c in cs for k in c["ids"]})
    if any(c.get("source") == "web" for c in cs):
        ss = web()
        paths = ss.web_list()[1]
        one = lambda k: ss.download(f"{ss.HF}/{paths[k]}", os.path.join(d, "meshes", k + ".glb"))
    else:
        files = tp.file_list(d)
        one = lambda k: tp.fetch_file(f"{tp.BASE}/resolve/main/{files[k]}", os.path.join(d, "meshes", os.path.basename(files[k])))
    with tp.ThreadPoolExecutor(4) as ex:
        list(ex.map(one, ids))
    print(len(ids), "models fetched")

def what_failed(p):
    """the kind of the exception and the exit code: the text can hold local paths"""
    m = re.search(r"\b[A-Za-z.]*(?:Exception|Error)\b|[Ss]tack overflow|[Oo]ut of memory", p.stderr or "")
    return f"{m.group(0) if m else 'no exception text'}, exit code {p.returncode}"

def files_taken(out):
    """the files of the scene, known before its partitions run; also of a scene without an answer"""
    if isinstance(out, bytes):
        out = out.decode(errors="replace")
    s = [json.loads(l[6:]) for l in (out or "").splitlines() if re.fullmatch(r"files \[[0-9,]*\]", l)]
    return s[-1] if s else []

def facts(out):
    """what is known of the inputs before the partitions run"""
    if isinstance(out, bytes):
        out = out.decode(errors="replace")
    s = [json.loads(l[6:]) for l in (out or "").splitlines() if l.startswith("facts {") and l.endswith("}")]
    return s[-1] if s else {}

def last_stage(out):
    """where a scene stopped; the judge itself can be what is slow"""
    if isinstance(out, bytes):      # (Windows gives text)
        out = out.decode(errors="replace")
    s = [l[6:].strip() for l in (out or "").splitlines() if l.startswith("stage ")]
    return "during: " + (s[-1] if s else "start")

def measure(c, d, timeout, tool, plant):
    t = time.time()
    try:
        p = subprocess.run(["dotnet", tool, "scene", c["kind"], str(c["seed"]), str(timeout // 2)] + (["plant"] if plant else []) + [tw.mesh_path(d, k) for k in c["ids"]],
                           capture_output=True, text=True, errors="replace", timeout=timeout)
        got = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
        r = got[0] if p.returncode == 0 and got else {"verdict": "process failed", "error": what_failed(p) + ", " + last_stage(p.stdout), "files_used": files_taken(p.stdout), **facts(p.stdout)}
    except subprocess.TimeoutExpired as e:
        r = {"verdict": "timeout", "error": last_stage(e.stdout), "files_used": files_taken(e.stdout), **facts(e.stdout)}
    r["ids"] = [c["ids"][i] for i in r.pop("files_used", [])] or c["ids"]
    r.update({"case": c["case"], "kind": c["kind"], "wall_s": round(time.time() - t, 1)})
    return r

def run(cases, d, out, timeout, tool, plant):
    old = os.environ.get("OLD_TOOL")
    if old:      # (old and new library in turns on this machine, five pairs)
        for c in tw.load_cases(cases):
            for rep in range(int(os.environ.get("PAIRS", "5"))):
                for arm in (("old", "new") if rep % 2 == 0 else ("new", "old")):
                    r = measure(c, d, timeout, old if arm == "old" else tool, plant)
                    r.update({"arm": arm, "rep": rep})
                    with open(out, "a") as f:
                        f.write(json.dumps(r) + "\n")
                    print("row| " + json.dumps(r), flush=True)
        return
    done = {r["case"] for r in tw.load_rows([out])} if os.path.exists(out) else set()
    for c in tw.load_cases(cases):
        if c["case"] in done:
            continue
        r = measure(c, d, timeout, tool, plant)
        with open(out, "a") as f:
            f.write(json.dumps(r) + "\n")
        print("row| " + json.dumps(r), flush=True)

def expected(tris):
    """seconds, registered on the issue: 10 us per input triangle and 0.1 s"""
    return 0.1 + 1e-5 * tris

def scene_verdict(r):
    """the worse of the two rules"""
    v = [x["verdict"] for x in r["runs"]]
    return next(w for w in ("wrong", "exception", "timeout", "refused", "marked", "accepted", "right") if w in v)

def bounds(k, n):
    """the exact 95 % bounds of a rate (Clopper and Pearson)"""
    def below(p, k):      # (P(X <= k))
        return sum(math.exp(math.lgamma(n + 1) - math.lgamma(i + 1) - math.lgamma(n - i + 1) + i * math.log(p) + (n - i) * math.log(1 - p)) for i in range(k + 1))
    def root(f):
        lo, hi = 0.0, 1.0
        for _ in range(50):
            m = 0.5 * (lo + hi)
            lo, hi = (m, hi) if f(m) else (lo, m)
        return lo
    return (root(lambda p: 1 - below(p, k - 1) < 0.025) if k > 0 else 0.0), (root(lambda p: below(p, k) > 0.025) if k < n else 1.0)

SOURCES = {"web": "web models (Objaverse)", "cad": "CAD parts (FreeCAD parts library)"}

def source(r):
    return SOURCES.get(r["case"][:3], "Thingi10K files")

def rates(rows):
    """right scenes of all that have usable inputs. A scene without an answer is not right; one that stopped before its inputs were judged counts in both groups"""
    print("\n| source | inputs | scenes | right | rate | 95 % bounds | wrong | no answer |\n|---|---|---|---|---|---|---|---|")
    for s in sorted({source(r) for r in rows}):
        part = [r for r in rows if source(r) == s and r["verdict"] != "no scene" and r.get("usable", True)]
        for name, group in (("clean", [r for r in part if not r.get("crossings")]), ("cross themselves", [r for r in part if r.get("crossings", 1)]), ("all", part)):
            v = [scene_verdict(r) if r["verdict"] == "ok" else "none" for r in group]
            if v:
                lo, hi = bounds(v.count("right"), len(v))
                print(f"| {s} | {name} | {len(v)} | {v.count('right')} | {100 * v.count('right') / len(v):.1f} % | {100 * lo:.1f} to {100 * hi:.1f} | {v.count('wrong')} | {v.count('none')} |")

def summary(paths, expected_scenes=0):
    rows = list({r["case"]: r for r in tw.load_rows(paths) if "case" in r}.values())
    ok = [r for r in rows if r["verdict"] == "ok"]
    usable, words = [r for r in ok if r["usable"]], ("right", "wrong", "marked", "refused", "timeout", "exception", "accepted")
    sets = " and ".join(sorted({source(r) for r in rows}))
    print(f"## Partitions of {len(rows)} scenes from random {sets or 'files'}\n")
    if expected_scenes:
        print(f"Expected: {expected_scenes} scenes." + ("" if len(rows) == expected_scenes else f" **{expected_scenes - len(rows)} are missing: the run is not complete.**") + "\n")
    print(f"Without a scene (no usable files): {sum(r['verdict'] == 'no scene' for r in rows)}. No answer at all: {sum(r['verdict'] in ('timeout', 'process failed') for r in rows)}. "
          f"Files that are no solid: {sum(r.get('no_solid', 0) for r in rows)}, accepted all the same: {sum(r.get('no_solid_accepted', 0) for r in rows)}, exception or no answer in 30 s: {sum(r.get('no_solid_failed', 0) for r in rows)}. Files that the reader did not take: {sum(r.get('unreadable', 0) for r in rows)}.")
    rates(rows)
    print()
    print("A scene counts as the worse of its two rules. Accepted: a result for inputs that are no solids.\n\n| scenes | number | " + " | ".join(words) + " |\n|---|---|" + "---|" * len(words))
    def line(name, part):
        v = [scene_verdict(r) for r in part]
        if v:
            print(f"| {name} | {len(v)} | " + " | ".join(f"{v.count(w)}" for w in words) + " |")
    line("clean inputs", [r for r in usable if r["crossings"] == 0])
    line("inputs that cross themselves", [r for r in usable if r["crossings"] > 0])
    for k in KINDS:
        line(k, [r for r in usable if r["kind"] == k])
    line("not usable after all", [r for r in ok if not r["usable"]])
    line("of the usable: an input partly inside out", [r for r in usable if r.get("inside_out")])
    print(f"\nFiles that are no solid because they are inside out as a whole: {sum(r.get('no_solid_closed', 0) for r in rows)}, named by the partition: {sum(r.get('no_solid_named', 0) for r in rows)}. "
          f"The others are not closed. A region that an input goes round the wrong way is not in any material; the partition must name the input (InsideOutVolumes), else the scene counts as wrong.")
    runs = [(r, x) for r in usable for x in r["runs"] if "s" in x]
    if runs:
        f = sorted(x["s"] / expected(r["tris"]) for r, x in runs)
        s = sorted(x["s"] for _, x in runs)
        q = lambda v, p: v[min(len(v) - 1, int(p * len(v)))]
        print(f"\nTime of a partition: median {q(s, 0.5):.2f} s, 90 % below {q(s, 0.9):.2f} s, largest {s[-1]:.1f} s. Against the expected time (0.1 s + 10 us per input triangle): "
              f"median factor {q(f, 0.5):.1f}, 90 % below {q(f, 0.9):.1f}, largest {f[-1]:.0f}; {sum(x > 10 for x in f)} of {len(f)} above 10.")
        both = sorted(sum(x["s"] for x in r["runs"]) / len(r["runs"]) / r["booleans_s"] for r in usable if r.get("booleans_s") and all("s" in x for x in r["runs"]))
        if both:
            print(f"Against the same materials by single exact booleans: median {q(both, 0.5):.2f} times their time, largest {both[-1]:.1f}.")
        print("\nSlowest: " + ", ".join(f"{r['case']} {x['rule']} {x['s']:.1f} s ({r['tris']} triangles, factor {x['s'] / expected(r['tris']):.0f})" for r, x in sorted(runs, key=lambda y: -y[1]["s"])[:8]))
        place = max((x.get("place", 0) for _, x in runs), default=0)
        drift = max((x.get("drift", 0) for _, x in runs), default=0)
        print(f"Largest distance of a differing material from an input surface: {drift:.1e} diagonals, of a wall from one: {place:.1e}; largest gap of the volume sums: {max((x.get('sum_off', 0) for _, x in runs), default=0):.1e} cubed diagonals.")
        look = [(r, x) for r, x in runs if x["verdict"] == "right" and x.get("volume_off", 0) > 1e-9]
        print(f"Right, but a mesh volume is more than 1e-9 diagonals times its area off the exact one (to be looked at): " + (", ".join(f"{r['case']} {x['rule']} {x['volume_off']:.0e}" for r, x in look) or "none"))
        print(f"Lines without a usable direction: {sum(r.get('lines_lost', 0) for r in usable)} of {sum(r.get('lines', 0) + r.get('lines_lost', 0) for r in usable)}. Scenes where no two inputs meet: {sum(r.get('pairs_first_two' if r['kind'] == 'touch' else 'pairs_between') == 0 for r in usable)}.")
    touch = [(r, x) for r, x in runs if x.get("sides_of_4")]
    print(f"Results with a side at which one material has four walls or more (a contact with itself; #4397: the exact result must have it too): {len(touch)}" + "".join(f", {r['case']} {x['rule']} {x['sides_of_4']}" for r, x in touch[:40]))
    missed = [(r["case"], x["planted_missed"]) for r in ok for x in r["runs"] if x.get("planted_missed")]
    planted = sum("planted_missed" in x for r in ok for x in r["runs"])
    if planted:
        print(f"Planted faults: in {planted} results, missed in {len(missed)}: {missed}")
    print("\n### Not right\n")
    for r in ok:
        for x in r["runs"]:
            if x["verdict"] != "right":
                print(f"- {r['case']} ({'+'.join(r['ids'])}, {r['tris']} triangles, {x['rule']}): {x['verdict']} {x.get('why', '')} {x.get('bad', '')} {x.get('counts', '')}")
    for r in rows:
        if r["verdict"] != "ok":
            print(f"- {r['case']} ({'+'.join(r['ids'])}): {r['verdict']} {r.get('error', '')}")

def main():
    ap = argparse.ArgumentParser(); sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("plan"); p.add_argument("dir"); p.add_argument("out"); p.add_argument("--source", choices=("thingi", "web", "cad"), default="thingi")
    for name, default in (("count", 5), ("first", 0), ("max-tris", 100000), ("shard", 0), ("shards", 1)):
        p.add_argument("--" + name, type=int, default=default)
    p = sp.add_parser("fetch"); p.add_argument("dir"); p.add_argument("cases")
    p = sp.add_parser("run"); p.add_argument("cases"); p.add_argument("dir"); p.add_argument("out")
    p.add_argument("--timeout", type=int, default=600); p.add_argument("--tool", default=TOOL); p.add_argument("--plant", action="store_true")
    p = sp.add_parser("summary"); p.add_argument("paths", nargs="+"); p.add_argument("--expected", type=int, default=0)
    a = ap.parse_args()
    if a.cmd in ("plan", "fetch") and not tw.outside_repository(a.dir):
        sys.exit("the directory must be outside the repository (models are never committed)")
    if a.cmd == "plan":
        if not 0 <= a.shard < a.shards or a.first < 0 or a.count < 1:
            sys.exit("shard must be in [0, shards), first at least 0, count at least 1")
        os.makedirs(a.dir, exist_ok=True)
        plan(a.dir, a.out, a.first, a.count, a.max_tris, a.shard, a.shards, a.source)
    elif a.cmd == "fetch": fetch(a.dir, a.cases)
    elif a.cmd == "run": run(a.cases, a.dir, a.out, a.timeout, a.tool, a.plant)
    else: summary(a.paths, a.expected)

if __name__ == "__main__":
    main()
