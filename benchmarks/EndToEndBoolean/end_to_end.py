# End-to-end booleans on random Thingi10K models as they are in the file, judged without any code of the library. README.md.
#   python3 end_to_end.py plan <data dir> <cases.jsonl> --pairs N [--shard I --shards K] [--max-tris T] [--source thingi10k|objaverse|objaverse-all|gso] [--only a,b,c]
#   python3 end_to_end.py fetch <data dir> <cases.jsonl>
#   python3 end_to_end.py run <data dir> <cases.jsonl> <rows.jsonl> [--timeout S] [--meshfix BIN]
#   python3 end_to_end.py canary                       procedural cases with a known answer; exit 1 if the judge or a path is wrong
#   python3 end_to_end.py trace <data dir> <id,id,...>  why a repair is wrong: the models alone, two judges, the repair in several settings
#   python3 end_to_end.py import <data dir> <cases.jsonl>   is every triangle of the files read? against libigl's readers
#   python3 end_to_end.py summary <rows or logs>...      (E2E_PATHS=truth run ...: rows with the truth only, to judge older rows again)
# Nothing of the data is part of the repository; rows hold ids, counts, verdicts and times only.
import argparse, csv, json, math, os, shutil, subprocess, sys, tempfile, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "BooleanComparison", "data"))
import thingi_pairs as tp
from collections import Counter, defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.environ.get("E2E_TOOL", os.path.join(HERE, "bin/Release/net10.0/EndToEndBoolean.dll"))
SEED = 20261222
POSES = [x for x in os.environ.get("E2E_POSES", "").split(",") if x] or ["random", "flush", "near"]
OPS = ["Union", "Intersection", "Difference"]
OLD = ["pipeline_refusal_old", "repair_old"] if os.environ.get("E2E_TOOL_OLD") else []      # (run branch: the same paths with a second build of the library)
OURS = OLD + ["exact", "pipeline", "pipeline_given", "pipeline_repair", "pipeline_refusal", "pipeline_strict", "pipeline_unconfirmed", "pipeline_exactmarked", "repair", "repair_raw"]      # (repair_raw: with MeshRobustRepair.RawInputReference)
ORDER = OURS + ["repair_manifold", "manifold", "meshfix_manifold"]
ONLY = [x for x in os.environ.get("E2E_PATHS", "").split(",") if x]             # only these paths (empty: all)
WRONG = 0.01          # a wrong solid: the points on the wrong side are more than this share of the solid the operation should give ...
LEAST = 5             # ... and at least this many points
SURE, SIZE = 0.8, 200      # a pair is judged only if this share of all points, and this many points of A u B, can be judged (1000 would leave out just the thin-walled models, where most errors are)
FAILED = ("refused", "timeout", "crash")
POINTS = 20000
META_SHARD = "000-077"      # of Objaverse, source "objaverse": the one shard of the published and registered web pairs. New samples: "objaverse-all" (the list over all shards)

def metadata(d):
    fs = {}
    for f in ("geometry_data.csv", "input_summary.csv"):
        tp.fetch_file(f"{tp.BASE}/resolve/main/metadata/{f}", os.path.join(d, f))
        fs[f] = list(csv.DictReader(open(os.path.join(d, f))))
    return {r["file_id"]: r for r in fs["geometry_data.csv"]}, {r["ID"]: r for r in fs["input_summary.csv"]}

def classes(k, g, s):
    r = g.get(k); q = s.get(k)
    if r is None or q is None: return ["no metadata"]
    out = []
    if q["Closed"] != "TRUE": out.append("open")
    if int(r["num_self_intersections"] or 0) > 0: out.append("self-intersecting")
    if q["Edge manifold"] != "TRUE" or q["Vertex manifold"] != "TRUE": out.append("non-manifold")
    if q["No degenerate faces"] != "TRUE" or q["No duplicated faces"] != "TRUE": out.append("degenerate")
    if q["Closed"] == "TRUE" and q["PWN"] != "TRUE": out.append("orientation")
    return out

def plan(d, out, pairs, shard, shards, max_tris, source="thingi10k", only=()):
    files, g, s = {}, {}, {}
    if source == "thingi10k": files = tp.file_list(d); g, s = metadata(d); ids = sorted(files, key=int)
    else: files = web_models(source, max_tris); ids = sorted(files)
    rng = tp.SplitMix64(SEED); rows = []; skipped = 0; n = 0
    while n < pairs:
        pick = []
        while len(pick) < 2:
            k = ids[rng.below(len(ids))]
            nf = int(g[k]["num_faces"]) if k in g and g[k]["num_faces"] else 0
            if nf > max_tris: skipped += 1; continue      # (reported: the share of models left out by size)
            if k not in pick: pick.append(k)
        u = [rng.uniform() for _ in range(6)]
        q = [math.sqrt(1 - u[0]) * math.sin(2 * math.pi * u[1]), math.sqrt(1 - u[0]) * math.cos(2 * math.pi * u[1]),
             math.sqrt(u[0]) * math.sin(2 * math.pi * u[2]), math.sqrt(u[0]) * math.cos(2 * math.pi * u[2])]
        t = [0.6 * (x - 0.5) for x in u[3:]]
        if (len(only) == 0 and n % shards == shard) or (n in only and only.index(n) % shards == shard):
            rows.append({"pair": n, "a": pick[0], "b": pick[1], "q": q, "t": t, "faces": [int(g[k]["num_faces"]) if k in g else -1 for k in pick],
                         "classes": [classes(k, g, s) for k in pick]} if source == "thingi10k" else
                        {"pair": n, "a": pick[0], "b": pick[1], "q": q, "t": t, "faces": [-1, -1], "classes": [[], []], "source": source, "get": [files[k] for k in pick]})
        n += 1
    open(out, "w").write("".join(json.dumps(r) + "\n" for r in rows))
    print(len(rows), "pairs of", len(ids), "files;", skipped, "draws skipped above", max_tris, "triangles, of", skipped + 2 * pairs)

def web_models(source, max_tris):
    """the other two sources, through benchmarks/RealDataModulesThingi/scanned_sets.py: id -> what to download. Their metadata does not say what is defective: the
    column "defects_A/B" of the prepare step does. Only CC-BY and CC0 objects of Objaverse; Google Scanned Objects are CC-BY"""
    ss = scanned_sets()
    if source == "gso": return {ss.safe_id(n): n for n in ss.gso_names()}
    meta, paths = ss.objaverse_source("all" if source == "objaverse-all" else META_SHARD)
    return {k: v[0] for k, v in ss.select_objaverse(meta, paths, 100, max_tris).items()}

def scanned_sets():
    sys.path.insert(0, os.path.join(os.path.dirname(HERE), "RealDataModulesThingi"))
    import scanned_sets as ss
    return ss

def fetch_web(d, rows):
    ss = scanned_sets(); todo = {r[k]: (r["source"], r["get"][i]) for r in rows for i, k in enumerate("ab")}
    for k, (source, x) in sorted(todo.items()):
        if source.startswith("objaverse"): ss.download(f"{ss.HF}/{x}", os.path.join(d, "meshes", k + ".glb")); continue
        z = os.path.join(d, "zips", k + ".zip"); ss.download(f"{ss.FUEL}/{ss.urllib.parse.quote(x, safe='')}.zip", z)
        with ss.zipfile.ZipFile(z) as f: ss.extract_model(f, os.path.join(d, "meshes", k + ".obj"))
        os.remove(z)
    print(len(todo), "models")

def fetch(d, cases):
    if any("get" in r for r in load(cases)): return fetch_web(d, load(cases))
    files = tp.file_list(d); ids = sorted({r[k] for r in load(cases) for k in ("a", "b")})
    with tp.ThreadPoolExecutor(4) as ex:
        list(ex.map(lambda k: tp.fetch_file(f"{tp.BASE}/resolve/main/{files[k]}", os.path.join(d, "meshes", os.path.basename(files[k]))), ids))
    print(len(ids), "models")

def load(p): return [json.loads(l) for l in open(p) if l.strip()]

# ---- the judge: libigl's fast winding number and random points; no code of the library

def read_off(p):
    import numpy as np
    with open(p) as f: L = [l for l in f if l.strip() and not l.lstrip().startswith("#")]      # (other tools write comment lines after the header)
    if not L[0].startswith("OFF"): raise ValueError("no OFF header")
    nv, nt = map(int, L[1].split()[:2])
    a = np.array(" ".join(L[2:]).split(), float)[:3 * nv + 4 * nt]
    return a[:3 * nv].reshape(-1, 3), a[3 * nv:].reshape(-1, 4)[:, 1:].astype(np.int64)

def winding(V, F, P):
    import igl, numpy as np
    if len(F) == 0: return np.zeros(len(P))
    return np.asarray(igl.fast_winding_number(V, F.astype(np.int64), P)).ravel()

def volume(V, F):
    import numpy as np
    if len(F) == 0: return 0.0
    c = V.mean(0); a, b, d = V[F[:, 0]] - c, V[F[:, 1]] - c, V[F[:, 2]] - c
    return float(np.einsum("ij,ij->i", a, np.cross(b, d)).sum() / 6)

def parity(V, F, P, seed=3):
    """inside by the parity of the crossings of a ray (the majority of three directions): needs no orientation, so it judges files with flipped triangles.
    The triangles are sorted into a grid across the ray"""
    import numpy as np
    rng = np.random.default_rng(seed); votes = np.zeros(len(P), int); c = V[F].reshape(-1, 3).mean(0)
    for _ in range(3):
        R = np.linalg.qr(rng.normal(size=(3, 3)))[0]; T = (V[F] - c) @ R; Q = (P - c) @ R      # the ray runs along the third axis
        lo, hi = T[:, :, :2].min(1), T[:, :, :2].max(1); a, size = lo.min(0), np.maximum(np.ptp(T[:, :, :2].reshape(-1, 2), axis=0), 1e-300); G = min(256, max(1, int(len(F) ** 0.5)))
        while True:
            u, v = np.clip(((lo - a) / size * G).astype(int), 0, G - 1), np.clip(((hi - a) / size * G).astype(int), 0, G - 1); n = (v - u + 1).prod(1)
            if G == 1 or n.sum() <= 2e7: break
            G //= 2
        k = np.repeat(np.arange(len(F)), n); m = np.arange(len(k)) - np.repeat(np.cumsum(n) - n, n); w = (v - u + 1)[k, 1]
        cell = (u[k, 0] + m // w) * G + u[k, 1] + m % w; s = np.argsort(cell, kind="stable"); cell, k = cell[s], k[s]
        g = np.floor((Q[:, :2] - a) / size * G).astype(int); on = np.flatnonzero(((Q[:, :2] >= a) & (Q[:, :2] <= a + size)).all(1)); g = np.clip(g, 0, G - 1); at = g[on, 0] * G + g[on, 1]; s = np.argsort(at, kind="stable"); on, at = on[s], at[s]
        for x in np.unique(at):
            q = Q[on[np.searchsorted(at, x):np.searchsorted(at, x, "right")]]; ids = on[np.searchsorted(at, x):np.searchsorted(at, x, "right")]; f = T[k[np.searchsorted(cell, x):np.searchsorted(cell, x, "right")]]
            if len(f) == 0: continue
            d = f[None, :, :, :2] - q[:, None, None, :2]; e = np.stack([d[:, :, i, 0] * d[:, :, j, 1] - d[:, :, i, 1] * d[:, :, j, 0] for i, j in ((1, 2), (2, 0), (0, 1))], 2)
            area = e.sum(2); hit = ((e > 0).all(2) | (e < 0).all(2)) & (area != 0); z = (e * f[None, :, :, 2]).sum(2) / np.where(area == 0, 1, area)
            votes[ids] += (hit & (z > q[:, 2:])).sum(1) & 1
    return votes >= 2

def stacked(V, F, edge, tri):
    """the triangles that lie on another one with the same edge (same side of the edge, same plane within 0.1 degrees) and face the same way: a sheet that is there
    several times. edge, tri: for the sides 01, 12, 20 of the triangles in turn, the number of the edge and of the triangle"""
    import numpy as np
    T = V[F]; n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); size = np.linalg.norm(n, axis=1)
    n = n / np.where(size == 0, 1, size)[:, None]; k = np.arange(len(tri)) % 3; a, b, c = (T[tri, (k + i) % 3] for i in range(3)); e = b - a
    side = np.cross(n[tri], e); side /= np.maximum(np.linalg.norm(side, axis=1), 1e-300)[:, None]      # in the triangle, across the edge, to its third corner
    s = np.argsort(edge, kind="stable"); x = edge[s]; out = np.zeros(len(F), bool); i = np.arange(len(s)); step = 1; near = np.cos(np.radians(0.1))
    while True:
        i = i[i + step < len(s)]; i = i[x[i] == x[i + step]]
        if len(i) == 0: return out
        p, q = s[i], s[i + step]; hit = ((side[p] * side[q]).sum(1) > near) & ((n[tri[p]] * n[tri[q]]).sum(1) > near)
        out[tri[p[hit]]] = True; out[tri[q[hit]]] = True; step += 1

def mixed_parts(V, F):
    """the closed parts whose triangles are not oriented alike, as masks of triangles, and the mask of all of them. Corners at the same position are one vertex,
    a triangle with two equal corners is in no part. Closed: every edge has an even number of triangles; mixed: they do not run through some edge equally often in both directions.
    A part with a sheet that is there several times (see stacked) is not one of them: parity would cancel the sheet"""
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    none = np.zeros(len(F), bool)
    if len(F) == 0: return [], none
    W = np.unique(V + 0.0, axis=0, return_inverse=True)[1].ravel()[F]; keep = np.flatnonzero((W[:, 0] != W[:, 1]) & (W[:, 1] != W[:, 2]) & (W[:, 2] != W[:, 0])); W = W[keep]
    if len(W) == 0: return [], none
    a, b = W.ravel(), W[:, [1, 2, 0]].ravel(); edge = np.unique(np.minimum(a, b) * (int(W.max()) + 1) + np.maximum(a, b), return_inverse=True)[1].ravel(); tri = np.repeat(np.arange(len(W)), 3); m = edge.max() + 1
    odd = np.bincount(edge) % 2 == 1; skew = np.bincount(edge, np.where(a < b, 1, -1)) != 0
    part = connected_components(coo_matrix((np.ones(len(tri)), (tri, len(W) + edge)), shape=(len(W) + m,) * 2), directed=False)[1]; n = part.max() + 1
    pick = (np.bincount(part[len(W):], skew, n) > 0) & (np.bincount(part[len(W):], odd, n) == 0); out = []
    if not pick.any(): return [], none
    pick = np.flatnonzero(pick & (np.bincount(part[:len(W)], stacked(V, F[keep], edge, tri), n) == 0))
    for x in pick:
        s = none.copy(); s[keep[part[:len(W)] == x]] = True; out.append(s)
    return out, np.any(out, axis=0) if out else none

def own_volume(V, F):
    """the volume measured from the mean of the corners of these triangles: with flipped triangles it depends on that point, so it must not depend on the rest of the file"""
    import numpy as np
    return volume(V[F].reshape(-1, 3), np.arange(3 * len(F)).reshape(-1, 3))

def file_volume(V, F):
    parts, rest = mixed_parts(V, F)
    return volume(V, F) if not parts else volume(V, F[~rest]) + sum(own_volume(V, F[s]) for s in parts)

def solid_number(V, F, P):
    """the winding number at the points, where a closed part with mixed orientation counts by ray parity: 0 or 1, with the sign of its volume; and how many such parts there are"""
    import numpy as np
    parts, rest = mixed_parts(V, F); w = winding(V, F[~rest], P) if parts else winding(V, F, P)
    for s in parts:
        U = V[F[s]].reshape(-1, 3); near = np.flatnonzero(((P >= U.min(0)) & (P <= U.max(0))).all(1))
        w[near] += np.where(parity(V, F[s], P[near]), -1.0 if own_volume(V, F[s]) < 0 else 1.0, 0.0)
    return w, len(parts)

def alike(H, W):
    """the triangles turned so that neighbours over an edge of two triangles run through it in opposite ways (W: H by position)"""
    import collections
    on = collections.defaultdict(list); turn = [None] * len(W)
    for i, t in enumerate(W.tolist()):
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])): on[min(a, b), max(a, b)].append((i, a < b))
    near = [[] for _ in turn]
    for x in on.values():
        if len(x) == 2: (i, p), (j, q) = x; near[i].append((j, p == q)); near[j].append((i, p == q))
    for s in range(len(turn)):
        if turn[s] is not None: continue
        turn[s] = False; todo = [s]
        while todo:
            i = todo.pop()
            for j, x in near[i]:
                if turn[j] is None: turn[j] = turn[i] != x; todo.append(j)
    H = H.copy(); H[turn] = H[turn][:, ::-1]; return H

def one_side(V, F):
    """a file that stores solids with both sides of every triangle (#3729): the winding numbers of the sides cancel, but the file shows a solid. Triangles that are there as often one way
    as the other are taken once, by connected part: closed ones (every edge an even number of times) face away from the ray parity of the part; an open one is taken only if it holds something
    (winding number of one side above 0.7 in at least half of the volume that the sum over its triangles gives; a share of its box would miss thin plates, pair 141). The others stay. Written apart from the library's own reading"""
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    if len(F) == 0: return V, F
    W = np.unique(V + 0.0, axis=0, return_inverse=True)[1].ravel()[F]; S = np.sort(W, 1); good = (S[:, 0] != S[:, 1]) & (S[:, 1] != S[:, 2])
    even = (W == S).all(1) | (W == S[:, [1, 2, 0]]).all(1) | (W == S[:, [2, 0, 1]]).all(1); _, first, inv = np.unique(S, axis=0, return_index=True, return_inverse=True); inv = np.asarray(inv).ravel()
    gone = (np.bincount(inv, np.where(even, 1.0, -1.0)) == 0)[inv] & good
    if not gone.any(): return V, F
    one = np.zeros(len(F), bool); one[first] = True; k = np.flatnonzero(one & gone); G = S[k]; E = np.concatenate([G[:, [0, 1]], G[:, [1, 2]], G[:, [0, 2]]]); tri = np.tile(np.arange(len(k)), 3)
    edge = np.asarray(np.unique(E, axis=0, return_inverse=True)[1]).ravel(); m = edge.max() + 1; part = connected_components(coo_matrix((np.ones(len(tri)), (tri, len(k) + edge)), shape=(len(k) + m,) * 2), directed=False)[1]
    odd = np.bincount(edge) % 2 == 1; opened = np.bincount(part[len(k):], odd) > 0; rng = np.random.default_rng(5); drop = np.zeros(len(F), bool); extra = []
    for x in np.unique(part[:len(k)]):
        own = k[part[:len(k)] == x]; H = F[own]; T = V[H]; n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); size = np.linalg.norm(n, axis=1); lo, hi = T.reshape(-1, 3).min(0), T.reshape(-1, 3).max(0); d = 1e-6 * np.linalg.norm(hi - lo)
        if len(own) < 4 or not (hi - lo > 0).all(): continue
        if not opened[x]:
            inside = parity(V, H, T.mean(1) + d * n / np.where(size == 0, 1, size)[:, None]); H = np.where(inside[:, None], H[:, ::-1], H)
            if abs(own_volume(V, H)) < 1e-9 * size.sum() ** 1.5: continue
            q = T.mean(1) - d * n / np.where(size == 0, 1, size)[:, None] * np.where(inside, -1, 1)[:, None]; q = q[parity(V, H, q)]
        else:
            H = alike(H, W[own]); q = rng.uniform(lo, hi, (2000, 3)); w = winding(V, H, q)
            if (abs(w) > 0.7).mean() * (hi - lo).prod() < 0.5 * abs(own_volume(V, H)) or not (abs(w) > 0.7).any(): continue      # (its volume is really there: a leaf that bends has a volume by the sum only)
            if w[abs(w) > 0.7].mean() < 0: H = H[:, ::-1]
            q = q[abs(w) > 0.7]
        if len(q) and (abs(winding(V, F, q)) > 0.5).mean() > 0.98: continue      # (solid in the file as given: the walls between solids that touch, pair 135)
        drop[np.isin(inv, inv[own])] = True; extra.append(H)
    return (V, np.vstack([F[~drop]] + extra)) if extra else (V, F)

def turned_parts(V, F):
    """a file in which single closed parts are inside out while the file as a whole is not (#3729, a mirrored copy of a foot under a body): these parts are turned. A part counts as one if
    its own volume is negative, no other part lies in it (one that is inside out too may), and more than half of the points in it have a negative winding number in the whole file (in the wall of a hollow space it is
    0). Written apart from the library's own reading: inside is the ray parity of the part, and the points lie between points of its surface and in its box"""
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    if len(F) == 0 or not file_volume(V, F) > 0: return V, F, 0
    W = np.unique(V + 0.0, axis=0, return_inverse=True)[1].ravel()[F]; a, b = W.ravel(), W[:, [1, 2, 0]].ravel(); tri = np.repeat(np.arange(len(W)), 3); use = a != b
    edge = np.unique(np.minimum(a, b) * (int(W.max()) + 1) + np.maximum(a, b), return_inverse=True)[1].ravel(); m = edge.max() + 1; net = np.bincount(edge, np.where(use, np.where(a < b, 1, -1), 0)) != 0
    part = connected_components(coo_matrix((np.ones(len(tri)), (tri, len(W) + edge)), shape=(len(W) + m,) * 2), directed=False)[1]; bad = np.bincount(part[len(W):], net) > 0; part = part[:len(W)]; ids = np.unique(part)
    if len(ids) < 2: return V, F, 0
    rng = np.random.default_rng(23); out = F.copy(); n = 0
    T = V[F]; mid = T.reshape(-1, 3).mean(0); vol = np.bincount(part, np.einsum("ij,ij->i", T[:, 0] - mid, np.cross(T[:, 1] - mid, T[:, 2] - mid)) / 6)
    K = len(part) and part.max() + 1; low, high = np.full((K, 3), np.inf), np.full((K, 3), -np.inf); one = np.zeros((K, 3)); one[part] = T[:, 0]; other = ~((vol[ids] < 0) & ~bad[ids])
    for i in range(3): np.minimum.at(low, part, T[:, i]); np.maximum.at(high, part, T[:, i])
    for x in ids[(vol[ids] < 0) & ~bad[ids]]:
        own = F[part == x]; U = V[own]; lo, hi = U.reshape(-1, 3).min(0), U.reshape(-1, 3).max(0)
        c = np.einsum("nkij,nki->nkj", U[rng.integers(len(own), size=(2000, 2))], rng.dirichlet((1, 1, 1), (2000, 2))); P = np.vstack([c.mean(1), rng.uniform(lo, hi, (2000, 3))]); P = P[parity(V, own, P)]
        if len(P) == 0 or 2 * (winding(V, F, P) < -0.5).sum() <= len(P): continue
        q = one[ids[(ids != x) & other & ((low[ids] >= lo) & (high[ids] <= hi)).all(1)]]
        if len(q) and parity(V, own, q).any(): continue
        out[part == x] = own[:, ::-1]; n += len(own)
    return V, out, n

def read_as(V, F): return turned_parts(*one_side(V, F))[:2]

class Truth:
    """what the two files mean: a point is in the solid where the winding number of the triangles as given is 1 or more (nonzero rule), outside where it is
    0; a mesh whose volume is negative is reversed first. A point whose winding number is not within 0.15 of an integer, or is negative, is not judged:
    the file does not say (a hole near it, flipped triangles in a part with holes). Closed parts with flipped triangles: see solid_number."""
    def __init__(self, A, B, seed=1, points=POINTS):
        import numpy as np
        rng = np.random.default_rng(seed); n = len(A[1]), len(B[1]); A, B = one_side(*A), one_side(*B)
        P, self.info, self.boxes = [], {}, []
        if (len(A[1]), len(B[1])) != n: self.info["doubled"] = [n[0] - len(A[1]), n[1] - len(B[1])]
        (*A, j), (*B, k) = turned_parts(*A), turned_parts(*B)
        if j or k: self.info["turned"] = [j, k]
        for V, F in (A, B):                       # uniform in both boxes, so that each solid gets its points
            U = V[np.unique(F)]; lo, hi = U.min(0), U.max(0); e = 0.02 * (hi - lo).max(); self.boxes.append((lo - e, hi + e))
            P.append(rng.uniform(lo - e, hi + e, (points // 2, 3)))
        self.P = np.vstack(P); inside, sure = [], []
        for n, (V, F) in zip("AB", (A, B)):
            if file_volume(V, F) < 0: F = F[:, ::-1]; self.info["reversed_" + n] = True
            w, k = solid_number(V, F, self.P); r = np.round(w)
            if k: self.info["mixed_" + n] = k
            sure.append((abs(w - r) <= 0.15) & (r >= 0)); inside.append(r >= 1)
            # (the fourth count, asked for by the second reader of #1786: the file has surface, but no judged point is in a solid)
            if not (inside[-1] & sure[-1]).any(): self.info["nothing_" + n] = True
            self.info["unsure_" + n] = round(float((~sure[-1]).mean()), 4); self.info["fill_" + n] = round(float(inside[-1].mean()), 4)
        self.sure = sure[0] & sure[1]; a, b = inside
        self.op = {"Union": a | b, "Intersection": a & b, "Difference": a & ~b}
        self.size = int((self.sure & (a | b)).sum())
        self.info.update(judged=round(float(self.sure.mean()), 4), size=self.size, own={o: int((self.sure & x).sum()) for o, x in self.op.items()})
    def wrong(self, op, V, F):
        """the number of judged points on the wrong side. A result has winding number 1 inside and 0 outside; 2 (a shell inside another) or -1 is wrong"""
        import numpy as np
        return int((self.sure & (np.round(winding(V, F, self.P)) != self.op[op])).sum())
    def outside(self, V, F):
        """vertices where no sample point can be: in neither of the two boxes"""
        import numpy as np
        U = V[np.unique(F)] if len(F) else V[:0]
        return int((~np.any([np.all((U >= lo) & (U <= hi), axis=1) for lo, hi in self.boxes], axis=0)).sum())

class ByVolume:
    """run branch only, beside the judge, which it does not change: the same rule, but the points are uniform in the box where the solid of the operation can be, so the share is a share
    of its volume. The judge takes half of its points from each file's box, so an error in the smaller file weighs more there"""
    def __init__(self, A, B, points=200000):
        import numpy as np
        A, B = read_as(*A), read_as(*B); M = [(V, F[:, ::-1] if file_volume(V, F) < 0 else F) for V, F in (A, B)]; box = [(V[np.unique(F)].min(0), V[np.unique(F)].max(0)) for V, F in M]
        rng = np.random.default_rng(7); self.op = {}; (la, ha), (lb, hb) = box
        for op, lo, hi in (("Union", np.minimum(la, lb), np.maximum(ha, hb)), ("Intersection", np.maximum(la, lb), np.minimum(ha, hb)), ("Difference", la, ha)):
            if not (hi > lo).all(): continue
            P = rng.uniform(lo, hi, (points, 3)); k = [solid_number(V, F, P)[0] for V, F in M]; r = [np.round(x) for x in k]
            sure = (abs(k[0] - r[0]) <= 0.15) & (abs(k[1] - r[1]) <= 0.15); a, b = r[0] != 0, r[1] != 0
            self.op[op] = P, sure, {"Union": a | b, "Intersection": a & b, "Difference": a & ~b}[op]
    def count(self, op, V, F):
        """judged points in the solid, judged points on the wrong side, points on the wrong side that are not judged, all points in the box"""
        import numpy as np
        if op not in self.op: return None
        P, sure, own = self.op[op]; bad = np.round(winding(V, F, P)) != own
        return [int((own & sure).sum()), int((bad & sure).sum()), int((bad & ~sure).sum()), len(P)]

class ByPart:
    """run branch only, beside the judge: every part of the files (triangles connected over edges, by position) by itself. A part decides at a point inside it if the operation gives another
    answer without the part; it is lost if most of the judged points where it decides are wrong in the result. A hollow space is a part that takes solid away. Counted: parts that decide, lost,
    hollow spaces that decide, lost (filled). Nonzero rule: a separate shell that faces inward (-1) is a solid, as in the library"""
    def __init__(self, A, B, points=200, most=400):
        import numpy as np
        A, B = read_as(*A), read_as(*B); M = [(V, F[:, ::-1] if file_volume(V, F) < 0 else F) for V, F in (A, B)]; rng = np.random.default_rng(11); self.parts = []; P, own, src = [], [], []
        ext = max(np.linalg.norm(V.max(0) - V.min(0)) for V, F in M)
        for i, (V, F) in enumerate(M):
            _, w = np.unique(V + 0.0, axis=0, return_inverse=True); w = np.asarray(w).ravel(); G = w[F]
            E = np.sort(np.stack([G[:, [0, 1]], G[:, [1, 2]], G[:, [2, 0]]], 1).reshape(-1, 2), axis=1); _, e = np.unique(E, axis=0, return_inverse=True); e = np.asarray(e).ravel()
            root = np.arange(len(F))
            def find(x):
                while root[x] != x: root[x] = root[root[x]]; x = root[x]
                return x
            first = {}
            for k, x in enumerate(e):
                t = k // 3
                if x in first: root[find(t)] = find(first[x])
                else: first[x] = t
            lab = np.array([find(t) for t in range(len(F))]); ids, n = np.unique(lab, return_counts=True)
            for q in ids[np.argsort(-n)][:most]:
                S = F[lab == q]; U = V[S].reshape(-1, 3); lo, hi = U.min(0), U.max(0)
                if len(S) < 4 or np.linalg.norm(hi - lo) <= 2e-5 * ext: continue
                p = rng.uniform(lo, hi, (points, 3)); T = V[S[rng.integers(len(S), size=(points, 2))]]; r = rng.dirichlet((1, 1, 1), (points, 2)); c = np.einsum("nkij,nki->nkj", T, r); t = rng.uniform(size=(points, 1))
                p = np.vstack([p, c[:, 0] + t * (c[:, 1] - c[:, 0])]); P.append(p); own.append(solid_number(V, S, p)[0]); src.append(i)
        self.P = np.vstack(P) if P else np.zeros((0, 3)); self.own, self.src, self.n = own, src, 2 * points
        self.w = [solid_number(V, F, self.P)[0] if len(self.P) else np.zeros(0) for V, F in M]
    def count(self, op, V, F):
        import numpy as np
        if not len(self.P): return [0, 0, 0, 0]
        R = np.round(winding(V, F, self.P)) != 0; f = {"Union": lambda a, b: a | b, "Intersection": lambda a, b: a & b, "Difference": lambda a, b: a & ~b}[op]; out = [0, 0, 0, 0]
        for k, (o, i) in enumerate(zip(self.own, self.src)):
            s = slice(k * self.n, (k + 1) * self.n); w = [x[s] for x in self.w]; r = [np.round(x) for x in w]; sure = np.all([abs(x - y) <= 0.15 for x, y in zip(w, r)], axis=0) & (abs(o - np.round(o)) <= 0.15) & (np.round(o) != 0)
            a = [y != 0 for y in r]; b = list(a); b[i] = np.round(w[i] - o) != 0; want = f(*a); d = sure & (want != f(*b))
            if d.sum() < 5: continue
            lost = (R[s] != want)[d].mean() > 0.5; hollow = (a[i] < b[i])[d].mean() > 0.5
            out[0] += 1; out[1] += bool(lost); out[2] += bool(hollow); out[3] += bool(hollow and lost)
        return out

# ---- the paths

class BySurface:
    """run branch only, beside the judge: every part of the files as they are (triangles connected at corners, by position), open or closed. In a Union every surface of the files is at the surface of
    the result or in its solid. A part is gone if more than half of its sample points are neither. Counted: parts looked at, gone, their share of the area, and their convex hulls together
    as a share of the volume of the result (what they could enclose at most)"""
    def __init__(self, A, B, points=100, most=2000):
        import numpy as np, scipy.sparse as sp
        from scipy.sparse.csgraph import connected_components
        rng = np.random.default_rng(13); self.parts = []; self.size = max(np.linalg.norm(V[np.unique(F)].max(0) - V[np.unique(F)].min(0)) for V, F in (A, B)); self.area = 0
        for V, F in (A, B):
            _, w = np.unique(V + 0.0, axis=0, return_inverse=True); G = np.asarray(w).ravel()[F]; n = G.max() + 1
            lab = connected_components(sp.coo_matrix((np.ones(2 * len(G)), (np.r_[G[:, 0], G[:, 1]], np.r_[G[:, 1], G[:, 2]])), shape=(n, n)), directed=False)[1][G[:, 0]]
            a = np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1) / 2; self.area += a.sum(); ids, first = np.unique(lab, return_index=True); size = np.bincount(lab, a)
            order = np.argsort(lab, kind="stable"); cut = np.searchsorted(lab[order], np.r_[ids, ids[-1] + 1])
            for k in np.argsort(-size[ids])[:most]:
                T = order[cut[k]:cut[k + 1]]; U = V[np.unique(F[T])]
                if a[T].sum() <= 0 or np.linalg.norm(U.max(0) - U.min(0)) <= 1e-3 * self.size: continue
                t = V[F[T[rng.choice(len(T), points, p=a[T] / a[T].sum())]]]; self.parts.append((np.einsum("nk,nkj->nj", rng.dirichlet((1, 1, 1), points), t), U, a[T].sum()))
    def count(self, op, V, F):
        import igl, numpy as np
        from scipy.spatial import ConvexHull, QhullError
        if op != "Union" or not self.parts or len(F) == 0: return None
        P = np.vstack([p for p, _, _ in self.parts]); d = np.sqrt(np.asarray(igl.point_mesh_squared_distance(P, V, F.astype(np.int64))[0]).ravel()); far = d > 1e-3 * self.size
        far[far] = np.round(winding(V, F, P[far])) == 0; at = 0; gone, area, hull = 0, 0.0, 0.0
        for p, U, a in self.parts:
            g = far[at:at + len(p)].mean(); at += len(p)
            if g <= 0.5: continue
            gone += 1; area += a
            try: hull += ConvexHull(U).volume
            except (QhullError, ValueError): pass       # (flat)
        return [len(self.parts), gone, round(area / self.area, 5), round(hull / max(abs(volume(V, F)), 1e-300), 5)]

def ours(work, path, timeout, tool=None):
    if path in OLD:
        row = ours(work, path[:-4], timeout, os.environ["E2E_TOOL_OLD"])
        for o in OPS:
            f = os.path.join(work, f"{path[:-4]}_{o}.off")
            if os.path.exists(f): os.rename(f, os.path.join(work, f"{path}_{o}.off"))
        for n in "AB":
            f = os.path.join(work, f"{n}_repaired.off")
            if os.path.exists(f): os.remove(f)
        return row
    try:
        q = subprocess.run(["dotnet", tool or TOOL, "run", work, path], capture_output=True, text=True, timeout=timeout)
        return json.loads(q.stdout.strip().splitlines()[-1]) if q.returncode == 0 and q.stdout.strip() else {o: {"status": "crash", "why": q.stderr[-200:]} for o in OPS}
    except subprocess.TimeoutExpired:
        return {o: {"status": "timeout"} for o in OPS}

MANIFOLD = r'''
import sys, json, time, os
sys.path.insert(0, sys.argv[3])
import numpy as np, manifold3d as m3, end_to_end as e
work, src, name = sys.argv[1], sys.argv[2], sys.argv[4]
row, M = {}, []
t = time.time()
for n in "AB":
    V, F = e.read_off(os.path.join(work, src % n))
    mesh = m3.Mesh64(vert_properties=V, tri_verts=F.astype(np.uint64)); mesh.merge()
    try: m = m3.Manifold(mesh)
    except m3.ManifoldError as x: row["input_" + n] = str(x); M = None; break      # (manifold3d 3.x raises for an input it refuses)
    row["input_" + n] = str(m.status()); M.append(m)
load_ms = (time.time() - t) * 1000
ok = M is not None and all(m.status() == m3.Error.NoError and not m.is_empty() for m in M)
for op in e.OPS:
    if not ok: row[op] = {"status": "refused", "why": "input"}; continue
    t = time.time()
    r = M[0] + M[1] if op == "Union" else M[0] ^ M[1] if op == "Intersection" else M[0] - M[1]
    g = r.to_mesh64(); row[op] = {"status": "ok" if r.status() == m3.Error.NoError else "refused", "clean": True, "ms": round((time.time() - t) * 1000 + load_ms / 3)}
    V, F = np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts)
    with open(os.path.join(work, name + "_" + op + ".off"), "w") as f:
        f.write("OFF\n%d %d 0\n" % (len(V), len(F))); f.writelines("%r %r %r\n" % tuple(map(float, v)) for v in V); f.writelines("3 %d %d %d\n" % tuple(t) for t in F)
print(json.dumps(row))
'''

def manifold(work, name, src, timeout):
    try:
        q = subprocess.run([sys.executable, "-c", MANIFOLD, work, src, HERE, name], capture_output=True, text=True, timeout=timeout)
        return json.loads(q.stdout.strip().splitlines()[-1]) if q.returncode == 0 else {o: {"status": "crash", "why": q.stderr[-200:]} for o in OPS}
    except subprocess.TimeoutExpired:
        return {o: {"status": "timeout"} for o in OPS}

def meshfix(work, binary, timeout):
    t = time.time(); r = {}
    for n in "AB":
        try: subprocess.run([binary, os.path.join(work, n + ".off"), os.path.join(work, n + "_fixed.off")], capture_output=True, timeout=timeout)
        except subprocess.TimeoutExpired: return {o: {"status": "timeout"} for o in OPS}
        if not os.path.exists(os.path.join(work, n + "_fixed.off")): return {o: {"status": "refused", "why": "meshfix"} for o in OPS}
    ms = round((time.time() - t) * 1000)
    r = manifold(work, "meshfix_manifold", "%s_fixed.off", timeout); r["repair_ms"] = ms
    return r

def measure(work, truth, paths, timeout):
    """both judges on every result file <path>_<operation>.off: the points on the wrong side, and the checks for a valid solid"""
    files = [os.path.join(work, f"{x}_{o}.off") for x in paths for o in OPS if paths[x].get(o, {}).get("status") == "ok" and os.path.exists(os.path.join(work, f"{x}_{o}.off"))]      # (a killed process leaves half a file)
    chk = {}
    if files:
        try:
            q = subprocess.run(["dotnet", TOOL, "check"] + files, capture_output=True, text=True, timeout=2 * timeout)
            chk = {j["file"]: j for j in map(json.loads, q.stdout.strip().splitlines())}
        except subprocess.TimeoutExpired: pass
    try: dense = ByVolume(read_off(os.path.join(work, "A.off")), read_off(os.path.join(work, "B.off"))) if files else None
    except FileNotFoundError: dense = None
    except Exception as e: dense = None; print("by volume: not measured", repr(e)[:200])
    try: part = ByPart(read_off(os.path.join(work, "A.off")), read_off(os.path.join(work, "B.off"))) if files else None
    except FileNotFoundError: part = None
    except Exception as e: part = None; print("by part: not measured", repr(e)[:200])
    try: skin = BySurface(read_off(os.path.join(work, "A.off")), read_off(os.path.join(work, "B.off"))) if files else None
    except FileNotFoundError: skin = None
    except Exception as e: skin = None; print("by surface: not measured", repr(e)[:200])
    for f in files:
        n = os.path.basename(f)[:-4]; x, o = n.rsplit("_", 1)
        r = paths[x][o]; V, F = read_off(f); r["tris"] = len(F)
        r["bad"] = truth.wrong(o, V, F); r["wrong"] = round(r["bad"] / max(truth.size, 1), 5); r["outside"] = truth.outside(V, F)
        if dense: r["by_volume"] = dense.count(o, V, F)
        if part: r["by_part"] = part.count(o, V, F)
        if skin: r["by_surface"] = skin.count(o, V, F)
        if n in chk: r["defects"] = chk[n]["defects"]
        if "crossing" in chk.get(n, {}): r["crossing"] = chk[n]["crossing"]

def case(A, B, pose, q, t, timeout, fix):
    """one pair in one pose: every path, every operation, judged"""
    work = tempfile.mkdtemp(prefix="e2e")
    try:
        row = {"pose": pose}
        p = subprocess.run(["dotnet", TOOL, "prepare", A, B, work, pose] + [repr(x) for x in q + t], capture_output=True, text=True, timeout=timeout)
        if p.returncode or not p.stdout.strip(): row["prepare"] = "crash " + p.stderr[-200:]; return row
        row["prepare"] = json.loads(p.stdout.strip().splitlines()[-1])
        if "read" in row["prepare"]: return row
        truth = Truth(read_off(os.path.join(work, "A.off")), read_off(os.path.join(work, "B.off"))); row["truth"] = truth.info
        paths = {x: ours(work, x, timeout) for x in OURS if not ONLY or x in ONLY}
        if not ONLY: paths["manifold"] = manifold(work, "manifold", "%s.off", timeout)
        if fix and not ONLY: paths["meshfix_manifold"] = meshfix(work, fix, timeout)
        if ONLY: pass      # (E2E_PATHS=truth: no path at all, only what the files mean)
        elif os.path.exists(os.path.join(work, "A_repaired.off")): paths["repair_manifold"] = manifold(work, "repair_manifold", "%s_repaired.off", timeout)
        else: paths["repair_manifold"] = {o: {"status": paths["repair"].get(o, {}).get("status", "refused"), "why": "repair"} for o in OPS}
        measure(work, truth, paths, timeout)
        row["paths"] = paths
        return row
    finally:
        shutil.rmtree(work, ignore_errors=True)

def judged(t): return t is not None and t.get("judged", 0) >= SURE and t.get("size", 0) >= SIZE

def wrong_solid(r, t, limit):
    """None: not measured. Older rows hold the share of A u B instead of the number of points"""
    bad = r.get("bad", round(r["wrong"] * t["size"]) if "wrong" in r else None)
    if bad is None: return None
    return r.get("outside", 0) > 0 or (bad >= LEAST and bad > limit * t["own"][r["op"]])

def verdict(r, t, op, limit=WRONG):
    """r: the result of a path, t: Truth.info of the pair.
    not judged: the files do not say what the solids are; right: an answer the caller can use; refused: the path says no; flagged: a result that its own flag
    calls not clean; silent: reported as good, and it is the wrong solid or not a valid solid (open, non-manifold, crossing itself; tiny triangles alone are
    not counted, and neither is a solid that only touches itself along an edge or at a vertex, see touching); unmeasured: an answer without a measurement"""
    if not judged(t): return "not judged"
    st = r.get("status")
    if st != "ok": return st if st in FAILED else "crash"
    d, w = r.get("defects"), wrong_solid({**r, "op": op}, t, limit)
    if w is None or d is None or d == "not checked": return "unmeasured"
    bad = "wrong solid" if w else ""
    if not bad and d not in ("", "empty"):
        rest = [x for x in d.replace(";", ",").split(",") if x.strip() and "degenerate" not in x and not (r.get("crossing") == 0 and "self-intersections" in x)]
        if rest: bad = "invalid"
    if not bad: return "right"
    return ("silent: " if r.get("clean", True) else "flagged: ") + bad

def verdicts(row, path, limit=WRONG):
    """of the three operations. A row without paths (a file that cannot be read, a crash of the preparation, an error here) is a failure of every path.
    path "pipeline, then repair": the pipeline, and where it refuses the repaired files"""
    if "paths" not in row: return ["not judged" if "truth" in row and not judged(row["truth"]) else "no row"] * len(OPS)
    if path == BOTH:
        a, b = row["paths"].get("pipeline", {}), row["paths"].get("repair", {})
        return [verdict((b if a.get(o, {}).get("status", "crash") in FAILED else a).get(o, {}), row["truth"], o, limit) for o in OPS]
    return [verdict(row["paths"].get(path, {}).get(o, {}), row["truth"], o, limit) for o in OPS]

BOTH = "pipeline, then repair"

def touching(r): return r.get("crossing") == 0

def doubted(r):
    """right by both judges, but the path itself calls its result not clean: a caller who asks for the flag, as the README of the library does, throws it away"""
    return not r.get("clean", True)

def run(d, cases, out, timeout, fix):
    done = {(r["pair"], r["pose"]) for r in load(out)} if os.path.exists(out) else set()
    names = {f.split(".")[0]: os.path.join(d, "meshes", f) for f in os.listdir(os.path.join(d, "meshes"))}
    with open(out, "a") as w:
        for c in load(cases):
            for pose in POSES:
                if (c["pair"], pose) in done: continue
                t0 = time.time()
                try: r = case(names[c["a"]], names[c["b"]], pose, c["q"], c["t"], timeout, fix)
                except Exception as e: r = {"pose": pose, "error": repr(e)[:300]}
                r.update({k: c[k] for k in ("pair", "a", "b", "faces", "classes", "source") if k in c}); r["case_s"] = round(time.time() - t0, 1)
                s = json.dumps(r); w.write(s + "\n"); w.flush(); print("row| " + s, flush=True)

def trace(d, ids, points=4000):
    """models alone: the winding numbers of the file, the solid by winding and by parity, and what the repair in some settings makes of them"""
    import numpy as np
    files = tp.file_list(d)
    for k in ids:
        f = os.path.join(d, "meshes", os.path.basename(files[k])); tp.fetch_file(f"{tp.BASE}/resolve/main/{files[k]}", f)
        w = tempfile.mkdtemp(prefix="trace"); print("trace|", k, flush=True)
        q = subprocess.run(["dotnet", TOOL, "trace", f, w], capture_output=True, text=True); print(q.stdout, q.stderr[-500:])
        V, F = read_off(os.path.join(w, "in.off")); lo, hi = V.min(0), V.max(0); P = np.random.default_rng(1).uniform(lo, hi, (points, 3))
        g = winding(V, F, P); par = parity(V, F, P); r = np.round(g)
        print("winding histogram", dict(Counter(np.round(g, 1).tolist()).most_common(12)), "solid by winding", round(float((r >= 1).mean()), 4), "by |winding|", round(float((abs(r) >= 1).mean()), 4), "by parity", round(float(par.mean()), 4))
        for n in ("default", "raw_reference", "check_inside_out", "no_pass_through", "no_exact"):
            if os.path.exists(os.path.join(w, n + ".off")):
                x = np.round(winding(*read_off(os.path.join(w, n + ".off")), P)) >= 1
                print(n, "solid", round(float(x.mean()), 4), "differs from winding", round(float((x != (r >= 1)).mean()), 4), "from parity", round(float((x != par).mean()), 4))
        shutil.rmtree(w, ignore_errors=True)

# ---- canary: cases with a known answer

def distinct(V, F):
    """the triangles of a mesh as a set: the positions of the corners in single precision, in any order; without those of no area"""
    import numpy as np
    C = V.astype(np.float32).astype(float) + 0.0; T = C[F]; area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1) / 2
    return {tuple(sorted(map(tuple, t.tolist()))): x for t, x in zip(T, area) if x > 0}

def read_glb(p):
    """the second reader for glTF, which libigl does not read: trimesh (MIT) with the node transforms applied; a mirroring node turns the winding (glTF 2.0, 3.7.4)"""
    import numpy as np, trimesh
    s = trimesh.load(p, force="scene", process=False); V, F, n = [], [], 0
    for node in s.graph.nodes_geometry:
        M, name = s.graph[node]; g = s.geometry[name]
        if not isinstance(g, trimesh.Trimesh): continue      # (points and lines)
        V.append(g.vertices @ M[:3, :3].T + M[:3, 3]); F.append((g.faces[:, ::-1] if np.linalg.det(M[:3, :3]) < 0 else g.faces) + n); n += len(g.vertices)
    return (np.concatenate(V), np.concatenate(F)) if F else (np.zeros((0, 3)), np.zeros((0, 3), int))

def oriented(V, F, W, G, tol=1e-6):
    """the triangles of (V, F) and (W, G) as sets with their winding, and their areas; positions closer than tol times the size of (V, F) are one (two
    readers need not round a transformed vertex the same way); without the triangles of no area"""
    import numpy as np
    from scipy.spatial import cKDTree
    P = np.concatenate([V, W]); eps = tol * float(np.linalg.norm(np.ptp(V, axis=0))) if len(V) else 0.0
    U, back = np.unique(P, axis=0, return_inverse=True)
    pairs = cKDTree(U).query_pairs(eps, output_type="ndarray")
    rep = np.arange(len(U))
    for a, b in pairs[np.lexsort((pairs[:, 1], pairs[:, 0]))]: rep[b] = min(rep[b], rep[a])
    ids = rep[back.reshape(-1)]
    def triangles(X, H, offset):
        area = np.linalg.norm(np.cross(X[H[:, 1]] - X[H[:, 0]], X[H[:, 2]] - X[H[:, 0]]), axis=1) / 2
        T = ids[H + offset]
        return {min((a, b, c), (b, c, a), (c, a, b)): x for (a, b, c), x in zip(T.tolist(), area) if x > 0 and a != b != c != a}
    return triangles(V, F, 0), triangles(W, G, len(V))

def import_check(d, cases):
    """(run branch only) walls that run inward (or outward in a file inside out) and lie in several bodies together: which files have one, and what the rule for them changes"""
    names = {f.split(".")[0]: os.path.join(d, "meshes", f) for f in os.listdir(os.path.join(d, "meshes"))}
    n = Counter(); t0 = time.time()
    def one(k, f):
        w = tempfile.mkdtemp(prefix="read"); r = {"id": k}
        try:
            q = subprocess.run(["dotnet", TOOL, "read", f, os.path.join(w, "o.off")], capture_output=True, text=True, timeout=400); r.update(json.loads(q.stdout.strip().splitlines()[-1]))
        except Exception as e: r["error"] = repr(e)[:200]
        shutil.rmtree(w, ignore_errors=True); return r
    # canary: two blocks that touch with a hollow across the joint, and the same with the hollow in one block
    c = tempfile.mkdtemp(prefix="canary")
    for name, lo, hi, want in (("across", (-0.7, -0.6, -0.6), (0.7, 0.6, 0.6), 1), ("inside", (-0.9, -0.6, -0.6), (-0.2, 0.6, 0.6), 0)):
        V, F = [], []
        hv, hf = box(lo, hi)
        for v, f in (box((-1, -1, -1), (0, 1, 1)), box((0, -1, -1), (1, 1, 1)), (hv, [t[::-1] for t in hf])): F += [[i + len(V) for i in t] for t in f]; V += v
        write_off(os.path.join(c, name + ".off"), V, F); r = one(name, os.path.join(c, name + ".off")); print("canary| " + json.dumps(r), flush=True)
        if r.get("across", {}).get("walls") != want: sys.exit("canary failed")
    with tp.ThreadPoolExecutor(4) as ex:
        for r in ex.map(lambda k: one(k, names[k]), sorted({r[x] for r in load(cases) for x in "ab"})):
            a = r.get("across") or {}
            n["files"] += 1; n["error"] += "error" in r; n["several parts"] += a.get("comps", 0) > 1; n["a part that runs inward"] += a.get("inward", 0) > 0 and a.get("comps", 0) > 1; n["wall across"] += a.get("walls", 0) > 0
            if a.get("walls") or "error" in r: print("across| " + json.dumps(r), flush=True)
    print("census:", dict(n), round(time.time() - t0), "s")

def box(lo, hi):
    import itertools
    V = [[(lo, hi)[i][k] for k, i in enumerate(p)] for p in itertools.product((0, 1), repeat=3)]
    F = [[0,1,3],[0,3,2],[4,6,7],[4,7,5],[0,4,5],[0,5,1],[2,3,7],[2,7,6],[0,2,6],[0,6,4],[1,5,7],[1,7,3]]
    return V, F

def write_off(p, V, F):
    with open(p, "w") as f:
        f.write(f"OFF\n{len(V)} {len(F)} 0\n" + "".join("%r %r %r\n" % tuple(map(float, v)) for v in V) + "".join("3 %d %d %d\n" % tuple(t) for t in F))

def canary_judge(d, join, cube):
    """planted results with a known verdict, through the same code as the real ones (measure, verdict)"""
    import numpy as np
    flip = lambda m: (m[0], [t[::-1] for t in m[1]])
    empty = ([], []); small = box((0.25, 0.25, 0.25), (0.75, 0.75, 0.75)); far = box((3, 3, 3), (3.1, 3.1, 3.1)); edge = join(cube, box((1, 1, 0), (2, 2, 1)))
    fan = (cube[0] + [[0.5, 0.5, 1], [0.5, 0.505, 1]], cube[1][:-1] + [[1, 7, 8], [7, 9, 8], [7, 3, 9], [3, 1, 9], [1, 8, 9]])     # the cube with a sliver in its top face
    sliver = (fan[0], fan[1][:-1])      # the same with the sliver open
    halves = join(box((0, 0, 0), (0.502, 1, 1)), box((0.498, 0, 0), (1, 1, 1)))        # winding number 2 in 0.4 %: the solid is right, its shells cross
    corner = box((0.93, 0.93, 0), (1.93, 1.93, 1)); thin = box((0.93, 0.93, 0), (1, 1, 1))      # an intersection of 0.25 % of the union
    half = (cube[0], cube[1][::2])
    turn = lambda m, *k: (m[0], [t[::-1] if i in k else t for i, t in enumerate(m[1])])      # closed, some triangles flipped: the solid is that of m
    side = box((2, 0, 0), (3, 1, 1)); mix = turn(cube, 0, 5, 9); hollow = join(mix, flip(small)); soup = ([mix[0][i] for f in mix[1] for i in f], [[3 * i, 3 * i + 1, 3 * i + 2] for i in range(12)]); holed = (cube[0], turn(cube, 0, 5, 9)[1][:-1])
    lid = cube[1][:-2]; other = [t for a, b in zip(lid[::2], lid[1::2]) for t in ([a[0], a[1], b[2]], [a[1], a[2], b[2]])]      # a cube without its lid, and the same cut along the other diagonals
    away = box((6, 0, 0), (7, 1, 1)); cave = join(cube, turn(flip(small), 0, 1), away)      # measured from the middle of the file the volume of the cavity has the wrong sign
    pull = join(cube, turn(away, 2, 3)); lap = join(mix, turn(box((0.5, 0, 0), (1.5, 1, 1)), 1, 6))      # the same for a whole file; two parts that overlap
    c = 0.5 ** 0.5; over = join(cube, ([[c * (x - y), c * (x + y), z] for x, y, z in cube[0]], cube[1])); inner = box((0.2, 0.6, 0.25), (0.3, 0.75, 0.75))      # one part, oriented alike, that overlaps itself: 2 is inside
    both = lambda m: (m[0] + m[0], m[1] + [[i + len(m[0]) for i in t[::-1]] for t in m[1]]); leaf = both((cube[0], cube[1][:2])); pan = both((cube[0], cube[1][:-2]))      # (#3729: solids and a leaf stored with both sides)
    tilt = lambda m: ([[0.6 * x - 0.8 * z, y, 0.8 * x + 0.6 * z] for x, y, z in m[0]], m[1]); slab = tilt(box((3, 0, 0), (6, 3, 0.03))); slit = (slab[0] + [[(slab[0][slab[1][0][0]][i] + slab[0][slab[1][0][1]][i]) / 2 for i in range(3)]], slab[1])
    a, b, c = slab[1][0]; slit = (slit[0], [[a, 8, c]] + slab[1][1:])      # (half of one large triangle is open)
    doubles = [(join(cube, both(slit)), small, "Union", join(cube, slab), True, "right"), (both(cube), small, "Union", cube, True, "right"), (both(cube), small, "Union", small, True, "silent: wrong solid"), (both(cube), small, "Intersection", small, True, "right"), (both(cube), small, "Intersection", empty, True, "silent: wrong solid"),
        (join(side, both(cube)), small, "Union", side, True, "silent: wrong solid"), (join(side, both(cube)), small, "Union", join(side, cube), True, "right"), (join(side, leaf), small, "Union", join(side, small), True, "right"), (join(side, pan), small, "Union", side, True, "not judged")]
    foot = box((0.6, 0.6, 0.6), (1.6, 1, 1)); stand = join(cube, flip(foot)); near = box((1.4, 0.5, 0.5), (2, 1.1, 1.1)); body = join(box((0, 0, 0), (1, 1, 0.6)), box((0, 0, 0.6), (1, 0.6, 1)), box((0, 0.6, 0.6), (0.6, 1, 1))); lone = box((2, 0, 0), (2.8, 1, 1))      # (#3729: one part inside out)
    far2, in2 = box((3, 0, 0), (3.8, 0.8, 0.8)), box((3.05, 0.05, 0.05), (3.75, 0.75, 0.75))
    turned = [(join(cube, flip(lone)), small, "Union", join(cube, lone), True, "right"), (join(cube, flip(lone)), small, "Union", cube, True, "silent: wrong solid"), (stand, near, "Union", join(body, near), True, "silent: wrong solid"),
        (stand, near, "Intersection", box((1.4, 0.6, 0.6), (1.6, 1, 1)), True, "right"), (stand, near, "Intersection", empty, True, "silent: wrong solid"), (stand, far, "Difference", body, True, "silent: wrong solid"),
        (join(cube, flip(small)), side, "Union", join(cube, flip(small), side), True, "right"), (join(cube, flip(small)), side, "Union", join(cube, side), True, "silent: wrong solid"),
        # two inside-out boxes in each other: both are solid
        (join(cube, flip(join(far2, in2))), small, "Union", join(cube, far2), True, "right"), (join(cube, flip(join(far2, in2))), small, "Union", join(cube, far2, flip(in2)), True, "silent: wrong solid")]
    plants = doubles + turned + [      # A, B, operation, the result, its own flag, the verdict
        (cube, small, "Union", cube, True, "right"), (cube, small, "Union", cube, False, "right"), (cube, small, "Intersection", small, True, "right"),
        (cube, small, "Difference", join(cube, flip(small)), True, "right"), (cube, small, "Difference", cube, True, "silent: wrong solid"),
        (cube, small, "Difference", cube, False, "flagged: wrong solid"), (cube, small, "Intersection", empty, True, "silent: wrong solid"),
        (cube, small, "Union", flip(cube), True, "silent: wrong solid"), (cube, small, "Union", join(cube, small), True, "silent: wrong solid"),
        (cube, small, "Union", join(cube, far), True, "silent: wrong solid"), (cube, small, "Union", None, True, "unmeasured"),
        (cube, small, "Union", sliver, True, "silent: invalid"), (cube, small, "Union", sliver, False, "flagged: invalid"), (cube, small, "Union", halves, True, "silent: invalid"),
        (edge, small, "Union", edge, True, "right"), (flip(cube), small, "Union", cube, True, "right"),
        (cube, corner, "Intersection", thin, True, "right"), (cube, corner, "Intersection", empty, True, "silent: wrong solid"),
        (cube, corner, "Intersection", box((0.93, 0, 0), (1, 0.07, 1)), True, "silent: wrong solid"), (cube, far, "Intersection", empty, True, "right"),
        (cube, corner, "Union", cube, True, "silent: wrong solid"), (half, small, "Union", cube, True, "not judged"), (half, half, "Union", empty, True, "not judged"),
        (mix, small, "Union", cube, True, "right"), (mix, small, "Union", small, True, "silent: wrong solid"), (mix, small, "Difference", join(cube, flip(small)), True, "right"),
        (join(mix, side), small, "Union", join(cube, side), True, "right"), (join(mix, side), small, "Union", side, True, "silent: wrong solid"),
        (hollow, side, "Union", join(cube, flip(small), side), True, "right"), (hollow, side, "Union", join(cube, side), True, "silent: wrong solid"),
        (join(cube, turn(small, *range(3, 12))), side, "Union", join(cube, flip(small), side), True, "right"), (holed, small, "Union", cube, True, "not judged"),
        (soup, small, "Union", cube, True, "right"), ((mix[0], mix[1] + [[0, 0, 1]]), small, "Union", cube, True, "right"), (turn(edge, 0, 5, 9, 14), small, "Union", edge, True, "right"),
        (join(mix, turn(side, 1, 2, 7)), small, "Union", join(cube, side), True, "right"), (join(cube, box((0, 0, 0), (0.5, 0.6, 1))), small, "Union", cube, True, "right"),
        ((cube[0], lid * 2), small, "Union", small, True, "not judged"), ((cube[0], lid + other), small, "Union", small, True, "not judged"), ((cube[0], lid + [t[::-1] for t in lid]), small, "Union", small, True, "not judged"),
        (cave, away, "Union", join(cube, flip(small), away), True, "right"), (cave, away, "Union", join(cube, away), True, "silent: wrong solid"),
        (pull, small, "Union", join(cube, away), True, "right"), ((mix[0], mix[1] + [[0, 1, 7], [7, 1, 0]]), small, "Union", cube, True, "right"),
        ((mix[0], mix[1] + [[0, 1, 7], [7, 1, 0]] * 2), small, "Union", cube, True, "not judged"),
        ((mix[0] + [[0.9, 0.87, 1]], mix[1] + [[0, 1, 7], [7, 1, 0], [0, 1, 8], [8, 1, 0]]), small, "Union", cube, True, "right"),      # one degree between two sheets is no repetition
        (join(mix, (box((1.2, 0, 0), (1.25, 0.05, 0.05))[0], lid * 2)), small, "Union", cube, True, "right"), ((cube[0], lid + [[0, 0, 1]] + lid), small, "Union", small, True, "not judged"),
        (lap, small, "Union", box((0, 0, 0), (1.5, 1, 1)), True, "right"), (over, inner, "Intersection", inner, True, "right")]
    bad = [] if len(one_side(*map(np.array, both(slit)))[1]) == len(slit[1]) and len(one_side(*map(np.array, leaf))[1]) == len(leaf[1]) else ["thin plate or leaf"]
    for i, (A, B, op, m, clean, want) in enumerate(plants):
        T = Truth(*(tuple(map(np.array, x)) for x in (A, B))); p = {"plant": {op: {"status": "ok", "clean": clean}}}; f = os.path.join(d, f"plant_{op}.off")
        if os.path.exists(f): os.remove(f)
        if m is not None: write_off(f, *m)
        measure(d, T, p, 120); r = p["plant"][op]; got = verdict(r, T.info, op)
        if got != want or (got == "right" and doubted(r) == clean): bad.append(f"plant {i} {op}: {got}, not {want} {r} {T.info}")
    print("canary plants", len(plants), "wrong", len(bad))
    t = {"judged": 1.0, "size": 10000, "own": {o: 5000 for o in OPS}}; ok = {"status": "ok", "clean": True, "defects": ""}
    if [verdict({**ok, "bad": n}, {**t, "own": {"Union": 100}}, "Union") for n in (LEAST - 1, LEAST)] != ["right", "silent: wrong solid"]: bad.append("least number of points")
    for r, limit, want in (({**ok, "bad": 100}, WRONG, "silent: wrong solid"), ({**ok, "bad": 50}, WRONG, "right"), ({**ok, "bad": 50}, 0.005, "silent: wrong solid"), ({**ok, "wrong": 0.02}, WRONG, "silent: wrong solid"),
                           ({**ok, "wrong": 0.0}, WRONG, "right"), (ok, WRONG, "unmeasured"), ({"status": "ok", "clean": True, "bad": 0}, WRONG, "unmeasured"), ({**ok, "bad": 0, "defects": "not checked"}, WRONG, "unmeasured"),
                           ({}, WRONG, "crash"), ({"status": "timeout"}, WRONG, "timeout"), ({"status": "refused"}, WRONG, "refused")):
        if verdict(r, t, "Union", limit) != want: bad.append(f"verdict {r}: {verdict(r, t, 'Union', limit)}, not {want}")
    return bad

def canary_summary(d):
    """rows that failed stay in the denominator, pairs that cannot be judged do not count as right"""
    t = {"judged": 0.9, "size": 5000, "own": {o: 2500 for o in OPS}}; good = {"status": "ok", "clean": True, "bad": 0, "defects": ""}; no = {"status": "refused"}
    row = lambda n, truth, a, b, pose="random": {"pair": n, "pose": pose, "classes": [[], []], "prepare": {}, "truth": truth, "paths": {"pipeline": {o: a for o in OPS}, "repair": {o: b for o in OPS}}}
    rows = [row(0, t, good, good), row(1, t, no, good), row(2, t, {**good, "bad": 900}, good), row(3, {**t, "judged": 0.5}, good, good), row(4, t, good, good), row(4, {**t, "size": 10}, good, good, "flush"),
            row(5, t, good, {**good, "clean": False}), row(6, t, no, {**good, "clean": False})]
    rows += [{"pair": 7, "pose": "random", "classes": [[], []], "error": "x"}, {"pair": 8, "pose": "random", "classes": [[], []], "prepare": {"read": "A"}}, {"pair": 9, "pose": "random", "classes": [[], []], "prepare": "crash"}]
    got = {p: pair_counts(rows, p) for p in ("pipeline", "repair", BOTH)}
    want = {"pipeline": (10, 8, 2, 2, 1, 2), "repair": (10, 8, 5, 3, 0, 2), BOTH: (10, 8, 4, 3, 1, 2)}
    print("canary summary", got)
    return [f"summary {p}: {got[p]}, not {want[p]}" for p in want if got[p] != want[p]]

def canary(fix=None):
    import numpy as np
    d = tempfile.mkdtemp(prefix="canary"); bad = []
    def join(*ms):
        V, F = [], []
        for v, f in ms: F += [[i + len(V) for i in t] for t in f]; V += v
        return V, F
    clean = box((0, 0, 0), (1, 1, 1))
    two = join(box((0, 0, 0), (1, 1, 1)), box((0.5, 0.2, 0.2), (1.6, 0.8, 0.8)))         # two overlapping shells in one file
    hole = (clean[0], clean[1][1:])                                                       # one triangle missing
    inv = (clean[0], [t[::-1] for t in clean[1]])                                         # inside-out
    for n, m in (("clean", clean), ("two", two), ("hole", hole), ("inv", inv)): write_off(os.path.join(d, n + ".off"), *m)
    q, t = [0.1, 0.2, 0.3, math.sqrt(1 - 0.14)], [0.21, 0.13, 0.17]
    for n in ("clean", "two", "hole", "inv"):
        for pose in POSES:
            r = case(os.path.join(d, n + ".off"), os.path.join(d, "clean.off"), pose, q, t, 120, fix)
            v = {p: verdicts(r, p) for p in r["paths"]}
            if r["truth"]["judged"] < (0.85 if n == "hole" else 0.95): bad.append(f"{n} {pose}: only {r['truth']['judged']} judged")
            print("canary", n, pose, json.dumps(v), json.dumps(r["truth"]))
            for p in r["paths"]:
                why = r["paths"][p][OPS[0]].get("why", "")
                if "crash" in v[p]: print("canary crash", p, why)
            if v["repair"] != ["right"] * 3: bad.append(f"{n} {pose}: repair {v['repair']}")
            for p in ("pipeline_refusal", "pipeline_strict", "pipeline_exactmarked"):
                if v.get(p, ["right"] * 3) != ["right"] * 3: bad.append(f"{n} {pose}: {p} {v[p]}")
            if n == "clean" and any(x != ["right"] * 3 for x in v.values()): bad.append(f"clean {pose}: {v}")
    # (run branch only) a block with a notch that has its own walls and over it the faces of the block: the repair fills a part of it, says so, and the default refuses
    w, V, F = ([0, 2.5, 4], [0, 2.5, 4], [0, 1.5, 3]), [[x, y, z] for x in (0, 2.5, 4) for y in (0, 2.5, 4) for z in (0, 1.5, 3)], []
    for c in [(i, j, k) for i in (0, 1) for j in (0, 1) for k in (0, 1)]:
        for ax in range(3):
            for side in (0, 1):
                n = list(c); n[ax] += 2 * side - 1; out = not 0 <= n[ax] <= 1
                if c == (1, 1, 1) and not out or not out and tuple(n) != (1, 1, 1): continue
                a = list(c); a[ax] += side; u, v = (ax + 1) % 3, (ax + 2) % 3; q4 = []
                for du, dv in ((0, 0), (1, 0), (1, 1), (0, 1)):
                    p = list(a); p[u] += du; p[v] += dv; q4.append(p[0] * 9 + p[1] * 3 + p[2])
                if not side: q4 = q4[::-1]
                F += [[q4[0], q4[1], q4[2]], [q4[0], q4[2], q4[3]]]
    write_off(os.path.join(d, "notch.off"), V, F)
    r = case(os.path.join(d, "notch.off"), os.path.join(d, "clean.off"), "random", q, t, 120, fix)
    r1, s1 = r["paths"].get("repair", {}), r["paths"].get("pipeline_strict", {}).get("Union", {})
    print("canary notch", r1.get("divided_A"), r1.get("losses_A"), s1.get("status"), (s1.get("step_failed") or "")[-300:], len(F))
    if not 0.01 < r1.get("divided_A", 0) < 0.06 or "DividedSpace" not in r1.get("losses_A", "") or s1.get("status") != "refused": bad.append("notch not seen")
    # (run branch only) a hollow space across two bodies that touch: the repair keeps it (before the change it came back solid, without a mark; the space is a third of the solid)
    hv, hf = box((-0.7, -0.6, -0.6), (0.7, 0.6, 0.6))
    write_off(os.path.join(d, "across.off"), *join(box((-1, -1, -1), (0, 1, 1)), box((0, -1, -1), (1, 1, 1)), (hv, [f[::-1] for f in hf])))
    r = case(os.path.join(d, "across.off"), os.path.join(d, "clean.off"), "random", q, t, 120, fix)
    r1, v1 = r["paths"].get("repair", {}), verdicts(r, "repair")
    print("canary across", r1.get("repair_A"), r1.get("losses_A"), v1, [r1.get(o, {}).get("wrong") for o in OPS])
    if v1 != ["right"] * 3: bad.append("hollow across two bodies not kept")
    # (run branch only) the same with a body standing in the hollow: it was turned and lost
    write_off(os.path.join(d, "across_core.off"), *join(box((-1, -1, -1), (0, 1, 1)), box((0, -1, -1), (1, 1, 1)), (hv, [f[::-1] for f in hf]), box((-0.35, -0.4, -0.4), (0.45, 0.4, 0.4))))
    r = case(os.path.join(d, "across_core.off"), os.path.join(d, "clean.off"), "random", q, t, 120, fix)
    r1, v1 = r["paths"].get("repair", {}), verdicts(r, "repair")
    print("canary across_core", r1.get("repair_A"), r1.get("losses_A"), v1, [r1.get(o, {}).get("wrong") for o in OPS])
    if v1 != ["right"] * 3: bad.append("body in a hollow across two bodies not kept")
    # a touch is no crossing: two cubes with a common edge are right on every path of ours and marked as touching; two overlapping shells handed on as they are cross
    edge = box((1, 1, 0), (2, 2, 1)); write_off(os.path.join(d, "edge.off"), *join(clean, edge))
    for f in ("edge", "two"):
        j = json.loads(subprocess.run(["dotnet", TOOL, "check", os.path.join(d, f + ".off")], capture_output=True, text=True).stdout)
        print("canary check", f, j)
        if ("self-intersections" not in j["defects"]) or (j["crossing"] == 0) != (f == "edge"): bad.append(f"touch or crossing: {j}")
    # a corner of two walls beside a cube is gone from the cube alone, and could enclose half of a cube; in the result with it, or in the solid, nothing is gone
    import numpy as np
    V, F = map(np.array, clean); half = (np.array(clean[0], float) + [3, 0, 0], F[np.isin(np.arange(12), [0, 1, 4, 5])]); inner = (np.array(clean[0], float) * 0.5 + 0.2, half[1]); whole = join((V.tolist(), F.tolist()), (half[0].tolist(), half[1].tolist()))
    for name, b, res, want in (("gone", half, (V, F), 1), ("there", half, tuple(map(np.array, whole)), 0), ("inside", inner, (V, F), 0)):
        got = BySurface((V * 1.0, F), (b[0], b[1])).count("Union", res[0] * 1.0, res[1]); print("canary surface", name, got)
        if got[:2] != [2, want] or want and not 0.1 < got[3] < 0.6: bad.append(f"surface {name}: {got}")
    bad += canary_judge(d, join, clean) + canary_summary(d)
    print("CANARY", "FAILED " + "; ".join(bad) if bad else "ok")
    shutil.rmtree(d, ignore_errors=True)
    return 1 if bad else 0

# ---- summary

def wilson(k, n):
    if n == 0: return (0, 0)
    z = 1.96; p = k / n; c = (p + z * z / (2 * n)) / (1 + z * z / n); h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return (100 * (c - h), 100 * (c + h))

def rows_of(files):
    out = {}
    for f in files:
        for l in open(f, errors="replace"):
            i = l.find("row| "); l = l[i + 5:] if i >= 0 else l
            if l.lstrip().startswith("{"):
                try: r = json.loads(l)
                except ValueError: continue
                if "pose" not in r: continue
                k = (r["pair"], r["pose"])
                if k not in out or r.get("paths", True): out[k] = r
                else:      # a row of E2E_PATHS=truth completes an older row, which has no sizes of the operations; it must be the same truth
                    a, b = out[k].get("truth"), r["truth"]
                    if a is None: out[k]["truth"] = b; continue
                    if any(a[x] != b[x] for x in a if x != "own"): sys.exit(f"pair {k}: another truth, {a} and {b}")
                    a["own"] = b["own"]
    return [out[k] for k in sorted(out)]

def pair_counts(rows, p, limit=WRONG):
    """pairs, judged pairs, right in every operation and pose, of these without a flag of the path, with a silent error, not judged (in any pose)"""
    g = defaultdict(list)
    for r in rows: g[r["pair"]].append(r)
    n = Counter()
    for R in g.values():
        v = [x for r in R for x in verdicts(r, p, limit)]
        if "not judged" in v: n["not judged"] += 1; continue
        n["judged"] += 1; n["silent"] += any(x.startswith("silent") for x in v)
        if v != ["right"] * len(v): continue
        n["right"] += 1
        q = lambda r, o: r["paths"]["repair"][o] if p == BOTH and r["paths"]["pipeline"].get(o, {}).get("status", "crash") in FAILED else r["paths"]["pipeline" if p == BOTH else p][o]
        n["unflagged"] += not any(doubted(q(r, o)) for r in R for o in OPS)
    return len(g), n["judged"], n["right"], n["unflagged"], n["silent"], n["not judged"]

def summary(files):
    rows = rows_of(files)
    print(len(rows), "rows,", len({r["pair"] for r in rows}), "pairs; errors:", Counter(r["error"][:60] for r in rows if "error" in r), "; unreadable:", sum("read" in r.get("prepare", {}) for r in rows if isinstance(r.get("prepare"), dict)))
    if any("own" not in r["truth"] for r in rows if "truth" in r): sys.exit("rows without the sizes of the operations: add the rows of a run with E2E_PATHS=truth")
    used = [p for p in ORDER if any(p in r.get("paths", {}) for r in rows)]
    print("\n## Pairs: every operation right in every pose\n| path | pairs | not judged | judged | right | right % (95 %) | right and not flagged by the path | with a silent error | right at 0.5 % | right at 0.2 % |\n|---|---|---|---|---|---|---|---|---|---|")
    for p in used + ([BOTH] if {"pipeline", "repair"} <= set(used) else []):
        n, j, k, u, s, x = pair_counts(rows, p); lo, hi = wilson(k, j)
        print(f"| {p} | {n} | {x} | {j} | {k} | {100 * k / max(j, 1):.1f} ({lo:.0f} to {hi:.0f}) | {u} | {s} | {pair_counts(rows, p, 0.005)[2]} | {pair_counts(rows, p, 0.002)[2]} |")
    bad = lambda r: any(r["classes"]) if "source" not in r else isinstance(r.get("prepare"), dict) and any(r["prepare"].get(k) for k in ("defects_A", "defects_B"))
    groups = {"all": lambda r: True, "both files clean": lambda r: not bad(r), "at least one defective": bad,
              "at least one open": lambda r: any("open" in c for c in r["classes"]),
              "self-intersecting, none open": lambda r: any("self-intersecting" in c for c in r["classes"]) and not any("open" in c for c in r["classes"])}
    for pose in ["all"] + POSES:
        for g, f in groups.items():
            sel = [r for r in rows if (pose == "all" or r["pose"] == pose) and f(r)]
            if not sel: continue
            print(f"\n## pose {pose}, {g}: {len(sel)} rows")
            print("| path | operations | right % | of these, touching itself | of these, flagged not clean by the path | rows (a pair in one pose) with all right % | and none flagged % | not judged | refused | timeout/crash/no row | unmeasured | flagged | silent wrong solid | silent invalid | median s | p95 s |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
            for p in used:
                v = Counter(); ms = []; allright = n = touch = doubt = sure = 0
                for r in sel:
                    if "paths" in r and p not in r["paths"]: continue
                    vs = verdicts(r, p); v.update(vs)
                    if vs[0] == "not judged": continue
                    n += 1; x = r.get("paths", {}).get(p, {}); ok = [x[o] for o, y in zip(OPS, vs) if y == "right"]
                    touch += sum(map(touching, ok)); dn = sum(map(doubted, ok)); doubt += dn; allright += len(ok) == len(OPS); sure += len(ok) == len(OPS) and dn == 0
                    if all("ms" in x.get(o, {}) for o in OPS): ms.append((x.get("repair_ms", 0) + sum(x[o]["ms"] for o in OPS)) / 1000)
                t = sum(v.values()) - v["not judged"]; ms.sort()
                if t == 0: continue
                fl = sum(c for k, c in v.items() if k.startswith("flagged")); lo, hi = wilson(allright, n)
                print(f"| {p} | {t} | {100 * v['right'] / t:.1f} | {touch} | {doubt} | {100 * allright / n:.1f} ({lo:.0f} to {hi:.0f}) | {100 * sure / n:.1f} | {v['not judged']} | {v['refused']} | {v['timeout'] + v['crash'] + v['no row']} | {v['unmeasured']} | {fl} | {v['silent: wrong solid']} | {v['silent: invalid']} | {ms[len(ms) // 2] if ms else 0:.2f} | {ms[int(0.95 * len(ms))] if ms else 0:.2f} |")
    print("\n## every silent result of our paths")
    for r in rows:
        for p in OURS:
            for o in OPS:
                x = r.get("paths", {}).get(p, {}).get(o, {})
                if x and verdict(x, r["truth"], o).startswith("silent"): print(p, r["pose"], o, r["a"], r["b"], r["classes"], "wrong", x.get("wrong"), "|", x.get("defects"), "|", r["paths"][p].get("repair_A"), r["paths"][p].get("repair_B"), r["truth"])

if __name__ == "__main__":
    q = argparse.ArgumentParser(); q.add_argument("cmd"); q.add_argument("args", nargs="*")
    q.add_argument("--pairs", type=int, default=5); q.add_argument("--shard", type=int, default=0); q.add_argument("--shards", type=int, default=1)
    q.add_argument("--max-tris", type=int, default=200000); q.add_argument("--timeout", type=int, default=120); q.add_argument("--meshfix", default="")
    q.add_argument("--only", default="", help="only these pair numbers (a,b,c) of the seeded order; --pairs must reach them")
    q.add_argument("--source", choices=["thingi10k", "objaverse", "objaverse-all", "gso"], default="thingi10k")
    a = q.parse_args()
    if a.cmd == "plan": plan(a.args[0], a.args[1], a.pairs, a.shard, a.shards, a.max_tris, a.source, [int(x) for x in a.only.split(",") if x])
    elif a.cmd == "fetch": fetch(*a.args)
    elif a.cmd == "run": run(a.args[0], a.args[1], a.args[2], a.timeout, a.meshfix)
    elif a.cmd == "canary": sys.exit(canary(a.meshfix or None))
    elif a.cmd == "import": import_check(*a.args)
    elif a.cmd == "trace": trace(a.args[0], a.args[1].split(","))
    elif a.cmd == "summary": summary(a.args)
    else: sys.exit("unknown command")
