"""run branch only: parts of web models that are outline skins (the model once more, slightly larger, facing inward), see the registration on #1786"""
import json, os, sys, time
import numpy as np
RAYS, NEAR, SHARE, MOST = 128, 0.05, 0.6, 80

def parts(V, F):
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    _, w = np.unique(V.astype(np.float32) + 0.0, axis=0, return_inverse=True); G = np.asarray(w).ravel()[F]
    ok = (G[:, 0] != G[:, 1]) & (G[:, 1] != G[:, 2]) & (G[:, 0] != G[:, 2]); F, G = F[ok], G[ok]
    if not len(F): return F, G, np.zeros(0, int), 0
    a, b = G[:, [0, 1]].ravel(), G[:, [1, 2]].ravel(); n, lab = connected_components(coo_matrix((np.ones(len(a)), (a, b)), shape=(G.max() + 1,) * 2), directed=False)
    u, l = np.unique(lab[G[:, 0]], return_inverse=True); return F, G, l, len(u)

def closed(G):
    E = np.sort(np.stack([G[:, [0, 1]], G[:, [1, 2]], G[:, [2, 0]]], 1).reshape(-1, 2), axis=1); _, n = np.unique(E, axis=0, return_counts=True); return float((n % 2 == 1).mean())

def first_hit(P, D, T, far):
    """the first triangle a ray meets within far: its number (-1: none), whether it faces the start, the distance"""
    lo, hi = T.min(1), T.max(1); out = np.full(len(P), -1); face = np.zeros(len(P), bool); dist = np.full(len(P), np.inf)
    for i, (p, d) in enumerate(zip(P, D)):
        q = p + far * d; k = np.nonzero(((lo <= np.maximum(p, q)) & (hi >= np.minimum(p, q))).all(1))[0]
        if not len(k): continue
        a, u, v = T[k, 0], T[k, 1] - T[k, 0], T[k, 2] - T[k, 0]; h = np.cross(d, v); det = np.einsum("ij,ij->i", u, h)
        with np.errstate(all="ignore"):
            f = 1 / det; s = p - a; x = f * np.einsum("ij,ij->i", s, h); c = np.cross(s, u); y = f * (c @ d); t = f * np.einsum("ij,ij->i", v, c)
            hit = (abs(det) > 0) & (x >= 0) & (y >= 0) & (x + y <= 1) & (t > 1e-6 * far) & (t <= far)
        if hit.any(): j = np.nonzero(hit)[0]; j = j[np.argmin(t[j])]; out[i], face[i], dist[i] = k[j], det[j] > 0, t[j]
    return out, face, dist

def census(V, F, seed=1):
    F, G, lab, n = parts(V, F); r = {"tris": len(F), "parts": n, "skins": [], "hollow": [], "out": 0.0, "in": 0.0}
    if not n: return r
    T = V[F]; N = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); A = np.linalg.norm(N, axis=1) / 2; total = A.sum() or 1; rng = np.random.default_rng(seed)
    order = np.argsort(-np.bincount(lab, A))[:MOST]
    for q in order:
        k = np.nonzero(lab == q)[0]; B = T[k].reshape(-1, 3); size = np.linalg.norm(np.ptp(B, axis=0)); c = B.mean(0)
        if len(k) < 4 or not size > 0 or not A[k].sum() > 0: continue
        vol = np.einsum("ij,ij->i", T[k, 0] - c, np.cross(T[k, 1] - c, T[k, 2] - c)).sum() / 6; op = closed(G[k]); inward = vol < 0; share = float(A[k].sum() / total)
        r["in" if inward else "out"] += share
        if op > 0.02: continue
        t = rng.choice(k, RAYS, p=A[k] / A[k].sum()); P = np.einsum("nij,ni->nj", T[t], rng.dirichlet((1, 1, 1), RAYS)); D = N[t] / (2 * A[t])[:, None]
        # (a skin: along the normals of the inward part, which point into it. A hollow body: against those of an outward part)
        o, face, d = first_hit(P, D if inward else -D, T, NEAR * size); other = (o >= 0) & (lab[np.maximum(o, 0)] != q)
        good = other & (face if inward else ~face)
        if good.mean() < SHARE: continue
        to = np.bincount(lab[o[good]]).argmax()
        r["skins" if inward else "hollow"].append({"tris": len(k), "area": round(share, 4), "size": round(float(size / np.linalg.norm(np.ptp(V[F].reshape(-1, 3), axis=0))), 4), "hits": round(float(good.mean()), 3),
            "thick": round(float(np.median(d[good]) / size), 5), "same_count": bool((lab == to).sum() == len(k)), "open": round(op, 4)})
    r["out"], r["in"] = round(r["out"], 3), round(r["in"], 3); return r

def doubled(V, F):
    """triangles that cancel (#3729): the same three corners as often with one orientation as with the other. And the closed parts that are inside out"""
    F, G, lab, n = parts(V, F); r = {"cancel": 0.0}
    if not len(F): return r
    T = V[F]; A = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1) / 2; total = A.sum() or 1; S = np.sort(G, 1)
    even = (G == S).all(1) | (G == S[:, [1, 2, 0]]).all(1) | (G == S[:, [2, 0, 1]]).all(1); _, i, inv = np.unique(S, axis=0, return_index=True, return_inverse=True); inv = np.asarray(inv).ravel()
    net = np.bincount(inv, np.where(even, 1.0, -1.0)); gone = net[inv] == 0; r["cancel"] = round(float(A[gone].sum() / total), 5); r["times"] = np.bincount(np.bincount(inv))[:9].tolist()
    box = float(np.prod(np.ptp(T.reshape(-1, 3), axis=0))) or 1.0
    # (the parts of these triangles, those that are closed, what they enclose as a share of the box, those of them that face inward)
    def solids(k):
        if not len(k): return {"parts": 0, "closed": 0, "volume": 0.0, "inward": 0}
        F1, G1, l, m = parts(V, F[k])
        E = np.sort(np.stack([G1[:, [0, 1]], G1[:, [1, 2]], G1[:, [2, 0]]], 1).reshape(-1, 2), axis=1); _, x, y = np.unique(E, axis=0, return_inverse=True, return_counts=True); odd = (y % 2 == 1)[np.asarray(x).ravel()].reshape(-1, 3).any(1)
        ok = np.bincount(l, odd, m) == 0; t = V[F1] - V[F1].reshape(-1, 3).mean(0); w = np.bincount(l, np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])) / 6, m)
        return {"parts": int(m), "closed": int(ok.sum()), "volume": round(float(abs(w[ok]).sum()) / box, 6), "inward": int((ok & (w < 0)).sum())}
    one = np.zeros(len(F), bool); one[i] = True; r["pairs"], r["rest"] = solids(np.nonzero(gone & one)[0]), solids(np.nonzero(~gone)[0]); return r

def materials(p):
    b = open(p, "rb").read(); n = int.from_bytes(b[12:16], "little"); m = json.loads(b[20:20 + n]).get("materials", []); names = [x.get("name", "") for x in m]
    return {"materials": len(m), "two_sided": sum(bool(x.get("doubleSided")) for x in m), "outline_name": sum("outline" in x.lower() or "contour" in x.lower() for x in names)}

def canary():
    import trimesh
    a, b = trimesh.creation.icosphere(3, 1.0), trimesh.creation.icosphere(3, 1.03); j = lambda x, y: (np.vstack([a.vertices, b.vertices]), np.vstack([a.faces[:, ::x], b.faces[:, ::y] + len(a.vertices)]))
    skin, hollow, both = census(*j(1, -1)), census(*j(-1, 1)), census(*j(1, 1))
    ok = len(skin["skins"]) == 1 and not skin["hollow"] and len(hollow["hollow"]) == 1 and not hollow["skins"] and not both["skins"] and not both["hollow"]
    V, F = a.vertices, np.asarray(a.faces); twice, half = doubled(V, np.vstack([F, F[:, ::-1]])), doubled(V, F); mixed = doubled(np.vstack([V, V + 5]), np.vstack([F, F + len(V), F[:, ::-1] + len(V)]))
    good = [twice["cancel"] == 1, twice["pairs"]["closed"] == 1, half["cancel"] == 0, half["rest"]["closed"] == 1, abs(mixed["cancel"] - 2 / 3) < 1e-3, mixed["rest"]["closed"] == mixed["pairs"]["closed"] == 1, doubled(V, np.vstack([F, F]))["cancel"] == 0, doubled(V, F[:, ::-1])["rest"]["inward"] == 1]
    ok &= all(good); print("canary", "right" if ok else "WRONG", good, skin, hollow, both, twice, half, mixed, flush=True); return ok

def run(data, cases, out, reserved):
    import end_to_end as e
    if not canary(): sys.exit(1)
    rows = e.load(cases); known = set()
    if reserved: known = {r[k] for r in e.load(reserved) for k in "ab"}
    with open(out, "w") as f:
        for r in rows:
            for k in "ab":
                if r[k] in known: continue
                x = {"pair": r["pair"], "side": k, "id": r[k]}; t = time.time(); p = os.path.join(data, "meshes", r[k] + ".glb")
                try: V, F = e.read_glb(p); x.update(census(V, F)); x.update(doubled(V, F)); x.update(materials(p))
                except Exception as ex: x["error"] = repr(ex)[:200]
                x["s"] = round(time.time() - t, 1); f.write(json.dumps(x) + "\n"); f.flush()
if __name__ == "__main__": run(*sys.argv[1:5]) if len(sys.argv) > 4 else run(*sys.argv[1:4], None)
