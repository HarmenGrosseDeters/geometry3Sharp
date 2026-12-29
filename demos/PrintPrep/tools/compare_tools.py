#!/usr/bin/env python3
"""Compares PrintPrep with other tools on the same files, with the same judge (#3248).

  compare_tools.py run --cli <PrintPrep.Cli> --meshes <dir> --sets random=ID,ID;hard=ID,ID --out rows.jsonl [--tools a,b] [--timeout 300]
  compare_tools.py report rows.jsonl
  compare_tools.py tool <name> <input.obj> <result.obj>      (one tool on one file, used by `run` in a process of its own)

GPL and AGPL tools (MeshFix, MeshLab, PrusaSlicer) are black boxes: installed as packages on a GitHub runner, run through their documented
interface, never read. One tool runs at a time. Rows hold numbers and ids, never coordinates or messages of a tool.
"""
import argparse
import json
import os
import random
import re
import resource
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
import zipfile

OURS = {"printprep repair": "repair", "printprep wrap": "wrap", "printprep prepare": "prepare", "mark wrap": "wrapmark", "default wrap": "wrapdefault"}
DEFAULT_WRAP = (1 / 20, 1 / 600)     # MeshAlphaWrap's own alpha and offset, shares of the diagonal
# what the test cubes have to give, or the run is invalid: the repair closes the missing side, which the judge calls a flat side,
# and the closed skin around a hollow cube leaves the hollow out
CANARY = {("broken cube", "printprep repair"): "flat_side", ("broken cube", "printprep wrap"): "hollow", ("broken cube", "printprep prepare"): "flat_side", ("hollow cube", "printprep wrap"): "hidden_lost"}
OTHERS = ["meshfix", "meshfix all parts", "meshfix from file", "meshlab", "cgal wrap (meshlab)", "ftetwild", "trimesh"]
SLICER = "prusaslicer"
WALL_MM = 0.4
WRAP_MM = (0.25, 0.21)     # alpha and offset: the same as PrintPrep's first skin


# --- meshes ---------------------------------------------------------------------------------------------------------------------------------

def read_obj(path):
    import numpy as np
    v, f = [], []
    with open(path) as file:
        for line in file:
            p = line.split()
            if p and p[0] == "v":
                v.append([float(x) for x in p[1:4]])
            elif p and p[0] == "f":
                f.append([int(x.split("/")[0]) - 1 for x in p[1:4]])
    return np.array(v, float).reshape(-1, 3), np.array(f, np.int32).reshape(-1, 3)


def read_original(path):
    """The model as it is in the file, without our reader: every face, equal points taken as one (as the STL readers of the tools do)."""
    import numpy as np
    import trimesh
    m = trimesh.load(path, process=False, force="mesh")
    v, index = np.unique(np.asarray(m.vertices, float).reshape(-1, 3), axis=0, return_inverse=True)
    if path.endswith((".glb", ".gltf")):        # y is up there, and z for a printer
        v = np.stack([v[:, 0], -v[:, 2], v[:, 1]], 1)
    return v, index.reshape(-1)[np.asarray(m.faces, np.int64).reshape(-1, 3)].astype(np.int32)


def write_obj(path, v, f):
    with open(path, "w") as file:
        file.writelines("v %r %r %r\n" % tuple(map(float, p)) for p in v)
        file.writelines("f %d %d %d\n" % (a + 1, b + 1, c + 1) for a, b, c in f)


def write_stl(path, v, f):
    import numpy as np
    t = v[f]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    length = np.linalg.norm(n, axis=1, keepdims=True)
    rows = np.zeros(len(f), dtype=[("n", "<f4", 3), ("t", "<f4", (3, 3)), ("a", "<u2")])
    rows["n"], rows["t"] = n / np.where(length > 0, length, 1), t
    with open(path, "wb") as file:
        file.write(b"\0" * 80 + np.uint32(len(f)).tobytes() + rows.tobytes())


def mm_per_unit(v):
    """As PrintableCheck.ReadSizeMm: an extent of 5 to 300 is mm, anything else is read as 100 mm."""
    extent = float((v.max(0) - v.min(0)).max())
    return 1.0 if 5 <= extent <= 300 else 100.0 / extent


def is_closed(v, f):
    """Every edge has an even number of faces, equal points taken as one. Web files are often sheets, which are no solid."""
    import numpy as np
    _, index = np.unique(v, axis=0, return_inverse=True)
    f = index.reshape(-1)[f]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
    edges = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), axis=1)
    return bool((np.unique(edges, axis=0, return_counts=True)[1] % 2 == 0).all())


def boundary_of_tets(v, t):
    """The surface of a tetrahedral mesh: the faces that only one tetrahedron has, turned outward."""
    import numpy as np
    t = np.asarray(t, np.int64)
    volume = np.einsum("ij,ij->i", np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]]), v[t[:, 3]] - v[t[:, 0]])
    t = np.where(volume[:, None] < 0, t[:, [0, 2, 1, 3]], t)
    faces = np.concatenate([t[:, [0, 2, 1]], t[:, [0, 1, 3]], t[:, [1, 2, 3]], t[:, [0, 3, 2]]])
    _, first, count = np.unique(np.sort(faces, axis=1), axis=0, return_index=True, return_counts=True)
    surface = faces[first[count == 1]]
    used, index = np.unique(surface, return_inverse=True)
    return v[used], index.reshape(-1, 3)


def wrap(pymeshlab, ms, alpha, offset):
    """CGAL's alpha wrap; alpha and offset are shares of the diagonal. The names of the options differ between the releases."""
    share, percent = float, lambda x: pymeshlab.PercentageValue(100 * x)
    for names in (("alpha_fraction", "offset_fraction"), ("alpha", "offset")):
        for value in (percent, share):
            try:
                ms.apply_filter("generate_alpha_wrap", **dict(zip(names, (value(alpha), value(offset)))))
                return
            except pymeshlab.PyMeshLabException:
                pass
    raise ValueError("no known options")


# --- the tools ------------------------------------------------------------------------------------------------------------------------------

def tool(name, source, target):
    """Runs one tool on the original file. Its time is reading, the work and writing an STL; starting Python and loading the package are left out."""
    stl, own_stl = target + ".timed.stl", source.endswith(".stl")
    if name.startswith("meshfix"):
        import pymeshfix
    elif name in ("meshlab", "cgal wrap (meshlab)", "cgal default"):
        import pymeshlab
    elif name == "ftetwild":
        import pytetwild
    elif name != "trimesh":
        sys.exit(f"unknown tool {name}")
    import trimesh
    start = time.perf_counter()
    if name == "meshfix from file":     # MeshFix reads and writes by itself
        if not own_stl:
            own = target + ".in.stl"
            write_stl(own, *read_original(source))
            source = own
        read = time.perf_counter()
        pymeshfix.clean_from_file(source, target + ".stl")
        worked = end = time.perf_counter()
        print("ROW " + json.dumps({"ok": os.path.exists(target + ".stl"), "seconds": end - start, "work": worked - read}))
        return
    if name in ("meshlab", "cgal wrap (meshlab)", "cgal default"):
        ms = pymeshlab.MeshSet(verbose=False)
        if own_stl:
            ms.load_new_mesh(source)
        else:
            ms.add_mesh(pymeshlab.Mesh(*read_original(source)))
        read = time.perf_counter()
        if name == "meshlab":
            for step, options in (("meshing_remove_duplicate_vertices", {}), ("meshing_remove_duplicate_faces", {}), ("meshing_remove_null_faces", {}),
                                  ("meshing_repair_non_manifold_edges", {}), ("meshing_repair_non_manifold_vertices", {}),
                                  ("meshing_close_holes", {"maxholesize": 1000000}), ("meshing_re_orient_faces_coherently", {})):
                ms.apply_filter(step, **options)
        elif name == "cgal default":
            wrap(pymeshlab, ms, *DEFAULT_WRAP)
        else:
            v = ms.current_mesh().vertex_matrix()
            diagonal, unit = float(((v.max(0) - v.min(0)) ** 2).sum() ** 0.5), 1 / mm_per_unit(v)
            alpha, offset = (w * unit / diagonal for w in WRAP_MM)
            wrap(pymeshlab, ms, alpha, offset)
        worked = time.perf_counter()
        rv, rf = ms.current_mesh().vertex_matrix(), ms.current_mesh().face_matrix()
    else:
        v, f = read_original(source)
        read = time.perf_counter()
        if name.startswith("meshfix"):
            rv, rf = pymeshfix.clean_from_arrays(v, f, remove_smallest_components=name == "meshfix")
        elif name == "ftetwild":
            rv, rf = boundary_of_tets(*pytetwild.tetrahedralize(v, f, quiet=True)[:2])
        else:
            m = trimesh.Trimesh(v, f, process=True, validate=True)
            trimesh.repair.fix_winding(m)
            trimesh.repair.fill_holes(m)
            trimesh.repair.fix_normals(m)
            rv, rf = m.vertices, m.faces
        worked = time.perf_counter()
    if len(rf):
        write_stl(stl, rv, rf)
    seconds = time.perf_counter() - start
    if len(rf):
        write_obj(target, rv, rf)       # every digit, for the judge; not timed
    print("ROW " + json.dumps({"ok": len(rf) > 0, "seconds": seconds, "work": worked - read}))


# --- the slicer -----------------------------------------------------------------------------------------------------------------------------

def inside_rows(v, f, z, xs, ys):
    """Which points (xs, ys) at height z are inside: winding number not 0, counted along x. Second result: rows where the file is open."""
    import numpy as np
    t = v[f]
    up = t[:, :, 2] > z
    cut = up.any(1) & ~up.all(1)
    t, up = t[cut], up[cut]
    winding = np.zeros((len(ys), len(xs)), np.int32)
    ends = []
    for tri, u in zip(t, up):
        down_up = [None, None]
        for i in range(3):
            a, b = i, (i + 1) % 3
            if u[a] != u[b]:
                s = (z - tri[a, 2]) / (tri[b, 2] - tri[a, 2])
                down_up[int(u[b])] = tri[a, :2] + s * (tri[b, :2] - tri[a, :2])
        ends.append((*down_up[0], *down_up[1]))
    total = np.zeros(len(ys), np.int32)
    for x0, y0, x1, y1 in ends:
        sign = 1 if y1 > y0 else -1
        lo, hi = np.searchsorted(ys, (min(y0, y1), max(y0, y1)), side="left")
        for j in range(lo, hi):
            x = x0 + (ys[j] - y0) / (y1 - y0) * (x1 - x0)
            winding[j, np.searchsorted(xs, x):] += sign
            total[j] += sign
    return winding != 0, total != 0


def near_edge(mask, cells):
    """Cells within `cells` of a change between inside and outside."""
    import numpy as np
    big = small = mask
    for _ in range(cells):
        p = np.pad(big, 1)
        big = p[1:-1, 1:-1] | p[:-2, 1:-1] | p[2:, 1:-1] | p[1:-1, :-2] | p[1:-1, 2:]
        p = np.pad(small, 1)
        small = p[1:-1, 1:-1] & p[:-2, 1:-1] & p[2:, 1:-1] & p[1:-1, :-2] & p[1:-1, 2:]
    return big & ~small


def compare_layers(v, f, images, layer_mm, pixel_mm):
    """Shares of the solid's volume that the layers miss and add, away from the outline by 2 pixels, and the worst layer. The best of the 8 orientations."""
    import numpy as np
    low, high = v.min(0), v.max(0)
    from scipy import ndimage
    added = {k: [] for k in range(8)}
    turned = {k: [0.0] * 5 for k in range(8)}      # missing, extra, solid, worst layer, not decided because the file is open
    boxes = [np.nonzero(m) for m in images]
    filled = [b for b in boxes if len(b[0])]
    if not filled:
        return None
    r0, r1 = min(b[0].min() for b in filled), max(b[0].max() for b in filled)
    c0, c1 = min(b[1].min() for b in filled), max(b[1].max() for b in filled)
    half = int(max(r1 - r0, c1 - c0) / 2 + 6)
    mid_r, mid_c = (r0 + r1 + 1) // 2, (c0 + c1 + 1) // 2
    off_r, off_c = (r0 + r1 + 1) / 2 - mid_r, (c0 + c1 + 1) / 2 - mid_c
    centre = (low + high) / 2
    grid = (np.arange(-half, half) + 0.5) * pixel_mm
    for i, image in enumerate(images):
        z = low[2] + (i + 0.5) * layer_mm
        if z >= high[2]:
            continue
        crop = np.pad(image, half)[mid_r:mid_r + 2 * half, mid_c:mid_c + 2 * half]
        for k in range(8):
            m = np.rot90(crop, k % 4)
            shift = [(off_r, off_c), (-off_c, off_r), (-off_r, -off_c), (off_c, -off_r)][k % 4]
            if k >= 4:
                m, shift = m[:, ::-1], (shift[0], -shift[1])
            want, opened = inside_rows(v, f, z, centre[0] + grid - shift[1] * pixel_mm, centre[1] + grid - shift[0] * pixel_mm)
            use = ~near_edge(want, 2) & ~opened[:, None]
            missing, extra = (want & ~m & use).sum(), (m & ~want & use).sum()
            added[k].append((want, m & ~want & use))
            t = turned[k]
            t[0] += missing
            t[1] += extra
            t[2] += want.sum()
            t[3] = max(t[3], (missing + extra) / max(want.sum(), 1))
            t[4] += (want & opened[:, None]).sum()
    which = min(turned, key=lambda k: turned[k][0] + turned[k][1])
    best = turned[which]
    if not best[2]:
        return None
    # what was added outside of hollows that are closed all round: a filled hollow is not seen, as for the judge of the repairs
    empty = np.pad(~np.stack([want for want, _ in added[which]]), 1, constant_values=True)
    parts, _ = ndimage.label(empty)
    outside = (parts == parts[0, 0, 0])[1:-1, 1:-1, 1:-1]
    extra_outside = (np.stack([extra for _, extra in added[which]]) & outside).sum()
    return {"missing": float(best[0] / best[2]), "extra": float(best[1] / best[2]), "extra_outside": float(extra_outside / best[2]), "worst_layer": float(best[3]), "open": float(best[4] / best[2]), "layers": len(images)}


def slicer(source, folder, timeout):
    """PrusaSlicer's layers as pictures (its export for resin printers): they show which areas it takes for solid."""
    import numpy as np
    from PIL import Image
    v, f = read_original(source)
    v = v * mm_per_unit(v)
    extent = v.max(0) - v.min(0)
    pixel = max(0.05, float(max(extent[:2])) / 400)
    side = pixel * 480
    layer = round(max(0.05, float(extent[2]) / 40), 4)
    stl, out = os.path.join(folder, "in.stl"), os.path.join(folder, "out.sl1")
    write_stl(stl, v, f)
    command = ["prusa-slicer", "--export-sla", "--printer-technology", "SLA", "--display-width", f"{side:g}", "--display-height", f"{side:g}",
               "--display-pixels-x", "480", "--display-pixels-y", "480", "--bed-shape", f"0x0,{side:g}x0,{side:g}x{side:g},0x{side:g}",
               "--max-print-height", "400", "--layer-height", f"{layer:g}", "--initial-layer-height", f"{layer:g}", "--supports-enable=0", "--pad-enable=0",
               "--elefant-foot-compensation", "0", "--faded-layers", "3", "-o", out, stl]
    done = timed(command, timeout, folder)
    if not done["ok"] or not os.path.exists(out):
        return {**done, "ok": False, "reason": done.get("reason") or "no layers"}
    with zipfile.ZipFile(out) as z:
        names = sorted(n for n in z.namelist() if n.endswith(".png") and "/" not in n)
        images = [np.array(Image.open(z.open(n)).convert("L")) > 127 for n in names]
    found = compare_layers(v, f, images, layer, pixel)
    row = {**done, **(found or {})}
    row["seconds"] = done["wall"]
    row["reason"] = "nothing sliced" if not found else "open file" if found["open"] > 0.01 else "missing" if found["missing"] > 0.01 else "hollow filled" if found["extra"] > 0.01 >= found["extra_outside"] else "extra" if found["extra"] > 0.01 else ""
    return row


# --- the run --------------------------------------------------------------------------------------------------------------------------------

def timed(command, timeout, folder, one_thread=False):
    """In `folder`: fTetWild leaves files where it runs. one_thread: held on one processor, so that every tool, whatever it is made with, has one."""
    if one_thread:
        command = ["taskset", "-c", "0", *command]
    before, start = resource.getrusage(resource.RUSAGE_CHILDREN), time.perf_counter()
    try:
        p = subprocess.run(command, capture_output=True, text=True, timeout=timeout, cwd=folder)
    except subprocess.TimeoutExpired:
        return {"ok": False, "reason": "timeout", "wall": timeout}
    after = resource.getrusage(resource.RUSAGE_CHILDREN)
    row = {"ok": p.returncode == 0, "wall": time.perf_counter() - start, "cpu": after.ru_utime - before.ru_utime + after.ru_stime - before.ru_stime}
    if p.returncode != 0:
        row["reason"] = f"exit {p.returncode}"
        last = re.findall(r"^(\w*(?:Error|Exception))\b", p.stderr, re.M)
        if last:
            row["reason"] += " " + last[-1]     # the kind of error, never its text
    for line in p.stdout.splitlines():
        if line.startswith(("ROW ", "{")):
            row.update(json.loads(line.removeprefix("ROW ")))
    row.setdefault("seconds", row["wall"])
    return row


def cube(path, kind="cube"):
    """A cube of 20 mm; broken: one side is missing and a bar crosses it; hollow: with an empty cube of 12 mm inside."""
    import numpy as np
    def box(lo, hi):
        v = np.array([[(lo, hi)[(i >> a) & 1][a] for a in range(3)] for i in range(8)], float)
        return v, np.array([[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]])
    if kind.startswith("slot"):     # a block of 40 x 20 x 20 mm with a slot 10 mm deep, the number its width in tenths of a mm
        h = int(kind[4:]) / 20
        p = [(0, 0), (40, 0), (40, 20), (20 + h, 20), (20 + h, 10), (20 - h, 10), (20 - h, 20), (0, 20)]
        v = np.array([(x, y, z) for z in (0, 20) for x, y in p], float)
        cap = [(0, 1, 4), (0, 4, 5), (1, 2, 3), (1, 3, 4), (0, 5, 7), (5, 6, 7)]
        f = [t[::-1] for t in cap] + [tuple(i + 8 for i in t) for t in cap]
        for a in range(8):
            b = (a + 1) % 8
            f += [(a, b, b + 8), (a, b + 8, a + 8)]
        write_obj(path, v, np.array(f))
        return
    v, f = box((0, 0, 0), (20, 20, 20))
    if kind == "hollow cube":
        w, g = box((4, 4, 4), (16, 16, 16))
        v, f = np.concatenate([v, w]), np.concatenate([f, g[:, ::-1] + 8])
    if kind == "broken cube":
        w, g = box((-5, 8, 8), (25, 12, 12))
        v, f = np.concatenate([v, w]), np.concatenate([f[2:], g + 8])
    write_obj(path, v, f)


def plant_holes(points, faces, seed, holes=3):
    """Removes `holes` connected patches of triangles that do not touch each other (probe, not for merge)."""
    import numpy as np
    edges = {}
    for t, f in enumerate(faces):
        for i in range(3):
            edges.setdefault((min(f[i], f[(i + 1) % 3]), max(f[i], f[(i + 1) % 3])), []).append(t)
    near = [set() for _ in faces]
    at = {}
    for t, f in enumerate(faces):
        for v in f:
            at.setdefault(int(v), set()).add(t)
    for ts in edges.values():
        for t in ts:
            near[t].update(u for u in ts if u != t)
    size = min(40, max(6, len(faces) // 200))
    rng, gone, used = random.Random(seed), set(), set()
    for _ in range(200):
        if holes == 0:
            break
        patch = [rng.randrange(len(faces))]
        i = 0
        while i < len(patch) and len(patch) < size:
            patch += [u for u in sorted(near[patch[i]]) if u not in patch][:size - len(patch)]
            i += 1
        if len(patch) == size and not used.intersection(patch):
            gone.update(patch)
            for t in patch:
                for v in faces[t]:
                    used.update(at[int(v)])
            holes -= 1
    keep = np.array([t not in gone for t in range(len(faces))])
    return faces[keep], len(gone)


def plant_patch(faces, seed, share):
    """Removes one connected patch of the given share of the triangles (run 4 of #4466); returns the rest and the removed triangles."""
    import numpy as np
    edges = {}
    for t, f in enumerate(faces.tolist()):
        for i in range(3):
            a, b = f[i], f[(i + 1) % 3]
            edges.setdefault((a, b) if a < b else (b, a), []).append(t)
    near = [[] for _ in range(len(faces))]
    for ts in edges.values():
        for t in ts:
            near[t] += [u for u in ts if u != t]
    size = max(1, round(share * len(faces)))
    rng = random.Random(seed)
    for _ in range(50):
        patch, seen, i = [rng.randrange(len(faces))], set(), 0
        seen.add(patch[0])
        while i < len(patch) and len(patch) < size:
            for u in sorted(near[patch[i]]):
                if u not in seen and len(patch) < size:
                    seen.add(u)
                    patch.append(u)
            i += 1
        if len(patch) == size:
            break
    keep = np.ones(len(faces), bool)
    keep[patch] = False
    return faces[keep], faces[patch]


def diameter(points, patch):
    """Largest distance between two vertices of the patch."""
    import numpy as np
    v = points[np.unique(patch)]
    return float(max(np.linalg.norm(v[i:i + 512, None] - v[None], axis=2).max() for i in range(0, len(v), 512)))


PATCH_SHARES = {"patch 0.5 %": 0.005, "patch 5 %": 0.05, "patch 15 %": 0.15}


def volume(v, f):
    import numpy as np
    t = v[f] - v.mean(0)
    return float(np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6)


def farthest(source_points, source_faces, rv, rf, samples=40000):
    """Largest distance from the result's surface (its vertices and random points of its triangles) to the input's surface. The judge's share of
    result surface near the input lets up to 5 % lie anywhere, so a spike passes it."""
    import numpy as np
    import pyvista
    def surface(v, f):
        return pyvista.PolyData(np.asarray(v, float), np.column_stack([np.full(len(f), 3), f]).astype(np.int64))
    rng = np.random.default_rng(1)
    t = rv[rf]
    area = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1)
    pick = rng.choice(len(rf), samples, p=area / area.sum())
    a, b = rng.random(samples), rng.random(samples)
    a, b = np.where(a + b > 1, 1 - a, a), np.where(a + b > 1, 1 - b, b)
    pts = t[pick, 0] + a[:, None] * (t[pick, 1] - t[pick, 0]) + b[:, None] * (t[pick, 2] - t[pick, 0])
    pts = np.concatenate([pts, rv[np.unique(rf)]])
    d = pyvista.PolyData(pts).compute_implicit_distance(surface(source_points, source_faces))["implicit_distance"]
    return float(np.abs(d).max())


def read_by_both(cli, original, source):
    """The file as it is and as our reader gives it, which is written to `source` for the judge. A file that only one of them reads is still run: the tools
    that cannot read it fail on it, and it is judged against what the other one read. Points None: neither reads it. Last: which one failed, or ""."""
    try:
        file = read_original(original)
        file = file if len(file[1]) else None
    except Exception:
        file = None
    try:
        subprocess.run([cli, "compare", "input", original, source], check=True, capture_output=True)
        ours = read_obj(source)
    except (subprocess.CalledProcessError, OSError):
        ours = None
    if file is None and ours is None:
        return None, None, None, "both"
    if ours is None:
        write_obj(source, *file)
    return *(file or ours), ours or file, "our reader" if ours is None else "trimesh" if file is None else ""


def holefill_probe():
    project = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../benchmarks/HoleFillProbe")
    dll = os.path.join(project, "bin/Release/net10.0/HoleFillProbe.dll")
    if not os.path.exists(dll):
        subprocess.run(["dotnet", "build", project, "-c", "Release"], check=True, capture_output=True)
    return os.path.abspath(dll)


def run(a):
    tools = a.tools.split(",") if a.tools else [*OURS, *OTHERS, SLICER]
    import numpy as np
    cases = [("canary", "cube", None), ("canary", "broken cube", None), ("canary", "hollow cube", None)]
    for part in a.sets.split(";"):
        name, _, ids = part.partition("=")
        listed = [i for i in ids.replace(" ", "").split(",") if i]
        for group in PATCH_SHARES if name == "patch" else [name]:
            cases += [(group, i, i) for i in listed]
    cases += [("canary", "slot3", None), ("canary", "slot60", None), ("canary", "holed sphere", None)]
    spiked = os.path.join(tempfile.mkdtemp(), "cube.obj")
    cube(spiked)
    cv, cf = read_obj(spiked)
    sv = cv.copy()
    sv[0] -= 10         # the corner at the origin pushed 17 mm out
    if not (farthest(cv, cf, cv, cf) < 0.01 and farthest(cv, cf, sv, cf) > 5):
        sys.exit("canary: the check for surface too far away is wrong")
    a.cli, a.meshes = os.path.abspath(a.cli), os.path.abspath(a.meshes)
    here = [sys.executable, os.path.abspath(__file__), "tool"]
    with open(a.out, "w") as out:
        for group, model, file_id in cases:
            folder = tempfile.mkdtemp()
            source, original, result = os.path.join(folder, "judged.obj"), os.path.join(folder, "in.obj"), os.path.join(folder, "out.obj")
            if model == "holed sphere":
                import trimesh
                ball = trimesh.creation.icosphere(subdivisions=4, radius=10)
                write_obj(original, np.asarray(ball.vertices), np.asarray(ball.faces))
            elif file_id is None:
                cube(original, model)
            else:
                original = next(os.path.join(a.meshes, n) for n in sorted(os.listdir(a.meshes)) if n.split(".")[0] == file_id)
            points, faces, ours, unreadable = read_by_both(a.cli, original, source)
            if points is None:      # no reader reads it
                out.write(json.dumps({"set": group, "model": model, "unreadable": "by any reader"}) + "\n")
                shutil.rmtree(folder)
                continue
            triangles, closed = len(faces), is_closed(points, faces)
            # does our reader give the same faces and points as the file has? The judge takes ours, the second one the file
            same = not unreadable and len(ours[1]) == len(faces) and len(ours[0]) == len(np.unique(faces))
            judged_by_file = os.path.join(folder, "file.obj")
            write_obj(judged_by_file, points, faces)
            extra = {}
            if model == "holed sphere":          # a small patch (0.5 %) missing: every tool of run 4 has to fill it
                cut, patch = plant_patch(faces, 7, 0.005)
                original = os.path.join(folder, "holed.obj")
                write_obj(original, points, cut)
            if group in PATCH_SHARES:
                if not closed:
                    out.write(json.dumps({"set": group, "model": model, "skipped": "open input"}) + "\n")
                    shutil.rmtree(folder)
                    continue
                # a file that the judge refuses as it is (degenerate triangles, say) cannot show what a fill did: left out, and counted
                uncut = timed([a.cli, "compare", "judge", source, source], 900, folder)
                if uncut.get("Reason") not in ("", "hidden_lost"):
                    out.write(json.dumps({"set": group, "model": model, "skipped": "uncut model " + str(uncut.get("Reason", "not judged"))}) + "\n")
                    shutil.rmtree(folder)
                    continue
                cut, patch = plant_patch(faces, int(model) * 10 + list(PATCH_SHARES).index(group), PATCH_SHARES[group])
                full_volume = volume(points, faces)
                original = os.path.join(folder, "holed.obj")
                write_obj(original, points, cut)
                extra = {"removed": len(patch), "lost_volume": abs(volume(points, cut) - full_volume) / abs(full_volume), "diameter_mm": diameter(points, patch) * mm_per_unit(points)}
            if group == "planted":
                if not closed:
                    continue
                cut, removed = plant_holes(points, faces, int(model))
                full_volume = volume(points, faces)
                original = os.path.join(folder, "holed.obj")
                write_obj(original, points, cut)
                extra = {"removed": int(removed), "lost_volume": abs(volume(points, cut) - full_volume) / abs(full_volume)}
            for name in tools:
                first = os.path.join(folder, "first.obj")
                for old in (result, result + ".stl", first):
                    if os.path.exists(old):
                        os.remove(old)
                if name == SLICER:
                    try:
                        row = slicer(original, folder, a.timeout)
                    except Exception as e:
                        row = {"ok": False, "wall": 0.0, "reason": "not judged " + type(e).__name__}
                else:
                    command = [a.cli, "compare", "run", OURS[name], original, result] if name in OURS else [*here, name, original, result]
                    if name == "autoholefill":
                        command = ["dotnet", holefill_probe(), original, result]
                    alone = {}
                    if a.one_thread:
                        alone = timed(command, a.timeout, folder, one_thread=True)
                        if name == "ftetwild" and alone["ok"] and os.path.exists(result):
                            shutil.copy(result, first)
                        for old in (result, result + ".stl"):
                            if os.path.exists(old):
                                os.remove(old)
                    row = timed(command, a.timeout, folder)
                    if a.one_thread:
                        row["one_thread"] = {k: alone[k] for k in ("seconds", "work", "wall") if k in alone}
                    message = row.pop("note", "")
                    if name == "printprep prepare":
                        # judged inside, at the size and place it was brought to
                        row["reason"] = row.get("reason") or ("" if row["ok"] else "refused")
                        row["reason"] = row["reason"] or ("flat_side" if message.startswith("One flat side") else "")
                        row["corrected"] = message.startswith(("Scaled", "Walls", "The whole"))
                        row["scaled"] = "Scaled up" in message
                    elif row["ok"] and (written := next((p for p in (result, result + ".stl") if os.path.exists(p)), None)):
                        judged = timed([a.cli, "compare", "judge", source, written], 900, folder)
                        if judged.get("Reason") not in ("", "hidden_lost", "flat_side") and os.path.exists(first):
                            # fTetWild gives another result in every run: the better of its two runs counts
                            again = timed([a.cli, "compare", "judge", source, first], 900, folder)
                            if again.get("Reason") in ("", "hidden_lost", "flat_side"):
                                judged, row["other_run"] = again, True
                                shutil.copy(first, result)
                        row.update({k: judged[k] for k in ("Reason", "NotClean", "Triangles", "Kept", "KeptFine", "VisibleKept", "NearInput", "ThinArea") if k in judged})
                        row["reason"] = row.pop("Reason", "not judged")
                    else:
                        row["reason"] = row.get("reason") or "no result"
                place = row.pop("place", None)
                if name != SLICER and row["ok"] and (written := next((p for p in (result, result + ".stl") if os.path.exists(p)), None)):
                    second = timed([sys.executable, os.path.join(os.path.dirname(here[1]), "second_judge.py"), judged_by_file, written, *map(str, place or [])], 900, folder)
                    row["second"] = second.get("reason", "not judged")
                    row["second_row"] = {k: second[k] for k in ("manifold", "bad_rays", "kept", "kept_fine", "near", "thin") if k in second}
                if (group == "planted" or group in PATCH_SHARES) and row["ok"] and (written := next((p for p in (result, result + ".stl") if os.path.exists(p)), None)) and written.endswith((".obj", ".stl")):
                    import trimesh
                    filled = trimesh.load(written, force="mesh", process=False)
                    rv, rf = np.asarray(filled.vertices, float), np.asarray(filled.faces)
                    row["volume_error"] = abs(volume(rv, rf) - full_volume) / abs(full_volume)
                if row["ok"] and (written := next((p for p in (result, result + ".stl") if os.path.exists(p)), None)) and written.endswith((".obj", ".stl")):
                    import trimesh
                    m = trimesh.load(written, force="mesh", process=False)
                    if len(m.faces):
                        far = farthest(points, faces, np.asarray(m.vertices, float), np.asarray(m.faces))
                        row["far_mm"] = far * mm_per_unit(points)
                        # an alpha wrap stays within alpha + offset of its input; 5 % for the sampling and rounding
                        bound = sum(DEFAULT_WRAP) * float(np.linalg.norm(points.max(0) - points.min(0))) * mm_per_unit(points) if name in ("default wrap", "cgal default") else sum(WRAP_MM)
                        if group != "planted" and group not in PATCH_SHARES and is_closed(points, faces):
                            row["volume_ratio"] = volume(np.asarray(m.vertices, float), np.asarray(m.faces)) / volume(points, faces)
                        if name in ("printprep wrap", "mark wrap", "default wrap", "cgal wrap (meshlab)", "cgal default") and row["far_mm"] > 1.05 * bound and row.get("reason") in ("", "hidden_lost", "flat_side", "too_thin"):
                            row["reason_without_far"], row["reason"] = row["reason"], "shape_added"
                        # a filled patch has no fixed bound; farther than the patch was wide is wrong (#4466, comment 8150648881)
                        if group in PATCH_SHARES and row["far_mm"] > extra["diameter_mm"] and row.get("reason") in ("", "hidden_lost", "flat_side", "too_thin"):
                            row["reason_without_far"], row["reason"] = row["reason"], "shape_added"
                row = {**extra, "set": group, "model": model, "triangles": triangles, "closed": closed, "same_as_file": same, **({"unreadable_by": unreadable} if unreadable else {}), "tool": name, **row}
                out.write(json.dumps(row) + "\n")
                out.flush()
                print(group, model, name, row["reason"] or "printable", f"{row['seconds']:.2f} s" if "seconds" in row else "", flush=True)
            shutil.rmtree(folder)


# rows that take the best of several ways per file: MeshFix, so that no call of ours counts against it, and PrintPrep without thickening and scaling
BEST = {"MeshFix, best of its ways": ("meshfix", "meshfix all parts", "meshfix from file"), "PrintPrep, repair or else skin": ("printprep repair", "printprep wrap")}


def best_of(rows):
    order = ["", "hidden_lost", "flat_side", "unclear", "hollow", "too_thin", "large_cap", "shape_added", "detail_lost", "shape_lost", "not_clean"]
    out = []
    for group, model in dict.fromkeys((r["set"], r["model"]) for r in rows):
        for title, tools in BEST.items():
            ways = [r for r in rows if (r["set"], r["model"]) == (group, model) and r["tool"] in tools]
            if ways:
                best = {**min(ways, key=lambda r: order.index(r["reason"]) if r["reason"] in order else len(order)), "tool": title}
                repair, skin = (next((r for r in ways if r["tool"] == t), None) for t in ("printprep repair", "printprep wrap"))
                if repair and skin and repair["reason"] not in ("", "hidden_lost", "flat_side"):     # the skin comes after the failed repair, and takes its time too
                    both = [repair, skin]
                    best["seconds"] = sum(r.get("seconds", r["wall"]) for r in both)
                    if all(r.get("one_thread") for r in both):
                        best["one_thread"] = {"seconds": sum(r["one_thread"].get("seconds", r["one_thread"].get("wall", 0)) for r in both)}
                if any("second" in r for r in ways):
                    best["second"] = "" if any(r.get("second") == "" for r in ways) else best.get("second", "no result")
                out.append(best)
    return rows + out


def report(path):
    with open(path) as file:
        rows = [json.loads(line) for line in file]
    unread = [r["model"] for r in rows if "unreadable" in r]
    rows = best_of([r for r in rows if "unreadable" not in r and "skipped" not in r])
    print("Counts per tool. *Right shape*: closed, clean, and nothing lost or added (thin walls or surface hidden inside may be left). *Printable*: also thick enough, "
          "surface hidden inside does not count, and the solid is not empty. *Seconds*: reading the original file, the work and writing an STL, first call in the process, on all processors and on one; failed runs count. A *large cap* closes an open file with much surface that is not in it: right for a missing side, wrong for a sheet.\n")
    groups = {}
    for r in rows:
        groups.setdefault(r["set"], []).append(r)
        if r["set"] != "canary" and "closed" in r:
            groups.setdefault(r["set"] + (", closed files" if r["closed"] else ", open files"), []).append(r)
    for group, mine in groups.items():
        print(f"### {group}: {len({r['model'] for r in mine})} files\n\n| tool | clean | right shape | closed with a large cap | printable | also with one flat side closed | printable, second judge | median s | slowest s | one thread: median s | slowest s | why not |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|")
        for name in dict.fromkeys(r["tool"] for r in mine if r["tool"] != SLICER):
            t = [r for r in mine if r["tool"] == name]
            bad = ("not_clean", "no result", "refused", "timeout", "not judged", "exit")
            clean = [r for r in t if not r["reason"].startswith(bad)]
            shape = [r for r in clean if r["reason"] in ("", "too_thin", "hidden_lost", "flat_side")]
            capped = sum(r["reason"] in ("large_cap", "flat_side") for r in clean)
            why = {}
            for r in t:
                if r["reason"]:
                    key = r["reason"] + (f" ({r['NotClean']})" if r.get("NotClean") else "")
                    why[key] = why.get(key, 0) + 1
            seconds = [r.get("seconds", r["wall"]) for r in t]
            alone = [r["one_thread"].get("seconds", r["one_thread"].get("wall", 0)) for r in t if r.get("one_thread")]
            print(f"| {name} | {len(clean)} | {len(shape)} | {capped} | {sum(r['reason'] in ('', 'hidden_lost') for r in t)} | {sum(r['reason'] in ('', 'hidden_lost', 'flat_side') for r in t)} | {sum(r.get('second') == '' for r in t) if any('second' in r for r in t) else '-'} | {statistics.median(seconds):.2f} | {max(seconds):.1f} | "
                  + (f"{statistics.median(alone):.2f} | {max(alone):.1f} | " if alone else "- | - | ")
                  + ", ".join(f"{k} {n}" for k, n in sorted(why.items())) + " |")
        s = [r for r in mine if r["tool"] == SLICER]
        if s:
            print(f"\n{SLICER}, layers against the solid (another kind of success: it repairs nothing and says nothing about thin walls): "
                  f"{sum(r['reason'] == '' for r in s)} of {len(s)} right; median {statistics.median(r['wall'] for r in s):.1f} s, slowest {max(r['wall'] for r in s):.1f} s. "
                  + "; ".join(f"{r['model']}: {r['reason']}" + (f" (missing {r['missing']:.1%}, extra {r['extra']:.1%}, of it outside closed hollows {r.get('extra_outside', r['extra']):.1%}, open {r['open']:.1%})" if "missing" in r else "") for r in s if r["reason"]))
        apart = {r["model"] for r in mine if r.get("same_as_file") is False}
        print(f"\nFiles where our reader gives other faces or points than the file has: {len(apart)} of {len({r['model'] for r in mine})}. {' '.join(sorted(apart))}\n")
    if unread:
        print(f"Left out, because no reader reads them: {' '.join(unread)}\n")
    for who in ("our reader", "trimesh"):
        failed = sorted({r["model"] for r in rows if r.get("unreadable_by") == who})
        if failed:
            print(f"Not read by {who}, counted as a failure of the tools that use it: {' '.join(failed)}\n")
    twice = [r for r in rows if "second" in r and r["tool"] not in BEST]
    apart = [r for r in twice if (r["reason"] in ("", "hidden_lost")) != (r["second"] == "")]
    if twice:
        print(f"The two judges disagree on {len(apart)} of {len(twice)} results"
              + "".join(f"\n- {r['model']} {r['tool']}: {r['reason'] or 'printable'}, second judge {r['second'] or 'printable'} {json.dumps(r['second_row'])}" for r in apart) + "\n")
    canary = {(r["model"], r["tool"]): r["reason"] for r in rows if r["set"] == "canary"}
    wrong = [k for k, v in canary.items() if (k[0] == "cube" or k[1] in OURS) and v != CANARY.get(k, "")]
    wrong += [(r["model"], r["tool"], r["reason"]) for r in rows if r["set"] == "canary" and r["model"] == "holed sphere" and r["tool"] in ("autoholefill", "meshfix") and r["reason"] not in ("", "hidden_lost")]
    wrong += [(r["model"], r["tool"], "second judge") for r in twice if r["model"] == "cube" and r["second"] != ""]
    # and it has to refuse the closed side of the broken cube, or it could be one that takes everything
    wrong += [(r["model"], r["tool"], "second judge") for r in twice if (r["model"], r["tool"]) == ("broken cube", "printprep repair") and r["second"] == ""]
    print("Canaries: " + ("right" if canary and not wrong else f"WRONG {wrong}"))
    return 0 if canary and not wrong else 1


def main():
    if len(sys.argv) == 5 and sys.argv[1] == "tool":
        return tool(*sys.argv[2:])
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="command", required=True)
    r = sub.add_parser("run")
    for name in ("--cli", "--meshes", "--sets", "--out"):
        r.add_argument(name, required=True)
    r.add_argument("--one-thread", action="store_true", help="time every tool a second time on one processor")
    r.add_argument("--tools", default="")
    r.add_argument("--timeout", type=float, default=300)
    sub.add_parser("report").add_argument("rows")
    a = p.parse_args()
    return run(a) if a.command == "run" else report(a.rows)


if __name__ == "__main__":
    sys.exit(main())
