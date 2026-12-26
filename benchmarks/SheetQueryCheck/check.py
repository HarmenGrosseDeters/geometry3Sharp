#!/usr/bin/env python3
"""Judge for MeshSheetQuery2d results in exact fractions; it uses no library code (rules: issue #3981).

  python3 check.py FILE.json...   judges dumps written by the runner; exit 1 on any disagreement
  python3 check.py --selftest     plants errors into a correct result; exit 1 if one is accepted
"""
import copy
import json
import math
import sys
from fractions import Fraction as F

BARY_TOL = F(1, 2 ** 38)


def orient(a, b, c):
    d = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    return (d > 0) - (d < 0)


def area2d(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def on_segment(p, a, b):
    return (orient(a, b, p) == 0 and min(a[0], b[0]) <= p[0] <= max(a[0], b[0])
            and min(a[1], b[1]) <= p[1] <= max(a[1], b[1]))


class Model:
    def __init__(self, vertices, triangles, split_at_groups, wall_normal_z=0.0):
        self.v = {int(r[0]): (F(r[1]), F(r[2]), F(r[3])) for r in vertices}
        fv = {int(r[0]): (r[1], r[2]) for r in vertices}
        self.tri = {int(r[0]): (int(r[1]), int(r[2]), int(r[3])) for r in triangles}
        group = {int(r[0]): int(r[4]) for r in triangles}
        self.sign = {}
        self.vertical = set()
        limit = F(wall_normal_z) ** 2
        for t, c in self.tri.items():
            a, b, d = (self.v[i] for i in c)
            self.sign[t] = orient(a, b, d)
            if self.sign[t] == 0:
                flat = (orient((a[0], a[2]), (b[0], b[2]), (d[0], d[2])) == 0 and
                        orient((a[1], a[2]), (b[1], b[2]), (d[1], d[2])) == 0)
                if not flat:
                    self.vertical.add(t)
            elif limit:
                u = [b[i] - a[i] for i in range(3)]
                w = [d[i] - a[i] for i in range(3)]
                n = (u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0])
                if n[2] ** 2 <= limit * sum(x * x for x in n):
                    self.vertical.add(t)
                    self.sign[t] = 0
        edges = {}
        for t, c in self.tri.items():
            for i in range(3):
                edges.setdefault(frozenset((c[i], c[(i + 1) % 3])), []).append(t)
        near = {t: [] for t in self.tri}
        for ts in edges.values():
            if len(ts) > 2:
                raise ValueError("non-manifold edge: not a DMesh3")
            if len(ts) == 2:
                s, t = ts
                if self.sign[s] != 0 and self.sign[s] == self.sign[t] and (not split_at_groups or group[s] == group[t]):
                    near[s].append(t)
                    near[t].append(s)
        self.sheet = {}
        count = 0
        for t in sorted(self.tri):
            if self.sign[t] == 0:
                self.sheet[t] = -1
            elif t not in self.sheet:
                stack = [t]
                self.sheet[t] = count
                while stack:
                    for n in near[stack.pop()]:
                        if n not in self.sheet:
                            self.sheet[n] = count
                            stack.append(n)
                count += 1
        self.sheet_count = count
        # plan grid over double boxes (comparisons of doubles are exact)
        self.boxes = {}
        for t, c in self.tri.items():
            xs = [fv[i][0] for i in c]
            ys = [fv[i][1] for i in c]
            self.boxes[t] = (min(xs), min(ys), max(xs), max(ys))
        n = max(1, int(math.sqrt(len(self.tri))))
        if self.boxes:
            self.x0 = min(b[0] for b in self.boxes.values())
            self.y0 = min(b[1] for b in self.boxes.values())
            span = max(max(b[2] for b in self.boxes.values()) - self.x0,
                       max(b[3] for b in self.boxes.values()) - self.y0)
            self.cell = span / n if span > 0 else 1.0
        else:
            self.x0 = self.y0 = 0.0
            self.cell = 1.0
        self.grid, self.big = {}, []
        for t, b in self.boxes.items():
            i0, j0, i1, j1 = self._key(b[0], b[1]) + self._key(b[2], b[3])
            if (i1 - i0 + 1) * (j1 - j0 + 1) > 64:
                self.big.append(t)
                continue
            for i in range(i0, i1 + 1):
                for j in range(j0, j1 + 1):
                    self.grid.setdefault((i, j), []).append(t)

    def _key(self, x, y):
        return (math.floor((x - self.x0) / self.cell), math.floor((y - self.y0) / self.cell))

    def candidates(self, x, y):
        for t in self.grid.get(self._key(x, y), []) + self.big:
            b = self.boxes[t]
            if b[0] <= x <= b[2] and b[1] <= y <= b[3]:
                yield t

    def query(self, x, y):
        """(hits, vertical): hits {(sheet, triangle): [(w0,w1,w2), height, zrange, zmax]} as a list per key."""
        p = (F(x), F(y))
        points = {}  # (sheet, surface point) -> smallest triangle
        vertical = []
        for t in self.candidates(x, y):
            c = self.tri[t]
            a = [self.v[i] for i in c]
            if t in self.vertical and area2d(a[0], a[1], a[2]) != 0:
                sides = [orient(a[1], a[2], p), orient(a[2], a[0], p), orient(a[0], a[1], p)]
                if not (min(sides) < 0 < max(sides)):
                    total = area2d(a[0], a[1], a[2])
                    w = (area2d(p, a[1], a[2]) / total, area2d(a[0], p, a[2]) / total, area2d(a[0], a[1], p) / total)
                    z = sum(w[i] * a[i][2] for i in range(3))
                    vertical.append((t, z, z, a))
                continue
            if t in self.vertical:
                zs = []
                for i in range(3):
                    u, w = a[i], a[(i + 1) % 3]
                    if not on_segment(p, u, w):
                        continue
                    dx, dy = w[0] - u[0], w[1] - u[1]
                    if dx == 0 and dy == 0:
                        zs += [u[2], w[2]]
                    else:
                        s = (p[0] - u[0]) / dx if dx != 0 else (p[1] - u[1]) / dy
                        zs.append(u[2] + s * (w[2] - u[2]))
                if zs:
                    vertical.append((t, min(zs), max(zs), a))
                continue
            sign = self.sign[t]
            if sign == 0:
                continue
            sides = [orient(a[1], a[2], p), orient(a[2], a[0], p), orient(a[0], a[1], p)]
            if any(s * sign < 0 for s in sides):
                continue
            zero = [i for i in range(3) if sides[i] == 0]
            if len(zero) == 2:
                corner = 3 - sum(zero)
                key = ("v", c[corner])
            elif len(zero) == 1:
                key = ("e",) + tuple(sorted(c[i] for i in range(3) if i != zero[0]))
            else:
                key = ("t", t)
            k = (self.sheet[t], key)
            if k not in points or t < points[k]:
                points[k] = t
        hits = []
        for (sheet, _), t in points.items():
            a = [self.v[i] for i in self.tri[t]]
            total = area2d(a[0], a[1], a[2])
            w = (area2d(p, a[1], a[2]) / total, area2d(a[0], p, a[2]) / total, area2d(a[0], a[1], p) / total)
            height = sum(w[i] * a[i][2] for i in range(3))
            hits.append((sheet, t, w, height, a))
        hits.sort(key=lambda h: (h[3], h[0], h[1]))
        vertical.sort(key=lambda r: r[0])
        return hits, vertical


def height_tolerance(corners):
    zs = [c[2] for c in corners]
    return (max(zs) - min(zs)) * F(1, 2 ** 38) + max(abs(z) for z in zs) * F(1, 2 ** 51) + F(1, 2 ** 1074)


def judge(dump):
    """List of disagreements (empty: the result is right)."""
    model = Model(dump["vertices"], dump["triangles"], dump["splitAtGroups"], dump.get("wallNormalZ", 0.0))
    bad = []
    if dump["sheetCount"] != model.sheet_count:
        bad.append("sheet count %s, judge %s" % (dump["sheetCount"], model.sheet_count))
    given = {int(t): s for t, s in dump["sheetOf"]}
    if given != model.sheet:
        wrong = [t for t in model.sheet if given.get(t) != model.sheet[t]]
        bad.append("sheet ids differ on %d triangles, first %s" % (len(wrong), wrong[:3]))
    for index, q in enumerate(dump["queries"]):
        x, y = q["p"]
        hits, vertical = model.query(x, y)
        status = "OnVertical" if vertical else "Hit" if hits else "NoHit"
        where = "query %d at (%r, %r): " % (index, x, y)
        if q["status"] != status:
            bad.append(where + "status %s, judge %s" % (q["status"], status))
        mine = sorted((h[0], h[1]) for h in hits)
        theirs = sorted((h[0], h[1]) for h in q["hits"])
        if mine != theirs:
            bad.append(where + "hits (sheet, triangle) %s, judge %s" % (theirs, mine))
            continue
        exact = {(h[0], h[1]): h for h in hits}
        previous = None
        for sheet, t, w0, w1, w2, height in q["hits"]:
            _, _, w, z, corners = exact[(sheet, t)]
            for got, want in zip((w0, w1, w2), w):
                if (want in (0, 1) and F(got) != want) or abs(F(got) - want) > BARY_TOL:
                    bad.append(where + "triangle %d barycentric %r, judge %s" % (t, got, float(want)))
            if abs(F(height) - z) > height_tolerance(corners):
                bad.append(where + "triangle %d height %r, judge %r" % (t, height, float(z)))
            order = (height, sheet, t)
            if previous is not None and order < previous:
                bad.append(where + "hits out of order")
            previous = order
        if [r[0] for r in q["vertical"]] != [r[0] for r in vertical]:
            bad.append(where + "vertical %s, judge %s" % ([r[0] for r in q["vertical"]], [r[0] for r in vertical]))
            continue
        for (t, lo, hi), (_, elo, ehi, corners) in zip(q["vertical"], vertical):
            tol = height_tolerance(corners)
            if abs(F(lo) - elo) > tol or abs(F(hi) - ehi) > tol:
                bad.append(where + "vertical triangle %d z [%r, %r], judge [%r, %r]" % (t, lo, hi, float(elo), float(ehi)))
    return bad


def reference(vertices, triangles, split, points):
    """A correct dump, rounded from the judge's own values: the base of the self-test."""
    model = Model(vertices, triangles, split)
    queries = []
    for x, y in points:
        hits, vertical = model.query(x, y)
        queries.append({
            "p": [x, y],
            "status": "OnVertical" if vertical else "Hit" if hits else "NoHit",
            "hits": [[s, t] + [float(v) for v in w] + [float(z)] for s, t, w, z, _ in hits],
            "vertical": [[t, float(lo), float(hi)] for t, lo, hi, _ in vertical],
        })
    return {"vertices": vertices, "triangles": triangles, "splitAtGroups": split,
            "sheetCount": model.sheet_count, "sheetOf": [[t, s] for t, s in model.sheet.items()], "queries": queries}


def selftest():
    # Two unit squares, the lower at z = 0, the upper (not connected) sloped, and a wall under the edge x = 1 of the upper.
    vertices = [[0, 0.0, 0.0, 0.0], [1, 1.0, 0.0, 0.0], [2, 1.0, 1.0, 0.0], [3, 0.0, 1.0, 0.0],
                [4, 0.0, 0.0, 1.0], [5, 1.0, 0.0, 2.0], [6, 1.0, 1.0, 3.0], [7, 0.0, 1.0, 1.5],
                [8, 1.0, 0.0, 0.5], [9, 1.0, 1.0, 0.5]]
    triangles = [[0, 0, 1, 2, 0], [1, 0, 2, 3, 0], [2, 4, 5, 6, 0], [3, 4, 6, 7, 0], [4, 8, 9, 6, 0], [5, 8, 6, 5, 0]]
    points = [(0.5, 0.5), (0.25, 0.125), (0.0, 0.0), (1.0, 0.25), (3.0, 3.0), (0.1, 0.7)]
    good = reference(vertices, triangles, False, points)
    errors = []
    assert good["sheetCount"] == 2
    assert [len(q["hits"]) for q in good["queries"]] == [2, 2, 2, 2, 0, 2]
    assert [q["status"] for q in good["queries"]] == ["Hit", "Hit", "Hit", "OnVertical", "NoHit", "Hit"]
    assert [r[0] for r in good["queries"][3]["vertical"]] == [4, 5]
    if judge(good):
        errors.append("the correct result is rejected: %s" % judge(good)[:3])

    def planted(name, change):
        dump = copy.deepcopy(good)
        change(dump)
        if not judge(dump):
            errors.append("accepted: " + name)

    q = lambda d, i: d["queries"][i]
    planted("dropped hit", lambda d: q(d, 0)["hits"].pop())
    planted("hit per triangle at a shared edge", lambda d: q(d, 0)["hits"].append([0, 1] + q(d, 0)["hits"][0][2:]))
    planted("wrong triangle of a shared edge", lambda d: q(d, 0)["hits"][0].__setitem__(1, 1))
    planted("wrong sheet id in a hit", lambda d: q(d, 1)["hits"][0].__setitem__(0, 1))
    planted("merged sheets", lambda d: (d.__setitem__("sheetCount", 1), d.__setitem__("sheetOf", [[t, 0 if s >= 0 else -1] for t, s in d["sheetOf"]])))
    planted("height off by 1e-9 relative", lambda d: q(d, 1)["hits"][1].__setitem__(5, q(d, 1)["hits"][1][5] * (1 + 1e-9)))
    planted("swapped barycentrics", lambda d: q(d, 1)["hits"][0].__setitem__(slice(2, 4), q(d, 1)["hits"][0][2:4][::-1]))
    planted("barycentric not exactly zero on an edge", lambda d: q(d, 0)["hits"][0].__setitem__(3, 1e-17))
    planted("hits out of order", lambda d: q(d, 0)["hits"].reverse())
    planted("missing vertical interval", lambda d: q(d, 3)["vertical"].pop())
    planted("vertical interval too short", lambda d: q(d, 3)["vertical"][0].__setitem__(2, q(d, 3)["vertical"][0][2] - 1e-6))
    planted("status Hit on a wall", lambda d: q(d, 3).__setitem__("status", "Hit"))
    planted("status Hit beside the model", lambda d: q(d, 4).__setitem__("status", "Hit"))
    planted("invented hit beside the model", lambda d: q(d, 4).update(status="Hit", hits=[[0, 0, 1.0, 0.0, 0.0, 0.0]]))
    for e in errors:
        print(e)
    # A wall that is not exactly vertical: its plan triangle has area, and only a threshold makes it a wall.
    lean = [list(v) for v in vertices]
    lean[8][1] = lean[9][1] = 1.0 - 2.0 ** -20
    walls = reference(lean, triangles, False, [(1.0 - 2.0 ** -22, 0.5)])
    walls["wallNormalZ"] = 1e-5
    model = Model(lean, triangles, False, 1e-5)
    hits, vertical = model.query(1.0 - 2.0 ** -22, 0.5)
    assert [r[0] for r in vertical] == [5] and sorted(model.vertical) == [4, 5] and model.sheet_count == 2
    assert Model(lean, triangles, False).vertical == set() and len(Model(lean, triangles, False).query(1.0 - 2.0 ** -22, 0.5)[0]) == 3
    if not judge(walls):
        errors.append("accepted: a wall counted as a sheet under a wall threshold")
    print("selftest: %s" % ("FAILED" if errors else "ok, 15 planted errors rejected"))
    return 1 if errors else 0


def main(argv):
    if argv == ["--selftest"]:
        return selftest()
    failed = 0
    for path in argv:
        with open(path) as f:
            dump = json.load(f)
        bad = judge(dump)
        hits = sum(len(q["hits"]) for q in dump["queries"])
        print("%s: %d triangles, %d sheets, %d queries, %d hits, %d on vertical, %d disagreements" %
              (dump.get("name", path), len(dump["triangles"]), dump["sheetCount"], len(dump["queries"]), hits,
               sum(q["status"] == "OnVertical" for q in dump["queries"]), len(bad)))
        for line in bad[:5]:
            print("  " + line)
        failed += bool(bad)
    return 1 if failed or not argv else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
