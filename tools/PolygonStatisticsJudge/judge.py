#!/usr/bin/env python3
"""Exact checker of gs.TerrainPolygonStatistics (issue #3989). Python standard library only, no library code.

A different method from the library's: each polygon is cut into vertical slab trapezoids, every trapezoid is clipped against each
triangle (two surfaces: each triangle pair), and everything is summed in fractions.Fraction. Every reported number must be within the
reported error bound of the exact one, and every bound below its registered ceiling.

    python3 judge.py case.json...

case.json: {"up": "Z"|"Y"|"X", "datum": d, "first": {"v": [[x,y,z]...], "t": [[a,b,c]...]}, "second": null or the same,
"polygons": [{"outer": [[x,y]...], "holes": [[[x,y]...]...], "expect": status of an invalid polygon, else absent}],
"status": "Ok"|"PartialFailure", "results": [{"status", "polygonArea", "coveredArea", "uncoveredArea", "firstOnlyArea",
"secondOnlyArea", "neitherArea", "minimum", "maximum", "mean", "integral", "positivePart", "negativePart", "areaErrorBound",
"valueErrorBound", "integralErrorBound"}]}
"""
import json
import math
import sys
from fractions import Fraction as F

AREAS = ("polygonArea", "coveredArea", "uncoveredArea", "firstOnlyArea", "secondOnlyArea", "neitherArea")
VALUES = ("minimum", "maximum", "mean")
INTEGRALS = ("integral", "positivePart", "negativePart")
CEILING = F(1, 10 ** 9)


def plan(v, up):
    """(plan x, plan y, height), the cyclic permutation of TerrainUpAxis"""
    x, y, z = (F(c) for c in v)
    return (x, y, z) if up == "Z" else (z, x, y) if up == "Y" else (y, z, x)


def area2(p):
    """twice the signed area of a ring"""
    return sum(p[i - 1][0] * p[i][1] - p[i][0] * p[i - 1][1] for i in range(len(p)))


def side(a, b, p):
    return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])


def clip(poly, value):
    """the part of a convex polygon where the linear function value is >= 0"""
    out = []
    v = [value(p) for p in poly]
    for i, p in enumerate(poly):
        q, vp, vq = poly[i - 1], v[i], v[i - 1]
        if vp * vq < 0:
            t = vq / (vq - vp)
            out.append((q[0] + t * (p[0] - q[0]), q[1] + t * (p[1] - q[1])))
        if vp >= 0:
            out.append(p)
    return out


class Triangle:
    def __init__(self, a, b, c):
        if side(a, b, c) < 0:
            b, c = c, b
        self.p = [a[:2], b[:2], c[:2]]
        det = side(a, b, c)
        ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
        gx, gy = (uz * vy - vz * uy) / det, (ux * vz - vx * uz) / det
        self.plane = (gx, gy, a[2] - gx * a[0] - gy * a[1])
        self.box = box(self.p)

    def clip(self, poly):
        for i in range(3):
            a, b = self.p[i - 1], self.p[i]
            poly = clip(poly, lambda p: side(a, b, p))
            if len(poly) < 3:
                return []
        return poly


def box(points):
    return (min(p[0] for p in points), max(p[0] for p in points), min(p[1] for p in points), max(p[1] for p in points))


def meet(a, b):
    """do two boxes overlap with positive width"""
    return a[0] < b[1] and b[0] < a[1] and a[2] < b[3] and b[2] < a[3]


class Buckets:
    """triangles by the cells of a uniform grid their boxes reach, to find the ones near a box without testing all"""

    def __init__(self, tris):
        self.tris = tris
        n = max(1, int(len(tris) ** 0.5))
        self.x = float(min((t.box[0] for t in tris), default=0))
        self.y = float(min((t.box[2] for t in tris), default=0))
        self.w = (float(max((t.box[1] for t in tris), default=1)) - self.x) / n or 1.0
        self.h = (float(max((t.box[3] for t in tris), default=1)) - self.y) / n or 1.0
        self.n = n
        self.cells = {}
        for i, t in enumerate(tris):
            for key in self.keys(t.box):
                self.cells.setdefault(key, []).append(i)

    def keys(self, b):
        def index(v, lo, size):
            return min(self.n, max(-1, math.floor((float(v) - lo) / size)))
        for i in range(index(b[0], self.x, self.w), index(b[1], self.x, self.w) + 1):
            for j in range(index(b[2], self.y, self.h), index(b[3], self.y, self.h) + 1):
                yield i, j

    def near(self, b):
        found = set()
        for key in self.keys(b):
            found.update(self.cells.get(key, ()))
        return [self.tris[i] for i in sorted(found) if meet(self.tris[i].box, b)]


def triangles(mesh, up):
    v = [plan(p, up) for p in mesh["v"]]
    out = []
    for t in mesh["t"]:
        a, b, c = v[t[0]], v[t[1]], v[t[2]]
        if side(a, b, c) != 0:          # a vertical triangle has no plan area
            out.append(Triangle(a, b, c))
    return out


def extent(mesh):
    return max(max(F(p[c]) for p in mesh["v"]) - min(F(p[c]) for p in mesh["v"]) for c in range(3))


def ring(points):
    """closing point and repeats directly after each other dropped"""
    out = []
    for p in points:
        q = (F(p[0]), F(p[1]))
        if not out or q != out[-1]:
            out.append(q)
    if len(out) > 1 and out[-1] == out[0]:
        out.pop()
    return out


def trapezoids(rings):
    """convex pieces of the polygon with holes (even-odd), one column per pair of neighbouring vertex x values"""
    xs = sorted({p[0] for r in rings for p in r})
    edges = [(r[i - 1], r[i]) for r in rings for i in range(len(r)) if r[i - 1][0] != r[i][0]]
    for x0, x1 in zip(xs, xs[1:]):
        spans = []
        for a, b in edges:
            if min(a[0], b[0]) <= x0 and max(a[0], b[0]) >= x1:
                slope = (b[1] - a[1]) / (b[0] - a[0])
                spans.append((a[1] + slope * (x0 - a[0]), a[1] + slope * (x1 - a[0])))
        spans.sort(key=lambda s: s[0] + s[1])
        for lo, hi in zip(spans[::2], spans[1::2]):
            quad = []
            for p in ((x0, lo[0]), (x1, lo[1]), (x1, hi[1]), (x0, hi[0])):
                if not quad or p != quad[-1]:
                    quad.append(p)
            if len(quad) > 2 and quad[0] == quad[-1]:
                quad.pop()
            if len(quad) > 2:
                yield quad


def integrate(poly, f):
    """(area, integral of the linear function f) of a convex polygon"""
    area = total = F(0)
    v = [f(p) for p in poly]
    for i in range(1, len(poly) - 1):
        a = side(poly[0], poly[i], poly[i + 1]) / 2
        area += a
        total += a * (v[0] + v[i] + v[i + 1]) / 3
    return area, total


class Stats:
    def __init__(self, datum):
        self.datum = datum
        self.covered = self.integral = self.positive = self.negative = self.raw = F(0)
        self.low = self.high = None

    def add(self, poly, plane):
        """plane: the height (two surfaces: the difference) as gx x + gy y + c"""
        gx, gy, c = plane
        value = lambda p: gx * p[0] + gy * p[1] + c
        area, raw = integrate(poly, value)
        if area == 0:
            return
        self.covered += area
        self.raw += raw
        self.integral += raw - self.datum * area
        for sign in (1, -1):
            part = clip(poly, lambda p: sign * (value(p) - self.datum))
            if len(part) > 2:
                amount = sign * integrate(part, lambda p: value(p) - self.datum)[1]
                if sign > 0:
                    self.positive += amount
                else:
                    self.negative += amount
        for p in poly:
            h = value(p)
            self.low = h if self.low is None or h < self.low else self.low
            self.high = h if self.high is None or h > self.high else self.high


def exact(polygon, first, second, datum):
    """the exact numbers of one polygon; first, second: Buckets of a surface (second None: one surface)"""
    rings = [ring(polygon["outer"])] + [ring(h) for h in polygon.get("holes", [])]
    st = Stats(datum)
    total = in_first = in_second = F(0)
    for trap in trapezoids(rings):
        total += area2(trap) / 2
        tbox = box(trap)
        for t2 in second.near(tbox) if second is not None else []:
            part = t2.clip(trap)
            if part:
                in_second += area2(part) / 2
        for t1 in first.near(tbox):
            part = t1.clip(trap)
            if not part or area2(part) == 0:
                continue
            in_first += area2(part) / 2
            if second is None:
                st.add(part, t1.plane)
                continue
            for t2 in second.near(box(part)):
                both = t2.clip(part)
                if both:
                    st.add(both, tuple(b - a for a, b in zip(t1.plane, t2.plane)))
    out = {"polygonArea": total, "coveredArea": st.covered, "uncoveredArea": total - st.covered,
           "firstOnlyArea": F(0), "secondOnlyArea": F(0), "neitherArea": F(0)}
    if second is not None:
        out.update(firstOnlyArea=in_first - st.covered, secondOnlyArea=in_second - st.covered,
                   neitherArea=total - in_first - in_second + st.covered)
    if st.covered > 0:
        out.update(minimum=st.low, maximum=st.high, mean=st.raw / st.covered, integral=st.integral,
                   positivePart=st.positive, negativePart=st.negative)
    return out


def number(x):
    return float(x) if isinstance(x, str) else x


def compare(want, got, floor):
    """the violations of one result against the exact numbers; floor: the smallest H (2^-20 of the extent)"""
    bad = []
    covered = want["coveredArea"] > 0
    status = "Ok" if covered else "NoCoverage"
    if got["status"] != status:
        return ["status %s, expected %s" % (got["status"], status)]
    bounds = {}
    for name in ("areaErrorBound", "valueErrorBound", "integralErrorBound"):
        b = number(got[name])
        if not covered and name != "areaErrorBound":
            continue
        if not (math.isfinite(b) and b >= 0):
            return ["%s = %r" % (name, b)]
        bounds[name] = F(b)
    for names, bound in ((AREAS, "areaErrorBound"), (VALUES, "valueErrorBound"), (INTEGRALS, "integralErrorBound")):
        for name in names:
            x = number(got[name])
            if name not in want:
                if not math.isnan(x):
                    bad.append("%s = %r without covered area, expected NaN" % (name, x))
                continue
            if not math.isfinite(x):
                bad.append("%s = %r, exact %.17g" % (name, x, float(want[name])))
            elif names is AREAS and want[name] == 0 and name != "polygonArea":
                if x != 0:
                    bad.append("%s = %r, exactly 0 expected" % (name, x))
            elif abs(F(x) - want[name]) > bounds[bound]:
                bad.append("%s = %.17g, exact %.17g, off by %.3g with bound %.3g"
                           % (name, x, float(want[name]), float(abs(F(x) - want[name])), float(bounds[bound])))
    if bounds["areaErrorBound"] > CEILING * want["polygonArea"]:
        bad.append("areaErrorBound %.3g above its ceiling" % float(bounds["areaErrorBound"]))
    if covered:
        h = max(floor, want["largest"])
        if bounds["valueErrorBound"] > CEILING * h:
            bad.append("valueErrorBound %.3g above its ceiling" % float(bounds["valueErrorBound"]))
        if bounds["integralErrorBound"] > CEILING * h * want["polygonArea"]:
            bad.append("integralErrorBound %.3g above its ceiling" % float(bounds["integralErrorBound"]))
    return bad


def judge(case):
    """the list of violations; empty: the case passes"""
    up = case.get("up", "Z")
    datum = F(case.get("datum", 0))
    meshes = [case["first"]] + ([case["second"]] if case.get("second") else [])
    tris = [Buckets(triangles(m, up)) for m in meshes]
    second = tris[1] if len(tris) > 1 else None
    floor = max(extent(m) for m in meshes) / 2 ** 20
    polygons, results = case["polygons"], case["results"]
    if len(polygons) != len(results):
        return ["%d results for %d polygons" % (len(results), len(polygons))]
    bad = []
    for i, (polygon, got) in enumerate(zip(polygons, results)):
        if "expect" in polygon:
            if got["status"] != polygon["expect"]:
                bad.append("polygon %d: status %s, expected %s" % (i, got["status"], polygon["expect"]))
            continue
        want = exact(polygon, tris[0], second, datum)
        if "minimum" in want:       # H of the ceilings: the largest height or difference used
            want["largest"] = max(abs(want[k] - d) for k in ("minimum", "maximum") for d in (0, datum))
        bad += ["polygon %d: %s" % (i, b) for b in compare(want, got, floor)]
    all_ok = all(r["status"] == "Ok" for r in results)
    if case["status"] != ("Ok" if all_ok else "PartialFailure"):
        bad.append("status %s with %s polygons Ok" % (case["status"], "all" if all_ok else "not all"))
    return bad


def main(paths):
    failed = 0
    for path in paths:
        with open(path) as f:
            bad = judge(json.load(f))
        print("%s: %s" % (path, "PASS" if not bad else "FAIL"))
        for b in bad[:20]:
            print("  " + b)
        failed += bool(bad)
    return 1 if failed or not paths else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
