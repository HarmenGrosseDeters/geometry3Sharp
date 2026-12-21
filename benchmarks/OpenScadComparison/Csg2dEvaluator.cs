// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.Clipper2;

namespace OpenScadComparison
{
    /// <summary>
    /// Clean-room 2D CSG evaluator feeding OpenSCAD's 2D shapes (circle, square, polygon),
    /// transforms (multmatrix), 2D booleans (union, difference, intersection), and offset()
    /// through geometry3Sharp.Clipper2 (Clipper2Polygons) and GeneralPolygon2d.
    /// </summary>
    public sealed class Csg2dEvaluator
    {
        public static readonly HashSet<string> Supported2dContainers = new HashSet<string>(StringComparer.Ordinal) {
            "group", "union", "difference", "intersection", "multmatrix", "offset", "color", "render"
        };

        public static readonly HashSet<string> Supported2dLeaves = new HashSet<string>(StringComparer.Ordinal) {
            "circle", "square", "polygon"
        };

        public int DefaultFn = 32;
        public Action<string> OnUnsupported;
        public Action<string> OnFail;
        public int DisabledCount;
        public int BackgroundCount;
        public int DebugCount;

        public void ScanUnsupported(CsgNode node)
        {
            if (node.Modifier == CsgModifier.Disable) { DisabledCount++; return; }
            if (node.Modifier == CsgModifier.Background) { BackgroundCount++; return; }
            if (node.Modifier == CsgModifier.Debug) DebugCount++;

            if (Supported2dLeaves.Contains(node.Name) && !node.IsBlock)
                return;

            if (!Supported2dContainers.Contains(node.Name))
                OnUnsupported?.Invoke(node.Name);

            foreach (CsgNode c in node.Children)
                ScanUnsupported(c);
        }

        public List<GeneralPolygon2d> EvalChildren(IReadOnlyList<CsgNode> children, in CsgMatrix4 xform)
        {
            var result = new List<GeneralPolygon2d>();
            foreach (CsgNode c in children) {
                if (c.Modifier == CsgModifier.Disable || c.Modifier == CsgModifier.Background)
                    continue;
                List<GeneralPolygon2d> sub = EvalNode(c, xform);
                if (sub == null) return null;
                result.AddRange(sub);
            }
            return result;
        }

        public List<GeneralPolygon2d> EvalNode(CsgNode node, in CsgMatrix4 xform)
        {
            if (node.Modifier == CsgModifier.Disable || node.Modifier == CsgModifier.Background)
                return new List<GeneralPolygon2d>();

            switch (node.Name) {
                case "group":
                case "union": {
                    var polys = new List<GeneralPolygon2d>();
                    foreach (CsgNode c in node.Children) {
                        if (c.Modifier == CsgModifier.Disable || c.Modifier == CsgModifier.Background)
                            continue;
                        List<GeneralPolygon2d> sub = EvalNode(c, xform);
                        if (sub == null) return null;
                        polys.AddRange(sub);
                    }
                    if (polys.Count <= 1) return polys;
                    return RunUnion(polys);
                }

                case "difference": {
                    var active = node.Children.Where(c => c.Modifier != CsgModifier.Disable && c.Modifier != CsgModifier.Background).ToList();
                    if (active.Count == 0) return new List<GeneralPolygon2d>();
                    List<GeneralPolygon2d> first = EvalNode(active[0], xform);
                    if (first == null) return null;
                    if (first.Count == 0 || active.Count == 1) return first;
                    var clips = new List<GeneralPolygon2d>();
                    for (int i = 1; i < active.Count; ++i) {
                        List<GeneralPolygon2d> sub = EvalNode(active[i], xform);
                        if (sub == null) return null;
                        clips.AddRange(sub);
                    }
                    if (clips.Count == 0) return first;
                    Clipper2Result res = Clipper2Polygons.Difference(first, clips);
                    if (!res.Ok) { OnFail?.Invoke("Clipper2 Difference failed: " + res.Error); return null; }
                    return res.Polygons;
                }

                case "intersection": {
                    var active = node.Children.Where(c => c.Modifier != CsgModifier.Disable && c.Modifier != CsgModifier.Background).ToList();
                    if (active.Count == 0) return new List<GeneralPolygon2d>();
                    List<GeneralPolygon2d> acc = EvalNode(active[0], xform);
                    if (acc == null) return null;
                    for (int i = 1; i < active.Count && acc.Count > 0; ++i) {
                        List<GeneralPolygon2d> next = EvalNode(active[i], xform);
                        if (next == null) return null;
                        if (next.Count == 0) return new List<GeneralPolygon2d>();
                        Clipper2Result res = Clipper2Polygons.Intersection(acc, next);
                        if (!res.Ok) { OnFail?.Invoke("Clipper2 Intersection failed: " + res.Error); return null; }
                        acc = res.Polygons;
                    }
                    return acc;
                }

                case "multmatrix": {
                    if (!CsgMatrix4.TryFromCsgValue(node.GetArg("m", 0), out CsgMatrix4 local)) {
                        OnFail?.Invoke("invalid or non-finite 2D multmatrix");
                        return null;
                    }
                    double det2 = local.M00 * local.M11 - local.M01 * local.M10;
                    if (!double.IsFinite(det2) || det2 == 0.0) {
                        OnFail?.Invoke("singular 2D multmatrix");
                        return null;
                    }
                    CsgMatrix4 combined = CsgMatrix4.Multiply(xform, local);
                    return EvalChildren(node.Children, combined);
                }

                case "offset": {
                    // Evaluate children in local space, apply offset, then transform to world space.
                    List<GeneralPolygon2d> polys = EvalChildren(node.Children, CsgMatrix4.Identity);
                    if (polys == null || polys.Count == 0) return polys;
                    bool hasR = node.TryGetNumber("r", 0, out double rVal);
                    bool hasDelta = node.TryGetNumber("delta", -1, out double deltaVal);
                    CsgValue rArg = node.GetArg("r", 0);
                    CsgValue dArg = node.GetArg("delta", -1);
                    if ((rArg != null && rArg.Kind == CsgValueKind.Number && !double.IsFinite(rArg.NumberValue))
                        || (dArg != null && dArg.Kind == CsgValueKind.Number && !double.IsFinite(dArg.NumberValue))) {
                        OnFail?.Invoke("non-finite offset delta");
                        return null;
                    }
                    bool chamfer = node.GetBool("chamfer", -1, false);
                    double delta = hasR ? rVal : (hasDelta ? deltaVal : 0.0);
                    if (!double.IsFinite(delta)) { OnFail?.Invoke("non-finite offset delta"); return null; }
                    if (delta == 0.0) return TransformPolys(polys, xform);
                    var opts = new Clipper2Options {
                        JoinType = hasR ? JoinType.Round : (chamfer ? JoinType.Bevel : JoinType.Miter),
                    };
                    Clipper2Result res = Clipper2Polygons.Offset(polys, delta, opts);
                    if (!res.Ok) { OnFail?.Invoke("Clipper2 Offset failed: " + res.Error); return null; }
                    return TransformPolys(res.Polygons, xform);
                }

                case "color":
                case "render":
                    return EvalChildren(node.Children, xform);

                case "circle":
                    return TransformPolys(BuildCircle(node), xform);

                case "square":
                    return TransformPolys(BuildSquare(node), xform);

                case "polygon":
                    return TransformPolys(BuildPolygon(node), xform);

                default:
                    OnUnsupported?.Invoke(node.Name);
                    return null;
            }
        }

        List<GeneralPolygon2d> RunUnion(List<GeneralPolygon2d> polys, FillRule fillRule = FillRule.NonZero)
        {
            var opts = new Clipper2Options { FillRule = fillRule };
            Clipper2Result res = Clipper2Polygons.Union(polys, null, opts);
            if (!res.Ok) { OnFail?.Invoke("Clipper2 Union failed: " + res.Error); return null; }
            return res.Polygons;
        }

        List<GeneralPolygon2d> BuildCircle(CsgNode node)
        {
            CsgValue dArg = node.GetArg("d", -1);
            CsgValue rArg = node.GetArg("r", 0);
            if ((dArg != null && dArg.Kind == CsgValueKind.Number && !double.IsFinite(dArg.NumberValue))
                || (rArg != null && rArg.Kind == CsgValueKind.Number && !double.IsFinite(rArg.NumberValue))) {
                OnFail?.Invoke("circle has non-finite radius or diameter");
                return null;
            }
            double r = node.TryGetNumber("d", -1, out double dVal) ? 0.5 * dVal
                : node.TryGetNumber("r", 0, out double rVal) ? rVal : 1.0;
            if (!node.TryGetSegments("$fn", DefaultFn, 3, CsgEvaluator.MaxFn, out int fn, out string fnErr)) {
                OnFail?.Invoke("circle: " + fnErr);
                return null;
            }
            if (!double.IsFinite(r) || r <= 0) return new List<GeneralPolygon2d>();
            var verts = new Vector2d[fn];
            for (int i = 0; i < fn; ++i) {
                double ang = 2.0 * Math.PI * i / fn;
                verts[i] = new Vector2d(r * Math.Cos(ang), r * Math.Sin(ang));
            }
            return new List<GeneralPolygon2d> { new GeneralPolygon2d(new Polygon2d(verts)) };
        }

        List<GeneralPolygon2d> BuildSquare(CsgNode node)
        {
            Vector2d size = new Vector2d(1, 1);
            CsgValue sv = node.GetArg("size", 0);
            if (sv != null && sv.Kind != CsgValueKind.Undef) {
                if (sv.Kind == CsgValueKind.Number) {
                    size = new Vector2d(sv.NumberValue, sv.NumberValue);
                } else if (sv.Kind == CsgValueKind.Array && sv.ArrayValue.Count == 2) {
                    if (sv.ArrayValue[0].Kind != CsgValueKind.Number || sv.ArrayValue[1].Kind != CsgValueKind.Number) {
                        OnFail?.Invoke("square size elements must be numbers");
                        return null;
                    }
                    size = new Vector2d(sv.ArrayValue[0].NumberValue, sv.ArrayValue[1].NumberValue);
                } else {
                    OnFail?.Invoke("square size must be a number or 2-element array");
                    return null;
                }
            }
            if (!double.IsFinite(size.x) || !double.IsFinite(size.y)) {
                OnFail?.Invoke("square has non-finite size");
                return null;
            }
            if (size.x <= 0 || size.y <= 0)
                return new List<GeneralPolygon2d>();
            bool center = node.GetBool("center", 1, false);
            double x0 = center ? -0.5 * size.x : 0.0;
            double y0 = center ? -0.5 * size.y : 0.0;
            double x1 = x0 + size.x;
            double y1 = y0 + size.y;
            var outer = new Polygon2d(new[] {
                new Vector2d(x0, y0), new Vector2d(x1, y0),
                new Vector2d(x1, y1), new Vector2d(x0, y1)
            });
            return new List<GeneralPolygon2d> { new GeneralPolygon2d(outer) };
        }

        List<GeneralPolygon2d> BuildPolygon(CsgNode node)
        {
            if (!node.TryGetArray("points", 0, out List<CsgValue> ptsArr) || ptsArr.Count < 3)
                return new List<GeneralPolygon2d>();
            var pts = new List<Vector2d>(ptsArr.Count);
            foreach (CsgValue pv in ptsArr) {
                if (pv.Kind != CsgValueKind.Array || pv.ArrayValue.Count < 2) {
                    OnFail?.Invoke("polygon point must have at least 2 coordinates");
                    return null;
                }
                if (pv.ArrayValue[0].Kind != CsgValueKind.Number || pv.ArrayValue[1].Kind != CsgValueKind.Number) {
                    OnFail?.Invoke("polygon point coordinates must be numbers");
                    return null;
                }
                double px = pv.ArrayValue[0].NumberValue;
                double py = pv.ArrayValue[1].NumberValue;
                if (!double.IsFinite(px) || !double.IsFinite(py)) {
                    OnFail?.Invoke("polygon point coordinate is non-finite");
                    return null;
                }
                pts.Add(new Vector2d(px, py));
            }

            var loops = new List<GeneralPolygon2d>();
            if (!node.TryGetArray("paths", 1, out List<CsgValue> pathsArr) || pathsArr.Count == 0) {
                var poly = new Polygon2d(pts);
                if (poly.IsClockwise) poly.Reverse();
                loops.Add(new GeneralPolygon2d(poly));
                return RunUnion(loops, FillRule.EvenOdd);
            }

            foreach (CsgValue path in pathsArr) {
                if (path.Kind != CsgValueKind.Array || path.ArrayValue.Count < 3) continue;
                var ring = new List<Vector2d>(path.ArrayValue.Count);
                foreach (CsgValue iv in path.ArrayValue) {
                    if (iv.Kind != CsgValueKind.Number || !double.IsFinite(iv.NumberValue)) {
                        OnFail?.Invoke("polygon path index must be a finite number");
                        return null;
                    }
                    double rounded = Math.Round(iv.NumberValue);
                    if (rounded < 0 || rounded >= pts.Count) {
                        OnFail?.Invoke("polygon path index out of range");
                        return null;
                    }
                    ring.Add(pts[(int)rounded]);
                }
                var poly = new Polygon2d(ring);
                if (poly.IsClockwise) poly.Reverse();
                loops.Add(new GeneralPolygon2d(poly));
            }
            if (loops.Count == 0) return loops;
            // EvenOdd nesting matches OpenSCAD's documented multi-path polygon hole semantics.
            return RunUnion(loops, FillRule.EvenOdd);
        }

        List<GeneralPolygon2d> TransformPolys(List<GeneralPolygon2d> polys, in CsgMatrix4 xform)
        {
            if (polys == null || polys.Count == 0 || xform.IsIdentity)
                return polys;
            double det2 = xform.M00 * xform.M11 - xform.M01 * xform.M10;
            if (!double.IsFinite(det2) || det2 == 0.0) {
                OnFail?.Invoke("singular 2D transform");
                return null;
            }
            var outList = new List<GeneralPolygon2d>(polys.Count);
            foreach (GeneralPolygon2d gp in polys) {
                Polygon2d outer = TransformRing(gp.Outer, xform, det2 < 0);
                var ngp = new GeneralPolygon2d(outer);
                foreach (Polygon2d hole in gp.Holes) {
                    Polygon2d th = TransformRing(hole, xform, det2 < 0);
                    ngp.AddHole(th, bCheckContainment: false);
                }
                outList.Add(ngp);
            }
            return outList;
        }

        static Polygon2d TransformRing(Polygon2d ring, in CsgMatrix4 xform, bool flip)
        {
            var pts = new Vector2d[ring.VertexCount];
            for (int i = 0; i < pts.Length; ++i) {
                Vector2d p = ring[i];
                Vector3d tp = xform.TransformPoint(new Vector3d(p.x, p.y, 0.0));
                pts[i] = new Vector2d(tp.x, tp.y);
            }
            var r = new Polygon2d(pts);
            if (flip) r.Reverse();
            return r;
        }
    }
}
