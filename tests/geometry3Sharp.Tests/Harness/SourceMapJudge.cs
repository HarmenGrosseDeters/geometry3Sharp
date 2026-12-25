using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Judges the claims of a SourceMap with its own geometry (no library distances, trees or predicates): every listed
    /// input triangle exists; an On triangle lies on the union of its listed input triangles within the tolerance (its
    /// corners and a barycentric grid of points), each listed triangle is within the tolerance of it, where several are
    /// listed each shares an area with it and their shares cover its area; Unknown and New list nothing.
    /// </summary>
    internal static class SourceMapJudge
    {
        public struct Claim
        {
            public SourceKind Kind;
            public List<TriangleProvenance> Sources;
        }

        public static Claim[] Claims(SourceMap map)
        {
            var claims = new Claim[map.MaxTriangleID];
            for (int t = 0; t < claims.Length; ++t)
                claims[t] = new Claim { Kind = map.Kind(t), Sources = Enumerable.Range(0, map.SourceCount(t)).Select(i => map.Source(t, i)).ToList() };
            return claims;
        }

        /// <summary>
        /// the faults of the claims (empty: none). slivers: accept a listed triangle whose shared area rounds to nothing (the
        /// map decides overlaps exactly, and where the coordinates are rounded, triangles that only touched can share a sliver)
        /// </summary>
        public static List<string> Faults(DMesh3 result, Claim[] claims, IReadOnlyList<DMesh3> inputs, double tolerance, bool slivers = false, int most = 20)
        {
            var faults = new List<string>();
            if (claims.Length != result.MaxTriangleID)
                faults.Add($"{claims.Length} claims for {result.MaxTriangleID} triangle ids");
            // the judge's own rounding
            double size = inputs.Max(m => m.VertexIndices().Select(v => m.GetVertex(v)).Max(p => Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z)))));
            double tol = tolerance + size * 1e-14;
            foreach (int t in result.TriangleIndices()) {
                if (faults.Count >= most || t >= claims.Length)
                    break;
                Claim c = claims[t];
                if (c.Kind == SourceKind.Unknown || c.Kind == SourceKind.New) {
                    if (c.Sources.Count != 0)
                        faults.Add($"{t}: {c.Kind} lists a source");
                    continue;
                }
                if (c.Sources.Count == 0) {
                    faults.Add($"{t}: {c.Kind} lists nothing");
                    continue;
                }
                if (c.Sources.Any(s => s.MeshIndex < 0 || s.MeshIndex >= inputs.Count || !inputs[s.MeshIndex].IsTriangle(s.SourceTriangle))) {
                    faults.Add($"{t}: a source that does not exist");
                    continue;
                }
                for (int i = 1; i < c.Sources.Count; ++i) {
                    TriangleProvenance a = c.Sources[i - 1], b = c.Sources[i];
                    if (a.MeshIndex > b.MeshIndex || (a.MeshIndex == b.MeshIndex && a.SourceTriangle >= b.SourceTriangle))
                        faults.Add($"{t}: sources not sorted or not unique");
                }
                if (c.Kind != SourceKind.On)
                    continue;
                Vector3d[] tri = Corners(result, t);
                Vector3d[][] sources = c.Sources.Select(s => Corners(inputs[s.MeshIndex], s.SourceTriangle)).ToArray();
                const int n = 6;
                for (int i = 0; i <= n; ++i)
                    for (int j = 0; i + j <= n; ++j) {
                        Vector3d p = tri[0] + (double)i / n * (tri[1] - tri[0]) + (double)j / n * (tri[2] - tri[0]);
                        double d = sources.Min(s => Distance(p, s));
                        if (!(d <= tol)) {
                            faults.Add($"{t}: a point {d:G3} from its sources (tolerance {tol:G3})");
                            i = j = n + 1;
                        }
                    }
                Vector3d normal = (tri[1] - tri[0]).Cross(tri[2] - tri[0]);
                double twice = normal.Length;
                double perimeter = (tri[1] - tri[0]).Length + (tri[2] - tri[1]).Length + (tri[0] - tri[2]).Length;
                for (int i = 0; i < sources.Length; ++i)
                    if (!(Distance(tri, sources[i]) <= tol))
                        faults.Add($"{t}: listed source {c.Sources[i].MeshIndex}/{c.Sources[i].SourceTriangle} is away from it");
                if (c.Sources.Count > 1 && twice > 0) {
                    // (the listed triangles cover it, so their shares add up to it at least)
                    double sum = 0;
                    for (int i = 0; i < sources.Length; ++i) {
                        double share = SharedArea(tri, normal / twice, sources[i]);
                        sum += share;
                        if (!slivers && !(share > 0))
                            faults.Add($"{t}: listed source {c.Sources[i].MeshIndex}/{c.Sources[i].SourceTriangle} shares no area");
                    }
                    double area = 0.5 * twice;
                    if (sum < area - perimeter * tol - 1e-12 * area)
                        faults.Add($"{t}: its sources cover {sum / area:P2} of it");
                }
            }
            return faults;
        }

        // between two triangles: 0 where they cross, else a corner of one against the other, or two edges. (A result triangle
        // can be degenerate: the distance to it as a whole is then not a number, and its edges give it)
        static double Distance(Vector3d[] a, Vector3d[] b)
        {
            double d = double.MaxValue;
            void take(double x)
            {
                if (x < d)
                    d = x;
            }
            for (int i = 0; i < 3; ++i) {
                take(Distance(a[i], b));
                take(Distance(b[i], a));
                for (int j = 0; j < 3; ++j)
                    take(SegmentDistance(a[i], a[(i + 1) % 3], b[j], b[(j + 1) % 3]));
            }
            for (int i = 0; i < 3 && d > 0; ++i)
                if (Crosses(a[i], a[(i + 1) % 3], b) || Crosses(b[i], b[(i + 1) % 3], a))
                    d = 0;
            return d;
        }

        static double SegmentDistance(Vector3d p0, Vector3d p1, Vector3d q0, Vector3d q1)
        {
            Vector3d u = p1 - p0, v = q1 - q0, w = p0 - q0;
            double a = u.Dot(u), b = u.Dot(v), c = v.Dot(v), e = u.Dot(w), f = v.Dot(w), det = a * c - b * b;
            double s = det > 1e-14 * a * c ? Math.Max(0, Math.Min(1, (b * f - c * e) / det)) : 0;
            double t = c > 0 ? Math.Max(0, Math.Min(1, (b * s + f) / c)) : 0;
            s = a > 0 ? Math.Max(0, Math.Min(1, (b * t - e) / a)) : 0;
            return (p0 + s * u).Distance(q0 + t * v);
        }

        static bool Crosses(Vector3d p, Vector3d q, Vector3d[] t)
        {
            Vector3d n = (t[1] - t[0]).Cross(t[2] - t[0]);
            double dp = n.Dot(p - t[0]), dq = n.Dot(q - t[0]);
            if (!(dp * dq < 0))
                return false;
            Vector3d x = p + dp / (dp - dq) * (q - p);
            for (int e = 0; e < 3; ++e)
                if ((t[(e + 1) % 3] - t[e]).Cross(x - t[e]).Dot(n) < 0)
                    return false;
            return true;
        }

        static Vector3d[] Corners(DMesh3 m, int t)
        {
            Index3i f = m.GetTriangle(t);
            return new[] { m.GetVertex(f.a), m.GetVertex(f.b), m.GetVertex(f.c) };
        }

        // the area of the source's projection into the plane of the triangle, inside the triangle (Sutherland-Hodgman)
        static double SharedArea(Vector3d[] tri, Vector3d normal, Vector3d[] source)
        {
            Vector3d u = (tri[1] - tri[0]).Normalized, v = normal.Cross(u);
            Func<Vector3d, Vector2d> flat = p => new Vector2d((p - tri[0]).Dot(u), (p - tri[0]).Dot(v));
            var poly = source.Select(flat).ToList();
            var clip = tri.Select(flat).ToArray();
            for (int e = 0; e < 3 && poly.Count > 0; ++e) {
                Vector2d a = clip[e], dir = clip[(e + 1) % 3] - a;
                Func<Vector2d, double> side = p => dir.x * (p.y - a.y) - dir.y * (p.x - a.x);
                var kept = new List<Vector2d>();
                for (int i = 0; i < poly.Count; ++i) {
                    Vector2d p = poly[i], q = poly[(i + 1) % poly.Count];
                    double sp = side(p), sq = side(q);
                    if (sp >= 0)
                        kept.Add(p);
                    if ((sp > 0 && sq < 0) || (sp < 0 && sq > 0))
                        kept.Add(p + sp / (sp - sq) * (q - p));
                }
                poly = kept;
            }
            double twice = 0;
            for (int i = 0; i < poly.Count; ++i) {
                Vector2d p = poly[i], q = poly[(i + 1) % poly.Count];
                twice += p.x * q.y - p.y * q.x;
            }
            return 0.5 * Math.Abs(twice);
        }

        // distance of a point to a triangle (Ericson, Real-Time Collision Detection 5.1.5)
        public static double Distance(Vector3d p, Vector3d[] t)
        {
            Vector3d a = t[0], b = t[1], c = t[2], ab = b - a, ac = c - a, ap = p - a;
            double d1 = ab.Dot(ap), d2 = ac.Dot(ap);
            if (d1 <= 0 && d2 <= 0)
                return ap.Length;
            Vector3d bp = p - b;
            double d3 = ab.Dot(bp), d4 = ac.Dot(bp);
            if (d3 >= 0 && d4 <= d3)
                return bp.Length;
            double vc = d1 * d4 - d3 * d2;
            if (vc <= 0 && d1 >= 0 && d3 <= 0)
                return (p - (a + d1 / (d1 - d3) * ab)).Length;
            Vector3d cp = p - c;
            double d5 = ab.Dot(cp), d6 = ac.Dot(cp);
            if (d6 >= 0 && d5 <= d6)
                return cp.Length;
            double vb = d5 * d2 - d1 * d6;
            if (vb <= 0 && d2 >= 0 && d6 <= 0)
                return (p - (a + d2 / (d2 - d6) * ac)).Length;
            double va = d3 * d6 - d5 * d4;
            if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
                return (p - (b + (d4 - d3) / ((d4 - d3) + (d5 - d6)) * (c - b))).Length;
            double den = 1.0 / (va + vb + vc);
            return (p - (a + vb * den * ab + vc * den * ac)).Length;
        }
    }
}
