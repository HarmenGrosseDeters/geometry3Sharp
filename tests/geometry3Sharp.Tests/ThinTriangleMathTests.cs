using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using Xunit;

#pragma warning disable CS0618 // QueryTuple2d is obsolete; its answers stay pinned until it is removed

namespace geometry3Sharp.Tests
{
    // MathUtil.BarycentricCoords and AspectRatio of thin triangles, point-in-triangle queries of triangles without area (#3930, wave R11)
    public class ThinTriangleMathTests
    {
        // weights of V0 and V1 from integer coordinates, exact up to the last division
        static Vector3d ExactWeights(long[] p, long[] a, long[] b, long[] c)
        {
            BigInteger[] sub(long[] u, long[] v) => new BigInteger[] { (BigInteger)u[0] - v[0], (BigInteger)u[1] - v[1], (BigInteger)u[2] - v[2] };
            BigInteger[] cross(BigInteger[] u, BigInteger[] v) => new[] { u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0] };
            BigInteger dot(BigInteger[] u, BigInteger[] v) => u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
            BigInteger[] ac = sub(a, c), bc = sub(b, c), pc = sub(p, c), n = cross(ac, bc);
            double ratio(BigInteger num, BigInteger den) => (double)(num * BigInteger.Pow(10, 25) / den) * 1e-25;
            BigInteger area = dot(n, n), wa = dot(cross(pc, bc), n), wb = dot(cross(ac, pc), n);
            return new Vector3d(ratio(wa, area), ratio(wb, area), ratio(area - wa - wb, area));
        }

        static Vector3d V(long[] p) => new Vector3d(p[0], p[1], p[2]);

        static double MaxDifference(Vector3d a, Vector3d b) =>
            Math.Max(Math.Abs(a.x - b.x), Math.Max(Math.Abs(a.y - b.y), Math.Abs(a.z - b.z)));

        [Fact]
        public void Barycentric_RandomSliversAgainstExactWeights()
        {
            var random = new Random(1);
            double thinnest = 1;
            for (int i = 0; i < 20000; ++i) {
                bool flat = i % 2 == 0;
                long next(int range) => random.Next(-range, range + 1);
                int far = 1 << random.Next(3, 20), off = 1 << random.Next(0, 4);
                // c is near the middle of the edge ab, p somewhere near the edge
                var a = new long[] { next(100), next(100), flat ? 0 : next(100) };
                var d = new long[] { next(far), next(far), flat ? 0 : next(far) };
                var b = new long[] { a[0] + 2 * d[0], a[1] + 2 * d[1], a[2] + 2 * d[2] };
                var c = new long[] { a[0] + d[0] + next(off), a[1] + d[1] + next(off), flat ? 0 : a[2] + d[2] + next(off) };
                var p = new long[] { a[0] + d[0] / 2 + next(off), a[1] + d[1] / 2 + next(off), flat ? 0 : a[2] + d[2] / 2 + next(off) };
                double length = Math.Max(V(a).Distance(V(b)), Math.Max(V(b).Distance(V(c)), V(c).Distance(V(a))));
                double height = MathUtil.Area(V(a), V(b), V(c)) * 2 / length;
                if (!(height > 0))
                    continue;
                thinnest = Math.Min(thinnest, height / length);
                // one rounding of a coordinate moves a weight by about epsilon * length / height
                double allowed = 16 * MathUtil.Epsilon * length / height;
                Vector3d exact = ExactWeights(p, a, b, c);
                double size = Math.Max(1, Math.Max(Math.Abs(exact.x), Math.Abs(exact.y)));
                Vector3d weights = MathUtil.BarycentricCoords(V(p), V(a), V(b), V(c));
                Assert.True(MaxDifference(exact, weights) <= allowed * size, "3D, case " + i + ": " + MaxDifference(exact, weights) + " > " + allowed * size);
                if (flat) {
                    Vector3d weights2 = MathUtil.BarycentricCoords(V(p).xy, V(a).xy, V(b).xy, V(c).xy);
                    Assert.True(MaxDifference(exact, weights2) <= allowed * size, "2D, case " + i + ": " + MaxDifference(exact, weights2) + " > " + allowed * size);
                }
            }
            Assert.True(thinnest < 1e-5, "no thin triangle among the cases: " + thinnest);
        }

        [Fact]
        public void Barycentric_CentroidOfSliver()
        {
            Vector3d a = new Vector3d(0, 0, 0), b = new Vector3d(300000, 0, 0), c = new Vector3d(90000, 3, 0), p = new Vector3d(130000, 1, 0);
            var third = new Vector3d(1 / 3.0, 1 / 3.0, 1 / 3.0);
            Assert.True(MaxDifference(third, MathUtil.BarycentricCoords(p, a, b, c)) < 1e-15);
            Assert.True(MaxDifference(third, MathUtil.BarycentricCoords(p.xy, a.xy, b.xy, c.xy)) < 1e-15);
        }

        // a corner has the weight 1 and the others 0, bit for bit
        [Fact]
        public void Barycentric_CornersAreExact()
        {
            var random = new Random(2);
            Vector3d next() => new Vector3d(random.NextDouble(), random.NextDouble(), random.NextDouble()) * 100 - new Vector3d(50, 20, 0);
            for (int i = 0; i < 2000; ++i) {
                Vector3d a = next(), b = next(), c = next();
                Assert.Equal(new Vector3d(1, 0, 0), MathUtil.BarycentricCoords(a, a, b, c));
                Assert.Equal(new Vector3d(0, 1, 0), MathUtil.BarycentricCoords(b, a, b, c));
                Assert.Equal(new Vector3d(0, 0, 1), MathUtil.BarycentricCoords(c, a, b, c));
                Assert.Equal(new Vector3d(1, 0, 0), MathUtil.BarycentricCoords(a.xy, a.xy, b.xy, c.xy));
                Assert.Equal(new Vector3d(0, 1, 0), MathUtil.BarycentricCoords(b.xy, a.xy, b.xy, c.xy));
                Assert.Equal(new Vector3d(0, 0, 1), MathUtil.BarycentricCoords(c.xy, a.xy, b.xy, c.xy));
            }
        }

        // a point beside the plane has the weights of its foot point
        [Fact]
        public void Barycentric_PointOffThePlane()
        {
            var random = new Random(3);
            Vector3d next() => new Vector3d(random.NextDouble(), random.NextDouble(), random.NextDouble());
            for (int i = 0; i < 2000; ++i) {
                Vector3d a = next(), b = next(), c = next(), normal = MathUtil.Normal(a, b, c);
                if (MathUtil.Area(a, b, c) < 0.05)
                    continue;
                var expected = new Vector3d(0.2 + random.NextDouble(), random.NextDouble() - 0.5, 0);
                expected.z = 1 - expected.x - expected.y;
                Vector3d p = expected.x * a + expected.y * b + expected.z * c + (random.NextDouble() - 0.5) * normal;
                Assert.True(MaxDifference(expected, MathUtil.BarycentricCoords(p, a, b, c)) < 1e-13);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void WeightsAndAspectRatio_Invariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            Vector3d a = new Vector3d(0.1, 0.2, 0.3), b = new Vector3d(30.7, 1.9, 4.3), c = new Vector3d(12.3, 1.4, 2.2), p = new Vector3d(14.1, 1.3, 2.4);
            Vector3d weights = MathUtil.BarycentricCoords(p, a, b, c), weights2 = MathUtil.BarycentricCoords(p.xy, a.xy, b.xy, c.xy);
            double ratio = MathUtil.AspectRatio(a, b, c);
            Vector3d sa = s.Apply(a), sb = s.Apply(b), sc = s.Apply(c), sp = s.Apply(p);
            Vector3d scaled = MathUtil.BarycentricCoords(sp, sa, sb, sc);
            double scaledRatio = MathUtil.AspectRatio(sa, sb, sc);
            if (s.IsExact) {
                Assert.Equal(weights, scaled);
                Assert.Equal(weights2, MathUtil.BarycentricCoords(sp.xy, sa.xy, sb.xy, sc.xy));
                Assert.Equal(ratio, scaledRatio);
            } else {
                double tolerance = 1e-13 + 1000 * s.Resolution(30);
                Assert.True(MaxDifference(weights, scaled) < tolerance);
                Assert.True(Math.Abs(scaledRatio / ratio - 1) < tolerance);
            }
        }

        [Fact]
        public void SurfaceFrame_KeepsThePointInAThinTriangle()
        {
            var mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            mesh.AppendVertex(new Vector3d(300000, 150000, 75000));
            mesh.AppendVertex(new Vector3d(90000, 45003, 22500));
            int tid = mesh.AppendTriangle(0, 1, 2);
            var p = new Vector3d(130000, 65001, 32500);
            Assert.True(MeshQueries.SurfaceFrameD(mesh, tid, p).Origin.Distance(p) < 1e-9);
        }

        // isosceles triangle with base 2 and height h, legs l = sqrt(1 + h^2): the ratio is l^2 (l + 1) / (4 h^2)
        [Fact]
        public void AspectRatio_AnyHeight()
        {
            for (double h = 1e6; h > 1e-12; h *= 0.37) {
                double l = Math.Sqrt(1 + h * h), expected = l * l * (l + 1) / (4 * h * h);
                Assert.True(Math.Abs(MathUtil.AspectRatio(new Vector3d(-1, 0, 5), new Vector3d(1, 0, 5), new Vector3d(0, h, 5)) / expected - 1) < 1e-9, "height " + h);
            }
            Assert.Equal(1, MathUtil.AspectRatio(new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1)), 14);
        }

        [Fact]
        public void AspectRatio_ThinTrianglesOfAnySize()
        {
            foreach (double size in new[] { 1e-100, 1e-85, 1e-78, 1e-9, 1e9, 1e78, 1e100 }) {
                double ratio = MathUtil.AspectRatio(Vector3d.Zero, new Vector3d(2 * size, 0, 0), new Vector3d(size, 1e-4 * size, 0));
                Assert.True(Math.Abs(ratio / 5e7 - 1) < 1e-7, "size " + size + ": " + ratio);
            }
        }

        [Fact]
        public void ToTriangle_NotANumberIsOutside()
        {
            var points = new List<Vector2d> { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0, 1) };
            var test = new Vector2d(double.NaN, 0.2);
            Assert.Equal(1, new Query2d(points).ToTriangle(ref test, 0, 1, 2));
            Assert.Equal(1, new QueryTuple2d(points[0], points[1], points[2]).ToTriangle(test, 0, 1, 2));
        }

        // the hint of the warning is true: Query2d answers the same, the exact predicates the opposite sign (small integers: no rounding in either)
        [Fact]
        public void QueryTuple2d_IsAnObsoleteWarning_AndItsReplacementsAgree()
        {
            var obsolete = (ObsoleteAttribute)Attribute.GetCustomAttribute(typeof(QueryTuple2d), typeof(ObsoleteAttribute));
            Assert.NotNull(obsolete);
            Assert.False(obsolete.IsError);
            Assert.Contains("Query2d", obsolete.Message);
            Assert.Contains("ExactPredicates", obsolete.Message);
            var random = new Random(6);
            var seen = new HashSet<(string, int)>();
            for (int i = 0; i < 5000; ++i) {
                bool whole = i % 2 == 0;
                double next() => whole ? random.Next(-4, 5) : random.NextDouble();
                var v = new List<Vector2d> { new Vector2d(next(), next()), new Vector2d(next(), next()), new Vector2d(next(), next()) };
                if ((v[1] - v[0]).DotPerp(v[2] - v[0]) < 0)
                    v.Reverse();
                var test = new Vector2d(next(), next());
                var tuple = new QueryTuple2d(v[0], v[1], v[2]);
                var list = new Query2d(v);
                int line = tuple.ToLine(test, 0, 1), back = tuple.ToLine(test, 1, 0), circle = tuple.ToCircumcircle(test, 0, 1, 2);
                Assert.Equal(list.ToLine(ref test, 0, 1), line);
                Assert.Equal(list.ToLine(ref test, 1, 0), back);
                Assert.Equal(list.ToTriangle(ref test, 0, 1, 2), tuple.ToTriangle(test, 0, 1, 2));
                Assert.Equal(list.ToCircumcircle(ref test, 0, 1, 2), circle);
                Assert.Equal(list.ToLine(2, 0, 1), tuple.ToLine(2, 0, 1));
                if (whole) {
                    Assert.Equal(-Math.Sign(ExactPredicates.Orient2d(v[0], v[1], test)), line);
                    if ((v[1] - v[0]).DotPerp(v[2] - v[0]) > 0)
                        Assert.Equal(-Math.Sign(ExactPredicates.InCircle(v[0], v[1], v[2], test)), circle);
                    seen.Add(("line", line)); seen.Add(("circle", circle));
                }
            }
            Assert.Equal(6, seen.Count);
        }

        // MinimalHoleFill flips edges by comparing two of these ratios, which are often equal: other rounding gives other triangles there
        [Fact]
        public void AspectRatio_OrdinaryTrianglesKeepTheirRounding()
        {
            var random = new Random(5);
            Vector3d next() => new Vector3d(random.NextDouble(), random.NextDouble(), 0.01 * random.NextDouble());
            for (int i = 0; i < 2000; ++i) {
                Vector3d p = next(), q = next(), r = i % 2 == 0 ? next() : 0.5 * (p + q) + 0.02 * next();
                double a = p.Distance(q), b = q.Distance(r), c = r.Distance(p), s = (a + b + c) / 2;
                if (s - Math.Max(a, Math.Max(b, c)) > 1e-4 * s)
                    Assert.Equal((a * b * c) / (8.0 * (s - a) * (s - b) * (s - c)), MathUtil.AspectRatio(p, q, r));
            }
        }

        [Fact]
        public void AspectRatio_WithoutAreaIsInfinite()
        {
            Vector3d o = Vector3d.Zero, d = new Vector3d(1, 1, 0);
            Assert.Equal(double.PositiveInfinity, MathUtil.AspectRatio(o, d, 4 * d));
            Assert.Equal(double.PositiveInfinity, MathUtil.AspectRatio(o, o, d));
            Assert.Equal(double.PositiveInfinity, MathUtil.AspectRatio(d, d, d));
            for (int x = -3; x <= 3; ++x) for (int y = -3; y <= 3; ++y) for (int z = 1; z <= 3; ++z) for (int k = 2; k <= 9; ++k) {
                var step = new Vector3d(x, y, z);
                Assert.Equal(double.PositiveInfinity, MathUtil.AspectRatio(o, step, k * step));
                Assert.Equal(double.PositiveInfinity, MathUtil.AspectRatio(o, Math.Pow(2, 300) * step, Math.Pow(2, 300) * (k * step)));
            }
            // (collinear up to rounding: large, never negative)
            var random = new Random(4);
            for (int i = 0; i < 2000; ++i) {
                var step = new Vector3d(random.NextDouble(), random.NextDouble(), random.NextDouble());
                Assert.True(MathUtil.AspectRatio(0.1 * step, 0.3 * step, 0.7 * step) > 1e20);
            }
        }

        // every triangle of a 4 x 4 grid against every grid point; -1 inside, 0 on the boundary or on a triangle without area, +1 outside
        [Fact]
        public void ToTriangle_AllTrianglesOfAGrid()
        {
            const int n = 4;
            var points = new List<Vector2d>();
            for (int i = 0; i < n * n; ++i)
                points.Add(new Vector2d(i % n, i / n));
            int collapsed = 0;
            for (int a = 0; a < n * n; ++a) for (int b = 0; b < n * n; ++b) for (int c = 0; c < n * n; ++c) {
                Vector2d va = points[a], vb = points[b], vc = points[c];
                double area = (vb - va).DotPerp(vc - va);
                collapsed += area == 0 ? 1 : 0;
                var list = new Query2d(points);
                var tuple = new QueryTuple2d(va, vb, vc);
                var primal = new PrimalQuery2d(vid => points[vid]);
                foreach (Vector2d p in points) {
                    bool onEdge = OnSegment(p, va, vb) || OnSegment(p, vb, vc) || OnSegment(p, vc, va);
                    double sign = Math.Sign(area);
                    bool inside = area != 0 && sign * (vb - va).DotPerp(p - va) > 0 && sign * (vc - vb).DotPerp(p - vb) > 0 && sign * (va - vc).DotPerp(p - vc) > 0;
                    int expected = onEdge ? 0 : (inside ? -1 : 1);
                    Assert.Equal(expected, primal.ToTriangleUnsigned(p, a, b, c));
                    if (area < 0)       // (the others want a counterclockwise triangle)
                        continue;
                    Vector2d test = p;
                    Assert.Equal(expected, list.ToTriangle(ref test, a, b, c));
                    Assert.Equal(expected, tuple.ToTriangle(p, 0, 1, 2));
                    Assert.Equal(expected, primal.ToTriangle(p, a, b, c));
                }
            }
            Assert.True(collapsed > 500);
        }

        static bool OnSegment(Vector2d p, Vector2d a, Vector2d b) =>
            (b - a).DotPerp(p - a) == 0 && (p - a).Dot(p - b) <= 0;

        // a triangle without area on the line of a curve point took that point, although it lies in another triangle
        [Fact]
        public void InsertUVPolyCurve_PointOnTheLineOfACollapsedTriangle()
        {
            var mesh = new DMesh3();
            foreach (var v in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(2, 0, 0),
                                      new Vector3d(4, -3, 0), new Vector3d(10, -3, 0), new Vector3d(7, 5, 0) })
                mesh.AppendVertex(v);
            mesh.AppendTriangle(0, 1, 2);
            mesh.AppendTriangle(3, 4, 5);
            var curve = new PolyLine2d(new[] { new Vector2d(6, 0), new Vector2d(8, 0) });
            var insert = new MeshInsertUVPolyCurve(mesh, curve) { UseTriSpatial = false };
            Assert.True(insert.Apply());
            Assert.Equal(new Vector3d(6, 0, 0), mesh.GetVertex(insert.CurveVertices[0]));
            Assert.Equal(new Vector3d(8, 0, 0), mesh.GetVertex(insert.CurveVertices[1]));
            double area = 0;
            foreach (int tid in mesh.TriangleIndices())
                area += mesh.GetTriArea(tid);
            Assert.Equal(24, area, 12);
            Assert.Equal(1, mesh.GetVtxTriangleCount(0));
        }
    }
}
