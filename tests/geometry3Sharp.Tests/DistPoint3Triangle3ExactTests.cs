using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using Xunit;
using Vector3d = g3.Vector3d;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// DistPoint3Triangle3 against the distance in integer arithmetic (#3898, package 8): the quadratic form of upstream read distances below
    /// about 1e-8 of the triangle as 0, and thin triangles were off by up to 1e-4 of their size.
    /// </summary>
    public class DistPoint3Triangle3ExactTests
    {
        const int Shift = 400;

        // d * 2^Shift, exactly
        static BigInteger Exact(double d)
        {
            if (d == 0) return BigInteger.Zero;
            long bits = BitConverter.DoubleToInt64Bits(d);
            int e = (int)((bits >> 52) & 0x7FF) - 1075 + Shift;
            Assert.True(e >= 0, "coordinate too small for the test");
            BigInteger r = new BigInteger((bits & ((1L << 52) - 1)) | (1L << 52)) << e;
            return bits < 0 ? -r : r;
        }
        static BigInteger[] Exact(Vector3d v) => new[] { Exact(v.x), Exact(v.y), Exact(v.z) };
        static BigInteger[] Sub(BigInteger[] a, BigInteger[] b) => new[] { a[0] - b[0], a[1] - b[1], a[2] - b[2] };
        static BigInteger Dot(BigInteger[] a, BigInteger[] b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

        // sqrt(n / d) / 2^Shift, to about 1e-15 of itself
        static double Root(BigInteger n, BigInteger d)
        {
            if (n.IsZero) return 0;
            BigInteger q = (n << 400) / d;
            int down = 0;
            while (q > (BigInteger.One << 200)) { q >>= 100; down += 100; }
            return Math.Sqrt((double)q) * Math.Pow(2, down / 2 - 200 - Shift);
        }

        static void Edge(BigInteger[] u, BigInteger[] w, BigInteger[] p, ref BigInteger bestN, ref BigInteger bestD)
        {
            BigInteger[] dir = Sub(w, u), q = Sub(p, u);
            BigInteger len = Dot(dir, dir), t = Dot(q, dir), n, d = BigInteger.One;
            if (len.IsZero || t.Sign <= 0) n = Dot(q, q);
            else if (t >= len) { BigInteger[] r = Sub(p, w); n = Dot(r, r); }
            else { n = Dot(q, q) * len - t * t; d = len; }
            if (bestD.IsZero || n * bestD < bestN * d) { bestN = n; bestD = d; }
        }

        static double ExactDistance(Triangle3d tri, Vector3d point)
        {
            BigInteger[] a = Exact(tri.V0), b = Exact(tri.V1), c = Exact(tri.V2), p = Exact(point);
            BigInteger[] e0 = Sub(b, a), e1 = Sub(c, a), d = Sub(a, p);
            BigInteger a00 = Dot(e0, e0), a01 = Dot(e0, e1), a11 = Dot(e1, e1), b0 = Dot(e0, d), b1 = Dot(e1, d);
            BigInteger det = a00 * a11 - a01 * a01, s = a01 * b1 - a11 * b0, t = a01 * b0 - a00 * b1;
            if (det.Sign > 0 && s.Sign >= 0 && t.Sign >= 0 && s + t <= det) {
                var n = new[] { e0[1] * e1[2] - e0[2] * e1[1], e0[2] * e1[0] - e0[0] * e1[2], e0[0] * e1[1] - e0[1] * e1[0] };
                BigInteger x = Dot(n, d);
                return Root(x * x, det);
            }
            BigInteger bestN = BigInteger.Zero, bestD = BigInteger.Zero;
            Edge(a, b, p, ref bestN, ref bestD);
            Edge(b, c, p, ref bestN, ref bestD);
            Edge(c, a, p, ref bestN, ref bestD);
            return Root(bestN, bestD);
        }

        static Vector3d Direction(Random r)
        {
            while (true) {
                var v = new Vector3d(2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1);
                if (v.Length > 0.1 && v.Length < 1) return v.Normalized;
            }
        }

        // needles (the small angle at each corner in turn) and flat obtuse triangles, about 1 in size, and a point at 1 to 1e-16 of them
        static IEnumerable<KeyValuePair<Triangle3d, Vector3d>> Cases(double angle, int count)
        {
            var r = new Random(3898);
            for (int i = 0; i < count; ++i) {
                Vector3d x = Direction(r), y = x.Cross(Direction(r)).Normalized;
                double length = 0.3 + r.NextDouble();
                Vector3d a = Vector3d.Zero, b = length * x, c;
                if (i % 2 == 0)
                    c = (0.2 + 0.8 * r.NextDouble()) * length * (Math.Cos(angle) * x + Math.Sin(angle) * y);
                else
                    c = (0.25 + 0.5 * r.NextDouble()) * b + 0.3 * length * Math.Tan(angle) * y;
                Vector3d[] v = { a, b, c };
                int k = r.Next(3);
                bool turned = r.Next(2) == 0;
                var tri = new Triangle3d(v[k], v[(k + (turned ? 2 : 1)) % 3], v[(k + (turned ? 1 : 2)) % 3]);
                double s = r.NextDouble(), t = r.NextDouble();
                if (s + t > 1) { s = 1 - s; t = 1 - t; }
                double gap = Math.Pow(10, -16 * r.NextDouble());
                Vector3d away = (i % 3 == 0) ? Direction(r) : x.Cross(y);
                yield return new KeyValuePair<Triangle3d, Vector3d>(tri, tri.PointAt(1 - s - t, s, t) + gap * away);
            }
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(0.1)]
        [InlineData(0.02)]
        [InlineData(1e-3)]
        [InlineData(1e-5)]
        [InlineData(1e-7)]
        [InlineData(1e-10)]
        [InlineData(1e-14)]
        public void Distance_IsExact_AtEveryAngleAndGap(double angle)
        {
            foreach (var pair in Cases(angle, 1500)) {
                var q = new DistPoint3Triangle3(pair.Value, pair.Key).Compute();
                double exact = ExactDistance(pair.Key, pair.Value);
                Assert.True(Math.Abs(q.Get() - exact) < 2e-12, "distance " + q.Get() + ", exact " + exact);
                // the closest point and its coordinates are the ones of this distance
                Assert.True(Math.Abs(q.TriangleClosest.Distance(pair.Value) - exact) < 2e-12);
                Vector3d w = q.TriangleBaryCoords;
                Assert.True(w.x > -1e-15 && w.y > -1e-15 && w.z > -1e-15 && Math.Abs(w.x + w.y + w.z - 1) < 1e-15, "coordinates " + w);
                Assert.True(pair.Key.PointAt(w).Distance(q.TriangleClosest) < 1e-15 * 8);
            }
        }

        [Fact]
        public void Similarity_GivesTheSameDistance_BitForBitForPowersOfTwo()
        {
            foreach (double angle in new[] { 1.0, 0.02, 1e-7 }) {
                foreach (var pair in Cases(angle, 100)) {
                    double d = new DistPoint3Triangle3(pair.Value, pair.Key).Get();
                    foreach (Similarity sim in Similarity.All()) {
                        var tri = new Triangle3d(sim.Apply(pair.Key.V0), sim.Apply(pair.Key.V1), sim.Apply(pair.Key.V2));
                        double moved = new DistPoint3Triangle3(sim.Apply(pair.Value), tri).Get();
                        if (sim.IsExact)
                            Assert.Equal(sim.ApplyLength(d), moved);
                        else
                            Assert.True(Math.Abs(moved / sim.Scale - d) < 8 * sim.Resolution(2) + 4e-12, sim.Name + ": " + d + ", " + moved / sim.Scale);
                    }
                }
            }
        }

        [Fact]
        public void SharedCorner_HasOneDistance_InAllItsTriangles()
        {
            var r = new Random(5);
            for (int i = 0; i < 2000; ++i) {
                Vector3d corner = Direction(r), other = corner + Direction(r);
                Vector3d third = corner + Math.Pow(10, -9 * r.NextDouble()) * Direction(r);
                Vector3d p = corner - 0.3 * r.NextDouble() * ((other - corner) + (third - corner).Normalized);
                double d2 = corner.DistanceSquared(p);
                foreach (var tri in new[] { new Triangle3d(corner, other, third), new Triangle3d(third, corner, other), new Triangle3d(other, third, corner) }) {
                    var q = new DistPoint3Triangle3(p, tri).Compute();
                    if (q.TriangleClosest != corner) continue;
                    Assert.Equal(d2, q.DistanceSquared);
                }
                // a flat triangle whose sharp corner is the nearest point
                Vector3d beside = corner + 0.7 * (other - corner) + Math.Pow(10, -3 - 9 * r.NextDouble()) * Direction(r), before = corner - 0.3 * (other - corner) + 0.1 * Direction(r);
                foreach (var tri in new[] { new Triangle3d(corner, other, beside), new Triangle3d(beside, corner, other), new Triangle3d(other, beside, corner),
                                            new Triangle3d(other, corner, beside), new Triangle3d(beside, other, corner), new Triangle3d(corner, beside, other) }) {
                    var q = new DistPoint3Triangle3(before, tri).Compute();
                    Assert.Equal(corner, q.TriangleClosest);
                    Assert.Equal(corner.DistanceSquared(before), q.DistanceSquared);
                }
                // both edges point away from p for an acute corner, so the corner is the nearest point
                if ((other - corner).Dot(third - corner) > 0)
                    Assert.Equal(corner, new DistPoint3Triangle3(p, new Triangle3d(other, third, corner)).Compute().TriangleClosest);
            }
        }

        [Fact]
        public void TriangleWithoutArea_IsItsLongestEdge_OrItsPoint()
        {
            var p = new Vector3d(0.25, 1e-9, 0);
            Vector3d a = Vector3d.Zero, b = Vector3d.AxisX, m = new Vector3d(0.5, 0, 0);
            foreach (var tri in new[] { new Triangle3d(a, b, m), new Triangle3d(m, a, b), new Triangle3d(b, m, a), new Triangle3d(a, b, b),
                                        new Triangle3d(a, a, b), new Triangle3d(b, a, b) }) {
                var q = new DistPoint3Triangle3(p, tri).Compute();
                Assert.InRange(q.Get(), 1e-9 * (1 - 1e-14), 1e-9 * (1 + 1e-14));
                Assert.Equal(new Vector3d(0.25, 0, 0), q.TriangleClosest);
                Assert.Equal(q.TriangleClosest, tri.PointAt(q.TriangleBaryCoords));
            }
            Assert.Equal(p.LengthSquared, new DistPoint3Triangle3(p, new Triangle3d(a, a, a)).GetSquared());
        }

        [Fact]
        public void NewPoint_OnTheSameInstance_IsComputedAgain()
        {
            var tri = new Triangle3d(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY);
            var q = new DistPoint3Triangle3(new Vector3d(0.25, 0.25, 1), tri);
            Assert.Equal(1, q.Get());
            Assert.Equal(1, q.Get());
            q.Point = new Vector3d(0.25, 0.25, 1e-12);
            Assert.InRange(q.Get(), 1e-12 * (1 - 1e-14), 1e-12 * (1 + 1e-14));
        }

        [Fact]
        public void NearestTriangle_OfAGapSmallerThanTheOldRounding_IsTheRightOne()
        {
            // two parallel plates 3e-10 apart; the point lies between them, nearer to the second one
            var mesh = new DMesh3();
            foreach (double z in new[] { 0, 3e-10 }) {
                int v0 = mesh.AppendVertex(new Vector3d(-1, -1, z)), v1 = mesh.AppendVertex(new Vector3d(2, -1, z)), v2 = mesh.AppendVertex(new Vector3d(-1, 2, z));
                mesh.AppendTriangle(v0, v1, v2);
            }
            var tree = new DMeshAABBTree3(mesh, true);
            int tid = tree.FindNearestTriangle(new Vector3d(0.1, 0.2, 2e-10), out double d2);
            Assert.Equal(1, tid);
            Assert.InRange(Math.Sqrt(d2), 0.99e-10, 1.01e-10);
        }

        // the barycentric coordinates give the closest point also where two corners are at the same place, whichever triangle it is
        [Fact]
        public void RepeatedCorner_BarycentricCoordinatesGiveTheClosestPoint()
        {
            var b = new Triangle3d(new Vector3d(2, 1, 0), new Vector3d(2, -1, 0), new Vector3d(3, 0, 1));
            Vector3d p = Vector3d.Zero, q = Vector3d.AxisX;
            foreach (var a in new[] { new Triangle3d(q, p, q), new Triangle3d(p, q, q), new Triangle3d(q, q, p) }) {
                var ab = new DistTriangle3Triangle3(a, b).Compute(); var ba = new DistTriangle3Triangle3(b, a).Compute();
                Assert.True(a.PointAt(ab.Triangle0BaryCoords).Distance(q) < 1e-12 && a.PointAt(ba.Triangle1BaryCoords).Distance(q) < 1e-12);
                var line = new DistLine3Triangle3(new Line3d(new Vector3d(2, 0, 0), Vector3d.AxisZ), a);
                Assert.Equal(1.0, line.Get(), 12);
                Assert.True(a.PointAt(line.TriangleBaryCoords).Distance(q) < 1e-12, "line: " + line.TriangleBaryCoords);
            }
            // (the repeated corner over the inside of the other triangle: only then the edge of the second triangle decides)
            var wide = new Triangle3d(new Vector3d(-5, -5, -1), new Vector3d(5, -5, -1), new Vector3d(0, 5, -1));
            foreach (var a in new[] { new Triangle3d(p, Vector3d.AxisZ, p), new Triangle3d(p, p, Vector3d.AxisZ), new Triangle3d(Vector3d.AxisZ, p, p) }) {
                var d = new DistTriangle3Triangle3(wide, a).Compute();
                Assert.Equal(1.0, d.Get(), 12);
                Assert.True(a.PointAt(d.Triangle1BaryCoords).Distance(p) < 1e-12, "second triangle: " + d.Triangle1BaryCoords);
            }
        }
    }
}
