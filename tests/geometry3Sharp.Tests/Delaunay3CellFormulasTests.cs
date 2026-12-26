// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Volume and circumcenter of tetrahedra with very different edge lengths against exact arithmetic, in every order of the vertices,
    /// and the queries of Delaunay3 for ids that name no edge, facet or vertex (#3930, wave R9)
    /// </summary>
    public class Delaunay3CellFormulasTests
    {
        static readonly int[][] Orders = (from a in Enumerable.Range(0, 4) from b in Enumerable.Range(0, 4) from c in Enumerable.Range(0, 4)
                                          where a != b && b != c && c != a select new[] { a, b, c, 6 - a - b - c }).ToArray();

        static bool IsEven(int[] p)
        {
            int inversions = 0;
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) if (p[i] > p[j]) inversions++;
            return inversions % 2 == 0;
        }

        // the points as integers times 2^e, relative to the first
        static BigInteger[][] Integers(Vector3d[] p, out int e)
        {
            var m = new BigInteger[12]; var ex = new int[12];
            e = int.MaxValue;
            for (int k = 0; k < 12; ++k) {
                ExactPoint3.Decompose(p[k / 3][k % 3], out m[k], out ex[k]);
                if (!m[k].IsZero) e = Math.Min(e, ex[k]);
            }
            var r = new BigInteger[4][];
            for (int i = 0; i < 4; ++i) {
                r[i] = new BigInteger[3];
                for (int j = 0; j < 3; ++j) r[i][j] = m[3 * i + j].IsZero ? 0 : m[3 * i + j] << (ex[3 * i + j] - e);
            }
            for (int i = 3; i >= 0; --i) for (int j = 0; j < 3; ++j) r[i][j] -= r[0][j];
            return r;
        }
        static BigInteger[] Cross(BigInteger[] a, BigInteger[] b) => new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
        static BigInteger Dot(BigInteger[] a, BigInteger[] b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

        static double ExactVolume(Vector3d[] p)
        {
            var r = Integers(p, out int e);
            return ExactPoint3.ToDouble(Dot(Cross(r[1], r[2]), r[3]), 6, 3 * e);
        }

        static Vector3d ExactCircumcenter(Vector3d[] p)
        {
            var r = Integers(p, out int e);
            BigInteger[] vw = Cross(r[2], r[3]), wu = Cross(r[3], r[1]), uv = Cross(r[1], r[2]);
            BigInteger uu = Dot(r[1], r[1]), vv = Dot(r[2], r[2]), ww = Dot(r[3], r[3]), den = 2 * Dot(r[1], vw);
            var x = Vector3d.Zero;
            for (int j = 0; j < 3; ++j) x[j] = ExactPoint3.ToDouble(uu * vw[j] + vv * wu[j] + ww * uv[j], den, e);
            return x + p[0];
        }

        // the shapes: one vertex far from three; two pairs; one pair of near vertices. ratio = long edge / short edge
        static Vector3d[] Shape(int kind, double ratio, Random rnd)
        {
            Vector3d Next() => new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
            double s = 1 / ratio;
            // (well-shaped up to the ratio: the short edges at right angles to the long one and to each other)
            Vector3d x = Next().Normalized, y = x.Cross(Next()).Normalized, z = x.Cross(y), o = 0.01 * Next();
            switch (kind) {
                case 0: return new[] { o, o + s * y, o + s * z, o + x + 0.2 * y };
                case 1: return new[] { o, o + s * y, o + x, o + x + s * z };
                default: return new[] { o, o + s * y, o + x, o + 0.5 * x + 0.8 * z };
            }
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void Volume_OfANeedle_IsRight_InEveryOrder(int kind)
        {
            var rnd = new Random(11 + kind);
            double worst = 0;
            for (int i = 0; i < 400; ++i) {
                Vector3d[] p = Shape(kind, Math.Pow(2, i % 34), rnd);
                double want = ExactVolume(p);
                foreach (int[] o in Orders) {
                    double got = Delaunay3.CellVolume(p[o[0]], p[o[1]], p[o[2]], p[o[3]]) * (IsEven(o) ? 1 : -1);
                    worst = Math.Max(worst, Math.Abs(got - want) / Math.Abs(want));
                }
            }
            Assert.True(worst <= 1e-7, "relative error " + worst);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void Circumcenter_OfANeedle_IsRight_InEveryOrder(int kind)
        {
            var rnd = new Random(21 + kind);
            double worst = 0;
            for (int i = 0; i < 400; ++i) {
                Vector3d[] p = Shape(kind, Math.Pow(2, i % 34), rnd);
                Vector3d want = ExactCircumcenter(p);
                foreach (int[] o in Orders)
                    worst = Math.Max(worst, Delaunay3.Circumcenter(p[o[0]], p[o[1]], p[o[2]], p[o[3]]).Distance(want) / want.Distance(p[0]));
            }
            Assert.True(worst <= 1e-7, "relative error " + worst);
        }

        [Fact]
        public void PowersOfTwo_KeepTheBits_AlsoWhereAnotherVertexIsUsed()
        {
            var rnd = new Random(5);
            for (int i = 0; i < 300; ++i) {
                Vector3d[] p = Shape(i % 3, Math.Pow(2, i % 34), rnd);
                foreach (int[] o in Orders) {
                    Vector3d c = Delaunay3.Circumcenter(p[o[0]], p[o[1]], p[o[2]], p[o[3]]);
                    double v = Delaunay3.CellVolume(p[o[0]], p[o[1]], p[o[2]], p[o[3]]);
                    foreach (int e in new[] { -100, 1, 100 }) {
                        double s = Math.Pow(2, e);
                        Assert.Equal(c * s, Delaunay3.Circumcenter(p[o[0]] * s, p[o[1]] * s, p[o[2]] * s, p[o[3]] * s));
                        Assert.Equal(v * s * s * s, Delaunay3.CellVolume(p[o[0]] * s, p[o[1]] * s, p[o[2]] * s, p[o[3]] * s));
                    }
                }
            }
        }

        // the frames at 2^+-300 take the rescaled path, which had the same fault in the circumcenter
        [Theory]
        [InlineData(300)]
        [InlineData(-300)]
        public void Circumcenter_OfANeedle_IsRight_AtExtremeScales(int e)
        {
            var rnd = new Random(7);
            for (int i = 0; i < 100; ++i) {
                Vector3d[] p = Shape(i % 3, Math.Pow(2, i % 34), rnd);
                Vector3d want = ExactCircumcenter(p);
                double s = Math.Pow(2, e);
                foreach (int[] o in Orders)
                    Assert.True((Delaunay3.Circumcenter(p[o[0]] * s, p[o[1]] * s, p[o[2]] * s, p[o[3]] * s) * (1 / s)).Distance(want) <= 1e-7 * want.Distance(p[0]));
            }
        }

        [Fact]
        public void UsualTetrahedra_KeepTheBitsOfThePlainFormula()
        {
            // edge lengths up to 1 : 1000: results of alpha wrap and tetrahedralization must not change
            var rnd = new Random(3);
            for (int i = 0; i < 20000; ++i) {
                var p = new Vector3d[4];
                double size = Math.Pow(1000, -rnd.NextDouble());
                for (int k = 0; k < 4; ++k) p[k] = (k == i % 4 ? 1 : size) * new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                double shortest = Orders.Min(o => p[o[0]].Distance(p[o[1]])), longest = Orders.Max(o => p[o[0]].Distance(p[o[1]]));
                if (longest > 1000 * shortest) continue;
                Vector3d u = p[1] - p[0], v = p[2] - p[0], w = p[3] - p[0];
                Assert.Equal(u.Cross(v).Dot(w) / 6.0, Delaunay3.CellVolume(p[0], p[1], p[2], p[3]));
                Vector3d vw = v.Cross(w), wu = w.Cross(u), uv = u.Cross(v);
                Assert.Equal(p[0] + (u.LengthSquared * vw + v.LengthSquared * wu + w.LengthSquared * uv) / (2 * u.Dot(vw)), Delaunay3.Circumcenter(p[0], p[1], p[2], p[3]));
            }
        }

        [Fact]
        public void CoincidentVertices_GiveNoVolume()
        {
            Vector3d a = new Vector3d(300, 200, 1000), b = Vector3d.Zero, c = new Vector3d(1e-6, 0, 0);
            Assert.Equal(0, Delaunay3.CellVolume(a, b, b, c));
            Assert.Equal(0, Delaunay3.CellVolume(b, a, c, b));
            Assert.Equal(0, Delaunay3.CellVolume(b, b, b, b));
            Assert.False(Delaunay3.Circumcenter(a, b, b, c).IsFinite);
            Assert.False(Delaunay3.Circumcenter(b, a, c, b).IsFinite);
            // (the plain formula gives rounding noise for some of these)
            var rnd = new Random(4);
            for (int i = 0; i < 200; ++i) {
                var p = Enumerable.Range(0, 3).Select(k => new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble())).ToArray();
                foreach (int[] o in Orders)
                    Assert.Equal(0, Delaunay3.CellVolume(p[o[0] % 3], p[o[1] % 3], p[o[2] % 3], p[o[3] % 3]));
            }
        }

        [Fact]
        public void FlatNeedle_HasNoVolumeAndNoCircumcenter()
        {
            var p = new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(1 << 20, 1 << 21, 0) };
            foreach (int[] o in Orders) {
                Assert.Equal(0, Delaunay3.CellVolume(p[o[0]], p[o[1]], p[o[2]], p[o[3]]));
                Assert.False(Delaunay3.Circumcenter(p[o[0]], p[o[1]], p[o[2]], p[o[3]]).IsFinite);
            }
        }

        [Fact]
        public void CellVolume_OfATriangulationWithThreeNearPoints_IsPositiveAndRight()
        {
            var dt = new Delaunay3(new AxisAlignedBox3d(new Vector3d(-730.1, -820.3, -910.7), new Vector3d(950.9, 880.7, 770.3)));
            foreach (Vector3d p in new[] { Vector3d.Zero, new Vector3d(1e-6, 0, 0), new Vector3d(0, 1e-6, 0) })
                Assert.Equal(Delaunay3.InsertResult.Inserted, dt.Insert(p, -1, 0, out _));
            double sum = 0;
            foreach (int cell in dt.CellIndices()) {
                var p = Enumerable.Range(0, 4).Select(i => dt.GetVertex(dt.CellVertex(cell, i))).ToArray();
                double want = ExactVolume(p);
                Assert.True(want > 0);
                Assert.True(Math.Abs(dt.CellVolume(cell) - want) <= 1e-7 * want, "volume " + dt.CellVolume(cell) + ", exact " + want);
                Assert.True(dt.Circumcenter(cell).Distance(ExactCircumcenter(p)) <= 1e-7 * ExactCircumcenter(p).Distance(p[0]));
                sum += dt.CellVolume(cell);
            }
            Assert.Equal(1681.0 * 1701.0 * 1681.0, sum, 0);
        }

        [Fact]
        public void TetMeshQuality_MeasuresANeedle_InEveryOrder()
        {
            // a needle whose far vertex comes first had a volume below 0 in floating point and was reported as flat
            Vector3d[] p = Shape(0, 1e9, new Random(2));
            int[] first = Orders.First(o => ExactVolume(o.Select(k => p[k]).ToArray()) > 0);
            Vector3d[] q = first.Select(k => p[k]).ToArray();
            Assert.True(TetMeshQuality.Measure(q[0], q[1], q[2], q[3], out double ratio, out double min, out double max));
            Assert.InRange(ratio, 1e8, 1e10);
            foreach (int[] o in Orders.Where(IsEven)) {
                Assert.True(TetMeshQuality.Measure(q[o[0]], q[o[1]], q[o[2]], q[o[3]], out double r2, out double min2, out double max2));
                Assert.True(Math.Abs(r2 - ratio) <= 1e-6 * ratio, r2 + " in place of " + ratio);
                Assert.True(Math.Abs(min2 - min) <= 1e-4 && Math.Abs(max2 - max) <= 1e-4, $"angles {min2} {max2} in place of {min} {max}");
            }
        }

        [Fact]
        public void Queries_AreFalse_ForRepeatedAndUnknownVertices()
        {
            var dt = new Delaunay3(new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(3, 2, 1))) { RefinementSupport = true };
            Assert.Equal(Delaunay3.InsertResult.Inserted, dt.Insert(new Vector3d(1.1, 0.9, 0.4), -1, 0, out int x));
            Assert.Equal(Delaunay3.InsertResult.Inserted, dt.Insert(new Vector3d(1.7, 0.8, 0.6), -1, 0, out int y));
            Assert.True(dt.IsEdge(x, y, out int cell) && dt.VertexIndexIn(cell, x) >= 0 && dt.VertexIndexIn(cell, y) >= 0);
            Index4i t = dt.GetCell(cell);
            Assert.True(dt.IsFacet(t.a, t.b, t.c, out _, out _));
            Assert.False(dt.IsEdge(x, x, out cell) || cell != -1);
            foreach (var (a, b, c) in new[] { (x, x, y), (x, y, x), (y, x, x), (x, x, x) })
                Assert.False(dt.IsFacet(a, b, c, out cell, out int facet) || cell != -1 || facet != -1);
            var cells = new List<int> { 1, 2 };
            foreach (int unknown in new[] { dt.VertexCount, dt.VertexCount + 1, dt.VertexCount + 5, 1000, -1 }) {
                Assert.False(dt.IsEdge(unknown, x, out _) || dt.IsEdge(x, unknown, out _));
                Assert.False(dt.IsFacet(unknown, x, y, out _, out _) || dt.IsFacet(x, y, unknown, out _, out _));
                dt.IncidentCells(unknown, cells);
                Assert.Empty(cells);
            }
            dt.IncidentCells(x, cells);
            Assert.Equal(dt.CellIndices().Where(k => dt.VertexIndexIn(k, x) >= 0), cells.OrderBy(k => k));
        }
    }
}
