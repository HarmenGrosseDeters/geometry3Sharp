using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.DelaunayA
{
    /// <summary> Delaunay3: geometry helpers, queries, separation (see suspicions.md) </summary>
    public class DelaunayATests
    {
        // x = m * 2^e exactly
        static void Split(double x, out BigInteger m, out int e)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int be = (int)((bits >> 52) & 0x7FFL);
            long f = bits & 0xFFFFFFFFFFFFFL;
            if (be == 0) e = -1074; else { f |= 1L << 52; e = be - 1075; }
            m = new BigInteger(bits < 0 ? -f : f);
        }

        // ((b - a) x (c - a)) . (d - a) / 6 in integers, rounded at the end
        static double ExactVolume(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            var x = new double[] { a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, d.x, d.y, d.z };
            var m = new BigInteger[12]; var e = new int[12];
            int emin = int.MaxValue;
            for (int i = 0; i < 12; ++i) {
                Split(x[i], out m[i], out e[i]);
                if (!m[i].IsZero) emin = Math.Min(emin, e[i]);
            }
            for (int i = 0; i < 12; ++i)
                if (!m[i].IsZero) m[i] = m[i] << (e[i] - emin);
            BigInteger ux = m[3] - m[0], uy = m[4] - m[1], uz = m[5] - m[2];
            BigInteger vx = m[6] - m[0], vy = m[7] - m[1], vz = m[8] - m[2];
            BigInteger wx = m[9] - m[0], wy = m[10] - m[1], wz = m[11] - m[2];
            BigInteger det = (uy * vz - uz * vy) * wx + (uz * vx - ux * vz) * wy + (ux * vy - uy * vx) * wz;
            return (double)det * Math.Pow(2, 3 * emin) / 6.0;
        }

        // S1: a cell whose first vertex is far from the three others (three points 1e-6 apart, a box of about 2000).
        // Hand calculation: cell (0, 8, 9, 10) has the volume 1.5178e-10, the code gives -6.28e-10.
        [Fact]
        public void CellVolume_OfACellWithAFarFirstVertex_IsPositiveAndRight()
        {
            var dt = new Delaunay3(new AxisAlignedBox3d(new Vector3d(-730.1, -820.3, -910.7), new Vector3d(950.9, 880.7, 770.3)));
            double s = 1e-6;
            foreach (Vector3d p in new[] { Vector3d.Zero, new Vector3d(s, 0, 0), new Vector3d(0, s, 0) })
                Assert.Equal(Delaunay3.InsertResult.Inserted, dt.Insert(p, -1, 0, out _));
            Assert.Null(dt.Validate(true));
            foreach (int c in dt.CellIndices()) {
                Index4i t = dt.GetCell(c);
                double want = ExactVolume(dt.GetVertex(t.a), dt.GetVertex(t.b), dt.GetVertex(t.c), dt.GetVertex(t.d));
                double got = dt.CellVolume(c);
                Assert.True(want > 0);
                Assert.True(Math.Abs(got - want) <= 1e-3 * want, "cell " + t + ": volume " + got + ", exact " + want);
            }
        }

        // S2: the circumcentre of (0,0,0), (s,0,0), (0,s,0), (X,Y,Z) is (s/2, s/2, (X^2 + Y^2 + Z^2 - sX - sY) / (2Z)), in every
        // order of the four points. With the far point first the code is off by 270 to 1300 of 565.
        [Fact]
        public void Circumcenter_DoesNotDependOnTheOrderOfTheVertices()
        {
            double s = 1e-6;
            Vector3d b = Vector3d.Zero, c = new Vector3d(s, 0, 0), d = new Vector3d(0, s, 0), far = new Vector3d(300.1, 200.7, 1000.3);
            double z = (far.x * far.x + far.y * far.y + far.z * far.z - s * far.x - s * far.y) / (2 * far.z);     // 565.3007
            var want = new Vector3d(s / 2, s / 2, z);
            var orders = new List<Vector3d[]> {
                new[] { b, c, d, far }, new[] { b, far, c, d },
                new[] { far, b, c, d }, new[] { far, c, d, b }, new[] { far, d, b, c }, new[] { far, c, b, d }
            };
            for (int k = 0; k < orders.Count; ++k) {
                Vector3d[] o = orders[k];
                Vector3d got = Delaunay3.Circumcenter(o[0], o[1], o[2], o[3]);
                Assert.True(got.Distance(want) <= 1e-3, "order " + k + ": " + got + ", exact " + want);
            }
        }

        // S3: a collapsed triangle or edge is no facet / edge of a triangulation whose cells all have positive volume
        [Fact]
        public void IsFacetAndIsEdge_AreFalseForRepeatedVertices()
        {
            var dt = new Delaunay3(new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(3, 2, 1))) { RefinementSupport = true };
            Assert.True(dt.IsEdge(0, 7, out _));                 // the diagonal of the box
            Assert.False(dt.IsFacet(0, 7, 7, out _, out _), "(0, 7, 7) is not a facet");
            Assert.False(dt.IsFacet(0, 0, 7, out _, out _), "(0, 0, 7) is not a facet");
            Assert.False(dt.IsEdge(7, 7, out _), "(7, 7) is not an edge");
        }

        // O1: ids that no vertex has: empty before the first insertion, every cell of the triangulation after the second
        [Fact, Trait("Kind", "OpenContract")]
        public void IncidentCells_OfAnUnusedVertexId_IsEmpty()
        {
            var dt = new Delaunay3(new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)) { RefinementSupport = true };
            var cells = new List<int>();
            dt.IncidentCells(12, cells);
            Assert.Empty(cells);
            Assert.Equal(Delaunay3.InsertResult.Inserted, dt.Insert(new Vector3d(0.3, 0.4, 0.5), -1, 0, out _));
            Assert.Equal(Delaunay3.InsertResult.Inserted, dt.Insert(new Vector3d(0.6, 0.35, 0.55), -1, 0, out _));
            Assert.Equal(10, dt.VertexCount);
            dt.IncidentCells(12, cells);
            Assert.True(cells.Count == 0, cells.Count + " of " + dt.CellCount + " cells are given for vertex 12, which does not exist");
        }

        // O2: "closer than minSeparation" is refused; a point at exactly that distance is not closer
        [Fact, Trait("Kind", "OpenContract")]
        public void Insert_AtExactlyTheMinimumSeparation_IsNotTooClose()
        {
            var dt = new Delaunay3(new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(10, 10, 10)));
            Assert.Equal(Delaunay3.InsertResult.Inserted, dt.Insert(new Vector3d(5, 5, 5), -1, 1.0, out _));
            Assert.Equal(Delaunay3.InsertResult.Inserted, dt.Insert(new Vector3d(6, 5, 5), -1, 1.0, out _));
        }
    }
}
