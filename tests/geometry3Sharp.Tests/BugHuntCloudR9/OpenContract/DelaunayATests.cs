using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.OpenContract.DelaunayA
{
    /// <summary> Delaunay3: geometry helpers, queries, separation (see suspicions.md) </summary>
    [Trait("BugHunt", "OpenContract")]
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

        // ids that no vertex has: empty before the first insertion, every cell of the triangulation after the second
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

        // "closer than minSeparation" is refused; a point at exactly that distance is not closer
        [Fact, Trait("Kind", "OpenContract")]
        public void Insert_AtExactlyTheMinimumSeparation_IsNotTooClose()
        {
            var dt = new Delaunay3(new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(10, 10, 10)));
            Assert.Equal(Delaunay3.InsertResult.Inserted, dt.Insert(new Vector3d(5, 5, 5), -1, 1.0, out _));
            Assert.Equal(Delaunay3.InsertResult.Inserted, dt.Insert(new Vector3d(6, 5, 5), -1, 1.0, out _));
        }
    }
}
