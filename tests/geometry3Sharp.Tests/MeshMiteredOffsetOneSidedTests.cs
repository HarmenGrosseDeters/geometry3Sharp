using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// DoubleSided offset of a one-sided sheet (#3930): no orientation suits all faces, so somewhere two faces run through their edge in the same direction. Where they
    /// are coplanar their normals are opposite only up to rounding, and the two prisms missed each other by an ulp: a slit from the result down to the sheet.
    /// </summary>
    public class MeshMiteredOffsetOneSidedTests
    {
        const double D = 0.1;

        // a Moebius strip of segments quads, the cross edge at angle 0 moved outwards by pull
        static DMesh3 Moebius(int segments, double pull)
        {
            var m = new DMesh3(false, false, false, false);
            const double R = 3.0, halfWidth = 0.8;
            var low = new int[segments];
            var high = new int[segments];
            for (int i = 0; i < segments; ++i) {
                double u = 2.0 * Math.PI * i / segments, cu = Math.Cos(u), su = Math.Sin(u), c = Math.Cos(0.5 * u), s = Math.Sin(0.5 * u);
                double outwards = i == 0 ? pull : 0;
                low[i] = m.AppendVertex(new Vector3d((R - halfWidth * c) * cu + outwards, (R - halfWidth * c) * su, -halfWidth * s));
                high[i] = m.AppendVertex(new Vector3d((R + halfWidth * c) * cu + outwards, (R + halfWidth * c) * su, halfWidth * s));
            }
            for (int i = 0; i < segments; ++i) {
                int j = (i + 1) % segments;
                int nextLow = j == 0 ? high[0] : low[j], nextHigh = j == 0 ? low[0] : high[j];
                m.AppendTriangle(low[i], nextLow, nextHigh);
                m.AppendTriangle(low[i], nextHigh, high[i]);
            }
            return m;
        }

        static MeshMiteredOffset Offset(DMesh3 m, double d)
        {
            var o = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = d, MiterLimit = 4.0, SafeRounding = true };
            Assert.True(o.Compute(), o.ToString());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, o.Status);
            return o;
        }

        static double DistanceTo(DMesh3 mesh, Vector3d p)
        {
            var tree = new DMeshAABBTree3(mesh, true);
            return Math.Sqrt(MeshQueries.TriangleDistance(mesh, tree.FindNearestTriangle(p), p).DistanceSquared);
        }

        [Theory]
        [InlineData(16, 1.5)]
        [InlineData(16, 0.0)]
        [InlineData(24, -1.0)]
        public void MoebiusStrip_HasNoSlitToTheSheet(int segments, double pull)
        {
            DMesh3 m = Moebius(segments, pull);
            MeshMiteredOffset o = Offset(m, D);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
            // the middle of every quad edge lies on the sheet, away from its rim: the result stays D from it
            for (int i = 0; i < segments; ++i) {
                Vector3d mid = 0.5 * (m.GetVertex(2 * i) + m.GetVertex(2 * i + 1));
                Assert.True(DistanceTo(o.Result, mid) > 0.95 * D, "cross edge " + i + ": " + DistanceTo(o.Result, mid));
            }
        }

        // nine segments has creases across its one-sided edges: turning a face there too, not only where it is flat, made this offset fail
        [Fact]
        public void MoebiusStripWithACreaseAtTheOneSidedEdge_StaysASuccess()
        {
            MeshMiteredOffset o = Offset(Moebius(9, 1.5), D);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }

        // the strips that still keep a slit (walls split along crossing diagonals) are a Success and marked (#3930)
        [Theory]
        [InlineData(10, 1.5, true)]
        [InlineData(7, 0.0, true)]
        [InlineData(16, 1.5, false)]
        [InlineData(24, -1.0, false)]
        public void SlitToSheet_SaysWhetherASlitIsLeft(int segments, double pull, bool slit)
        {
            DMesh3 m = Moebius(segments, pull);
            MeshMiteredOffset o = Offset(m, D);
            Assert.Equal(slit, o.SlitToSheet);
            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact) continue;
                Assert.Equal(slit, Offset(Invariance.Transformed(m, sim), sim.ApplyLength(D)).SlitToSheet);
            }
        }

        // the mark is that of the last run: cleared for a sheet that can be oriented, for another mode and after a refusal
        [Fact]
        public void SlitToSheet_IsFalseForOtherSheetsAndModes()
        {
            MeshMiteredOffset o = Offset(Moebius(10, 1.5), D);
            Assert.True(o.SlitToSheet);

            var roof = new DMesh3(false, false, false, false);
            foreach (Vector3d v in new[] { new Vector3d(-2, -1, 0), new Vector3d(0, -1, 1), new Vector3d(2, -1, 0), new Vector3d(-2, 1, 0), new Vector3d(0, 1, 1), new Vector3d(2, 1, 0) })
                roof.AppendVertex(v);
            roof.AppendTriangle(0, 1, 4); roof.AppendTriangle(0, 4, 3);
            roof.AppendTriangle(1, 5, 2); roof.AppendTriangle(1, 4, 5);         // (wound the other way: still a sheet that can be oriented)
            o.Mesh = roof;
            Assert.True(o.Compute(), o.ToString());
            Assert.False(o.SlitToSheet);

            o.Mesh = Moebius(10, 1.5);
            Assert.True(o.Compute());
            Assert.True(o.SlitToSheet);
            o.Mode = MeshMiteredOffset.OffsetModes.Outward;
            Assert.False(o.Compute());
            Assert.False(o.SlitToSheet);
        }

        [Fact]
        public void MoebiusStrip_Pow2Frames_BitIdentical_AndRunsRepeat()
        {
            DMesh3 m = Moebius(16, 1.5);
            MeshMiteredOffset first = Offset(m, D);
            DMesh3 result = first.Result;
            Assert.True(first.Compute());
            Assert.Equal("", Invariance.Difference(result, first.Result));
            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact) continue;
                MeshMiteredOffset o = Offset(Invariance.Transformed(m, sim), sim.ApplyLength(D));
                Assert.Equal("", Invariance.Difference(result, Invariance.MappedBack(o.Result, sim)));
            }
        }
    }
}
