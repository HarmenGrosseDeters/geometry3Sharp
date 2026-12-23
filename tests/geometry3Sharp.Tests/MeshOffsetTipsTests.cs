using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // (#2623) The tip of a wedge is thinner than any cell somewhere: RefineMissingSurface goes on at a sixteenth to a sixty-fourth of the cell there alone
    public class MeshOffsetTipsTests
    {
        const double Ad = 0.25, Width = 1.5;

        // a slab that gets thicker with the slope s, and is 2 Ad thick at x = 1: what an inset by Ad leaves is a wedge with its edge near x = 1
        static DMesh3 Slab(double s, int degrees)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(0, 0, 0, 4, Width, 1)), NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (p.z > 0.5) m.SetVertex(v, new Vector3d(p.x, p.y, 2 * Ad + s * (p.x - 1)));
            }
            MeshTransforms.Rotate(m, Vector3d.Zero, Turn(degrees));
            return m;
        }
        static Quaterniond Turn(int degrees) => Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, degrees);

        static MeshOffset Run(DMesh3 m, double d, bool parallel = true)
        {
            var o = new MeshOffset(m, d) { RefineMissingSurface = true, UseParallel = parallel };
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            return o;
        }

        // the edge of the wedge, from the planes: known without the library's own cover
        static double FarthestOfTheEdge(DMesh3 result, double s, int degrees)
        {
            double x = 1 + Ad * (Math.Sqrt(1 + s * s) - 1) / s, worst = 0;
            var tree = new DMeshAABBTree3(result, true);
            for (int i = 0; i <= 200; ++i) {
                Vector3d p = Turn(degrees) * new Vector3d(x, Ad + (Width - 2 * Ad) * i / 200, Ad);
                tree.FindNearestTriangle(p, out double sq);
                worst = Math.Max(worst, Math.Sqrt(sq));
            }
            return worst;
        }

        [Theory]
        [InlineData(0.2, 0)]
        [InlineData(0.15, 0)]
        [InlineData(0.15, 20)]
        [InlineData(0.1, 0)]
        [InlineData(0.07, 0)]
        public void TheTipOfAWedge_IsComplete(double s, int degrees)
        {
            DMesh3 m = Slab(s, degrees);
            MeshOffset o = Run(m, -Ad);
            Assert.True(o.SurfaceComplete && o.BandCertified, $"{o.RefineRejectReason} {o.MissingBound}");
            Assert.True(o.MissingRefineFactor > 8, o.MissingRefineFactor.ToString());      // (without it the tip is still missing)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
            double h = o.UsedCellSize, tol = 0.5 * h;
            // the thinnest part counts from 0.02 h on: 0.02 h / s of the wedge's length may be left out
            Assert.InRange(FarthestOfTheEdge(o.Result, s, degrees), 0, tol + 0.02 * h / s);
            // every patch again, not only those near the last round
            MeshOffset.Cover all = MeshOffset.cover_offset(m, new DMeshAABBTree3(m, true), o.Result, -Ad, h, tol * (1 + 1e-9), true, () => false);
            Assert.True(all.Bound <= tol * (1 + 1e-9), $"{all.Bound / h} {all.Missing.Count} {all.Open.Count}");
            double band = MeshOffset.band_deviation(m, new DMeshAABBTree3(m, true), o.Result, -Ad, tol, 6, true, out int unc);
            Assert.InRange(band, 0.9 * o.BandDeviation, o.BandDeviation * (1 + 1e-9));
            Assert.Equal(o.UncertifiedTriangles, unc);
        }

        [Fact]
        public void TheTip_IsTheSame_InSerial_Again_AndAtOtherScales()
        {
            DMesh3 m = Slab(0.15, 0);
            MeshOffset o = Run(m, -Ad);
            var first = new DMesh3(o.Result);
            Assert.Equal(16, o.MissingRefineFactor);
            Assert.True(o.Compute());
            Assert.Equal("", Invariance.Difference(first, o.Result));
            Assert.Equal("", Invariance.Difference(first, Run(m, -Ad, parallel: false).Result));
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large })
                Assert.Equal("", Invariance.Difference(first, Invariance.MappedBack(Run(Invariance.Transformed(m, s), s.ApplyLength(-Ad)).Result, s)));
        }

        [Fact]
        public void TheTip_IsComplete_InEveryFrame()
        {
            DMesh3 m = Slab(0.15, 0);
            foreach (Similarity s in Similarity.All()) {
                MeshOffset o = Run(Invariance.Transformed(m, s), s.ApplyLength(-Ad));
                Assert.True(o.SurfaceComplete && o.BandCertified, $"{s.Name}: {o.RefineRejectReason} {o.MissingBound}");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
            }
        }

        // cells of the finest round are 8 to one of the grid along each axis: those of the grid within the margin, without the known ones
        [Theory]
        [InlineData(6, 27)]
        [InlineData(3, 1)]
        [InlineData(4, 8)]
        public void Outside_GivesTheCellsOfTheGridWithinTheMargin(int margin, int expected)
        {
            var cells = new List<Vector3i> { new Vector3i(83, 83, 83) };      // (cell 10 of the grid, 3 from its lower and 4 from its upper side)
            var all = MeshOffset.outside(cells, margin, new HashSet<Vector3i>());
            Assert.Equal(expected, all.Count);
            Assert.Contains(new Vector3i(10, 10, 10), all);
            Assert.Equal(expected - 1, MeshOffset.outside(cells, margin, new HashSet<Vector3i> { new Vector3i(10, 10, 10) }).Count);
            Assert.All(MeshOffset.outside(new List<Vector3i> { new Vector3i(1, 1, 1) }, margin, new HashSet<Vector3i>()), c => Assert.True(c.x >= 0 && c.y >= 0 && c.z >= 0));
        }

        // a patch at a vertex of the input is up to a whole cell of the first grid wide (1.5 tolerances if that is more): such a patch beside the replaced triangles is tested again
        [Theory]
        [InlineData(1, 1, 0.5, 5.5)]        // a round on the grid at the default tolerance: 6 rings
        [InlineData(1, 1, 1, 6.5)]          // and at a tolerance of a cell: 7
        [InlineData(0.125, 1, 0.5, 16)]     // the tips: cells of h / 8, the patches of the grid
        public void TheReachOfAPatch_CountsAWholeFirstCell(double h, double first, double tol, double rings)
        {
            Assert.Equal(rings, MeshOffset.covered_reach(h, first, tol), 12);
        }

        // the outside of the same shape as a gap: a wedge cut out of a block, whose thin end an offset nearly closes
        [Fact]
        public void TheTipOfAGap_IsComplete()
        {
            DMesh3 slab = Slab(0.15, 0), block = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(-1, -1, -1, 5, Width + 1, 2)), NoSharedVertices = false }.Generate().MakeDMesh();
            var cut = new ExactMeshBoolean(block, slab, ExactMeshBoolean.Operations.Difference);
            Assert.True(cut.Compute());
            MeshOffset o = Run(cut.Result, Ad);
            Assert.True(o.SurfaceComplete && o.BandCertified, $"{o.RefineRejectReason} {o.MissingBound}");
            Assert.True(o.MissingRefineFactor > 8, o.MissingRefineFactor.ToString());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }

        // the finest round is contoured with a wider region for the tips, and a few triangles of it are not certified: only once more with their cells it can be used
        [Fact]
        public void AWiderFinestRound_IsRepeated_WithTheCellsOfItsUncertifiedTriangles()
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(0, 0, 0, 2.643295807365, 1.5366391302722688, 1)), NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (p.z > 0.5) m.SetVertex(v, new Vector3d(p.x, p.y, 2 * Ad + 0.12455559917937759 * (p.x - 1) + 0.05040382698662758 * (p.y - 1.5366391302722688 / 2)));
            }
            MeshTransforms.Rotate(m, Vector3d.Zero, Turn(156));
            var o = new MeshOffset(m, -Ad) { RefineMissingSurface = true, BandTolerance = 0.125 * Ad };
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            Assert.True(o.SurfaceComplete && o.BandCertified, $"{o.RefineRejectReason} {o.MissingBound}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }

        // two plates whose offsets leave a gap of 0.05 cells: the cells for the whole gap are over the limit, and that is known before any round at the tips is contoured
        [Fact]
        public void AWideGapOverTheLimit_IsLeft_WithoutARound()
        {
            const double Gap = 2 * Ad + 0.05 * Ad / 4;
            DMesh3 m = Plate(0, 0.3);
            MeshEditor.Append(m, Plate(0.3 + Gap, 0.6 + Gap));
            var o = new MeshOffset(m, Ad) { RefineMissingSurface = true, MaxStoredNodes = 1000000 };
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            Assert.False(o.SurfaceComplete || o.BandCertified);
            Assert.Equal("node limit", o.RefineRejectReason);
            Assert.Equal(2, o.LocalRounds);      // (none at the tips: without the sample the finest round is contoured once more, 3)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }
        static DMesh3 Plate(double z0, double z1) => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(0, 0, z0, 2, 1.5, z1)), NoSharedVertices = false }.Generate().MakeDMesh();
    }
}
