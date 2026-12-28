using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshOffset.MissingThinPoints after the repair of missing surface (#3134). Where a whole part is missing at first, its thin end is found by the check after a round of the repair only.
    /// Those points were not counted, so a certified result named no thin points although the end of a tip was missing by more than the band tolerance.
    /// The known answer: the inset of a wedge is a wedge again, and that of a tetrahedron is a smaller tetrahedron.
    /// </summary>
    public class MeshOffsetThinAfterRepairTests
    {
        // the edge at the origin runs along z, the back is at x1
        static DMesh3 Wedge(double x1, double y1, double width)
        {
            var m = new DMesh3();
            foreach (double z in new[] { 0, width })
                foreach (Vector3d p in new[] { new Vector3d(0, 0, z), new Vector3d(x1, -y1, z), new Vector3d(x1, y1, z) })
                    m.AppendVertex(p);
            foreach (Index3i t in new[] { new Index3i(0, 2, 1), new Index3i(3, 4, 5), new Index3i(0, 1, 4), new Index3i(0, 4, 3), new Index3i(1, 2, 5), new Index3i(1, 5, 4), new Index3i(2, 0, 3), new Index3i(2, 3, 5) })
                m.AppendTriangle(t);
            return m;
        }

        // the largest distance from the result to points near the edge of the inset wedge, where that is `thick` thick
        static double EdgeDistance(DMesh3 result, double x1, double y1, double width, double d, double thick)
        {
            double slope = y1 / x1, x = Math.Abs(d) * Math.Sqrt(1 + slope * slope) / slope + 0.5 * thick / slope;
            var tree = new DMeshAABBTree3(result, true);
            double worst = 0;
            for (int i = 0; i <= 40; ++i) {
                tree.FindNearestTriangle(new Vector3d(x, 0, Math.Abs(d) + (width - 2 * Math.Abs(d)) * i / 40), out double sq);
                worst = Math.Max(worst, Math.Sqrt(sq));
            }
            return worst;
        }

        static MeshOffset Run(DMesh3 m, double d, double cell = 0, double tol = 0, bool parallel = true)
        {
            var o = new MeshOffset(m, d) { UseParallel = parallel };
            if (cell > 0) {
                o.CellSize = cell;
                o.BandTolerance = tol;
            }
            o.Compute();
            Assert.Equal(MeshOffset.Status.Success, o.ResultStatus);
            return o;
        }

        [Theory]
        [InlineData(6, 1.4, 2.5, 0.14)]         // (kept rounds of the repair)
        [InlineData(8.9, 1.31, 3.3, 0.03)]      // (and the finer cells at the tips)
        public void TheEndOfAWedge_ThatTheRepairLeaves_IsCounted(double x1, double y1, double width, double tol)
        {
            MeshOffset o = Run(Wedge(x1, y1, width), -1, 0.5, tol);
            Assert.True(o.MissingRefineFactor > 1 && o.SurfaceComplete && o.BandCertified);
            const double thick = 0.002;
            double away = EdgeDistance(o.Result, x1, y1, width, -1, thick);
            Assert.True(away > tol, $"{away}");         // (the end is missing)
            Assert.True(o.MissingThinPoints > 0);
            Assert.InRange(o.MissingThinDistance, away - thick, o.MissingBound + o.UsedCellSize);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }

        static DMesh3 Tetrahedron()
        {
            var m = new DMesh3();
            foreach (Vector3d p in new[] { new Vector3d(0, 0, 0), new Vector3d(6, 9, 3), new Vector3d(0, 10, 8), new Vector3d(10, 6, 0) })
                m.AppendVertex(p);
            foreach (Index3i t in new[] { new Index3i(1, 2, 3), new Index3i(0, 3, 2), new Index3i(0, 1, 3), new Index3i(0, 2, 1) })
                m.AppendTriangle(t);
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }

        [Fact]
        public void TheCornersOfATetrahedron_WithDefaultSettings_AreCounted()
        {
            DMesh3 m = Tetrahedron();
            MeshOffset o = Run(m, -0.38);
            Assert.True(o.MissingRefineFactor > 1 && o.SurfaceComplete);
            // the inset is the tetrahedron made smaller about the centre of its inscribed ball
            double[] area = m.TriangleIndices().Select(m.GetTriArea).ToArray();
            Vector3d centre = Vector3d.Zero;
            foreach (int t in m.TriangleIndices()) {
                Index3i v = m.GetTriangle(t);
                centre += area[t] / area.Sum() * m.GetVertex(6 - v.a - v.b - v.c);
            }
            double radius = 3 * Invariance.Volume(m) / area.Sum(), away = 0;
            var tree = new DMeshAABBTree3(o.Result, true);
            foreach (int v in m.VertexIndices()) {
                tree.FindNearestTriangle(centre + (1 - (0.38 + 0.003 * o.UsedCellSize) / radius) * (m.GetVertex(v) - centre), out double sq);
                away = Math.Max(away, Math.Sqrt(sq));
            }
            Assert.True(away > 0.5 * o.UsedCellSize, $"{away}");
            Assert.True(o.MissingThinPoints > 0);
            Assert.InRange(o.MissingThinDistance, away, o.MissingBound + o.UsedCellSize);
        }

        static DMesh3 SheetFarAway(double slope, int degrees, double d, double h)
        {
            DMesh3 m = DegenerateFamilies.Box(Vector3d.Zero, new Vector3d(4, 1.2, 1));
            double across = degrees == 86 ? 0.04622696521050621 : 0;
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (p.z > 0.5)
                    m.SetVertex(v, new Vector3d(p.x, p.y, 2 * d + slope * (p.x - 1) + across * (p.y - 0.6)));
            }
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, degrees));
            MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(-10, -10, 0), new Vector3d(-6, -6, 4)));
            MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(-10, 5, 0), new Vector3d(-8.5, 6.5, 2 * d + 0.004 * h)));
            return m;
        }

        // A round of the repair looks again only where it refined. A sheet of 0.004 cells far from there (nothing is refined for it) is known from the first check only, and stays counted whichever rounds are kept.
        // The large block keeps the rounds local
        [Theory]
        [InlineData(0.1176739681827249, 0, 16)]         // (a slab along the axes: a round of finer cells, then the tips)
        [InlineData(0.18479655465800154, 0, 32)]
        [InlineData(0.2221590310205515, 86, 8)]         // (the wider round for the tips is the last one)
        public void AThinSheetFarFromTheRepair_StaysCounted(double slope, int degrees, int factor)
        {
            const double d = 0.25, h = d / 4;
            DMesh3 m = SheetFarAway(slope, degrees, d, h);
            MeshOffset o = Run(m, -d);
            Assert.Equal(factor, o.MissingRefineFactor);
            Assert.True(o.MissingThinDistance > 5 && o.SurfaceComplete == false && o.BandCertified == false, $"{o.MissingThinDistance}");
            // (the library's own check of the whole surface, not only of what a round changed: each point is counted once)
            MeshOffset.Cover all = MeshOffset.cover_offset(m, new DMeshAABBTree3(m, true), o.Result, -d, h, 0.5 * h, true, () => false);
            Assert.InRange(o.MissingThinPoints, 1, 1.05 * all.Thin.Count);
        }

        // The same with larger cells (LargerCells): its rounds hand their thin points on as well
        [Theory]
        [InlineData(0.1176739681827249, 0)]
        [InlineData(0.18479655465800154, 0)]
        [InlineData(0.2221590310205515, 86)]
        public void AThinSheetFarFromTheRepair_StaysCounted_WithLargerCells(double slope, int degrees)
        {
            const double d = 0.25, h = d / 4;
            DMesh3 m = SheetFarAway(slope, degrees, d, h);
            var o = new MeshOffset(m, -d) { LargerCells = true, LargerDespiteThinParts = true };
            o.Compute();
            Assert.Equal(MeshOffset.Status.Success, o.ResultStatus);
            Assert.True(o.UsedLargerCells && o.MissingRefineFactor > 1, $"{o.LargerReason} {o.MissingRefineFactor}");
            Assert.True(o.MissingThinDistance > 5 && o.SurfaceComplete == false && o.BandCertified == false, $"{o.MissingThinDistance}");
            MeshOffset.Cover all = MeshOffset.cover_offset(m, new DMeshAABBTree3(m, true), o.Result, -d, h, 0.5 * h, true, () => false);
            Assert.InRange(o.MissingThinPoints, 1, 1.05 * all.Thin.Count);
        }

        [Fact]
        public void WhereTheRepairLeavesNothing_NothingIsCounted()
        {
            // (a plate whose sheet is 0.4 cells thick: missing at first, and complete after the repair)
            var u = new ExactMeshBoolean(DegenerateFamilies.Box(Vector3d.Zero, new Vector3d(2, 2, 2)), DegenerateFamilies.Box(new Vector3d(1, 0.3, 0.8), new Vector3d(4, 1.8, 1.325)), ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            MeshOffset o = Run(u.Result, -0.25);
            Assert.True(o.MissingRefineFactor > 1 && o.SurfaceComplete);
            Assert.Equal((0, 0.0), (o.MissingThinPoints, o.MissingThinDistance));
        }

        [Fact]
        public void Serial_Parallel_AndReuse_CountTheSame()
        {
            MeshOffset a = Run(Wedge(8.9, 1.31, 3.3), -1, 0.5, 0.03), b = Run(Wedge(8.9, 1.31, 3.3), -1, 0.5, 0.03, parallel: false);
            (int, double, double) first = (a.MissingThinPoints, a.MissingThinDistance, a.MissingBound);
            Assert.Equal(first, (b.MissingThinPoints, b.MissingThinDistance, b.MissingBound));
            Assert.True(a.Compute());
            Assert.Equal(first, (a.MissingThinPoints, a.MissingThinDistance, a.MissingBound));
        }

        public static IEnumerable<object[]> Frames => Similarity.All().Select(f => new object[] { f.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void Invariant(string name)
        {
            Similarity f = Similarity.All().Single(s => s.Name == name);
            MeshOffset one = Run(Wedge(6, 1.4, 2.5), -1, 0.5, 0.14);
            MeshOffset o = Run(Invariance.Transformed(Wedge(6, 1.4, 2.5), f), f.ApplyLength(-1), f.ApplyLength(0.5), f.ApplyLength(0.14));
            if (name.StartsWith("scale 2^"))
                Assert.Equal((one.MissingThinPoints, f.ApplyLength(one.MissingThinDistance)), (o.MissingThinPoints, o.MissingThinDistance));
            // (the end of the tip is there on other grids, or it is counted)
            double away = EdgeDistance(Back(o.Result, f), 6, 1.4, 2.5, -1, 0.002);
            Assert.True(away <= 0.14 + 0.002 || (o.MissingThinPoints > 0 && f.ApplyLength(away - 0.002) <= o.MissingThinDistance * (1 + 1e-6)), $"{away} {o.MissingThinPoints} {o.MissingThinDistance}");
        }

        static DMesh3 Back(DMesh3 m, Similarity f)
        {
            var b = new DMesh3(m);
            foreach (int v in b.VertexIndices())
                b.SetVertex(v, f.Inverse(b.GetVertex(v)));
            return b;
        }
    }
}
