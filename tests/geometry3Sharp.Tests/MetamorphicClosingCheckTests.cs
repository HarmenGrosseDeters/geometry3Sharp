using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using H = geometry3Sharp.Tests.MetamorphicGapHelpers;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The metamorphic closing check (MetamorphicGapHelpers.CheckClosing, #2127): the loss of a grid closing at acute convex edges is
    /// allowed (docs/guides/contouring-and-offsets.md, "Closing at acute convex edges"), computed from the input; nothing else is
    /// loosened, and a closing that skipped or shortened the erosion is caught.
    /// </summary>
    public class MetamorphicClosingCheckTests
    {
        const double Rc = 0.45;     // the coarsest RelativeCellSize the option allows, as the metamorphic suite uses

        static MeshOffset Dilate(DMesh3 mesh, double d)
        {
            var dil = new MeshOffset(new DMesh3(mesh), d) { RelativeCellSize = Rc };
            Assert.True(dil.Compute() && dil.ResultStatus == MeshOffset.Status.Success);
            return dil;
        }

        static MeshOffset Erode(MeshOffset dilate, double d)
        {
            var cl = new MeshOffset(new DMesh3(dilate.Result), -d) { RelativeCellSize = Rc };
            Assert.True(cl.Compute() && cl.ResultStatus == MeshOffset.Status.Success);
            return cl;
        }

        static (MeshOffset dilate, MeshOffset closing) Close(DMesh3 mesh, double d)
        {
            var dil = Dilate(mesh, d);
            return (dil, Erode(dil, d));
        }

        // the slack of the nightly (MetamorphicGapOffsetRepairTests)
        static double Slack(MeshOffset dilate, MeshOffset closing, double d) =>
            Math.Min(0.80 * d, 1.5 * (dilate.BandDeviation + closing.BandDeviation) + 2e-3 * d);

        [Fact]
        public void ClosingTipLoss_IsHalfACellTimesTanOfHalfTheTurn()
        {
            // a box: every edge turns the normal by 90 degrees: cell / 2
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.4, 0.3)) }.Generate().MakeDMesh();
            Assert.Equal(0.5 * 0.1, H.ClosingTipLoss(box, 0.1), 12);
            // the 7-point star prism of seed 1001112 (outer 0.9, inner 0.4): the tips are the convex edges with half-angle theta
            DMesh3 star = H.StarPrism(7, 0.9, 0.4, 0.6);
            double theta = Math.Atan2(0.4 * Math.Sin(Math.PI / 7), 0.9 - 0.4 * Math.Cos(Math.PI / 7));
            Assert.Equal(0.1 / (2 * Math.Tan(theta)), H.ClosingTipLoss(star, 0.1), 12);
            // a sharper star has a larger loss, and a flat-faced convex mesh with no sharp edge a small one
            Assert.True(H.ClosingTipLoss(H.StarPrism(7, 0.9, 0.2, 0.6), 0.1) > 2 * H.ClosingTipLoss(star, 0.1));
            var ico = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            Assert.InRange(H.ClosingTipLoss(ico, 0.1), 0.0, 0.1 * 0.25);
            // a concave-only turn adds nothing: an L-shaped prism's reflex edge is not a tip, its convex edges turn by 90 degrees
            Assert.Equal(0.5 * 0.1, H.ClosingTipLoss(H.LShape(1.0, 1.0, 0.6), 0.1), 12);
        }

        [Fact]
        public void ClosingTipLoss_IgnoresConcaveEdges()
        {
            // the unit square with a narrow V notch (walls 10 degrees from vertical, bottom at y = 0.4), extruded to height 0.5: the notch
            // bottom is a concave edge that turns the normal by 160 degrees (a spike of the closing is not lost there, the closing fills
            // the notch); every convex edge turns it by at most 90 degrees
            double t = 0.6 * Math.Tan(10 * Math.PI / 180);
            var poly = new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0.5 + t, 1), new Vector2d(0.5, 0.4), new Vector2d(0.5 - t, 1), new Vector2d(0, 1) };
            var m = new DMesh3();
            int n = poly.Length;
            foreach (double z in new[] { 0.0, 0.5 })
                foreach (var q in poly) m.AppendVertex(new Vector3d(q.x, q.y, z));
            int cb = m.AppendVertex(new Vector3d(0.5, 0.15, 0)), ct = m.AppendVertex(new Vector3d(0.5, 0.15, 0.5));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(cb, j, i);
                m.AppendTriangle(ct, n + i, n + j);
                m.AppendTriangle(i, j, n + j);
                m.AppendTriangle(i, n + j, n + i);
            }
            Assert.True(m.IsClosed() && Invariance.Volume(m) > 0);
            Assert.Equal(0.5 * 0.1, H.ClosingTipLoss(m, 0.1), 12);       // the 90 degree corners: cell / 2; counting the notch would give 2.8 cells
        }

        [Fact]
        public void ClosingBandLimit_IsTheLargerOfFortyPercentOfDAndOneAndAQuarterCells()
        {
            // the maximum over 10 nightly bases is 0.98 cell at the coarsest cell 0.45 d; 1.25 cells keep a margin above it, and below a cell of
            // 0.32 d the fixed 0.40 d decides (so the limit is unchanged for the cells the suite used before)
            Assert.Equal(1.25 * 0.45, H.ClosingBandLimit(1.0, 0.45), 12);
            Assert.Equal(0.40, H.ClosingBandLimit(1.0, 0.32), 12);
            Assert.Equal(0.40, H.ClosingBandLimit(1.0, 0.25), 12);
            Assert.Equal(1.25 * 0.5, H.ClosingBandLimit(1.0, 0.5), 12);
            Assert.Equal(0.80, H.ClosingBandLimit(2.0, 0.45), 12);             // a cell of 0.225 d: the fixed 0.40 d decides
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ClosingTipLoss_ScalesWithTheSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 star = H.StarPrism(7, 0.9, 0.4, 0.6);
            double expected = s.Scale * H.ClosingTipLoss(star, 0.1);
            double actual = H.ClosingTipLoss(Invariance.Transformed(star, s), s.Scale * 0.1);
            // (angles only: bit-near in the exact frames; far from the origin the coordinates carry the rounding of the position)
            double tol = s.IsExact ? 1e-9 : 1e-4;
            Assert.True(Math.Abs(actual - expected) <= tol * expected, $"{name}: {actual:R} vs {expected:R}");
        }

        [Theory]
        [InlineData(1001112)]       // the 7-point star: loses a tip by 1.13 times the formula
        [InlineData(1001113)]       // a rotated 6-point star: its proven band is above 0.40 d
        public void ClosingOfTheSeededStar_PassesWithTheAllowance_AndFailsWithoutOrWithHalfOfIt(int seed)
        {
            var rng = new Random(seed * 3571 + 19);
            DMesh3 mesh = H.SeededSolid(seed, allowSlivers: false);
            double d1 = (0.03 + 0.03 * rng.NextDouble()) * H.TriBounds(mesh).DiagonalLength;
            var (dil, cl) = Close(mesh, d1);
            Assert.True(dil.SelfIntersectionFree && cl.SelfIntersectionFree);
            double tip = H.ClosingTipLoss(mesh, cl.UsedCellSize);
            Assert.True(tip > 0.1 * d1, $"seed {seed}: no acute tip ({tip:G4})");
            // the closing is a closed 2-manifold of finite coordinates with a band within the cell-relative limit
            Assert.True(cl.Result.IsClosed() && cl.Result.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(cl.Result.Vertices().All(v => H.IsFiniteDouble(v.x) && H.IsFiniteDouble(v.y) && H.IsFiniteDouble(v.z)));
            Assert.True(cl.BandDeviation <= H.ClosingBandLimit(d1, cl.UsedCellSize), $"seed {seed}: band {cl.BandDeviation:G4}");
            double slack = Slack(dil, cl, d1);
            Assert.Equal("", H.CheckClosing(mesh, dil.Result, cl.Result, d1, slack, $"seed {seed}", tip, cl.BandDeviation));
            if (seed == 1001112) {
                // the containment clause is the one that needed it (the cut 0.0624 against the slack 0.0604) ...
                Assert.Contains("A in closing", H.CheckClosing(mesh, dil.Result, cl.Result, d1, slack, $"seed {seed}", 0, cl.BandDeviation));
                // ... and half of the allowance is not enough
                Assert.Contains("A in closing", H.CheckClosing(mesh, dil.Result, cl.Result, d1, slack, $"seed {seed}", 0.5 * tip, cl.BandDeviation));
            } else {
                // seed 1001113 needed the cell-relative band limit (grid band error of the coarsest allowed cell: its proven band is 0.0527
                // = 0.93 cell, the worst sampled error 0.62 cell): above 0.40 d1 = 0.0503 and within the limit (the factor is pinned below)
                Assert.True(cl.BandDeviation > 0.40 * d1 && cl.BandDeviation <= H.ClosingBandLimit(d1, cl.UsedCellSize));
            }
        }

        [Fact]
        public void ClosingCheck_CatchesAClosingThatSkippedOrShortenedTheErosion()
        {
            DMesh3 mesh = H.StarPrism(7, 0.9, 0.4, 0.6);
            double d1 = 0.15;       // (a coarser grid than the seeds' distance: the mutants do not depend on the tips)
            var dil = Dilate(mesh, d1);
            var cl = Erode(dil, d1);
            double slack = Slack(dil, cl, d1), tip = H.ClosingTipLoss(mesh, cl.UsedCellSize);
            Assert.Equal("", H.CheckClosing(mesh, dil.Result, cl.Result, d1, slack, "closing", tip, cl.BandDeviation));
            // the erosion skipped: the closing is the dilation
            Assert.Contains("from the dilated surface", H.CheckClosing(mesh, dil.Result, dil.Result, d1, slack, "skipped", tip, dil.BandDeviation));
            // eroded by half the distance
            var half = Erode(dil, 0.5 * d1);
            Assert.Contains("from the dilated surface", H.CheckClosing(mesh, dil.Result, half.Result, d1, slack, "shortened", tip, half.BandDeviation));
            // eroded by 1.5 d: the closing shrinks below A
            var deep = Erode(dil, 1.5 * d1);
            Assert.NotEqual("", H.CheckClosing(mesh, dil.Result, deep.Result, d1, slack, "over-eroded", tip, deep.BandDeviation));
        }

        [Fact]
        public void TipAllowance_LoosensOnlyTheContainmentOfTheInput()
        {
            // even an allowance of ten distances leaves "closing in dilated" and "closing within d + slack of A" as strict as before
            DMesh3 mesh = H.StarPrism(7, 0.9, 0.4, 0.6);
            double d1 = 0.15, huge = 10 * d1;
            var (dil, cl) = Close(mesh, d1);
            double slack = Slack(dil, cl, d1);
            // the dilation presented as the closing of the closing: it sticks out of "dilated" by about d
            Assert.Contains("closing in dilated", H.CheckClosing(mesh, cl.Result, dil.Result, d1, slack, "outside", huge));
            // offsets by 2 d and 3 d presented as closing and dilation: the closing is 2 d from A, more than d + slack
            var o2 = new MeshOffset(new DMesh3(mesh), 2 * d1) { RelativeCellSize = Rc }; Assert.True(o2.Compute());
            var o3 = new MeshOffset(new DMesh3(mesh), 3 * d1) { RelativeCellSize = Rc }; Assert.True(o3.Compute());
            Assert.Contains("from A > d+slack", H.CheckClosing(mesh, o3.Result, o2.Result, d1, slack, "far", huge));
        }

        [Fact]
        public void ClosingCheck_StaysStrictWithoutAcuteTips()
        {
            // a box: the allowance 1.25 * cell / 2 is below the slack, so the containment clause is exactly the flat slack
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.4, 0.3)) }.Generate().MakeDMesh();
            double d1 = 0.10;
            var (dil, cl) = Close(box, d1);
            double slack = Slack(dil, cl, d1);
            Assert.True(H.ClosingTipLossFactor * H.ClosingTipLoss(box, cl.UsedCellSize) < slack);
            Assert.Equal("", H.CheckClosing(box, dil.Result, cl.Result, d1, slack, "box", H.ClosingTipLoss(box, cl.UsedCellSize), cl.BandDeviation));
            // a closing that lost a corner of the box by more than the slack is still caught
            DMesh3 cut = new DMesh3(cl.Result);
            Vector3d corner = box.Vertices().OrderByDescending(v => v.x + v.y + v.z).First(), center = H.TriBounds(box).Center;
            foreach (int v in cut.VertexIndices()) {
                Vector3d p = cut.GetVertex(v);
                if ((p - corner).Length < 4 * d1) cut.SetVertex(v, p + (center - p).Normalized * (2 * (slack + 0.5 * d1)));
            }
            string lost = H.CheckClosing(box, dil.Result, cut, d1, slack, "cut", H.ClosingTipLoss(box, cl.UsedCellSize), double.NaN);
            Assert.True(lost.Contains("A in closing"), "got: '" + lost + "'");
        }
    }
}
