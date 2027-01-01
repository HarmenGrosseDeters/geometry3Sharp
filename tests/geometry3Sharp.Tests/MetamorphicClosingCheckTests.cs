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
    /// allowed (docs/guides/contouring-and-offsets.md, "Closing at acute convex edges"), computed from the input and only near the
    /// edge; the other clauses are not loosened by it, and a closing that skipped or shortened the erosion is caught. The offsets are
    /// computed once (the fixture) and shared by the tests.
    /// </summary>
    public class MetamorphicClosingCheckTests : IClassFixture<MetamorphicClosingCheckTests.ClosingFixture>
    {
        const double Rc = 0.45;     // the coarsest RelativeCellSize the option allows, as the metamorphic suite uses

        // repair false: the plain contour. The check is tested with the loss at the tips, which the default options (RefineMissingSurface, FallbackToFinerCell) remove (TheDefaultClosing_KeepsTheTips)
        internal static MeshOffset Dilate(DMesh3 mesh, double d, double rc = Rc, bool repair = false)
        {
            var dil = new MeshOffset(new DMesh3(mesh), d) { RelativeCellSize = rc, RefineMissingSurface = repair, FallbackToFinerCell = repair };
            Computed(dil, repair);
            return dil;
        }

        // the plain contour may lose a sharp tip farther than d (LargePartMissing, the result stays); with the default options nothing may be lost
        static void Computed(MeshOffset o, bool repair)
        {
            bool ok = o.Compute();
            Assert.True(ok ? o.ResultStatus == MeshOffset.Status.Success : !repair && o.ResultStatus == MeshOffset.Status.LargePartMissing, o.ResultStatus.ToString());
        }

        internal static MeshOffset Erode(MeshOffset dilate, double d, double rc = Rc, bool repair = false)
        {
            var cl = new MeshOffset(new DMesh3(dilate.Result), -d) { RelativeCellSize = rc, RefineMissingSurface = repair, FallbackToFinerCell = repair };
            Computed(cl, repair);
            return cl;
        }

        // the slack of the nightly (MetamorphicGapOffsetRepairTests)
        internal static double Slack(MeshOffset dilate, MeshOffset closing, double d) =>
            Math.Min(0.80 * d, 1.5 * (dilate.BandDeviation + closing.BandDeviation) + 2e-3 * d);

        public sealed class Case
        {
            public DMesh3 Mesh; public double D; public MeshOffset Dilate, Closing; public double Slack;
            internal Case(DMesh3 mesh, double d, double rcDilate = Rc, double rcErode = Rc, bool repair = false)
            {
                Mesh = mesh; D = d;
                Dilate = MetamorphicClosingCheckTests.Dilate(mesh, d, rcDilate, repair);
                Closing = MetamorphicClosingCheckTests.Erode(Dilate, d, rcErode, repair);
                Slack = MetamorphicClosingCheckTests.Slack(Dilate, Closing, d);
            }
            internal string Check(string label, H.ClosingTips tips) =>
                H.CheckClosing(Mesh, Dilate.Result, Closing.Result, D, Slack, label, tips, Closing.BandDeviation, Closing.UsedCellSize);
        }

        public sealed class ClosingFixture
        {
            public readonly Dictionary<int, Case> Seeds = new Dictionary<int, Case>();
            public readonly Case Mixed, StarBox, Box;
            public readonly MeshOffset BoxHalf, BoxDeep;
            public readonly DMesh3 StarBoxMesh;

            public ClosingFixture()
            {
                foreach (int seed in new[] { 1001112, 1001113 }) {
                    var rng = new Random(seed * 3571 + 19);
                    DMesh3 mesh = H.SeededSolid(seed, allowSlivers: false);
                    Seeds[seed] = new Case(mesh, (0.03 + 0.03 * rng.NextDouble()) * H.TriBounds(mesh).DiagonalLength);
                }
                // the star of seed 1001112 with another cell for the dilation (0.25) than for the erosion (0.45)
                Mixed = new Case(H.StarPrism(7, 0.9, 0.4, 0.6), 0.07792135347231112, 0.25, Rc);
                // a sharp star (inner radius 0.2) and, far from it, a box in one mesh
                StarBoxMesh = H.Combined(H.StarPrism(7, 0.9, 0.2, 0.6),
                    H.Shifted(new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.4, 0.3)) }.Generate().MakeDMesh(), new Vector3d(2.5, 0, 0)));
                StarBox = new Case(StarBoxMesh, 0.078);
                // a box: the erosion skipped, shortened and lengthened in the tests
                Box = new Case(new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.4, 0.3)) }.Generate().MakeDMesh(), 0.10);
                BoxHalf = Erode(Box.Dilate, 0.5 * Box.D);
                BoxDeep = Erode(Box.Dilate, 1.5 * Box.D);
            }
        }

        readonly ClosingFixture fx;
        public MetamorphicClosingCheckTests(ClosingFixture fixture) { fx = fixture; }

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
            // (angles only: the same bits in the exact frames; far from the origin the coordinates carry the rounding of the position)
            if (s.IsExact)
                Assert.True(actual == expected, $"{name}: {actual:R} vs {expected:R}");
            else
                Assert.True(Math.Abs(actual - expected) <= 1e-4 * expected, $"{name}: {actual:R} vs {expected:R}");
        }

        [Theory]
        [InlineData(1001112)]       // the 7-point star: loses a tip by 1.13 times the formula
        [InlineData(1001113)]       // a rotated 6-point star: its proven band was above 0.40 d (0.93 cell), now 0.67 cell (#2623)
        public void SeededStar_ClosingIsCleanAndWithinItsBandLimit(int seed)
        {
            var c = fx.Seeds[seed];
            Assert.True(c.Dilate.SelfIntersectionFree && c.Closing.SelfIntersectionFree);
            Assert.True(H.ClosingTips.Of(c.Mesh, c.Closing.UsedCellSize).Max > 0.1 * c.D, $"seed {seed}: no acute tip");
            // the closing is a closed 2-manifold of finite coordinates with a band within the cell-relative limit
            Assert.True(c.Closing.Result.IsClosed() && c.Closing.Result.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(c.Closing.Result.Vertices().All(v => H.IsFiniteDouble(v.x) && H.IsFiniteDouble(v.y) && H.IsFiniteDouble(v.z)));
            Assert.True(c.Closing.BandDeviation <= H.ClosingBandLimit(c.D, c.Closing.UsedCellSize), $"seed {seed}: band {c.Closing.BandDeviation:G4}");
            Assert.Equal("", H.CheckClosingOf(c.Mesh, c.Dilate, c.Closing, c.D, c.Slack, $"seed {seed}"));
            if (seed == 1001113) {
                // grid band error of the coarsest allowed cell: the worst sampled error is 0.62 cell, a lower bound of the true maximum, so the proven band
                // cannot be below it. It was 0.0527 = 0.93 cell, above 0.40 d = 0.0503 (the fixed bound of before failed it, #2127), while the centre
                // of a triangle beyond the tolerance stopped the splitting; since #2623 it is split three more levels for the number: 0.0378 = 0.67 cell
                Assert.InRange(c.Closing.BandDeviation, 0.62 * c.Closing.UsedCellSize, 0.75 * c.Closing.UsedCellSize);
            }
        }

        [Fact]
        public void Seed1001112_NeedsTheTipAllowance_AndHalfOfItIsNotEnough()
        {
            // the cut is 0.0624 against the slack 0.0604; the allowance is 1.25 * 0.0545
            var c = fx.Seeds[1001112];
            var tips = H.ClosingTips.Of(c.Mesh, c.Closing.UsedCellSize);
            Assert.Equal("", c.Check("with the allowance", tips));
            Assert.Contains("A in closing", c.Check("without it", null));
            Assert.Contains("A in closing", c.Check("with half of it", tips.Scaled(0.5)));
        }

        [Theory]
        [InlineData(1001112)] [InlineData(1001113)]
        public void TheDefaultClosing_KeepsTheTips(int seed)
        {
            // the same closings with the default options: the finer cells of the erosion bring the tips back, so no allowance is needed
            var plain = fx.Seeds[seed];
            var c = new Case(plain.Mesh, plain.D, repair: true);
            Assert.True(new MeshOffset(c.Mesh, c.D).RefineMissingSurface);
            Assert.True(!plain.Closing.SurfaceComplete && c.Closing.SurfaceComplete && c.Closing.MissingRefineFactor > 1);
            Assert.True(c.Closing.SelfIntersectionFree);
            Assert.Equal("", c.Check("default, no allowance", null));
        }

        [Fact]
        public void TipAllowance_UsesTheCellOfTheErosion_NotOfTheDilation()
        {
            // the star of seed 1001112 with a dilation cell 0.25 and an erosion cell 0.45: the cut follows the erosion's cell
            var c = fx.Mixed;
            Assert.NotEqual(c.Dilate.UsedCellSize, c.Closing.UsedCellSize);
            Assert.Equal("", H.CheckClosingOf(c.Mesh, c.Dilate, c.Closing, c.D, c.Slack, "mixed cells"));
            // the allowance of the dilation's cell (a smaller one) would reject this closing
            var wrong = H.ClosingTips.Of(c.Mesh, c.Dilate.UsedCellSize);
            Assert.Contains("A in closing", c.Check("cell of the dilation", wrong));
        }

        [Fact]
        public void TipAllowance_IsLocal_AStarDoesNotLoosenABoxFarAway()
        {
            var c = fx.StarBox;
            var tips = H.ClosingTips.Of(c.Mesh, c.Closing.UsedCellSize);
            // the sharp star loses its tips by more than the slack: the intact closing needs the allowance there ...
            Assert.Equal("", c.Check("intact", tips));
            Assert.Contains("A in closing", c.Check("intact, no allowance", null));
            // ... but a corner of the box, 1.6 from the star, pushed in by 2.5 times the slack is caught, which the allowance of the star as a
            // global maximum would let pass
            DMesh3 cut = new DMesh3(c.Closing.Result);
            DMesh3 box = H.Shifted(new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.4, 0.3)) }.Generate().MakeDMesh(), new Vector3d(2.5, 0, 0));
            Vector3d corner = box.Vertices().OrderByDescending(v => v.x + v.y + v.z).First(), center = H.TriBounds(box).Center;
            foreach (int v in cut.VertexIndices()) {
                Vector3d p = cut.GetVertex(v);
                if ((p - corner).Length < 4 * c.D) cut.SetVertex(v, p + (center - p).Normalized * (2.6 * c.Slack));
            }
            // (the corner of the box ends up outside the damaged closing by about the shift: between 2.5 times the slack and the star's allowance)
            var tr = new DMeshAABBTree3(cut, true);
            double poke = box.Vertices().Where(q => tr.WindingNumber(q) < 0.5).Select(q => Math.Sqrt(MeshQueries.TriDistanceSqr(cut, tr.FindNearestTriangle(q), q))).DefaultIfEmpty(0).Max();
            Assert.InRange(poke, 2.5 * c.Slack, 0.95 * H.ClosingTipLossFactor * tips.Max);
            string local = H.CheckClosing(c.Mesh, c.Dilate.Result, cut, c.D, c.Slack, "damaged box corner", tips);
            Assert.True(local.Contains("A in closing"), "got: '" + local + "'");
            Assert.Equal("", H.CheckClosing(c.Mesh, c.Dilate.Result, cut, c.D, c.Slack, "global allowance", H.ClosingTips.Constant(tips.Max)));
        }

        [Fact]
        public void ClosingCheck_CatchesAClosingThatSkippedOrShortenedTheErosion()
        {
            var c = fx.Box;
            var tips = H.ClosingTips.Of(c.Mesh, c.Closing.UsedCellSize);
            Assert.Equal("", c.Check("closing", tips));
            string Check(DMesh3 closed, string label, double band, double cell) =>
                H.CheckClosing(c.Mesh, c.Dilate.Result, closed, c.D, c.Slack, label, tips, band, cell);
            // the erosion skipped: the closing is the dilation
            Assert.Contains("from the dilated surface", Check(c.Dilate.Result, "skipped", c.Dilate.BandDeviation, c.Dilate.UsedCellSize));
            // eroded by half the distance
            Assert.Contains("from the dilated surface", Check(fx.BoxHalf.Result, "shortened", fx.BoxHalf.BandDeviation, fx.BoxHalf.UsedCellSize));
            // eroded by 1.5 d: the closing shrinks below A
            Assert.NotEqual("", Check(fx.BoxDeep.Result, "over-eroded", fx.BoxDeep.BandDeviation, fx.BoxDeep.UsedCellSize));
            // a claimed band as wide as d cannot make the clause vacuous: it is capped by the limit of the cell
            Assert.Contains("from the dilated surface", Check(c.Dilate.Result, "skipped, band claimed d", c.D, c.Closing.UsedCellSize));
            // a band without the cell is refused
            Assert.Contains("needs the cell", Check(c.Closing.Result, "no cell", c.Closing.BandDeviation, double.NaN));
        }

        [Fact]
        public void TipAllowance_LoosensOnlyTheContainmentOfTheInput()
        {
            // even an allowance of ten distances leaves "closing in dilated" and "closing within d + slack of A" as strict as before
            var c = fx.Box;
            var huge = H.ClosingTips.Constant(10 * c.D);
            // the dilation presented as the closing of the closing: it sticks out of "dilated" by about d
            Assert.Contains("closing in dilated", H.CheckClosing(c.Mesh, c.Closing.Result, c.Dilate.Result, c.D, c.Slack, "outside", huge));
            // offsets by 2 d and 3 d presented as closing and dilation: the closing is 2 d from A, more than d + slack
            var o2 = new MeshOffset(new DMesh3(c.Mesh), 2 * c.D) { RelativeCellSize = Rc }; Assert.True(o2.Compute());
            var o3 = new MeshOffset(new DMesh3(c.Mesh), 3 * c.D) { RelativeCellSize = Rc }; Assert.True(o3.Compute());
            Assert.Contains("from A > d+slack", H.CheckClosing(c.Mesh, o3.Result, o2.Result, c.D, c.Slack, "far", huge));
        }

        [Fact]
        public void ClosingCheck_StaysStrictWithoutAcuteTips()
        {
            // a box: the allowance 1.25 * cell / 2 is below the slack, so the containment clause is exactly the flat slack
            var c = fx.Box;
            var tips = H.ClosingTips.Of(c.Mesh, c.Closing.UsedCellSize);
            Assert.True(H.ClosingTipLossFactor * tips.Max < c.Slack);
            Assert.Equal("", c.Check("box", tips));
            // a closing that lost a corner of the box by more than the slack is still caught
            DMesh3 cut = new DMesh3(c.Closing.Result);
            Vector3d corner = c.Mesh.Vertices().OrderByDescending(v => v.x + v.y + v.z).First(), center = H.TriBounds(c.Mesh).Center;
            foreach (int v in cut.VertexIndices()) {
                Vector3d p = cut.GetVertex(v);
                if ((p - corner).Length < 4 * c.D) cut.SetVertex(v, p + (center - p).Normalized * (2 * (c.Slack + 0.5 * c.D)));
            }
            string lost = H.CheckClosing(c.Mesh, c.Dilate.Result, cut, c.D, c.Slack, "cut", tips);
            Assert.True(lost.Contains("A in closing"), "got: '" + lost + "'");
        }
    }
}
