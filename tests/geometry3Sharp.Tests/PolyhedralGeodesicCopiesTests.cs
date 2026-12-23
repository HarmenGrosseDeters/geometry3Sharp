using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Copies of one window that neither merge nor rule each other out double at every column of needles. Marching cubes on a flat face makes such columns,
    // and runs on these meshes did not finish in minutes (#3346, GEODESICS.md A.16)
    public class PolyhedralGeodesicCopiesTests
    {
        const PolyhedralGeodesicStatus Ok = PolyhedralGeodesicStatus.Ok;

        // Marching cubes on a plate with one or two plates standing on it. The faces lie next to a grid plane, so rows of needles run along them
        static DMesh3 Plates(int cells, double w0, double w1)
        {
            DMesh3 m = Box(1, 0.1, 0.6, Vector3d.Zero); MeshEditor.Append(m, Box(w0, 0.7, 0.6, new Vector3d(-0.4, 0.6, 0)));
            if (w1 > 0) MeshEditor.Append(m, Box(w1, 0.7, 0.6, new Vector3d(0.5, 0.6, 0)));
            double cell = m.CachedBounds.MaxDim / cells;
            var sd = new MeshSignedDistanceGrid(m, cell); sd.Compute();
            var mc = new MarchingCubes { Implicit = new DenseGridTrilinearImplicit(sd.Grid, sd.GridOrigin, sd.CellSize), Bounds = m.CachedBounds, CubeSize = cell, ParallelCompute = false };
            mc.Bounds.Expand(3 * cell); mc.Generate();
            var parts = new MeshConnectedComponents(mc.Mesh); parts.FindConnectedT();
            return new DMesh3(new DSubmesh3(mc.Mesh, parts.Components[parts.LargestByCount].Indices).SubMesh, true);
        }

        static DMesh3 Box(double x, double y, double z, Vector3d c) => new GridBox3Generator { Box = new Box3d(c, new Vector3d(x, y, z)), EdgeVertices = 2 }.Generate().MakeDMesh();

        public static IEnumerable<object[]> Cases() => new[] { new object[] { 16, 0.024, 0, 0 }, new object[] { 11, 0.108, 0.196, 13 }, new object[] { 25, 0.022, 0, 907 }, new object[] { 25, 0.03, 0, 628 } };

        static PolyhedralGeodesicDistance Limited(DMesh3 m) => new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 40L * m.VertexCount };

        // finishes with few windows, and every distance agrees with the proven one within the two stated errors
        [Theory]
        [MemberData(nameof(Cases))]
        public void MarchingCubesWithNeedleRows_Finishes(int cells, double w0, double w1, int source)
        {
            DMesh3 m = Plates(cells, w0, w1); var g = Limited(m);
            Assert.Equal(Ok, g.Compute(new[] { source }));
            var second = new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false }; Assert.Equal(Ok, second.Compute(new[] { source })); Assert.True(second.Proven);
            foreach (int v in m.VertexIndices()) Assert.True(Math.Abs(g.Distance[v] - second.Distance[v]) <= g.MaxErrorBound + second.MaxErrorBound, $"vertex {v}: {g.Distance[v]:R}, proven {second.Distance[v]:R}, stated error {g.MaxErrorBound}");
            Assert.True(g.MaxErrorBound <= 2e-6 * m.CachedBounds.MaxDim, $"stated error {g.MaxErrorBound}");
        }

        // the case is one: with the rule before #3346 the same run stops at the window limit
        [Theory]
        [MemberData(nameof(Cases))]
        public void MarchingCubesWithNeedleRows_NeedsTheAbsorption(int cells, double w0, double w1, int source)
        {
            var g = Limited(Plates(cells, w0, w1)); g.AbsorbCopies = false;
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { source })); Assert.Equal(0, g.Absorbed);
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void BlockIndex_EqualsTheFullScan_AndASecondRunTheFirst(int cells, double w0, double w1, int source)
        {
            DMesh3 m = Plates(cells, w0, w1); var g = Limited(m); var full = Limited(m); g.CheckBlockBoundsForTests = true; full.UseFullWindowScan = true;
            g.Compute(new[] { source }); full.Compute(new[] { source }); Assert.Equal(0, g.BlockBoundViolations); Same(full, g);
            double[] first = g.Distance; long windows = g.Windows, absorbed = g.Absorbed; double bound = g.MaxErrorBound; Assert.True(absorbed > 50, $"{absorbed}");
            g.Compute(new[] { source + 1 }); g.Compute(new[] { source });
            Assert.Equal((windows, absorbed, bound), (g.Windows, g.Absorbed, g.MaxErrorBound)); Assert.Equal(first.Select(BitConverter.DoubleToInt64Bits), g.Distance.Select(BitConverter.DoubleToInt64Bits));
        }

        static void Same(PolyhedralGeodesicDistance a, PolyhedralGeodesicDistance b)
        {
            Assert.Equal((a.Status, a.Windows, a.Merges, a.Absorbed, a.MaxErrorBound), (b.Status, b.Windows, b.Merges, b.Absorbed, b.MaxErrorBound));
            Assert.Equal(a.Distance.Select(BitConverter.DoubleToInt64Bits), b.Distance.Select(BitConverter.DoubleToInt64Bits)); Assert.Equal(a.NearestSource, b.NearestSource);
        }

        // finishes in every frame (the rounding of a turned or moved mesh makes other needles), with the same bits scaled by 2^k
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void MarchingCubesWithNeedleRows_FinishesInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name); DMesh3 a = Plates(11, 0.108, 0.196), b = Invariance.Transformed(a, s); var ga = Limited(a); var gb = Limited(b);
            Assert.Equal(Ok, ga.Compute(new[] { 13 })); Assert.Equal(Ok, gb.Compute(new[] { 13 }));
            if (s.IsExact) { Assert.Equal((ga.Windows, ga.Absorbed), (gb.Windows, gb.Absorbed)); Assert.Equal(ga.MaxErrorBound * s.Scale, gb.MaxErrorBound); }
            foreach (int v in a.VertexIndices())
                if (s.IsExact) Assert.Equal(BitConverter.DoubleToInt64Bits(ga.Distance[v] * s.Scale), BitConverter.DoubleToInt64Bits(gb.Distance[v]));
                else Assert.True(Math.Abs(ga.Distance[v] * s.Scale - gb.Distance[v]) <= ga.MaxErrorBound * s.Scale + gb.MaxErrorBound + (1e-9 + 32 * s.Resolution(1)) * s.Scale, $"vertex {v}: {ga.Distance[v] * s.Scale:R}, {gb.Distance[v]:R}");
        }

        // which bound for "too short" the joined window needs: only a part of the interval that one window alone holds brings that window's bound in
        [Theory]
        [InlineData(3, 4, 7, true, 5)]             // inside: every point has b's bound
        [InlineData(3, 4, 1, true, 5)]
        [InlineData(1, 6, 7, true, 7)]             // around: every point has win's bound
        [InlineData(1, 6, 3, true, 3)]
        [InlineData(2, 6, 3, true, 3)]
        [InlineData(1, 5, 3, true, 3)]
        [InlineData(2, 5, 7, true, 5)]             // the same interval: the smaller one
        [InlineData(2, 5, 3, true, 3)]
        [InlineData(1, 3, 7, true, 7)]             // overlap: the larger one
        [InlineData(1, 3, 3, true, 5)]
        [InlineData(4, 6, 7, true, 7)]
        [InlineData(4, 6, 3, true, 5)]
        [InlineData(5, 6, 7, true, 7)]             // touching
        [InlineData(1, 2, 7, true, 7)]
        [InlineData(5.5, 6, 7, true, double.NaN)]  // apart
        [InlineData(1, 1.5, 7, true, double.NaN)]
        [InlineData(3, 4, 7, false, 5)]            // b has made its children: only what lies inside
        [InlineData(2, 5, 7, false, 5)]
        [InlineData(1, 5, 7, false, double.NaN)]
        [InlineData(2, 6, 7, false, double.NaN)]
        [InlineData(1, 6, 3, false, double.NaN)]
        public void XiOfTheJoinedWindow(double l, double r, double xiWin, bool pending, double expected)
        {
            Assert.Equal(expected, PolyhedralGeodesicDistance.XiWithPiece(2, 5, 5, l, r, xiWin, pending));
        }

        // the whole rule on one pair: b = [2, 5], w = [4, 6], 2.9e-9 apart (dp = 1.9e-9, ds = 1e-9)
        const double Delta = 1e-12, Cap = 1e-6, CEps = 1e-15;
        static double[] B(int side = 0) => new[] { side, 2, 5, 3, -1, 7, 2e-6, 3e-7, 1e-10, 4e-9 };
        static double[] Win() => new[] { 0, 4, 6, 3 + 1.9e-9, -1, 7 + 1e-9, 3e-6, 4e-7, 2e-10, 3e-9 };

        static int Take(double[] b, double[] win, out List<(double l, double r)> keep, params (double l, double r)[] segs)
        {
            keep = new List<(double l, double r)>();
            return PolyhedralGeodesicDistance.TakeCopyForTests(b, win, (segs.Length > 0 ? segs : new[] { (win[1], win[2]) }).ToList(), keep, 10, Delta, Cap, CEps);
        }

        [Fact]
        public void JoinedWindow_CarriesTheErrorsOfBoth()
        {
            double[] b = B(), win = Win(); double dp = win[3] - 3, ds = win[5] - 7;
            Assert.Equal(1, Take(b, win, out var keep)); Assert.Empty(keep);
            Assert.Equal(new[] { 0.0, 2, 6, 3, -1, 7 }, b.Take(6));                                              // the union, b's place
            Assert.Equal(3e-6 + dp + ds, b[6]); Assert.Equal(4e-7 + dp + ds, b[7]); Assert.Equal(3e-9 + dp, b[9]);
            Assert.Equal(PolyhedralGeodesicDistance.MergedEndErrorForTests(1e-10, 2e-10, 3, -1, -1, 10, dp, CEps), b[8]); Assert.True(b[8] > 1.9e-9);
            b = B(); Assert.Equal(1, Take(b, win, out _, (3, 4))); Assert.Equal(2e-6, b[6]); Assert.Equal(4e-7 + dp + ds, b[7]);       // inside: b keeps its Xi, not its Cover
        }

        [Theory]
        [InlineData(3, 2.1e-9, 0)]        // the position: more than half of the larger P apart (the pair of P is 4e-9, 3e-9)
        [InlineData(3, 1.9e-9, 1)]
        [InlineData(4, 2.1e-9, 0)]
        [InlineData(5, 2.1e-9, 0)]        // sigma
        [InlineData(5, 1.9e-9, 1)]
        public void Copy_IsWithinHalfThePositionError(int entry, double off, int taken)
        {
            foreach (bool swap in new[] { false, true }) {
                double[] b = B(), win = Win(); win[3] = 3; win[5] = 7; win[entry] += off; if (swap) { b[9] = 3e-9; win[9] = 4e-9; }
                double[] before = (double[])b.Clone(); Assert.Equal(taken, Take(b, win, out var keep)); if (taken == 0) Assert.Equal(before, b);
            }
        }

        [Fact]
        public void Copy_WithoutAPositionError_IsWithinDelta()
        {
            foreach (double off in new[] { 0.9e-12, 1.2e-12 }) { double[] b = B(), win = Win(); b[9] = win[9] = 0; win[3] = 3; win[5] = 7; win[3] += off; Assert.Equal(off < Delta ? 1 : 0, Take(b, win, out _)); }
        }

        [Fact]
        public void Joining_StopsAtTheCapOfTheCover_AndAtFourTimesTheSmallerXi()
        {
            double[] b = B(), win = Win(); win[7] = Cap - 2e-9; Assert.Equal(0, Take(b, win, out _));                  // with dp + ds above the cap
            win[7] = Cap - 4e-9; Assert.Equal(1, Take(b, win, out _));
            b = B(); win = Win(); b[7] = 1.1e-6; Assert.Equal(0, Take(b, win, out _));
            b = B(); win = Win(); win[6] = 7.9e-6; Assert.Equal(1, Take(b, win, out _)); b = B(); win[6] = 8.1e-6; Assert.Equal(0, Take(b, win, out _));
            b = B(); b[6] = 13e-6; Assert.Equal(0, Take(b, Win(), out _)); b = B(); b[6] = 11e-6; Assert.Equal(1, Take(b, Win(), out _));
            b = B(); win[6] = 8.1e-6; Assert.Equal(1, Take(b, win, out _, (3, 4))); Assert.Equal(2e-6, b[6]);           // (inside, w's bound is not needed)
        }

        [Fact]
        public void PiecesApart_StayWithTheNewWindow()
        {
            double[] b = B(); Assert.Equal(2, Take(b, Win(), out var keep, (0, 1), (3, 5.5), (5.5, 6), (8, 9))); Assert.Equal(new[] { (0.0, 1.0), (8.0, 9.0) }, keep); Assert.Equal((2.0, 6.0), (b[1], b[2]));
        }

        [Fact]
        public void PropagatedWindow_IsNotChanged()
        {
            double[] b = B(-1), win = Win(); win[3] = 3; win[5] = 7; win[7] = 2e-7; win[8] = 1e-11; double[] before = (double[])b.Clone();
            Assert.Equal(1, Take(b, win, out var keep, (3, 4), (4.5, 6))); Assert.Equal(before, b); Assert.Equal(new[] { (4.5, 6.0) }, keep);
            foreach (var (k, x) in new[] { (7, 3.1e-7), (8, 1.1e-10), (9, 4.1e-9), (3, 3 + 1e-9) }) { double[] w = (double[])win.Clone(); w[k] = x; Assert.Equal(0, Take(b, w, out _, (3, 4))); Assert.Equal(before, b); }
        }

        // the skip of a block may not pass over a window that would take the new one in
        [Fact]
        public void Block_IsSearchedWhereAMemberCanBeACopy()
        {
            bool May(double[] win, params double[][] members) => PolyhedralGeodesicDistance.MayHoldCopyForTests(win, members, Delta);
            double[] far = B(); far[3] = 1; far[4] = -3; far[5] = 4;
            foreach (int k in new[] { 3, 4, 5 }) foreach (int sign in new[] { 1, -1 }) {
                double[] w = B(); w[k] += sign * 3.9e-9; Assert.True(May(w, B())); w[9] = 0; Assert.True(May(w, B())); w[9] = 4e-9; double[] exact = B(); exact[9] = 0; Assert.True(May(w, exact));       // either P counts
                w[k] = B()[k] + sign * 4.1e-9; Assert.False(May(w, B())); Assert.Equal(sign < 0, May(w, B(), far));
            }
        }

        [Fact]
        public void PropagatedWindow_TakesACopyOnlyIfItCarriesAsMuch()
        {
            Assert.True(PolyhedralGeodesicDistance.CarriesAsMuch(1, 2, 3, 1, 2, 3));
            Assert.False(PolyhedralGeodesicDistance.CarriesAsMuch(1, 2, 3, 1.5, 2, 3)); Assert.False(PolyhedralGeodesicDistance.CarriesAsMuch(1, 2, 3, 1, 2.5, 3)); Assert.False(PolyhedralGeodesicDistance.CarriesAsMuch(1, 2, 3, 1, 2, 3.5));
        }

        // the bound for "too long" of a vertex at 10 whose shortest path is held by a window worth d there
        [Fact]
        public void CoverOfAVertex_GrowsWithTheJoinedWindow()
        {
            Assert.Equal(1, PolyhedralGeodesicDistance.RaisedCover(1, 10, 10.5, 1.25));                                      // d - 1.25 is above 10 - 1
            Assert.InRange(PolyhedralGeodesicDistance.RaisedCover(1, 10, 10.5, 2), 1.5, 1.5 + 1e-15);
            Assert.True(PolyhedralGeodesicDistance.RaisedCover(0, 1, 1 + 2.220446049250313E-16, 1) > 1 - 2.220446049250313E-16);       // rounded up
        }

        // the smallest d + xi over all candidates bounds the true distance: without it this run is refused, its stated error is above 1e-4 of the extent
        // (the second mesh of TraceThatLeavesItsFace_ProvesNothing)
        [Fact]
        public void SmallestUpperBoundOfAllCandidates_AnswersARefusedRun()
        {
            DMesh3 m = PolyhedralGeodesicPathLimitTests.NeedleFan(); var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, g.Compute(new[] { 13 }));
            var second = new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false }; Assert.Equal(Ok, second.Compute(new[] { 13 })); Assert.True(second.Proven);
            foreach (int v in m.VertexIndices()) Assert.True(Math.Abs(g.Distance[v] - second.Distance[v]) <= g.MaxErrorBound + second.MaxErrorBound, $"vertex {v}");
        }
    }
}
