using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Copies of one window that neither merge nor rule each other out double at every column of needles. Marching cubes on a flat face makes such columns,
    // and runs on these meshes did not finish in minutes (#3346, GEODESICS_PROOFS.md A.16)
    public class PolyhedralGeodesicCopiesTests
    {
        const PolyhedralGeodesicStatus Ok = PolyhedralGeodesicStatus.Ok;

        static DMesh3 Plates(int cells, double w0, double w1) => PolyhedralGeodesicMarchingCubesTests.Plates(cells, w0, w1);
        static PolyhedralGeodesicDistance Limited(DMesh3 m) => PolyhedralGeodesicMarchingCubesTests.Limited(m);
        public static IEnumerable<object[]> Cases() => PolyhedralGeodesicMarchingCubesTests.Cases();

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
        public void Joining_StopsAtTheCapOfTheCover_AndWhereOneIsKnownMuchBetter()
        {
            double[] b = B(), win = Win(); win[7] = Cap - 2e-9; Assert.Equal(0, Take(b, win, out _));                  // with dp + ds above the cap
            win[7] = Cap - 4e-9; Assert.Equal(1, Take(b, win, out _));
            b = B(); win = Win(); b[7] = 1.1e-6; Assert.Equal(0, Take(b, win, out _));
            b = B(); win = Win(); win[6] = 7.9e-6; Assert.Equal(1, Take(b, win, out _)); b = B(); win[6] = 8.1e-6; Assert.Equal(0, Take(b, win, out _));       // Xi: four times the smaller one
            b = B(); b[6] = 13e-6; Assert.Equal(0, Take(b, Win(), out _)); b = B(); b[6] = 11e-6; Assert.Equal(1, Take(b, Win(), out _));
            b = B(); win[6] = 8.1e-6; Assert.Equal(1, Take(b, win, out _, (3, 4))); Assert.Equal(2e-6, b[6]);           // (inside, w's bound is not needed)
            foreach (var (pb, pw, taken) in new[] { (11.9e-9, 3e-9, 1), (12.1e-9, 3e-9, 0), (3e-9, 9.9e-9, 1), (3e-9, 10.2e-9, 0), (3.9e-12, 0, 1), (4.1e-12, 0, 0) }) {       // P: the same, or delta; w's with dp = 1.9e-9
                b = B(); win = Win(); b[9] = pb; win[9] = pw; if (pw == 0) { win[3] = 3; win[5] = 7; } Assert.Equal(taken, Take(b, win, out _));
            }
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

        // A joined window is worth more at vertex 12 than the value 12 already has, so SetDist rejects it, and with it its Cover (GEODESICS_PROOFS.md A.16). 12 is then farther above the
        // true distance than its own bound for "too long" says. Such windows do not join: one is known 100,000 times better than the other (found by the second exact review of #3597)
        [Fact]
        public void JoinedWindowThatAVertexRejects_DoesNotLoseAKnownError()
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.6, 0.3)), EdgeVertices = 3 }.Generate().MakeDMesh();
            void Split(int e, double t) => Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out DMesh3.EdgeSplitInfo _, t));
            void Poke(int t, double a, double b, double c) => Assert.Equal(MeshResult.Ok, m.PokeTriangle(t, new Vector3d(a, b, c), out DMesh3.PokeTriangleInfo _));
            Split(33, 2e-6); Poke(48, 0.7 - 3e-11, 3e-11, 0.3); Split(34, 7e-6); Poke(52, 2e-13, 3e-12, 1 - 3.2e-12);
            Split(79, 1 - 6e-12); Poke(57, 1 - 6e-11 - 1e-8, 6e-11, 1e-8); Poke(3, 1.877419969239758e-9, 0.9999998923345711, 1.0578800890842984e-7);
            double[] dist = null, xi = null, cover = null;
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, AroundLimit = (after, d, x, c) => { if (after) { dist = (double[])d.Clone(); xi = (double[])x.Clone(); cover = (double[])c.Clone(); } } };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 31 })); Assert.True(g.Absorbed > 0);
            var proof = new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false }; Assert.Equal(PolyhedralGeodesicStatus.Ok, proof.Compute(new[] { 31 })); Assert.True(proof.Proven);
            double slack = 1e-12 * m.CachedBounds.MaxDim;
            foreach (int v in m.VertexIndices()) {
                Assert.True(dist[v] <= proof.LastCheck.Upper[v] + cover[v] + slack, $"vertex {v}: too long by {dist[v] - proof.LastCheck.Upper[v]:E2}, its bound says {cover[v]:E2}");
                Assert.True(dist[v] >= proof.LastCheck.Lower[v] - xi[v] - slack, $"vertex {v} too short");
            }
        }

        // two bent strips with narrow columns and rows
        static DMesh3 Strip(bool second) => second
            ? PolyhedralGeodesicStatedErrorTests.Mesh(new[] { (0.0, 0.0, 0.0), (0.0, 4.445678986742681E-09, 0.0), (0.0, 8.891357973485362E-09, 0.0), (9.777999652409553E-09, 0.0, 3.190479257231114E-09), (9.777999652409553E-09, 4.445678986742681E-09, 3.1904792614862677E-09), (9.777999652409553E-09, 8.891357973485362E-09, 3.190479265741422E-09), (0.54691721636104, 0.0, 0.16969010598007023), (0.54691721636104, 4.445678986742681E-09, 0.16969010620638653), (0.54691721636104, 8.891357973485362E-09, 0.16969010643270288), (0.5469172261390396, 0.0, 0.16969010870516), (0.5469172261390396, 4.445678986742681E-09, 0.1696901089314763), (0.5469172261390396, 8.891357973485362E-09, 0.16969010915779265), (0.8468713553822877, 0.0, 0.24446155080629475), (0.8468713553822877, 4.445678986742681E-09, 0.244461551132334), (0.8468713553822877, 8.891357973485362E-09, 0.2444615514583733), (1.9666059469630914, 0.0, 0.3010642814259175), (1.9666059469630914, 4.445678986742681E-09, 0.30106428182744804), (1.9666059469630914, 8.891357973485362E-09, 0.30106428222897863), (2.2798631139453738, 0.0, 0.2476454934002226), (2.2798631139453738, 4.445678986742681E-09, 0.2476454937305083), (2.2798631139453738, 8.891357973485362E-09, 0.24764549406079403), (2.945989402449772, 0.0, 0.06341748859044644), (2.945989402449772, 4.445678986742681E-09, 0.06341748867502657), (2.945989402449772, 8.891357973485362E-09, 0.06341748875960672) },
                new[] { (0, 3, 1), (3, 4, 1), (1, 4, 5), (1, 5, 2), (3, 6, 4), (6, 7, 4), (4, 7, 8), (4, 8, 5), (6, 9, 10), (6, 10, 7), (7, 10, 11), (7, 11, 8), (9, 12, 13), (9, 13, 10), (10, 13, 11), (13, 14, 11), (12, 15, 13), (15, 16, 13), (13, 16, 14), (16, 17, 14), (15, 18, 19), (15, 19, 16), (16, 19, 17), (19, 20, 17), (18, 21, 22), (18, 22, 19), (19, 22, 23), (19, 23, 20) })
            : PolyhedralGeodesicStatedErrorTests.Mesh(new[] { (0.0, 0.0, 0.0), (0.0, 3.7525746075298134E-06, 0.0), (0.0, 0.6402531790700074, 0.0), (1.1389999950951897, 0.0, 0.3289152993468037), (1.1389999950951897, 3.7525746075298134E-06, 0.3289156696305638), (1.1389999950951897, 0.6402531790700074, 0.39209201916226993), (1.4224842783168352, 0.0, 0.3581798134282884), (1.4224842783168352, 3.7525746075298134E-06, 0.35818021665723027), (1.4224842783168352, 0.6402531790700074, 0.4269775426961375), (2.3209590155263244, 0.0, 0.26494504838864297), (2.3209590155263244, 3.7525746075298134E-06, 0.26494534665646124), (2.3209590155263244, 0.6402531790700074, 0.31583462124154865), (2.3209590155312427, 0.0, 0.26494504838742866), (2.3209590155312427, 3.7525746075298134E-06, 0.26494534665524694), (2.3209590155312427, 0.6402531790700074, 0.3158346212401011), (3.0473072545872397, 0.0, 0.034095415205920174), (3.0473072545872397, 3.7525746075298134E-06, 0.03409545358959697), (3.0473072545872397, 0.6402531790700074, 0.040644324599110854), (3.047307254592158, 0.0, 0.0340954152041469), (3.047307254592158, 3.7525746075298134E-06, 0.0340954535878237), (3.047307254592158, 0.6402531790700074, 0.04064432459699697), (4.09025455364556, 0.0, -0.2943008235842044), (4.09025455364556, 3.7525746075298134E-06, -0.29430115489994363), (4.09025455364556, 0.6402531790700074, -0.3508289349550169), (4.374167884139015, 0.0, -0.3416381763528497), (4.374167884139015, 3.7525746075298134E-06, -0.3416385609596734), (4.374167884139015, 0.6402531790700074, -0.40725865490332724), (4.582268470154793, 0.0, -0.35909402115258726), (4.582268470154793, 3.7525746075298134E-06, -0.3590944254107189), (4.582268470154793, 0.6402531790700074, -0.4280673477409802) },
                new[] { (0, 3, 4), (0, 4, 1), (1, 4, 2), (4, 5, 2), (3, 6, 7), (3, 7, 4), (4, 7, 8), (4, 8, 5), (6, 9, 10), (6, 10, 7), (7, 10, 8), (10, 11, 8), (9, 12, 10), (12, 13, 10), (10, 13, 11), (13, 14, 11), (12, 15, 16), (12, 16, 13), (13, 16, 14), (16, 17, 14), (15, 18, 16), (18, 19, 16), (16, 19, 17), (19, 20, 17), (18, 21, 19), (21, 22, 19), (19, 22, 20), (22, 23, 20), (21, 24, 22), (24, 25, 22), (22, 25, 23), (25, 26, 23), (24, 27, 28), (24, 28, 25), (25, 28, 29), (25, 29, 26) });

        // Every joined window keeps its bound for "too long" at the ends of its edge: the shortest path it covers is at least its value less its Cover there, and what the vertex says at the
        // end of the run (value less bound) is not above that, nor is its value above the window's. (At other vertices the bound can still be lost: #2244, GEODESICS_PROOFS.md A.16)
        [Fact]
        public void JoinedWindows_KeepTheirCoverAtTheEndsOfTheEdge()
        {
            int a = 0, b = 0;
            // (here a joined window is one unit in the last place shorter at an end than every other candidate)
            DMesh3 narrow = PolyhedralGeodesicStatedErrorTests.Mesh(new[] { (0.0, 0.0, 0.0), (0.0, 5.671172326740671E-06, 0.0), (0.0, 1.1342344653481342E-05, 0.0), (0.8312880905490778, 0.0, 0.0), (0.8312880905490778, 5.671172326740671E-06, 0.0), (0.8312880905490778, 1.1342344653481342E-05, 0.0), (1.3410082208649294, 0.0, 0.0), (1.3410082208649294, 5.671172326740671E-06, 0.0), (1.3410082208649294, 1.1342344653481342E-05, 0.0), (1.341019187733613, 0.0, 0.0), (1.341019187733613, 5.671172326740671E-06, 0.0), (1.341019187733613, 1.1342344653481342E-05, 0.0), (1.9920290500685507, 0.0, 0.0), (1.9920290500685507, 5.671172326740671E-06, 0.0), (1.9920290500685507, 1.1342344653481342E-05, 0.0), (2.7169595614485984, 0.0, 0.0), (2.7169595614485984, 5.671172326740671E-06, 0.0), (2.7169595614485984, 1.1342344653481342E-05, 0.0) },
                new[] { (0, 3, 4), (0, 4, 1), (1, 4, 5), (1, 5, 2), (3, 6, 7), (3, 7, 4), (4, 7, 5), (7, 8, 5), (6, 9, 7), (9, 10, 7), (7, 10, 8), (10, 11, 8), (9, 12, 10), (12, 13, 10), (10, 13, 14), (10, 14, 11), (12, 15, 16), (12, 16, 13), (13, 16, 17), (13, 17, 14) });
            foreach (var (m, source) in new[] { (Plates(16, 0.081, 0), 546), (Strip(true), 1), (Strip(false), 6), (narrow, 0) }) {
                double[] value = null, cov = null; var g = Limited(m); g.AroundLimit = (after, d, x, c) => { if (!after) { value = (double[])d.Clone(); cov = (double[])c.Clone(); } };
                g.JoinLog = new List<(int A, double AtA, int B, double AtB, double Cover)>(); Assert.Equal(Ok, g.Compute(new[] { source }));
                void Holds(int v, double at, double cover) => Assert.True(value[v] <= at && value[v] - cov[v] <= at - cover + 1e-15, $"vertex {v}: {value[v]:R} less {cov[v]:R}, the window says {at:R} less {cover:R}");
                foreach (var w in g.JoinLog) { if (w.A >= 0) { a++; Holds(w.A, w.AtA, w.Cover); } if (w.B >= 0) { b++; Holds(w.B, w.AtB, w.Cover); } }
            }
            Assert.True(a > 10 && b > 10, $"{a}, {b}");
        }

        // Two windows that are not joined because an end of the edge would have to emit again both stay whole: no piece of the new one is lost (the window count is pinned, since the
        // stored window is nearly the same as the piece and no distance shows the loss)
        [Fact]
        public void WindowsThatAreNotJoined_StayWhole()
        {
            var g = Limited(Strip(true)); g.MaxWindows = 0; g.UseReserve = false; Assert.Equal(Ok, g.Compute(new[] { 1 })); Assert.Equal((160L, 5L), (g.Windows, g.Absorbed));      // (159 windows with the piece lost)
        }

        // after a finished run every vertex has emitted with the bound for "too long" that it has at the end, or more, also after small raises (review of #3597)
        [Fact]
        public void EveryEmission_CarriesTheRaisedCover()
        {
            foreach (var (m, source) in new[] { (Plates(16, 0.081, 0), 546), (Strip(true), 1) }) {
                double[] value = null, cov = null; var g = Limited(m); g.MaxWindows = 0; g.AroundLimit = (after, d, x, c) => { if (!after) { value = (double[])d.Clone(); cov = (double[])c.Clone(); } };
                g.EmissionLog = new List<(int Vertex, double Sigma, double Xi, double XiV, double EdgeXi, double WindowXi)>();
                Assert.Equal(Ok, g.Compute(new[] { source })); Assert.True(g.Absorbed > 0); int far = m.VertexIndices().OrderByDescending(v => g.Distance[v]).First(); double unit = g.Distance[far] / value[far];
                var last = new Dictionary<int, double>(); foreach (var e in g.EmissionLog) last[e.Vertex] = e.Xi;
                foreach (var e in last) Assert.True(e.Value >= cov[e.Key] * unit, $"vertex {e.Key}: emitted with {e.Value}, its bound is {cov[e.Key] * unit}");
            }
        }

        // the bound of each vertex, lowered by the smallest upper bound of all candidates, against the proven distances: half of a candidate's bound, or one cut at the cap of a merge, is too small here
        [Fact]
        public void LoweredBoundOfEachVertex_HoldsTheProvenDistance()
        {
            foreach (var (m, source) in new[] { (Plates(16, 0.081, 0), 546), (Strip(false), 6) }) {
                double[] value = null, xi = null; var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; g.AroundLimit = (after, d, x, c) => { if (after) { value = (double[])d.Clone(); xi = (double[])x.Clone(); } };
                var second = new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false }; Assert.Equal(Ok, second.Compute(new[] { source })); Assert.True(second.Proven);
                Assert.Equal(Ok, g.Compute(new[] { source })); int far = m.VertexIndices().OrderByDescending(v => g.Distance[v]).First(); double unit = g.Distance[far] / value[far];      // (value and xi are in the units of the run)
                foreach (int v in m.VertexIndices()) Assert.True(second.Distance[v] - second.MaxErrorBound <= (value[v] + xi[v]) * unit + 1e-12 * m.CachedBounds.MaxDim, $"vertex {v}: {value[v] * unit:R} + {xi[v] * unit:R}, proven {second.Distance[v]:R}");
            }
        }

        // the smallest d + xi over all candidates bounds the true distance: without it this run is refused, its stated error is above 1e-4 of the extent
        // (a plate of 12 vertices, 4e-11 thick, at map coordinates)
        [Fact]
        public void SmallestUpperBoundOfAllCandidates_AnswersARefusedRun()
        {
            DMesh3 m = PolyhedralGeodesicStatedErrorTests.Mesh(new[] {
                (360808.83632377116, 561361.6864477812, -60.264294176449106), (360809.7749869206, 561360.5711863715, -60.10936948121278), (360808.4769734986, 561361.3223763155, -60.707903230299635), (360809.41563635785, 561360.207114716, -60.55297814420824), (360808.47645898705, 561361.3218561907, -60.70853012894468), (360809.41512355674, 561360.2065957106, -60.55360734716358),
                (360808.83632377116, 561361.6864477812, -60.264294176485336), (360809.7749869206, 561360.5711863715, -60.10936948124901), (360808.4769734986, 561361.3223763155, -60.707903230335866), (360809.4156363579, 561360.207114716, -60.55297814424447), (360808.4764589871, 561361.3218561907, -60.70853012898091), (360809.4151235568, 561360.2065957106, -60.55360734719981) },
                new[] { (0, 2, 3), (6, 9, 8), (0, 3, 1), (6, 7, 9), (2, 4, 5), (8, 11, 10), (2, 5, 3), (8, 9, 11), (2, 0, 6), (2, 6, 8), (1, 3, 9), (1, 9, 7), (0, 1, 7), (0, 7, 6), (4, 2, 8), (4, 8, 10), (5, 4, 10), (5, 10, 11), (3, 5, 11), (3, 11, 9) });
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, g.Compute(new[] { 6 }));
            var second = new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false }; Assert.Equal(Ok, second.Compute(new[] { 6 })); Assert.True(second.Proven);
            foreach (int v in m.VertexIndices()) Assert.True(Math.Abs(g.Distance[v] - second.Distance[v]) <= g.MaxErrorBound + second.MaxErrorBound, $"vertex {v}");
        }
    }
}
