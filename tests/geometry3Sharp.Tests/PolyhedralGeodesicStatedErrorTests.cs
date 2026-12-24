using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Finished runs of PolyhedralGeodesicDistance whose distance was wrong, or right only within a huge stated error (#3492). Only the public API, so the tests also run against
    /// the library before the change, where they fail.
    /// </summary>
    public class PolyhedralGeodesicStatedErrorTests
    {
        const PolyhedralGeodesicStatus Ok = PolyhedralGeodesicStatus.Ok;

        // two flat polygons, each glued to a copy of itself along the boundary, with points 1e-12 to 1e-9 apart inside; right: the exact distance (the best path over one boundary edge, in 128 digits)
        static DMesh3 Glued(int which, out int source, out int vertex, out double right)
        {
            (double X, double Y)[] p; (int A, int B, int C)[] t;
            if (which == 0) {
                p = new[] { (-0.981455186675985, 0.1916917226872552), (0.5593263270112018, -0.8289475616178373), (0.9139904354534866, -0.40573573160315324), (-0.028467147102118673, -0.27862468534823476), (-0.16736085226107522, -0.23808040381874643), (-0.1673608522617141, -0.2380804038180249), (0.21884469294723188, -0.2979586487606462), (-0.15857769308774894, -0.23944216613124183), (-0.1673940073454704, -0.23816594734806187) };
                t = new[] { (0, 1, 3), (1, 2, 3), (2, 0, 3), (2, 1, 4), (0, 2, 5), (4, 0, 5), (2, 4, 6), (5, 2, 6), (4, 5, 7), (6, 4, 7), (5, 6, 7), (1, 0, 8), (4, 1, 8), (0, 4, 8) }; source = 7; vertex = 1; right = 0.9289256124050203;
            } else {
                p = new[] { (-0.4802671734654936, 0.8771222503684795), (-0.7413397340877524, 0.6711299417122593), (-0.16236890274133886, -0.9867301249189535), (0.9957026261027191, -0.09260820898899222), (0.1019481324635575, 0.27690890627870823), (0.10194813276787151, 0.27690890595527623), (-0.23723594291764827, 0.6883741964844551), (-0.06316422736025695, 0.2861647101976115), (0.8265524709679724, 0.018525540029551153), (0.3768143299308091, 0.3140090753980722), (-0.036820015104554515, 0.5857719688763237) };
                t = new[] { (0, 1, 4), (1, 2, 5), (2, 3, 5), (3, 4, 5), (5, 4, 1), (3, 0, 6), (0, 4, 6), (4, 3, 6), (7, 1, 8), (2, 1, 7), (8, 3, 7), (8, 1, 9), (2, 7, 3), (9, 1, 10), (3, 8, 9), (0, 3, 10), (0, 10, 1), (3, 9, 10) }; source = 9; vertex = 5; right = 0.2773587008108817;
            }
            return Flat(p, t);
        }

        // two needles bound a slit: from 0 to 5 the way turns at the slit's end
        internal static DMesh3 Slit() => Flat(new[] { (-1.5684864526847377, -8.493079803884029E-07), (-1.5684858363238163, -8.535571396350861E-07), (0.5, -1), (0.8438436455908231, -5.029141902923584E-08), (1, 0), (0, 0), (0.0005730929551646113, 8.032657206058502E-09), (0.5, 1) },
            new[] { (0, 1, 3), (0, 2, 1), (1, 2, 3), (3, 2, 4), (5, 3, 4), (5, 4, 6), (5, 6, 7), (6, 4, 7) });

        static DMesh3 Flat((double X, double Y)[] p, (int A, int B, int C)[] t)
        {
            var m = new DMesh3(); foreach (var (x, y) in p) m.AppendVertex(new Vector3d(x, y, 0));
            foreach (var (a, b, c) in t) Assert.True(m.AppendTriangle(a, b, c) >= 0);
            return m;
        }

        // the origin of a window lay on the line of the next edge, over its inside: the window kept only the direction along the edge, and the way straight across was lost
        [Theory]
        [InlineData(0)]         // (0.9455 before)
        [InlineData(1)]         // (0.8335 before)
        public void OriginOverTheInsideOfAnEdge_KeepsAllDirections(int which)
        {
            DMesh3 m = Glued(which, out int source, out int vertex, out double right);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, g.Compute(new[] { source }));
            Assert.InRange(g.Distance[vertex], right - g.MaxErrorBound - 1e-15, right + g.MaxErrorBound + 1e-15); Assert.InRange(g.MaxErrorBound, 1e-16, 1e-5);        // (1e-8 without what is counted after the run, #3626)
            var own = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, CountLost = false }; own.Compute(new[] { source }); Assert.InRange(own.MaxErrorBound, 1e-16, 1e-8); Assert.Equal(own.Distance, g.Distance);
        }

        // the first run finds 1.57 and can only state an error of 1.69: it is refused, and the proven distances take its place
        [Fact]
        public void LargeStatedError_IsReplacedByTheProvenDistances()
        {
            var g = new PolyhedralGeodesicDistance(Slit()); Assert.Equal(Ok, g.Compute(new[] { 0 })); Assert.True(g.Proven);
            Assert.InRange(g.Distance[5], 3.25617, 3.25618); Assert.InRange(g.MaxErrorBound, 0, 1e-11);
            var alone = new PolyhedralGeodesicDistance(Slit()) { SecondAttempt = false }; Assert.Equal(PolyhedralGeodesicStatus.DegenerateTriangles, alone.Compute(new[] { 0 })); Assert.All(alone.Distance, d => Assert.True(double.IsNaN(d)));
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void BothRules_AreInvariant_AndRepeat(string name)
        {
            Similarity s = Similarity.ByName(name);
            for (int k = 0; k < 3; ++k) {
                int source = 0, vertex = 5; double right = 3.256173; DMesh3 m = k < 2 ? Glued(k, out source, out vertex, out right) : Slit(), q = Invariance.Transformed(m, s);
                foreach (bool second in new[] { false, true }) {
                    var a = new PolyhedralGeodesicDistance(m) { SecondAttempt = second }; var b = new PolyhedralGeodesicDistance(q) { SecondAttempt = second }; PolyhedralGeodesicStatus want = k == 2 && !second ? PolyhedralGeodesicStatus.DegenerateTriangles : Ok;      // (the slit's bound is too large without the second attempt)
                    Assert.Equal(want, a.Compute(new[] { source }));
                    for (int again = 0; again < 2; ++again) {
                        PolyhedralGeodesicStatus st = b.Compute(new[] { source });
                        if (s.IsExact) {
                            Assert.Equal(want, st); Assert.Equal(a.Proven, b.Proven); Assert.Equal(a.MaxErrorBound * s.Scale, b.MaxErrorBound);
                            foreach (int v in m.VertexIndices()) Assert.Equal(a.Distance[v] * s.Scale, b.Distance[v]);
                        } else if (st == Ok) {      // (a rotation or a translation moves the points by more than the needles' heights: another mesh, whose right distance is close)
                            double size = q.CachedBounds.MaxDim, far = System.Math.Max(System.Math.Abs(q.CachedBounds.Max.MaxAbs), size);
                            Assert.True(System.Math.Abs(b.Distance[vertex] - right * s.Scale) <= b.MaxErrorBound + 1e-5 * size + 1e-13 * far, $"{k} {second}: {b.Distance[vertex]} instead of {right * s.Scale}, stated {b.MaxErrorBound}");
                        }
                    }
                }
            }
        }

        internal static DMesh3 Mesh((double X, double Y, double Z)[] p, (int A, int B, int C)[] t)
        {
            var m = new DMesh3(); foreach (var (x, y, z) in p) m.AppendVertex(new Vector3d(x, y, z));
            foreach (var (a, b, c) in t) Assert.True(m.AppendTriangle(a, b, c) >= 0);
            return m;
        }

        static (DMesh3 mesh, int source) OnTheLine(int which) => which == 0
            ? (Mesh(new[] { (-1.0, 0.0, 0.3), (-1, -5.8053619637805516E-06, 1.952156708982803E-06), (-1, -0.5999919564273305, 2.010912472644241E-06), (-1, -4.736693045345984E-06, 0.29999763164611587), (-1, -8.51872390476872E-06, 0.29999574061801065), (-1, -1.464990265536211E-05, 0.29999267500808663) },
                new[] { (0, 1, 2), (0, 2, 3), (3, 2, 4), (4, 2, 5) }), 5)
            : (Mesh(new[] { (-1, -0.6, 0.3), (0, -0.6, 0.3), (-3.9125487789669145E-10, -4.6950585351224E-10, 0.3), (-0.9998862042579695, -0.5999317225548083, 0.3), (-0.9999990497207732, -0.5999994298324641, 0.3), (-0.9998862043706221, -0.5999317226223999, 0.3) },
                new[] { (0, 1, 2), (0, 2, 4), (5, 4, 2), (5, 2, 3) }), 3);

        // The source and the corner of the next face are both rounded onto the edge between them (heights of 1e-17): the crossing of the ray to that corner was 0 / 0, no window went on, and the
        // way straight across the edge was lost. The first run stated less than it was off (review of #3524)
        [Theory]
        [InlineData(0, 1e-6)]           // (4.7e-6 too long before)
        [InlineData(1, 5e-11)]          // (2.4e-10 too long before, stated 1.5e-11)
        public void OriginAndNextCornerOnTheEdge_KeepTheWayAcross(int which, double before)
        {
            var (m, source) = OnTheLine(which);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { source }));
            var proven = new PolyhedralGeodesicDistance(m); Assert.Equal(PolyhedralGeodesicStatus.Ok, proven.Compute(new[] { source }));
            foreach (int v in m.VertexIndices()) {
                double off = System.Math.Abs(g.Distance[v] - proven.Distance[v]); Assert.True(off < 0.1 * before && off <= g.MaxErrorBound + proven.MaxErrorBound + 1e-12, $"vertex {v}: off by {off}, stated {g.MaxErrorBound}");
            }
            foreach (double scale in new[] { 1.0 / (1 << 20), 1 << 20 }) {
                var q = new DMesh3(m); MeshTransforms.Scale(q, scale); var h = new PolyhedralGeodesicDistance(q) { SecondAttempt = false }; Assert.Equal(PolyhedralGeodesicStatus.Ok, h.Compute(new[] { source }));
                Assert.Equal(g.MaxErrorBound * scale, h.MaxErrorBound); foreach (int v in m.VertexIndices()) Assert.Equal(g.Distance[v] * scale, h.Distance[v]);
            }
            // (straight across: the flat sheet of the first case)
            if (which == 0) Assert.Equal(m.GetVertex(source).Distance(m.GetVertex(1)), g.Distance[1], 12);
        }
    }
}
