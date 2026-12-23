using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Finished runs whose stated error was too small, because a window was lost where the ray to the third corner of the next triangle crosses the edge at the edge's end, within the
    /// rounding (#3424, GEODESICS.md A.17). Only the public API, so the tests also run against the library before the change, where they fail.
    /// </summary>
    public class PolyhedralGeodesicLostChildTests
    {
        const PolyhedralGeodesicStatus Ok = PolyhedralGeodesicStatus.Ok;

        // two cones over one polygon, with one point next to vertex 2 and two next to vertex 3; the points' offsets are scaled by near and far.
        // reversed: the vertices in the opposite order, so that the ends of every edge (and with them the left and the right child) change places
        static DMesh3 Cones(double near = 1, double far = 1, double last = 1, bool reversed = false)
        {
            var p = new[] { new Vector3d(0, 0, 0.7709319612807277), new Vector3d(1, 0, 0), new Vector3d(0.6234898018587336, 0.7818314824680298, 0.3161499612108571), new Vector3d(-0.22252093395631434, 0.9749279121818236, 0),
                new Vector3d(-0.900968867902419, 0.43388373911755823, 0.6218133741625647), new Vector3d(-0.9009688679024191, -0.433883739117558, 0), new Vector3d(-0.2225209339563146, -0.9749279121818236, 0.03539600634733028),
                new Vector3d(0.6234898018587334, -0.7818314824680299, 0), new Vector3d(0.1, 0, -0.5), new Vector3d(0.6234898006665205, 0.7818314827401447, 0.316149960765333),
                new Vector3d(-0.22252090207869088, 0.9749278773360243, 3.2431035188679675E-08), new Vector3d(-0.2225209295332504, 0.9749278928031146, 1.532386743477838E-08) };
            if (near != 1) p[9] = p[2] + near * (p[9] - p[2]);
            if (far != 1) p[10] = p[3] + far * (p[10] - p[3]);
            if (last != 1) p[11] = p[3] + last * (p[11] - p[3]);
            int n = p.Length; var m = new DMesh3(); for (int i = 0; i < n; ++i) m.AppendVertex(p[reversed ? n - 1 - i : i]);
            foreach (var (a, b, c) in new[] { (0, 1, 2), (8, 2, 1), (0, 2, 9), (8, 9, 2), (0, 3, 4), (8, 4, 3), (0, 4, 5), (8, 5, 4), (0, 5, 6), (8, 6, 5), (0, 6, 7), (8, 7, 6), (0, 7, 1), (8, 1, 7), (9, 3, 10), (9, 8, 3), (3, 0, 11), (0, 9, 10), (0, 10, 11), (10, 3, 11) })
                Assert.True((reversed ? m.AppendTriangle(n - 1 - a, n - 1 - b, n - 1 - c) : m.AppendTriangle(a, b, c)) >= 0);
            return m;
        }

        // the largest excess of a distance over the two stated errors, against the proven second attempt (at most 0: the stated error holds)
        static double Excess(DMesh3 m, int source, out PolyhedralGeodesicStatus status)
        {
            var first = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; status = first.Compute(new[] { source }); if (status != Ok) return 0;
            var proof = new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false }; Assert.Equal(Ok, proof.Compute(new[] { source })); Assert.True(proof.Proven);
            double worst = double.NegativeInfinity; foreach (int v in m.VertexIndices()) worst = Math.Max(worst, Math.Abs(first.Distance[v] - proof.Distance[v]) - first.MaxErrorBound - proof.MaxErrorBound);
            return worst;
        }

        // the ray to the third corner crosses the edge 4e-17 from its end and rounds onto it: 8e-10 too long with a stated error of 5e-12
        [Fact]
        public void ChildWhoseClipRoundsToAPoint_IsNotLost()
        {
            double excess = Excess(Cones(), 2, out var status); Assert.Equal(Ok, status); Assert.True(excess <= 0, $"beyond the stated error by {excess:E2}");
        }

        // (in the two frames far from the origin the points 1e-9 apart fall together, and the run may be refused)
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void StatedErrorHoldsInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name); DMesh3 a = Cones(), b = Invariance.Transformed(a, s);
            double excess = Excess(b, 2, out var status); Assert.True(excess <= 0, $"beyond the stated error by {excess:E2}");
            if (s != Similarity.Utm && s != Similarity.RotatedUtmMillimetre) Assert.Equal(Ok, status);
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large) {
                var ga = new PolyhedralGeodesicDistance(a) { SecondAttempt = false }; ga.Compute(new[] { 2 }); var gb = new PolyhedralGeodesicDistance(b) { SecondAttempt = false }; gb.Compute(new[] { 2 });
                foreach (int v in a.VertexIndices()) Assert.Equal(ga.Distance[v] * s.Scale, gb.Distance[v]);
            }
        }

        // the same shape with the points nearer and farther: about 1 run in 200 was wrong. In the reversed order the points lie at the end of the edge where positions are 0 and nothing
        // rounds onto the end, so no run was wrong there: this case holds the argument of A.17 for that end
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void StatedErrorHoldsOnMeshesLikeIt(bool reversed)
        {
            var r = new Random(3424); int wrong = 0, answered = 0;
            for (int i = 0; i < 300; ++i) {
                DMesh3 m = Cones(Math.Pow(10, 2 * r.NextDouble() - 1), Math.Pow(10, 2 * r.NextDouble() - 1), Math.Pow(10, 2 * r.NextDouble() - 1), reversed);
                foreach (int v in m.VertexIndices()) { if (Excess(m, v, out var status) > 0) ++wrong; if (status == Ok) ++answered; }
            }
            Assert.Equal(0, wrong); Assert.True(answered >= 3598, $"answered {answered} of 3600");
        }
    }
}
