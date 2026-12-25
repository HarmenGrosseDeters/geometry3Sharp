using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Finished runs whose stated error was too small, because a window was lost where the ray to the third corner of the next triangle crosses the edge at the edge's end, within the
    /// rounding (#3424, GEODESICS_PROOFS.md A.17). Only the public API, so the tests also run against the library before the change, where they fail.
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

        // a closed body on which one window's end lies 2e-16 before the end of the edge, because its last length was computed in the parent's frame (found by the review of #3630)
        static DMesh3 Body()
        {
            var m = new DMesh3();
            foreach (var (x, y, z) in new[] { (41006.06255437645, 25306.165131725975, -47414.86958624039), (19361.358913648804, 103382.26248874141, 49718.82792136511), (3567.0498645869666, 31628.51522296563, -59640.44095931874), (14296.149781934539, -30897.69336306933, 58403.9524691783), (-42475.07000611997, 15597.153506021215, 67946.59397314664), (3567.049957393176, 31628.515644585415, -59640.44031673165), (-61832.24628745651, -13002.284036892966, 24037.11602166705), (67542.39141060776, 14329.38340518425, 7491.586211085039), (10628.554532367827, -53991.87160191386, -22234.876037648384), (41006.06255262691, 25306.165132021426, -47414.8695868117), (-61159.139317048815, 13287.78269364982, -25555.107647043013), (3567.0601512768812, 31628.561391235595, -59640.37052472558), (3567.070133742421, 31628.511800100343, -59640.434340500855), (-33681.76747839238, 38229.87839196184, -10017.049690706604), (3567.0500993976, 31628.516276832408, -59640.43935153318), (25866.048513352354, 79918.74980252443, 20528.104756664317), (41004.6402056101, 25302.452204890764, -47413.69059773566) }) m.AppendVertex(new Vector3d(x, y, z));
            foreach (var (a, b, c) in new[] { (8, 7, 3), (8, 10, 2), (1, 6, 4), (8, 6, 10), (1, 2, 13), (1, 3, 7), (8, 4, 6), (12, 8, 2), (1, 15, 9), (8, 3, 4), (16, 9, 0), (1, 4, 3), (11, 14, 5), (1, 10, 6), (2, 1, 5), (16, 0, 7), (1, 9, 11), (1, 11, 5), (1, 7, 15), (12, 14, 11), (12, 9, 8), (12, 11, 9), (2, 10, 13), (10, 1, 13), (14, 2, 5), (14, 12, 2), (15, 0, 9), (15, 7, 0), (16, 8, 9), (16, 7, 8) }) Assert.True(m.AppendTriangle(a, b, c) >= 0);
            return m;
        }

        [Fact]
        public void WindowThatEndsARoundingStepBeforeTheEdge_KeepsItsChild()
        {
            double excess = Excess(Body(), 0, out var status); Assert.Equal(Ok, status); Assert.True(excess <= 0, $"beyond the stated error by {excess:E2}");
        }

        // the body turned and scaled: the crossing also falls just beyond the end of the edge. About 1 run in 4 of these was wrong without the rule, 1 in 20 with exact ends only
        [Fact]
        public void StatedErrorHoldsOnTurnedAndScaledBodies()
        {
            var r = new Random(3630); int wrong = 0, answered = 0; DMesh3 body = Body();
            for (int i = 0; i < 1000; ++i) {
                var turn = new Quaterniond(new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized, 360 * r.NextDouble()); double scale = 0.3 + 3 * r.NextDouble();
                var m = new DMesh3(body); foreach (int v in m.VertexIndices()) m.SetVertex(v, scale * (turn * m.GetVertex(v)));
                if (Excess(m, 0, out var status) > 0) ++wrong; if (status == Ok) ++answered;
            }
            Assert.Equal(0, wrong); Assert.Equal(1000, answered);
        }

        // the end of the edge emits here, so nothing is hidden: with the child kept all the same, a window with a large error follows and the run is refused
        [Fact]
        public void EndThatEmits_NeedsNoChild()
        {
            var m = new DMesh3();
            foreach (var (x, y, z) in new[] { (0.0, 0.0, 0.7196584192661841), (1.0, 0.0, 0.0), (0.6234898018587336, 0.7818314824680298, 0.646878121302872), (-0.22252093395631434, 0.9749279121818236, 0.0), (-0.900968867902419, 0.43388373911755823, 0.6742995658769736), (-0.9009688679024191, -0.433883739117558, 0.0), (-0.2225209339563146, -0.9749279121818236, 0.5171170653389381), (0.6234898018587334, -0.7818314824680299, 0.0), (0.1, 0.0, -0.5), (-0.22252093386297833, 0.9749279121605203, 7.136673840167333E-11), (-0.22252093386297833, 0.9749279121605203, 7.136673838387289E-11) }) m.AppendVertex(new Vector3d(x, y, z));
            foreach (var (a, b, c) in new[] { (0, 1, 2), (8, 2, 1), (0, 2, 9), (8, 9, 2), (0, 3, 4), (8, 4, 3), (0, 4, 5), (8, 5, 4), (0, 8, 6), (8, 0, 5), (0, 6, 7), (8, 7, 6), (0, 7, 1), (8, 1, 7), (9, 10, 0), (9, 8, 10), (10, 3, 0), (10, 8, 3) }) Assert.True(m.AppendTriangle(a, b, c) >= 0);
            double excess = Excess(m, 10, out var status); Assert.Equal(Ok, status); Assert.True(excess <= 0, $"beyond the stated error by {excess:E2}");
        }
    }
}
