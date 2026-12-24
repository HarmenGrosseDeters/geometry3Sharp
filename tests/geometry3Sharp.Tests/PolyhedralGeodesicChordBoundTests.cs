using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The chord rule of GEODESICS_PROOFS.md A.11 (#2208) at its boundary: the outward rounding of the chord's lower bound and of the test, the
    /// recorded stop state, and the source limit.
    /// </summary>
    public class PolyhedralGeodesicChordBoundTests
    {
        const double Eps = 1.1102230246251565E-16;   // 2^-53

        static ExactDyadic SquaredDistance(Vector3d a, Vector3d b)
        {
            ExactDyadic dx = ExactDyadic.Of(a.x) - ExactDyadic.Of(b.x), dy = ExactDyadic.Of(a.y) - ExactDyadic.Of(b.y), dz = ExactDyadic.Of(a.z) - ExactDyadic.Of(b.z);
            return dx * dx + dy * dy + dz * dz;
        }

        // the bound is below the exact distance (its square at most the exact squared distance) and close to it; at (1, 1, 0) the rounded root
        // sqrt(2) = 1.4142135623730951 lies above the exact one, so a bound by Math.Sqrt alone would not be one
        [Fact]
        public void ChordLower_IsBelowTheExactDistance_AndClose()
        {
            double r2 = PolyhedralGeodesicDistance.ChordLower(1, 1, 0, 0, 0, 0);
            Assert.True(ExactDyadic.Compare(ExactDyadic.Of(r2) * ExactDyadic.Of(r2), ExactDyadic.Of(2)) <= 0, $"{r2:R}");
            Assert.True(ExactDyadic.Compare(ExactDyadic.Of(Math.Sqrt(2)) * ExactDyadic.Of(Math.Sqrt(2)), ExactDyadic.Of(2)) > 0);
            var rnd = new Random(2208);
            for (int i = 0; i < 2000; ++i) {
                double S() => (rnd.NextDouble() - 0.5) * Math.Pow(2, rnd.Next(-30, 30));
                var a = new Vector3d(S(), S(), S()); var b = i % 3 == 0 ? a + new Vector3d(S(), 0, 0) * 1e-9 : new Vector3d(S(), S(), S());
                double L = PolyhedralGeodesicDistance.ChordLower(a.x, a.y, a.z, b.x, b.y, b.z);
                Assert.True(L >= 0 && ExactDyadic.Compare(ExactDyadic.Of(L) * ExactDyadic.Of(L), SquaredDistance(a, b)) <= 0, $"case {i}: {L:R}");
                Assert.True(L >= a.Distance(b) * (1 - 16 * Eps), $"case {i}: {L:R} against {a.Distance(b):R}");
            }
        }

        // the test d <= L + cEps with the sum rounded down: each part decides a case
        [Fact]
        public void IsChordFinal_EveryPartDecidesACase()
        {
            double u = 2 * Eps;                                                                          // the spacing of the doubles in [1, 2)
            Assert.True(PolyhedralGeodesicDistance.IsChordFinal(1 + u, 1, 4 * u));                       // the slack: d = L would not keep it
            Assert.True(PolyhedralGeodesicDistance.IsChordFinal(1 + 3 * u, 1, 4 * u));                   // the boundary: the interval's lower end of
            Assert.False(PolyhedralGeodesicDistance.IsChordFinal(1 + 4 * u, 1, 4 * u));                  // the exact sum 1 + 4 u is one step below it; <=
            Assert.False(PolyhedralGeodesicDistance.IsChordFinal(1 + 8 * u, 1, 4 * u));                  // beyond the slack (twice it would keep it)
            Assert.False(PolyhedralGeodesicDistance.IsChordFinal(1 + u, 1, 0.75 * u));                   // round to nearest gives 1 + u above the exact 1 + 0.75 u
            Assert.True(PolyhedralGeodesicDistance.IsChordFinal(1, 1, 0.75 * u));
            Assert.False(PolyhedralGeodesicDistance.IsChordFinal(1, double.NaN, u));
        }

        // the kept set is the keep test or the chord test on the stop's recorded state, on a thin strip (where the chord rule keeps most) and on
        // the saddle (where the keep test keeps most and the chord rule adds the vertices next to the source)
        [Theory]
        [InlineData("strip")]
        [InlineData("saddle")]
        public void KeptSet_IsTheKeepTestOrTheChordTest(string which)
        {
            DMesh3 m = which == "strip" ? PolyhedralGeodesicChordKeepTests.Strip(1e-8, 9, 5, true) : PolyhedralGeodesicWindowLimitTests.Family("saddle");
            int src = which == "strip" ? 0 : PolyhedralGeodesicWindowLimitTests.Centre;
            // (without the absorption of #3346, with which the strip is answered)
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, AbsorbCopies = false, RecordStopState = true, MaxWindows = which == "strip" ? 0 : 20000 };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { src }));
            Assert.Equal(16 * Eps * (which == "strip" ? 2 : 1.0), g.StopChordSlack);      // 16 Eps times the extent
            int keep = 0, chord = 0, reached = 0;
            foreach (int v in m.VertexIndices()) {
                if (double.IsNaN(g.ReachedAtStop[v])) { Assert.True(double.IsNaN(g.Distance[v]) && double.IsNaN(g.ChordAtStop[v])); continue; }
                ++reached;
                Assert.True(g.ChordAtStop[v] <= m.GetVertex(v).Distance(m.GetVertex(src)) && g.ChordAtStop[v] >= m.GetVertex(v).Distance(m.GetVertex(src)) * (1 - 16 * Eps));
                bool k = PolyhedralGeodesicDistance.IsFinalAtStop(g.ReachedAtStop[v], g.XiAtStop[v], g.StopMaxXi, g.StopKey);
                bool c = PolyhedralGeodesicDistance.IsChordFinal(g.ReachedAtStop[v], g.ChordAtStop[v], g.StopChordSlack);
                Assert.Equal(k || c, !double.IsNaN(g.Distance[v]));
                if (k) ++keep; else if (c) ++chord;
            }
            Assert.True(chord > 0 && keep + chord < reached + (which == "strip" ? 1 : 0), $"{which}: {keep} by the keep test, {chord} by the chord test alone, of {reached}");
        }

        // the chord rule tests every source, up to ChordSourceLimit of them; with more the keep test alone decides
        [Fact]
        public void ChordRule_TakesUpToTheSourceLimit()
        {
            DMesh3 m = PolyhedralGeodesicChordKeepTests.Strip(1e-8, 9, 9, false);
            int[] Sources(int k) => Enumerable.Range(0, k).ToArray();
            foreach (int k in new[] { PolyhedralGeodesicDistance.ChordSourceLimit, PolyhedralGeodesicDistance.ChordSourceLimit + 1 }) {
                var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, RecordStopState = true, MaxWindows = 200 };
                Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(Sources(k)));
                bool on = k <= PolyhedralGeodesicDistance.ChordSourceLimit;
                Assert.Equal(on, m.VertexIndices().Any(v => !double.IsNaN(g.ChordAtStop[v])));
                Assert.Equal(on, m.VertexIndices().Any(v => !double.IsNaN(g.Distance[v]) && !PolyhedralGeodesicDistance.IsFinalAtStop(g.ReachedAtStop[v], g.XiAtStop[v], g.StopMaxXi, g.StopKey)));
            }
            Assert.Equal(64, PolyhedralGeodesicDistance.ChordSourceLimit);
        }
    }
}
