using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The keep test of GEODESICS_PROOFS.md A.11 (#1966) at its boundary, and why each of its terms is needed: (d + xi + X) (1 + 8 Eps) &lt; K.
    /// The runs here turn the chord rule (#2208) off, so the keep test alone decides; PolyhedralGeodesicChordBoundTests has the two together.
    /// </summary>
    public class PolyhedralGeodesicWindowLimitBoundTests
    {
        const double Eps = 1.1102230246251565E-16;   // 2^-53

        // each term decides a case at the boundary: without X, without xi, without the factor, or with <= the test would keep it
        [Fact]
        public void IsFinalAtStop_EveryTermDecidesACase()
        {
            Assert.True(PolyhedralGeodesicDistance.IsFinalAtStop(1, 0, 0, 1.5));
            Assert.False(PolyhedralGeodesicDistance.IsFinalAtStop(1, 0, 0.5, 1.25));                 // X
            Assert.False(PolyhedralGeodesicDistance.IsFinalAtStop(1, 0.5, 0, 1.25));                 // xi
            Assert.False(PolyhedralGeodesicDistance.IsFinalAtStop(1, 0, 0, 1 + 4 * Eps));            // the factor: a key 4 Eps above the exact minimum
            Assert.False(PolyhedralGeodesicDistance.IsFinalAtStop(1, 0, 0, 1 + 8 * Eps));            // strict: K equal to the bound
            Assert.True(PolyhedralGeodesicDistance.IsFinalAtStop(1, 0, 0, 1 + 16 * Eps));
            Assert.False(PolyhedralGeodesicDistance.IsFinalAtStop(double.PositiveInfinity, 0, 0, double.PositiveInfinity));
            Assert.Equal(1 + 8 * Eps, PolyhedralGeodesicDistance.KeepFactor);
        }

        // SetDist's covering filter (A.11 point 7): each term decides a case (the xiV term between distV and distV + xiVv, the factor within 4 Eps)
        [Fact]
        public void MayCover_EveryTermDecidesACase()
        {
            Assert.True(PolyhedralGeodesicDistance.MayCover(2, 0.75, 1, 0.5));                      // d - xi = 1.25 in (distV, distV + xiVv]: without xiVv, false
            Assert.True(PolyhedralGeodesicDistance.MayCover(1 + 2 * Eps, 0, 1, 0));                  // d - xi = 1 + 2 Eps, within the factor: without it, false
            Assert.False(PolyhedralGeodesicDistance.MayCover(1 + 8 * Eps, 0, 1, 0));                 // beyond the factor
            Assert.False(PolyhedralGeodesicDistance.MayCover(3, 0.5, 1, 0.5));                       // clearly outside
            Assert.True(PolyhedralGeodesicDistance.MayCover(5, 0, double.PositiveInfinity, 0));     // an unreached vertex: every candidate may cover
        }

        // the test hooks agree with Distance: a vertex is kept exactly where the keep test holds on the stop's state
        [Fact]
        public void KeptSet_IsTheKeepTestOnTheStopsState()
        {
            DMesh3 m = PolyhedralGeodesicWindowLimitTests.Family("saddle");
            var g = new PolyhedralGeodesicDistance(m) { RecordStopState = true, MaxWindows = 20000, ChordRule = false };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { PolyhedralGeodesicWindowLimitTests.Centre }));
            Assert.True(g.StopKey > 0 && g.StopMaxXi >= 0 && g.StopMaxXi < 1e-6, $"K {g.StopKey}, X {g.StopMaxXi}");
            int kept = 0, reached = 0;
            foreach (int v in m.VertexIndices()) {
                if (double.IsNaN(g.ReachedAtStop[v])) { Assert.True(double.IsNaN(g.Distance[v])); continue; }
                ++reached;
                Assert.True(g.CovAtStop[v] <= g.StopMaxXi, $"vertex {v}: cover {g.CovAtStop[v]} above X {g.StopMaxXi}");
                bool keep = PolyhedralGeodesicDistance.IsFinalAtStop(g.ReachedAtStop[v], g.XiAtStop[v], g.StopMaxXi, g.StopKey);
                Assert.Equal(keep, !double.IsNaN(g.Distance[v]));
                if (keep) { ++kept; Assert.Equal(g.ReachedAtStop[v], g.Distance[v]); }
            }
            Assert.True(kept > 0 && kept < reached, $"{kept} of {reached}");
        }

        // X takes the windows' covers too: at a stop right after the source's emission no vertex has more than cEps (the edges from the source),
        // while each emission window carries PinSlack cEps in its cover (GEODESICS_PROOFS.md A.7 (d))
        [Fact]
        public void StopMaxXi_IncludesTheWindowsCovers()
        {
            DMesh3 m = PolyhedralGeodesicWindowLimitTests.Family("saddle");      // extent 1, so cEps = 16 Eps
            var g = new PolyhedralGeodesicDistance(m) { RecordStopState = true, MaxWindows = 1, EdgeSlack = 1 };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { PolyhedralGeodesicWindowLimitTests.Centre }));
            double cEps = 16 * Eps;
            Assert.True(m.VertexIndices().All(v => double.IsNaN(g.CovAtStop[v]) || g.CovAtStop[v] <= cEps));
            Assert.True(g.StopMaxXi >= PolyhedralGeodesicDistance.PinSlack * cEps, $"X {g.StopMaxXi}");
        }

        // an emission's edge steps carry the slack of its windows: they are part of the cover of a dropped fan (A.7 rule 4'')
        [Fact]
        public void EdgeSteps_CarryTheDropSlack()
        {
            DMesh3 m = PolyhedralGeodesicWindowLimitTests.Family("saddle");
            var g = new PolyhedralGeodesicDistance(m) { RecordStopState = true, MaxWindows = 1 };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { PolyhedralGeodesicWindowLimitTests.Centre }));
            var reached = m.VertexIndices().Where(v => v != PolyhedralGeodesicWindowLimitTests.Centre && !double.IsNaN(g.XiAtStop[v])).ToList();
            Assert.NotEmpty(reached);
            Assert.All(reached, v => Assert.True(g.XiAtStop[v] >= PolyhedralGeodesicDistance.DropSlack * 16 * Eps, $"vertex {v}: {g.XiAtStop[v]}"));
        }

        // X is the windows' largest xi and the running maximum of every xi SetDist was offered by a candidate that can cover (A.11 point 7). Beside a sliver ring (1e-3 around the
        // centre of a 12 x 12 fan) the running maximum exceeds every window's xi at early stops, so neither term is dominated there
        [Fact]
        public void StopMaxXi_TakesTheRunningMaximumOfTheAcceptedXi()
        {
            DMesh3 m = PolyhedralGeodesicSliverTests.Fan(12, 1e-3, 0); int src = 30;
            int above = 0;
            for (long budget = 1; budget <= 600; ++budget) {
                var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, RecordStopState = true, MaxWindows = budget };
                Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { src }));
                Assert.Equal(Math.Max(g.StopWindowsXi, g.StopXiSeen), g.StopMaxXi);
                foreach (int v in m.VertexIndices()) if (!double.IsNaN(g.XiAtStop[v])) Assert.True(g.CovAtStop[v] <= g.StopXiSeen, $"budget {budget}, vertex {v}");
                if (g.StopXiSeen > g.StopWindowsXi) ++above;
            }
            Assert.True(above >= 3, $"the accepted xi exceeded the windows' at {above} budgets (measured 16 of 600)");
        }

        // X takes the detour a vertex carries for the fans dropped beside it (#3492): next to narrow columns it exceeds every window's cover at some stops, before that vertex emits again;
        // at others the largest cover is that of a window that has reached no vertex yet
        [Fact]
        public void StopMaxXi_TakesTheCarriedFansAndTheWindows()
        {
            int above = 0, windows = 0;
            for (int seed = 0; seed < 24; ++seed) {
                DMesh3 m = PolyhedralGeodesicSecondAttemptTests.RandomSheet(seed, out _);
                for (long budget = 1; budget <= 40; ++budget) {
                    var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, RecordStopState = true, MaxWindows = budget };
                    if (g.Compute(new[] { seed % m.VertexCount }) != PolyhedralGeodesicStatus.WindowLimit) break;
                    double carried = m.VertexIndices().Where(v => !double.IsNaN(g.CovAtStop[v])).Max(v => g.CovAtStop[v] + g.FanAtStop[v]);
                    Assert.True(carried <= g.StopMaxXi * (1 + 1e-15), $"seed {seed}, budget {budget}: {carried} above X {g.StopMaxXi}");
                    if (carried > 1.01 * Math.Max(g.StopWindowsXi, g.StopXiSeen)) ++above;
                    if (g.StopWindowsXi > g.StopXiSeen) ++windows;
                }
            }
            Assert.True(above >= 5 && windows >= 5, $"{above} and {windows} stops");
        }

        // next to a sliver ring (1e-7 around the source): exactly the values that pass the keep test within the bound are kept. The stop at 201 windows held back two vertices for their own xi alone
        // before a traced path lowered it (#3540); PolyhedralGeodesicStopBoundTests has a strip where xi alone still decides
        [Fact]
        public void SliverFan_KeepsWhatPassesTheKeepTest()
        {
            DMesh3 m = PolyhedralGeodesicSliverTests.Fan(12, 1e-7, 0); int src = 6 * 13 + 6, kept = 0;
            for (int budget = 100; budget < 400; ++budget) {
                var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, RecordStopState = true, MaxWindows = budget, ChordRule = false };
                if (g.Compute(new[] { src }) != PolyhedralGeodesicStatus.WindowLimit) break;
                foreach (int v in m.VertexIndices()) {
                    if (double.IsNaN(g.ReachedAtStop[v])) continue;
                    bool keep = PolyhedralGeodesicDistance.IsFinalAtStop(g.ReachedAtStop[v], g.XiAtStop[v], g.StopMaxXi, g.StopKey);
                    bool within = Math.Max(g.XiAtStop[v], g.CovAtStop[v]) <= 1e-4 * m.CachedBounds.MaxDim;      // (a value with a large bound of its own is dropped, #3336)
                    Assert.Equal(keep && within, !double.IsNaN(g.Distance[v]));
                    if (keep && within) ++kept;
                }
            }
            Assert.True(kept >= 1000, $"{kept} kept");
        }

        // without the comparison with K (keep every reached vertex, the looser rule) a kept value would be wrong: the stop has reached
        // vertices whose values later fall by up to about 6e-3. Dropping one of the terms X, xi or the factor, or < to <=, keeps nothing more
        // on these runs (measured at every budget of 1 to 99 %: X is below 2e-8 against gaps of the order of an edge, and X >= xi); only
        // IsFinalAtStop_EveryTermDecidesACase, at the boundary, tells those rules apart
        [Theory]
        [InlineData("plane")]
        [InlineData("saddle")]
        [InlineData("terrain")]
        public void KeepingEveryReachedVertex_WouldKeepWrongValues(string family)
        {
            DMesh3 m = PolyhedralGeodesicWindowLimitTests.Family(family); int c = PolyhedralGeodesicWindowLimitTests.Centre;
            var full = new PolyhedralGeodesicDistance(m); Assert.Equal(PolyhedralGeodesicStatus.Ok, full.Compute(new[] { c }));
            double worstReached = 0, worstKept = 0;
            foreach (int pct in new[] { 10, 30, 60 }) {
                var g = new PolyhedralGeodesicDistance(m) { RecordStopState = true, MaxWindows = full.Windows * pct / 100, ChordRule = false };
                Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { c }));
                foreach (int v in m.VertexIndices()) {
                    if (double.IsNaN(g.ReachedAtStop[v])) continue;
                    double over = g.ReachedAtStop[v] - full.Distance[v];
                    Assert.True(over >= 0, $"{family} {pct} %: vertex {v} below the complete run");
                    worstReached = Math.Max(worstReached, over);
                    if (!double.IsNaN(g.Distance[v])) worstKept = Math.Max(worstKept, over);
                    if (!double.IsNaN(g.Distance[v])) Assert.True(g.ReachedAtStop[v] < g.StopKey);
                }
            }
            Assert.Equal(0, worstKept);
            Assert.True(worstReached > (family == "plane" ? 0 : 1e-3), $"{family}: reached values at most {worstReached:G3} above the complete run");
        }
    }
}
