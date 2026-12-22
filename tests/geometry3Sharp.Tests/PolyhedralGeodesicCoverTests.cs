using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The overshoot bound of an emission (#2228, GEODESICS.md A.7 amendment). Coverage C needs the windows a pseudo-source q emits to carry a bound
    /// of dist[q] - d(q). That is the covering candidate's xi less the margin by which a later, lower value undercut it, not the xi of the value
    /// accepted last. The case where the covering candidate arrives after a lower value and is rejected is the open gap of #2228's follow-up; it is
    /// not pinned (the scan tests of #2779 keep the soundness check; closing the gap is #2244).
    /// </summary>
    public class PolyhedralGeodesicCoverTests
    {
        const double Eps = 1.1102230246251565E-16;   // 2^-53

        // a bump stage (after the Gemini cross-review of #2219): source 0, a vertex 1 raised by z (the windows around it merge on the edge 4-5, and
        // the merge overshoots at vertex 6), and a second source on the boundary edge 5-6, tAlt from vertex 6; with delta > 0 a vertex u sits on
        // that edge delta from vertex 6, so the second source's value reaches vertex 6 only when u emits, after the covering candidate
        internal static DMesh3 BumpStage(double z, double tAlt, double delta, out int sAlt)
        {
            var m = new DMesh3();
            var p = new[] { new Vector3d(0, 0, 0), new Vector3d(0.3, 0, z), new Vector3d(0.3, -0.5, 0), new Vector3d(0.3, 0.5, 0), new Vector3d(0.6, -0.5, 0),
                new Vector3d(0.6, 0.5, 0), new Vector3d(0.8, 0.65, 0), new Vector3d(1.1, 0.4, 0), new Vector3d(1.2, 0.9, 0), new Vector3d(1.4, 0.65, 0) };
            foreach (var q in p) m.AppendVertex(q);
            Vector3d dir = (p[5] - p[6]).Normalized;
            sAlt = m.AppendVertex(p[6] + dir * tAlt);
            var tris = new List<int[]> { new[] { 0, 2, 1 }, new[] { 0, 1, 3 }, new[] { 1, 2, 4 }, new[] { 1, 4, 5 }, new[] { 1, 5, 3 }, new[] { 4, 7, 6 }, new[] { 6, 7, 8 }, new[] { 7, 9, 8 } };
            if (delta > 0) {
                int u = m.AppendVertex(p[6] + dir * delta);
                tris.AddRange(new[] { new[] { 4, 6, u }, new[] { 4, u, sAlt }, new[] { 4, sAlt, 5 } });
            } else tris.AddRange(new[] { new[] { 4, 6, sAlt }, new[] { 4, sAlt, 5 } });
            foreach (var t in tris) Assert.True(m.AppendTriangle(t[0], t[1], t[2]) >= 0);
            return m;
        }

        // the stage with the second source placed at frac of vertex 6's overshoot (without u) above the certified distance from source 0; returns the mesh, the
        // two sources and the oracle's Upper of vertex 6 from source 0 alone. Tuned to the oracle's bits: the tests that use it must not depend on which candidate wins
        static (DMesh3 m, int[] src, double upper0) Stage(double z, double delta, double frac)
        {
            DMesh3 probe = BumpStage(z, 0.1, 0, out _);
            var orc0 = new ExactMeshGeodesicDistance(probe); Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, orc0.Compute(new[] { 0 }));
            var g0 = new PolyhedralGeodesicDistance(probe); Assert.Equal(PolyhedralGeodesicStatus.Ok, g0.Compute(new[] { 0 }));
            double over = g0.Distance[6] - orc0.Upper[6];
            Assert.True(over > 2e-13, $"the merge's overshoot at vertex 6 is {over:G3}");
            DMesh3 m = BumpStage(z, orc0.Upper[6] + frac * over, delta, out int sAlt);
            return (m, new[] { 0, sAlt }, orc0.Upper[6]);
        }

        static List<(int Vertex, double Sigma, double Xi, double XiV, double EdgeXi, double WindowXi)> Emissions(DMesh3 m, int[] src, out PolyhedralGeodesicDistance g)
        {
            g = new PolyhedralGeodesicDistance(m) { EmissionLog = new List<(int, double, double, double, double, double)>(), EdgeSlack = 1 };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(src));
            return g.EmissionLog;
        }

        // Stage scan (#2779): which candidate wins at vertex 6 depends on the last bits of the second source's distance, so no stage is tuned to
        // one value. An earlier version took it from the exact oracle's Upper of another mesh; the tighter placement of #2773 moved it out of the
        // case. The distance runs in steps of 1e-14 below the plain-double merge value of source 0 on the probe mesh.
        static IEnumerable<(List<(int Vertex, double Sigma, double Xi, double XiV, double EdgeXi, double WindowXi)> Log, double Upper6)> ScanStages(double z, double delta, int kFrom, int kTo)
        {
            DMesh3 probe = BumpStage(z, 0.1, 0, out _);
            var g0 = new PolyhedralGeodesicDistance(probe); Assert.Equal(PolyhedralGeodesicStatus.Ok, g0.Compute(new[] { 0 }));
            double c0 = g0.Distance[6];
            for (int k = kFrom; k <= kTo; ++k) {
                DMesh3 m = BumpStage(z, c0 - k * 1e-14, delta, out int sAlt);
                var log = Emissions(m, new[] { 0, sAlt }, out _).Where(e => e.Vertex == 6).ToList();
                Assert.NotEmpty(log);
                var orc = new ExactMeshGeodesicDistance(m); Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, orc.Compute(new[] { 0, sAlt }));
                yield return (log, orc.Upper[6]);
            }
        }

        // the overwrite case: vertex 6 first gets a covering value, then a lower one with a smaller xi (through u). C needs every emission of 6 to carry
        // the covering bound, not the last value's xi (before #2228 it carried the last value's, 1.7e-13, where the covering candidate's was 2.9e-13).
        // Every stage carries at least its own value's xi through edges and windows; at least two emissions over the scan must have the covering bound the larger one
        // (dropping cov from the emission leaves none). The rule itself is pinned by CoverAfterAccept_EveryPartDecidesACase.
        [Fact]
        public void Overwrite_TheEmissionCarriesTheOvershoot()
        {
            int covStages = 0;
            foreach (var (log, upper6) in ScanStages(3.981809787024346E-07, 1e-3, 10, 100))
                foreach (var e in log) {
                    // soundness: the true distance is at most the oracle's Upper, so sigma - xi <= d needs sigma - Upper <= xi (a necessary condition, whatever the oracle's last bits)
                    Assert.True(e.Sigma - upper6 <= e.Xi, $"overshoot at least {e.Sigma - upper6:G3} against the carried {e.Xi:G3}");
                    Assert.True(e.Xi >= e.XiV, $"the emission carries {e.Xi:G3}, below its own value's {e.XiV:G3}");
                    Assert.True(e.EdgeXi >= e.Xi * (1 - 1e-12) && e.WindowXi >= e.Xi * (1 - 1e-12), $"edges {e.EdgeXi:G3}, windows {e.WindowXi:G3} against {e.Xi:G3}");
                    if (e.Xi > e.XiV) ++covStages;
                }
            Assert.True(covStages >= 2, $"only {covStages} emissions exercise the covering bound");
        }

        // the documented gap (#2228's follow-up, #2244): a covering candidate rejected at an equal value is not tracked, so the emission carries only
        // the accepted chain's bound. A scan over the second source's distance (no calibration to one oracle value) keeps the invariants that hold in
        // every stage; the pinned gap itself had no stage-independent form, and closing it is #2244
        [Fact]
        public void RejectedCoveringCandidate_StagesKeepTheOwnBound()
        {
            foreach (var (log, upper6) in ScanStages(4.6773514128719825E-07, 0, 10, 100))
                foreach (var e in log) {
                    Assert.True(e.Sigma - upper6 <= e.Xi, $"overshoot at least {e.Sigma - upper6:G3} against the carried {e.Xi:G3}");
                    Assert.True(e.Xi >= e.XiV, $"the emission carries {e.Xi:G3}, below its own value's {e.XiV:G3}");
                    Assert.True(e.EdgeXi >= e.Xi * (1 - 1e-12) && e.WindowXi >= e.Xi * (1 - 1e-12), $"edges {e.EdgeXi:G3}, windows {e.WindowXi:G3} against {e.Xi:G3}");
                }
        }

        // the tie path (review of #2250, F1): on a flat strip of width 1 the boundary vertex p at 0 is 3 - 1 ulp from both sources (ids 0 and 5)
        // by windows; source 5's value comes first with the larger xi, source 0's equal value later with a smaller one and wins the tie (lower id).
        // The emission must still carry the first one's bound: cov above the tie's xiV
        [Fact]
        public void Tie_KeepsTheCoveringBound()
        {
            double[] xs = { -3, -1, 0, 2, 2.5, 3 };
            var m = new DMesh3();
            foreach (double x in xs) m.AppendVertex(new Vector3d(x, 0, 0));
            foreach (double x in xs) m.AppendVertex(new Vector3d(x, 1, 0));
            for (int i = 0; i + 1 < xs.Length; ++i) { int a = i, b = i + 1, c = i + 6, d = i + 7; Assert.True(m.AppendTriangle(a, b, d) >= 0); Assert.True(m.AppendTriangle(a, d, c) >= 0); }
            var log = Emissions(m, new[] { 0, 5 }, out var g).Where(e => e.Vertex == 2).ToList();
            Assert.Equal(0, g.NearestSource[2]);
            Assert.Contains(log, e => e.Xi > e.XiV);
        }

        // the accept rule at the unit level: each of its parts decides a case
        [Fact]
        public void CoverAfterAccept_EveryPartDecidesACase()
        {
            // a tie (the same value from a lower source id, accepted without lowering dist): the covering bound stays (review of #2250, F1)
            Assert.True(PolyhedralGeodesicDistance.CoverAfterAccept(1e-12, 1.0, 1.0, 1e-15) >= 1e-12);
            // the first value: its own xi
            Assert.Equal(2e-13, PolyhedralGeodesicDistance.CoverAfterAccept(5e-13, double.PositiveInfinity, 1.0, 2e-13));
            // the rule: the covering bound 1e-12 less the drop 2e-13 is larger than the new xi 1e-15 (dropping the rule gives 1e-15)
            Assert.True(PolyhedralGeodesicDistance.CoverAfterAccept(1e-12, 1.0, 1.0 - 2e-13, 1e-15) >= 8e-13);
            // the new xi when the drop exceeds the old bound
            Assert.Equal(3e-13, PolyhedralGeodesicDistance.CoverAfterAccept(1e-13, 1.0, 0.5, 3e-13));
            // the directed rounding: c - D = 1 + 2^-54 rounds down to 1 in round-to-nearest; the result must exceed 1
            double c = 1 + 2 * Eps;
            Assert.True(PolyhedralGeodesicDistance.CoverAfterAccept(c, 6 * Math.Pow(2, -54), 3 * Math.Pow(2, -54), 0) > 1);
            // the counter-examples of the GX cross-review of #2228 (values more than 2x apart: the drop distOld - d rounds, and a bound that is rounded
            // up afterwards cancels against c): each result must be at least the exact c - (distOld - d)
            Assert.True(PolyhedralGeodesicDistance.CoverAfterAccept(3, 4, 1 + Math.Pow(2, -52), 0) >= Math.Pow(2, -52));
            Assert.True(PolyhedralGeodesicDistance.CoverAfterAccept(999, 1000, 1 + Math.Pow(2, -44), 0) >= Math.Pow(2, -44));
            Assert.True(PolyhedralGeodesicDistance.CoverAfterAccept(999 - Math.Pow(2, -45), 1000, 1 + Math.Pow(2, -44), 0) >= Math.Pow(2, -45));
            Assert.True(PolyhedralGeodesicDistance.CoverAfterAccept(c, 1.0, Math.Pow(2, -60), 0) >= Math.Pow(2, -52) + Math.Pow(2, -60));
        }

        // A.11's X takes every vertex's cov (#2228): the directed rounding can lift cov a few ulps above the xi it came from (a tie, the same value
        // from a lower source id, gives the next double above). The invariant X >= cov is checked here; no stop found separates the term from the
        // others of X (the windows' xi dominate whenever a stop has windows), so the mutant that drops it survives (A.11, "Known gap")
        [Fact]
        public void StopMaxXi_TakesEveryCov()
        {
            DMesh3 m = PolyhedralGeodesicWindowLimitTests.Grid(21, (x, y) => 0);
            int[] src = { 0, 21 * 21 - 1 };
            for (long budget = 1; budget <= 600; budget += 7) {
                var g = new PolyhedralGeodesicDistance(m) { RecordStopState = true, MaxWindows = budget };
                if (g.Compute(src) != PolyhedralGeodesicStatus.WindowLimit) break;
                double maxCov = m.VertexIndices().Where(v => !double.IsNaN(g.CovAtStop[v])).Max(v => g.CovAtStop[v]);
                Assert.True(maxCov <= g.StopMaxXi, $"budget {budget}: cov {maxCov:R} above X {g.StopMaxXi:R}");
            }
        }

        // 2^k scales give the same emissions, scaled; reuse gives the same bits
        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void Overwrite_IsInvariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            var (m, src, _) = Stage(3.981809787024346E-07, 1e-3, 0.5);
            var a = Emissions(m, src, out var ga);
            DMesh3 mb = Invariance.Transformed(m, s);
            var gb = new PolyhedralGeodesicDistance(mb) { EmissionLog = new List<(int, double, double, double, double, double)>(), EdgeSlack = 1 };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, gb.Compute(src));
            if (!s.IsExact) return;
            Assert.Equal(a.Count, gb.EmissionLog.Count);
            for (int i = 0; i < a.Count; ++i) {
                Assert.Equal(a[i].Vertex, gb.EmissionLog[i].Vertex);
                Assert.Equal(a[i].Sigma * s.Scale, gb.EmissionLog[i].Sigma);
                Assert.Equal(a[i].Xi * s.Scale, gb.EmissionLog[i].Xi);
            }
            foreach (int v in m.VertexIndices()) Assert.Equal(ga.Distance[v] * s.Scale, gb.Distance[v]);
        }

        [Fact]
        public void Overwrite_Reuse_SameBits()
        {
            var (m, src, _) = Stage(3.981809787024346E-07, 1e-3, 0.5);
            var g = new PolyhedralGeodesicDistance(m) { EmissionLog = new List<(int, double, double, double, double, double)>() };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(src));
            var first = g.EmissionLog.ToList(); double[] d1 = (double[])g.Distance.Clone();
            g.EmissionLog = new List<(int, double, double, double, double, double)>();
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(src));
            Assert.Equal(first, g.EmissionLog);
            Assert.Equal(d1, g.Distance);
        }
    }
}
