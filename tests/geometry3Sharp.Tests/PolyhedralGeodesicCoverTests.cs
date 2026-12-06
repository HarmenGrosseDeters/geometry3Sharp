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
    /// pinned here as it behaves now.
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
        // two sources and the oracle's Upper of vertex 6 from source 0 alone (d(6) <= Upper0 with both sources: the second one is farther)
        static (DMesh3 m, int[] src, double upper0) Stage(double z, double delta, double frac)
        {
            DMesh3 probe = BumpStage(z, 0.1, 0, out _);      // the overshoot of the merge, measured without u
            var orc0 = new ExactMeshGeodesicDistance(probe); Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, orc0.Compute(new[] { 0 }));
            var g0 = new PolyhedralGeodesicDistance(probe); Assert.Equal(PolyhedralGeodesicStatus.Ok, g0.Compute(new[] { 0 }));
            double over = g0.Distance[6] - orc0.Upper[6];
            Assert.True(over > 2e-13, $"the merge's overshoot at vertex 6 is {over:G3}");
            // (u and the second source split a boundary edge: the surface, and so d(6) from source 0, stay the same, and Upper0 bounds it)
            DMesh3 m = BumpStage(z, orc0.Upper[6] + frac * over, delta, out int sAlt);
            return (m, new[] { 0, sAlt }, orc0.Upper[6]);
        }

        static List<(int Vertex, double Sigma, double Xi, double XiV, double EdgeXi, double WindowXi)> Emissions(DMesh3 m, int[] src, out PolyhedralGeodesicDistance g)
        {
            g = new PolyhedralGeodesicDistance(m) { EmissionLog = new List<(int, double, double, double, double, double)>() };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(src));
            return g.EmissionLog;
        }

        // the overwrite case: vertex 6 first gets a covering value, then a lower one with a smaller xi (through u). C needs every emission of 6 to carry
        // at least its overshoot: before #2228 it carried the last value's xi, 1.7e-13, against an overshoot of at least 2.3e-13
        [Fact]
        public void Overwrite_TheEmissionCarriesTheOvershoot()
        {
            var (m, src, upper0) = Stage(3.981809787024346E-07, 1e-3, 0.5);
            var log = Emissions(m, src, out _).Where(e => e.Vertex == 6).ToList();
            Assert.NotEmpty(log);
            foreach (var e in log) Assert.True(e.Sigma - upper0 <= e.Xi, $"overshoot at least {e.Sigma - upper0:G3} against the carried {e.Xi:G3}");
            // and both the edge steps and the windows carry it (less their own slack, up to the rounding of adding and taking it off)
            foreach (var e in log) Assert.True(e.EdgeXi >= e.Xi * (1 - 1e-12) && e.WindowXi >= e.Xi * (1 - 1e-12), $"edges {e.EdgeXi:G3}, windows {e.WindowXi:G3} against {e.Xi:G3}");
            Assert.Contains(log, e => e.Sigma - upper0 > e.XiV);       // the last value's xi alone would not cover it: the accept rule decides
        }

        // the documented gap (#2228's follow-up): here the second source's value reaches vertex 6 first, and the covering candidate (xi about 1.3e-12)
        // is rejected at an equal value. The emission carries only the accepted chain's bound, below the overshoot. This pins the behaviour as it is;
        // when the follow-up closes the gap, the assertion flips
        [Fact]
        public void RejectedCoveringCandidate_IsTheDocumentedGap()
        {
            var (m, src, upper0) = Stage(4.6773514128719825E-07, 0, 0.9);
            var log = Emissions(m, src, out _).Where(e => e.Vertex == 6).ToList();
            Assert.Contains(log, e => e.Sigma - upper0 > e.Xi);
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
            var gb = new PolyhedralGeodesicDistance(mb) { EmissionLog = new List<(int, double, double, double, double, double)>() };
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
