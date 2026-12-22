using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> the angular error a merge of two windows leaves (#3218) </summary>
    public class PolyhedralGeodesicMergeTests
    {
        // the mesh of the fuzzer's seed 1040039 before its Geodesic step (5576 triangles): nearly planar regions whose vertices a translation
        // rounds to exactly flat ones, with window origins nearly on edge lines
        static (DMesh3 mesh, int src) FuzzerMesh()
        {
            var chain = new PipelineChain("cylinder", 16, 53, new[] { new PipelineStepSpec("Offset", 786797), new PipelineStepSpec("Reduce", 796545) });
            DMesh3 m = PipelineFuzzer.BuildInput(chain);
            foreach (PipelineStepSpec spec in chain.Steps) m = PipelineFuzzer.FindStep(spec.Name).Run(new DMesh3(m), new Random(spec.Seed)).Mesh;
            int[] ids = m.VertexIndices().ToArray();
            return (m, ids[new Random(938164).Next(ids.Length)]);
        }

        // before the fix: WindowLimit after 174 s at the default budget (merges with xi above xiCap stop). The budget here is about
        // twice the windows the fixed code needs, so the old code fails in seconds
        [Theory]
        [InlineData(632117.25, 5712043.5, 113.75)]
        [InlineData(1024, 1024, 1024)]
        public void Translated_NearlyFlatMesh_EndsOkWithinTheBudget(double tx, double ty, double tz)
        {
            var (m, src) = FuzzerMesh();
            var reference = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, reference.Compute(new[] { src }));
            var moved = new DMesh3(m);
            foreach (int v in moved.VertexIndices()) moved.SetVertex(v, moved.GetVertex(v) + new Vector3d(tx, ty, tz));
            var g = new PolyhedralGeodesicDistance(moved) { MaxWindows = 120_000 };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            foreach (int v in m.VertexIndices()) Assert.True(Math.Abs(g.Distance[v] - reference.Distance[v]) <= 1e-8 * m.CachedBounds.MaxDim, $"vertex {v}");
        }

        // collapsed windows that only repeat their end vertex's rays are not stored (#3249): 153,624 windows before, about 125,000 now
        [Fact]
        public void CollapsedWindowsCoveredByTheirEndVertex_AreNotStored()
        {
            var (m, src) = FuzzerMesh();
            var g = new PolyhedralGeodesicDistance(m) { MaxWindows = 135_000 };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            // the reference drops nothing (finite MaxDistance)
            var reference = new PolyhedralGeodesicDistance(m) { MaxDistance = 1e9, MaxWindows = 1_000_000 };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, reference.Compute(new[] { src }));
            foreach (int v in m.VertexIndices()) Assert.True(Math.Abs(g.Distance[v] - reference.Distance[v]) <= 1e-8 * m.CachedBounds.MaxDim, $"vertex {v}");
        }

        // the collapsed window is dropped only where q's own windows cover its fan: the origin beyond q on the edge's line, q a pseudo-source
        [Theory]
        [InlineData(true, -0.5, 0, 0, 1, true)]         // beyond the end a
        [InlineData(true, 0.0, 0, 0, 1, true)]          // at it
        [InlineData(false, 1.5, 0, 0, 1, true)]         // beyond the end b
        [InlineData(true, 0.25, 0, 0, 1, false)]        // above the edge: the fan has rays on both sides of the origin
        [InlineData(false, 0.75, 0, 0, 1, false)]
        [InlineData(true, 1.5, 0, 0, 1, false)]         // beyond the other end
        [InlineData(true, -0.5, 0, 0, 0, false)]        // q is not a pseudo-source: it emits nothing
        [InlineData(true, -0.5, 1024, 0, 1, true)]      // h + 2 Pc at the slack (in cEps)
        [InlineData(true, -0.5, 1025, 0, 1, false)]
        [InlineData(true, -0.5, 0, 513, 1, false)]
        public void CollapsedFan_IsCoveredByItsEndVertex_OnlyWithinTheSlack(bool qIsA, double csx, double h, double pc, int kind, bool covered)
        {
            const double cEps = 4e-15;
            Assert.Equal(covered, PolyhedralGeodesicDistance.CoveredByEnd(qIsA, csx, 1.0, h * cEps, pc * cEps, kind, cEps));
        }

        // the merged rays come from an origin dp away: seen from the kept origin at any point of the edge [0, len] they turn by no more
        // than the bound adds, also with the origin nearly on the edge's line (h = 3e-12, dp = 4e-17 is the case of #3218)
        [Theory]
        [InlineData(-0.73, 3e-12, 0.06, 4e-17)]     // beyond the near end, nearly on the line
        [InlineData(0.5, 0.3, 0.9, 1e-12)]          // above the edge
        [InlineData(2.0, 1e-9, 0.4, 1e-12)]         // beyond the far end
        [InlineData(0.25, 2e-12, 0.3, 1e-12)]       // above the edge, almost on it: no bound below 1
        public void MergedEndError_CoversTheTurnOfTheMergedRays(double sx, double h, double len, double dp)
        {
            const double cEps = 4e-15;
            double e = PolyhedralGeodesicDistance.MergedEndErrorForTests(0, 0, sx, -h, -h, len, dp, cEps);
            double nearest = Math.Sqrt(Math.Pow(Math.Min(Math.Max(sx, 0), len) - sx, 2) + h * h);
            if (nearest <= 2 * dp) { Assert.True(e >= 1); return; }
            Assert.True(e >= Math.Asin(dp / nearest), $"{e} below the turn {Math.Asin(dp / nearest)}");
            Assert.True(e <= 1.001 * dp / nearest, $"{e} far above the turn");
        }

        // w's end error E_w R^2 / h_w stays covered when b's origin is farther from the line than w's: E is carried by h_b / h_w, and the
        // larger of the two errors is kept
        [Fact]
        public void MergedEndError_CarriesTheOtherWindowsEndError()
        {
            const double cEps = 4e-15, ew = 1e-11;
            double Merged(double eb, double winSy, double sy, double sx = -0.5, double dp = 0) =>
                PolyhedralGeodesicDistance.MergedEndErrorForTests(eb, ew, sx, sy, winSy, 0.6, dp, cEps);
            Assert.InRange(Merged(0, -1e-12, -3e-12), 2.999999 * ew, 3.000001 * ew);
            Assert.Equal(1e-9, Merged(1e-9, -1e-12, -3e-12));
            // farther from the line in w than in b: nothing to carry down
            Assert.Equal(ew, Merged(0, -3e-12, -1e-12));
            // both on the line: h is floored at cEps, as in EndError
            Assert.Equal(ew, Merged(0, 0, 0));
            // the origin on the edge: equal origins add nothing, and R is floored at cEps
            Assert.Equal(ew, Merged(0, 0, 0, 0.3));
            Assert.InRange(Merged(0, 0, 0, 0.3, cEps / 100), 0.01, 0.0103);
            // a turn of 1 (no bound) also carries w's end error by (R_w / R_b)^2 <= 4
            Assert.InRange(Merged(0, 0, 0, 0.3, cEps), 1 + 3.9 * ew, 1 + 4.1 * ew);
        }
    }
}
