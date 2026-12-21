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
        [InlineData(0, 0, 0)]
        [InlineData(632117.25, 5712043.5, 113.75)]
        [InlineData(1024, 1024, 1024)]
        public void Translated_NearlyFlatMesh_EndsOkWithinTheBudget(double tx, double ty, double tz)
        {
            var (m, src) = FuzzerMesh();
            var reference = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, reference.Compute(new[] { src }));
            var moved = new DMesh3(m);
            foreach (int v in moved.VertexIndices()) moved.SetVertex(v, moved.GetVertex(v) + new Vector3d(tx, ty, tz));
            var g = new PolyhedralGeodesicDistance(moved) { MaxWindows = tx == 0 ? 300_000 : 120_000 };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            foreach (int v in m.VertexIndices()) Assert.True(Math.Abs(g.Distance[v] - reference.Distance[v]) <= 1e-8 * m.CachedBounds.MaxDim, $"vertex {v}");
        }

        // the merged rays come from an origin dp away: seen from the kept origin at any point of the union they turn by no more than the
        // bound adds, also with the origin nearly on the edge's line (h = 3e-12, dp = 4e-17 is the case of #3218)
        [Theory]
        [InlineData(-3e-12, 3e-12, 0.73, 0.79, 4e-17)]      // beside the interval, nearly on the line
        [InlineData(0.5, 0.3, 0.2, 0.9, 1e-12)]             // above the interval
        [InlineData(2.0, 1e-9, 0.1, 0.4, 1e-12)]            // beyond its far end
        [InlineData(0.25, 2e-12, 0.25, 0.3, 1e-12)]         // the nearest point almost at the origin: no bound below 1
        public void MergedEndError_CoversTheTurnOfTheMergedRays(double sx, double h, double b0, double b1, double dp)
        {
            const double cEps = 4e-15;
            double e = PolyhedralGeodesicDistance.MergedEndError(0, 0, sx, -h, -h, b0, b1, dp, cEps);
            double nearest = Math.Sqrt(Math.Pow(Math.Min(Math.Max(sx, b0), b1) - sx, 2) + h * h);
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
            double e = PolyhedralGeodesicDistance.MergedEndError(0, ew, 0, -3e-12, -1e-12, 0.5, 0.6, 0, cEps);
            Assert.InRange(e, 2.999999 * ew, 3.000001 * ew);
            Assert.Equal(1e-9, PolyhedralGeodesicDistance.MergedEndError(1e-9, ew, 0, -3e-12, -1e-12, 0.5, 0.6, 0, cEps));
            // farther from the line in w than in b: nothing to carry down
            Assert.Equal(ew, PolyhedralGeodesicDistance.MergedEndError(0, ew, 0, -1e-12, -3e-12, 0.5, 0.6, 0, cEps));
            // both nearly on the line: h is floored at cEps, as in EndError
            Assert.Equal(ew, PolyhedralGeodesicDistance.MergedEndError(0, ew, 0, 0, 0, 0.5, 0.6, 0, cEps));
            // two windows collapsed onto an edge (the origin on the interval): equal origins add nothing, R is floored at cEps
            Assert.Equal(ew, PolyhedralGeodesicDistance.MergedEndError(0, ew, 0.5, 0, 0, 0.4, 0.6, 0, cEps));
            Assert.InRange(PolyhedralGeodesicDistance.MergedEndError(0, 0, 0.5, 0, 0, 0.4, 0.6, cEps / 100, cEps), 0.01, 0.0102);
            // a turn of 1 (no bound) also carries w's end error by (R_b / R_w)^2 <= 4
            Assert.InRange(PolyhedralGeodesicDistance.MergedEndError(0, ew, 0.5, 0, 0, 0.4, 0.6, cEps, cEps), 1 + 3.9 * ew, 1 + 4.1 * ew);
        }
    }
}
