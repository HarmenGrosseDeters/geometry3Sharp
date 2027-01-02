using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> UVAtlasGenerator.ConeAttempts and ConeFlattening.PlacementTrace: diagnostics of the cone placement (no effect on the result) </summary>
    public class ConeAttemptDiagnosticsTests
    {
        [Fact]
        public void PlacementTrace_ListsEverySolve_AndEndsBelowTheLimitOrAtMaxCones()
        {
            var cf = new ConeFlattening(UVAtlasTests.Sphere(8)) { MaxScaleFactor = 0.2, MaxCones = 64 };
            Assert.True(cf.Compute().Succeeded);
            Assert.NotEmpty(cf.PlacementTrace);
            // one solve per cone count 1..n, the last one stops the loop
            for (int i = 0; i < cf.PlacementTrace.Count; ++i)
                Assert.Equal(i + 1, cf.PlacementTrace[i].Key);
            Assert.True(cf.PlacementTrace.Last().Value <= 0.2 || cf.ConeVertices.Count >= 64);
            // the first cone of a sphere has the largest scale factor
            Assert.True(cf.PlacementTrace[0].Value > cf.PlacementTrace.Last().Value);
            // a second Compute starts a new trace
            int n = cf.PlacementTrace.Count;
            Assert.True(cf.Compute().Succeeded);
            Assert.Equal(n, cf.PlacementTrace.Count);
        }

        [Fact]
        public void PlacementTrace_IsEmptyForGivenCones()
        {
            var cf = new ConeFlattening(UVAtlasTests.Sphere(6)) { Cones = new[] { 0, 5 } };
            cf.Compute();
            Assert.True(cf.PlacementTrace.Count <= 1);   // the Yamabe solve of the given set only
        }

        [Fact]
        public void ConeAttempts_RecordTheAcceptedAttempt_AndAreResetByCompute()
        {
            var gen = new UVAtlasGenerator(UVAtlasTests.Sphere(8)) { Method = UVAtlasGenerator.Methods.Cones };
            Assert.True(gen.Compute());
            var a = Assert.Single(gen.ConeAttempts);
            Assert.True(a.Accepted && a.Injective && a.WithinLimits);
            Assert.Equal(gen.ConeCount, a.Cones);
            Assert.Equal(gen.Mesh.TriangleCount, a.Triangles);
            Assert.Equal(a.Cones, a.Trace.Last().Key);
            gen.Compute();
            Assert.Single(gen.ConeAttempts);
        }

        [Fact]
        public void ConeAttempts_AreEmptyWithoutCones_AndKeepTheDiscardedAttempt()
        {
            var charts = new UVAtlasGenerator(UVAtlasTests.Sphere(8)) { Method = UVAtlasGenerator.Methods.Charts };
            charts.Compute();
            Assert.Empty(charts.ConeAttempts);
            // too few cones allowed: the attempt is tried, kept in the diagnostics and not accepted
            var few = new UVAtlasGenerator(UVAtlasTests.Sphere(8)) { Method = UVAtlasGenerator.Methods.Cones, MaxCones = 2 };
            few.Compute();
            var a = Assert.Single(few.ConeAttempts);
            Assert.False(a.Accepted);
            Assert.True(a.Trace.Count >= 1);
            Assert.True(few.ChartCount >= 1);
        }
    }
}
