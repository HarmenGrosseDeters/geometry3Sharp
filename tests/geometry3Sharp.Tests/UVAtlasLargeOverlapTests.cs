using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #4205: after three failed SLIM retries on a line of splits, a large rest of an overlapping chart waits until it has halved </summary>
    public class UVAtlasLargeOverlapTests
    {
        // a flat ribbon of 1,600 coarse triangles winding 40 times over itself: SLIM cannot pull its turns apart
        static DMesh3 Coil()
        {
            const int along = 400, across = 2;
            var m = new DMesh3();
            for (int i = 0; i <= along; ++i) {
                double t = 40 * 2 * Math.PI * i / along;
                for (int j = 0; j <= across; ++j) {
                    double r = 3 + (double)j / across;
                    m.AppendVertex(new Vector3d(r * Math.Cos(t), r * Math.Sin(t), 0));
                }
            }
            for (int i = 0; i < along; ++i)
                for (int j = 0; j < across; ++j) {
                    int a = i * (across + 1) + j, b = a + across + 1;
                    m.AppendTriangle(a, a + 1, b + 1); m.AppendTriangle(a, b + 1, b);
                }
            return m;
        }

        static UVAtlasGenerator Atlas(DMesh3 m, int floor)
        {
            var g = new UVAtlasGenerator(m) { Method = UVAtlasGenerator.Methods.Charts, SlimRetryFloor = floor };
            Assert.True(g.Compute(), g.Status + " " + g.Error);
            UVOverlap overlap = UVOverlap.Compute(g.AtlasMesh, g.UV);
            Assert.True(overlap.IsInjective, "overlaps " + overlap.OverlappingPairs);
            Assert.Equal(m.TriangleCount, g.AtlasMesh.TriangleCount);
            return g;
        }

        [Fact]
        public void LargeRestOfAFailedChart_IsNotRetried_SameOnReuseAndRepeat()
        {
            DMesh3 coil = Coil();
            UVAtlasGenerator g = Atlas(coil, 0);
            Assert.True(g.SlimSkipped > 0, "no retry skipped");
            Vector2d[] uv = g.UV;
            int skipped = g.SlimSkipped;
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(skipped, g.SlimSkipped);
            Assert.Equal(uv, g.UV);
            Assert.Equal(uv, Atlas(coil, 0).UV);
        }

        [Fact]
        public void LargeRestOfAFailedChart_SameInPowerOfTwoFrames()
        {
            DMesh3 coil = Coil();
            Vector2d[] uv = Atlas(coil, 0).UV;
            foreach (var s in Similarity.All().Where(s => s.IsExact))
                Assert.Equal(uv, Atlas(Invariance.Transformed(coil, s), 0).UV);
        }

        [Fact]
        public void Retry_IsSkippedOnlyForALargeRestWithoutFoldsAfterThreeFailures()
        {
            var g = new UVAtlasGenerator(Coil());
            Assert.True(g.skipSlimRetry(true, 20001, 40000, 3));
            Assert.False(g.skipSlimRetry(false, 20001, 40000, 3));      // a folded chart is always retried
            Assert.False(g.skipSlimRetry(true, 20000, 30000, 3));       // and so is a small one
            Assert.False(g.skipSlimRetry(true, 20001, 40000, 2));       // and any before the third failure
            Assert.False(g.skipSlimRetry(true, 25000, 50000, 3));       // and a rest of half the failed chart
            Assert.True(g.skipSlimRetry(true, 25001, 50000, 3));
        }

        [Fact]
        public void WithoutThreeFailures_NothingIsSkipped()
        {
            var g = new UVAtlasGenerator(Coil()) { Method = UVAtlasGenerator.Methods.Charts };
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(0, g.SlimSkipped);
            UVAtlasGenerator all = Atlas(Coil(), 0);
            all.SlimRetryTries = int.MaxValue;
            Assert.True(all.Compute(), all.Error);
            Assert.Equal(0, all.SlimSkipped);
        }

        [Fact]
        public void LargeOverlappingChart_IsSplitByDistance_WithFewerCharts()
        {
            DMesh3 coil = Coil();
            var byNormals = new UVAtlasGenerator(coil) { Method = UVAtlasGenerator.Methods.Charts, DistanceSplitFloor = int.MaxValue };
            Assert.True(byNormals.Compute(), byNormals.Error);
            UVAtlasGenerator g = ByDistance(coil);
            Assert.True(g.DistanceSplits > 0, "no split by distance");
            Assert.True(g.ChartCount < byNormals.ChartCount, g.ChartCount + " against " + byNormals.ChartCount);
            Vector2d[] uv = g.UV;
            int splits = g.DistanceSplits;
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(splits, g.DistanceSplits);
            Assert.Equal(uv, g.UV);
            Assert.Equal(uv, ByDistance(coil).UV);
            foreach (var s in Similarity.All().Where(s => s.IsExact))
                Assert.Equal(uv, ByDistance(Invariance.Transformed(coil, s)).UV);
        }

        static UVAtlasGenerator ByDistance(DMesh3 m)
        {
            var g = new UVAtlasGenerator(m) { Method = UVAtlasGenerator.Methods.Charts, DistanceSplitFloor = 50, DistanceSplitShare = 10 };
            Assert.True(g.Compute(), g.Status + " " + g.Error);
            Assert.True(UVOverlap.Compute(g.AtlasMesh, g.UV).IsInjective, "overlaps");
            Assert.Equal(m.TriangleCount, g.AtlasMesh.TriangleCount);
            return g;
        }

        [Fact]
        public void DistanceSplit_OnlyForLargeChartsWithUnevenSplitsAndAFreeChartBudget()
        {
            var g = new UVAtlasGenerator(Coil());
            Assert.Equal(5000, g.DistanceSplitFloor);
            Assert.Equal(500, g.DistanceSplitShare);
            Assert.True(g.splitByDistanceInstead(5001, 10, 255, 1024));
            Assert.False(g.splitByDistanceInstead(5000, 1, 1, 1024));
            Assert.False(g.splitByDistanceInstead(5500, 11, 1, 1024));      // one in 500 is even enough
            Assert.False(g.splitByDistanceInstead(5001, 10, 256, 1024));    // a quarter of the budget used
            Assert.False(g.splitByDistanceInstead(5001, 10, 1, 255));       // a small budget
            Assert.True(g.splitByDistanceInstead(5001, 10, 1, 256));
        }
    }
}
