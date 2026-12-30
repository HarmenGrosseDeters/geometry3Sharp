using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for UVAtlasGenerator when ComponentCount already meets or exceeds MaxCharts / RetryLimit (#4727).
    /// All test meshes are generated procedurally.
    /// </summary>
    public class UVAtlasManyComponentsTests
    {
        static DMesh3 ManyFlatTrianglesPlusSpherePatch(int flatCount)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < flatCount; ++i) {
                double x = i * 3.0;
                int v0 = mesh.AppendVertex(new Vector3d(x, 0, 0));
                int v1 = mesh.AppendVertex(new Vector3d(x + 1, 0, 0));
                int v2 = mesh.AppendVertex(new Vector3d(x, 1, 0));
                mesh.AppendTriangle(v0, v1, v2);
            }
            // Add one closed icosphere/cube-sphere component that cannot flatten in 1 chart within default limits.
            var sphere = new Sphere3Generator_NormalizedCube { Radius = 0.5, EdgeVertices = 6 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sphere, new Vector3d(-5.0, 0, 0));
            MeshEditor.Append(mesh, sphere);
            return mesh;
        }

        [Fact]
        public void ComponentCountAtOrAboveMaxCharts_ReportsComponentCountAndSkipsUselessRetry()
        {
            DMesh3 mesh = ManyFlatTrianglesPlusSpherePatch(10); // 11 components total
            var gen = new UVAtlasGenerator(mesh) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxCharts = 10,
                RetryLimitFrom = 10,
                RetryLimit = 11
            };

            Assert.False(gen.Compute());
            Assert.Equal(UVAtlasStatus.DistortionLimitExceeded, gen.Status);
            Assert.Equal(11, gen.ComponentCount);
            Assert.Equal(11, gen.ChartCount);
            Assert.Equal(10, gen.ChartLimit);
            Assert.Equal(1, gen.ChartsOverLimit);
            Assert.Contains("11 components", gen.Error);
            Assert.Contains("MaxCharts = 10", gen.Error);
            Assert.Contains("a value above 11 may help", gen.Error);
            Assert.DoesNotContain("is reached, a higher one may help", gen.Error);
            Assert.Equal(0, gen.Retries);
            Assert.Equal(0, gen.Overlap.OverlappingPairs);
            Assert.Equal(0, gen.Overlap.InvertedTriangles);
            Assert.Equal(0, gen.CollapsedTriangleCount);
        }

        [Fact]
        public void ComponentCountEqualToRetryLimit_SkipsRetryAndReportsAdvice()
        {
            DMesh3 mesh = ManyFlatTrianglesPlusSpherePatch(9); // 10 components total
            var gen = new UVAtlasGenerator(mesh) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxCharts = 4,
                RetryLimitFrom = 4,
                RetryLimit = 10
            };
            Assert.False(gen.Compute());
            Assert.Equal(UVAtlasStatus.DistortionLimitExceeded, gen.Status);
            Assert.Equal(10, gen.ComponentCount);
            Assert.Equal(4, gen.ChartLimit);
            Assert.Equal(0, gen.Retries);
            Assert.Contains("10 components", gen.Error);
            Assert.Contains("a value above 10 may help", gen.Error);

            // Boundary message at MaxCharts == ComponentCount (10 == 10)
            gen.MaxCharts = 10;
            gen.RetryLimitFrom = 10;
            Assert.False(gen.Compute());
            Assert.Equal(0, gen.Retries);
            Assert.Contains("10 components", gen.Error);
            Assert.Contains("MaxCharts = 10", gen.Error);
            Assert.Contains("a value above 10 may help", gen.Error);
        }

        [Fact]
        public void ComponentCountAtMaxChartsButBelowRetryLimit_StillRetriesAndSucceeds()
        {
            DMesh3 mesh = ManyFlatTrianglesPlusSpherePatch(10); // 11 components total
            var gen = new UVAtlasGenerator(mesh) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxCharts = 10,
                RetryLimitFrom = 10,
                RetryLimit = 40
            };
            Assert.True(gen.Compute(), gen.Error);
            Assert.Equal(UVAtlasStatus.Success, gen.Status);
            Assert.Equal(1, gen.Retries);
            Assert.Equal(40, gen.ChartLimit);

            // Reuse resets Retries to 0.
            gen.MaxCharts = 10;
            gen.RetryLimitFrom = 10;
            gen.RetryLimit = 11;
            Assert.False(gen.Compute());
            Assert.Equal(0, gen.Retries);
        }

        [Fact]
        public void SingleComponentWithMaxChartsOne_KeepsOrdinaryLimitMessage()
        {
            var sphere = new Sphere3Generator_NormalizedCube { Radius = 0.5, EdgeVertices = 6 }.Generate().MakeDMesh();
            var gen = new UVAtlasGenerator(sphere) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxCharts = 1
            };
            Assert.False(gen.Compute());
            Assert.Equal(UVAtlasStatus.DistortionLimitExceeded, gen.Status);
            Assert.Equal(1, gen.ComponentCount);
            Assert.Contains("the chart limit MaxCharts = 1 is reached, a higher one may help", gen.Error);
            Assert.DoesNotContain("1 components", gen.Error);
        }

        [Fact]
        public void ComponentCountAboveMaxCharts_RaisingLimitPastComponentsSucceeds()
        {
            DMesh3 mesh = ManyFlatTrianglesPlusSpherePatch(10); // 11 components total
            var gen = new UVAtlasGenerator(mesh) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxCharts = 40
            };

            Assert.True(gen.Compute(), gen.Error);
            Assert.Equal(UVAtlasStatus.Success, gen.Status);
            Assert.Equal(11, gen.ComponentCount);
            Assert.True(gen.ChartCount > 11);
            Assert.Equal(0, gen.ChartsOverLimit);
            Assert.Equal(0, gen.Overlap.OverlappingPairs);
            Assert.Equal(0, gen.Overlap.InvertedTriangles);
            Assert.Equal(0, gen.CollapsedTriangleCount);
        }
    }
}
