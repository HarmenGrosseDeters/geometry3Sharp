using System;
using g3;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// How UVAtlasGenerator spends MaxCharts (#3402): the segmentation takes at most half of it, the rest goes to
    /// splitting the worst charts first, and the default limit is high enough for surfaces that need many charts.
    /// </summary>
    public class UVAtlasChartBudgetTests
    {
        readonly ITestOutputHelper output;
        public UVAtlasChartBudgetTests(ITestOutputHelper output) { this.output = output; }

        // an open tube of radius 1 + 0.35 sin, with `ridges` ridges: the normals turn by more than 50 degrees many
        // times, so the segmentation alone takes any small chart limit
        static DMesh3 Bellows(int ridges, int around, int perRidge)
        {
            var mesh = new DMesh3();
            int rings = ridges * perRidge;
            for (int j = 0; j <= rings; ++j) {
                double z = 0.25 * ridges * j / rings, r = 1 + 0.35 * Math.Sin(2 * Math.PI * j / perRidge);
                for (int i = 0; i < around; ++i) {
                    double t = 2 * Math.PI * i / around;
                    mesh.AppendVertex(new Vector3d(r * Math.Cos(t), r * Math.Sin(t), z));
                }
            }
            for (int j = 0; j < rings; ++j)
                for (int i = 0; i < around; ++i) {
                    int a = j * around + i, b = j * around + (i + 1) % around, c = a + around, d = b + around;
                    mesh.AppendTriangle(a, b, d);
                    mesh.AppendTriangle(a, d, c);
                }
            return mesh;
        }

        UVAtlasGenerator Run(DMesh3 mesh, int? maxCharts = null)
        {
            var atlas = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts };
            if (maxCharts.HasValue) atlas.MaxCharts = maxCharts.Value;
            atlas.Compute();
            output.WriteLine($"limit {atlas.MaxCharts}: {atlas.Status}, {atlas.ChartCount} charts, {atlas.ChartsOverLimit} over; {atlas.Error}");
            return atlas;
        }

        static void AssertSuccess(DMesh3 mesh, UVAtlasGenerator atlas)
        {
            Assert.Equal(UVAtlasStatus.Success, atlas.Status);
            Assert.Equal(0, atlas.ChartsOverLimit);
            Assert.True(atlas.ChartCount <= atlas.MaxCharts);
            Assert.Equal(mesh.TriangleCount, atlas.AtlasMesh.TriangleCount);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out string why), why);
        }

        static void AssertSameAtlas(UVAtlasGenerator a, UVAtlasGenerator b)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.ChartCount, b.ChartCount);
            Assert.Equal(a.TriangleChart, b.TriangleChart);
            Assert.Equal(a.AtlasToInputTriangle, b.AtlasToInputTriangle);
            Assert.Equal(a.UV, b.UV);
        }

        // at this limit the segmentation alone used to take every chart: DistortionLimitExceeded
        [Fact]
        public void BindingLimit_IsLeftForSplittingTheWorstCharts()
        {
            DMesh3 mesh = Bellows(12, 32, 8);
            AssertSuccess(mesh, Run(mesh, 24));
        }

        // the other side: the half leaves too coarse a segmentation here (one chart in 1% of the area over the limits), and
        // the segmentation of the whole budget succeeds, as before
        [Fact]
        public void BindingLimit_WholeBudgetSegmentationKeptWhereItIsBetter()
        {
            DMesh3 mesh = Bellows(56, 12, 6);
            AssertSuccess(mesh, Run(mesh, 128));
        }

        // needs more than 128 charts, the former default limit
        [Fact]
        public void DefaultLimit_AllowsMoreThan128Charts()
        {
            DMesh3 mesh = Bellows(64, 12, 6);
            UVAtlasGenerator atlas = Run(mesh);
            AssertSuccess(mesh, atlas);
            Assert.True(atlas.ChartCount > 128, $"{atlas.ChartCount} charts");
        }

        // a limit that does not bind has no effect on the result, whatever order the charts were split in
        [Fact]
        public void UnboundLimit_SameAtlas_AndOnASecondCompute()
        {
            DMesh3 mesh = Bellows(8, 48, 10);
            UVAtlasGenerator first = Run(mesh);
            AssertSuccess(mesh, first);
            AssertSameAtlas(first, Run(mesh, 4096));
            var again = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts };
            again.Compute();
            again.Compute();
            AssertSameAtlas(first, again);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void BindingLimit_UnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 mesh = Bellows(8, 48, 10);
            var moved = new DMesh3(mesh);
            foreach (int v in moved.VertexIndices())
                moved.SetVertex(v, s.Apply(moved.GetVertex(v)));
            UVAtlasGenerator atlas = Run(moved, 16);
            AssertSuccess(moved, atlas);
            if (s.IsExact)
                AssertSameAtlas(Run(mesh, 16), atlas);
        }
    }
}
