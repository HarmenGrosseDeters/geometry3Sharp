using System;
using System.Linq;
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
        static DMesh3 Bellows(int ridges, int around, int perRidge, double secondHalf = 1)
        {
            var mesh = new DMesh3();
            int rings = ridges * perRidge;
            for (int j = 0; j <= rings; ++j) {
                double z = 0.25 * ridges * j / rings, r = 1 + 0.35 * Math.Sin(2 * Math.PI * j / perRidge) * (2 * j < rings ? 1 : secondHalf);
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

        // the whole budget succeeds here, so its result stays: the half would leave a much coarser segmentation (one
        // chart over the limits in the first case, several times the area distortion in the second)
        [Theory]
        [InlineData(56, 12, 6, 128, 0.25)]     // the limit of a success
        [InlineData(20, 16, 8, 64, 0.01)]
        public void BindingLimit_WhereTheWholeBudgetSucceeds_ItsSegmentationStays(int ridges, int around, int perRidge, int limit, double maxAreaDistortion)
        {
            DMesh3 mesh = Bellows(ridges, around, perRidge);
            UVAtlasGenerator atlas = Run(mesh, limit);
            AssertSuccess(mesh, atlas);
            Assert.True(atlas.Distortion.MeanAreaDistortion < maxAreaDistortion, $"{atlas.Distortion.MeanAreaDistortion}");
        }

        // noise: the normals turn by more than MaxNormalAngle across many edges, so no chart limit is enough, and the
        // component is left to 128 charts
        [Fact]
        public void RoughComponent_IsLeftAt128Charts()
        {
            var mesh = new DMesh3();
            var random = new Random(7);
            const int n = 72;
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i < n; ++i) {
                    double th = Math.PI * (j + 0.02) / (n + 0.04), ph = 2 * Math.PI * i / n, r = 1 + 0.15 * (2 * random.NextDouble() - 1);
                    mesh.AppendVertex(r * new Vector3d(Math.Sin(th) * Math.Cos(ph), Math.Sin(th) * Math.Sin(ph), Math.Cos(th)));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * n + i, b = j * n + (i + 1) % n, c = a + n, d = b + n;
                    mesh.AppendTriangle(a, c, d);
                    mesh.AppendTriangle(a, d, b);
                }
            UVAtlasGenerator atlas = Run(mesh);
            Assert.Equal(UVAtlasStatus.DistortionLimitExceeded, atlas.Status);
            Assert.True(atlas.ChartCount <= 128, $"{atlas.ChartCount} charts");
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
        }

        // the half pass splits the worst chart first: breadth first leaves five charts over the limits instead of three
        [Fact]
        public void BindingLimit_WorstChartsAreSplitFirst()
        {
            UVAtlasGenerator atlas = Run(Bellows(20, 16, 8, 0.8), 32);
            Assert.True(atlas.ChartsOverLimit <= 3, $"{atlas.ChartsOverLimit} charts over");
        }

        // and "worst" counts the chart's surface: by the excess alone, 40 % of the surface stays over the limits
        [Fact]
        public void BindingLimit_WorstIsByAreaTimesExcess()
        {
            UVAtlasGenerator atlas = Run(Bellows(16, 16, 6, 0.6), 16);
            double all = 0, over = 0;
            foreach (int t in atlas.AtlasMesh.TriangleIndices()) {
                double area = atlas.AtlasMesh.GetTriArea(t);
                all += area;
                if (!atlas.Charts[atlas.TriangleChart[t]].WithinLimits) over += area;
            }
            Assert.True(over < 0.2 * all, $"{over / all} of the surface over the limits");
        }

        // one chart from the segmentation, the rest from splits: the charts come breadth first through the split tree,
        // as before this class of tests existed (the triangle counts are those of the previous version)
        [Fact]
        public void ChartOrder_IsBreadthFirstThroughTheSplits()
        {
            var atlas = new UVAtlasGenerator(Bellows(8, 48, 10, 0.6)) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 179 };
            Assert.True(atlas.Compute(), atlas.Error);
            var sizes = new int[atlas.ChartCount];
            foreach (int t in atlas.AtlasMesh.TriangleIndices()) sizes[atlas.TriangleChart[t]]++;
            Assert.Equal(new[] { 4704, 194, 480, 288, 480, 336, 480, 718 }, sizes);
        }

        // needs more than 128 charts, the former default limit
        // n x n pyramids of height one cell, each face split into k*k triangles: a faceted surface
        static DMesh3 Knurl(int n, int k)
        {
            var mesh = new DMesh3();
            var ids = new System.Collections.Generic.Dictionary<Vector3d, int>();
            Func<Vector3d, int> vertex = p => ids.TryGetValue(p, out int id) ? id : ids[p] = mesh.AppendVertex(p);
            for (int x = 0; x < n; ++x)
                for (int y = 0; y < n; ++y) {
                    var corner = new[] { new Vector3d(x, y, 0), new Vector3d(x + 1, y, 0), new Vector3d(x + 1, y + 1, 0), new Vector3d(x, y + 1, 0) };
                    var top = new Vector3d(x + 0.5, y + 0.5, 1);
                    for (int side = 0; side < 4; ++side) {
                        Vector3d a = corner[side], u = (corner[(side + 1) % 4] - a) / k, v = (top - a) / k;
                        Func<int, int, int> at = (i, j) => vertex(a + i * u + j * v);
                        for (int i = 0; i < k; ++i)
                            for (int j = 0; j < k - i; ++j) {
                                mesh.AppendTriangle(at(i, j), at(i + 1, j), at(i, j + 1));
                                if (j < k - i - 1) mesh.AppendTriangle(at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
                            }
                    }
                }
            return mesh;
        }

        // sharp edges alone are not noise: a quarter of this mesh's edges are sharp, but three quarters lie in a facet.
        // It needs about 400 charts, so it fails where it is taken for noise and left at 128
        [Fact]
        public void FacetedComponent_SucceedsAsBefore()
        {
            DMesh3 mesh = Knurl(13, 4);
            AssertSuccess(mesh, Run(mesh, 1024));
        }

        // several charts per segmentation pass leave the second of two components fewer than one per pass would: the
        // charts are computed again one per pass, which leaves half as much of the surface over the limits
        [Fact]
        public void BatchedSegmentationThatUsesUpTheLimit_IsRedoneOneByOne()
        {
            DMesh3 mesh = Knurl(9, 4), other = Knurl(5, 4);
            MeshTransforms.Translate(other, new Vector3d(40, 0, 0));
            MeshEditor.Append(mesh, other);
            double share = ShareOverLimits(Run(mesh, 227));
            Assert.True(share < 0.1, $"{share} of the surface over the limits");
        }

        static double ShareOverLimits(UVAtlasGenerator atlas)
        {
            double all = 0, over = 0;
            foreach (int t in atlas.AtlasMesh.TriangleIndices()) {
                double area = atlas.AtlasMesh.GetTriArea(t);
                all += area;
                if (!atlas.Charts[atlas.TriangleChart[t]].WithinLimits) over += area;
            }
            return over / all;
        }

        // where the first computation leaves more than half of the surface over the limits there is no second one:
        // here it would leave a quarter, after many times the work of the first on a large mesh
        [Fact]
        public void NoSecondPass_WhereMostOfTheSurfaceIsOverTheLimits()
        {
            double share = ShareOverLimits(Run(Bellows(8, 48, 10, 0.6), 6));
            Assert.True(share > 0.5, $"{share} of the surface over the limits");
        }

        [Fact]
        public void DefaultLimit_AllowsMoreThan128Charts()
        {
            DMesh3 mesh = Bellows(64, 12, 6);
            UVAtlasGenerator atlas = Run(mesh);
            AssertSuccess(mesh, atlas);
            Assert.True(atlas.ChartCount > 128, $"{atlas.ChartCount} charts");
        }

        // from batchFrom charts on a pass adds several (the speed of large limits); the last pass stops at the limit
        [Theory]
        [InlineData(129)]
        [InlineData(400)]
        public void SegmentationInBatches_StopsAtTheLimit(int limit)
        {
            DMesh3 mesh = Bellows(64, 12, 6);
            int[] tris = mesh.TriangleIndices().ToArray();
            int n = MeshChartSegmentation.Segment(mesh, tris, 10, limit, 0.1, 4, 1, out int[] batched, out _, 128);
            Assert.Equal(limit, n);
            Assert.Equal(limit, batched.Distinct().Count());
            MeshChartSegmentation.Segment(mesh, tris, 10, limit, 0.1, 4, 1, out int[] single, out _);
            // below 192 charts a batch is one or two
            Assert.Equal(limit < 192, batched.SequenceEqual(single));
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
