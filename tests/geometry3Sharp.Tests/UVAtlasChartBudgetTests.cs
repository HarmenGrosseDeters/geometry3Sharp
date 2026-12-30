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
        // times, so the segmentation alone takes any small chart limit. PortableMath: the same bits on every platform.
        // A shape this regular gives the segmentation and the splits many ties, which a last-bit difference in the
        // platform's math then decides; where a test depends on which chart is split, `noise` (radial, seeded) breaks them
        static DMesh3 Bellows(int ridges, int around, int perRidge, double secondHalf = 1, double noise = 0, int seed = 0)
        {
            var mesh = new DMesh3();
            var random = new Random(seed);
            int rings = ridges * perRidge;
            for (int j = 0; j <= rings; ++j) {
                double z = 0.25 * ridges * j / rings, r = 1 + 0.35 * PortableMath.Sin(2 * Math.PI * j / perRidge) * (2 * j < rings ? 1 : secondHalf);
                for (int i = 0; i < around; ++i) {
                    double t = 2 * Math.PI * i / around, q = r * (1 + noise * (random.NextDouble() - 0.5));
                    mesh.AppendVertex(new Vector3d(q * PortableMath.Cos(t), q * PortableMath.Sin(t), z));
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

        UVAtlasGenerator Run(DMesh3 mesh, int? maxCharts = null, bool useChartMerge = true)
        {
            var atlas = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, UseChartMerge = useChartMerge };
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

        // the half pass splits the worst chart first: breadth first leaves four charts over the limits instead of two
        [Fact]
        public void BindingLimit_WorstChartsAreSplitFirst()
        {
            UVAtlasGenerator atlas = Run(Bellows(8, 10, 6, 0.6, 0.004, 9), 28);
            Assert.True(atlas.ChartsOverLimit <= 2, $"{atlas.ChartsOverLimit} charts over");
        }

        // and "worst" counts the chart's surface: by the excess alone, more of the surface stays over the limits
        [Fact]
        public void BindingLimit_WorstIsByAreaTimesExcess()
        {
            double share = ShareOverLimits(Run(Bellows(10, 10, 6, 0.3, 0.012, 26), 50));
            Assert.True(share < 0.16, $"{share} of the surface over the limits");
        }

        // one chart from the segmentation, the rest from splits: the charts come breadth first through the split tree,
        // as before this class of tests existed (the triangle counts are those of the previous version)
        [Fact]
        public void ChartOrder_IsBreadthFirstThroughTheSplits()
        {
            var atlas = new UVAtlasGenerator(Bellows(8, 48, 10, 0.6, 0.004, 1)) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 179 };
            Assert.True(atlas.Compute(), atlas.Error);
            var sizes = new int[atlas.ChartCount];
            foreach (int t in atlas.AtlasMesh.TriangleIndices()) sizes[atlas.TriangleChart[t]]++;
            Assert.Equal(new[] { 4704, 576, 678, 714, 336, 672 }, sizes);
        }

        // here the second pass leaves almost twice the surface of the first over the limits, so the first stays
        [Fact]
        public void SecondPass_IsDroppedWhereItIsWorse()
        {
            double share = ShareOverLimits(Run(Bellows(20, 16, 6, 0.3, 0.03, 26), 117));
            Assert.True(share < 0.18, $"{share} of the surface over the limits");
        }

        // the first component needs fewer charts in its second pass; the second component still gets the budget it
        // had after the first pass (one chart), so that it cannot come out differently than it did before
        [Fact]
        public void LaterComponents_KeepTheirFirstPassBudget()
        {
            DMesh3 mesh = Bellows(9, 12, 6, 1, 0.004, 37), other = Bellows(8, 12, 6, 0.6, 0.004, 7);
            MeshTransforms.Translate(other, new Vector3d(5, 0, 0));
            MeshEditor.Append(mesh, other);
            // Pins pre-merge first-pass budget accounting.
            UVAtlasGenerator atlas = Run(mesh, 62, useChartMerge: false);
            Assert.Equal(52, atlas.ChartCount);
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

        // where the first computation leaves more than a quarter of the surface over the limits there is no second one:
        // here it would leave a quarter, after many times the work of the first on a large mesh
        [Fact]
        public void NoSecondPass_WhereMostOfTheSurfaceIsOverTheLimits()
        {
            double share = ShareOverLimits(Run(Bellows(8, 48, 10, 0.6, 0.004, 2), 6));
            Assert.True(share > 0.5, $"{share} of the surface over the limits");
        }

        // a result over the limits says whether the chart limit stopped it (#4205), and only then
        [Fact]
        public void Error_NamesTheChartLimit_OnlyWhereItIsReached()
        {
            UVAtlasGenerator atlas = Run(Bellows(8, 48, 10, 0.6, 0.004, 2), 6);
            Assert.Equal(UVAtlasStatus.DistortionLimitExceeded, atlas.Status);
            Assert.Contains("MaxCharts = 6 is reached", atlas.Error);
            var single = new UVAtlasGenerator(new Sphere3Generator_NormalizedCube { EdgeVertices = 8 }.Generate().MakeDMesh()) { Method = UVAtlasGenerator.Methods.SingleChart };
            single.Compute();
            Assert.Equal(UVAtlasStatus.DistortionLimitExceeded, single.Status);
            Assert.DoesNotContain("MaxCharts", single.Error);
            // one chart per part whatever the limit: no advice where the parts reach it
            single.MaxCharts = 1;
            single.Compute();
            Assert.Equal(1, single.ChartCount);
            Assert.DoesNotContain("MaxCharts", single.Error);
        }

        // the limits of the third try lowered: from limit to more
        UVAtlasGenerator RunRetry(DMesh3 mesh, int limit, int from, int more, bool useChartMerge = true)
        {
            var atlas = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, MaxCharts = limit, RetryLimitFrom = from, RetryLimit = more, UseChartMerge = useChartMerge };
            atlas.Compute();
            output.WriteLine($"limit {limit}: {atlas.Status}, {atlas.ChartCount} charts at limit {atlas.ChartLimit}, {atlas.ChartsOverLimit} over, coverage {atlas.Coverage}");
            return atlas;
        }

        // 3 of 12 charts stay over the limits at 12: the atlas at 48 is taken, the one a limit of 48 gives (#4205)
        [Fact]
        public void FailureAtTheDefaultLimit_IsTriedWithMoreCharts()
        {
            DMesh3 mesh = Bellows(8, 48, 10);
            UVAtlasGenerator atlas = RunRetry(mesh, 12, 12, 48);
            AssertAtlas(mesh, atlas);
            Assert.Equal(48, atlas.ChartLimit);
            Assert.Equal(12, atlas.MaxCharts);
            Assert.True(atlas.ChartCount > 12, $"{atlas.ChartCount} charts");
            Assert.Null(atlas.Error);
            AssertSameAtlas(Run(mesh, 48), atlas);
            var again = RunRetry(mesh, 12, 12, 48);
            again.Compute();
            AssertSameAtlas(atlas, again);
        }

        // the result of the second try is copied field by field: none may be forgotten, also one that is added later
        [Fact]
        public void EveryResultField_ComesFromTheTryWithMoreCharts()
        {
            DMesh3 mesh = Bellows(8, 48, 10);
            UVAtlasGenerator direct = Run(mesh, 48), first = Run(mesh, 12), atlas = RunRetry(mesh, 12, 12, 48);
            int differ = 0;
            foreach (System.Reflection.FieldInfo field in typeof(UVAtlasGenerator).GetFields(System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Instance)) {
                if (field.Name == "MaxCharts" || field.Name == "Mesh")
                    continue;
                object expected = field.GetValue(direct), value = field.GetValue(atlas);
                if (expected is ParameterizationDistortion d)
                    Assert.Equal((d.MeanAreaDistortion, d.MeanConformal), (((ParameterizationDistortion)value).MeanAreaDistortion, ((ParameterizationDistortion)value).MeanConformal));
                else if (expected is System.Collections.ICollection c)
                    Assert.True(c.Count == ((System.Collections.ICollection)value).Count, field.Name);
                else if (expected != null && (expected is string || expected.GetType().IsValueType))
                    Assert.True(expected.Equals(value), $"{field.Name}: {value}, not {expected}");
                else if (expected != null)
                    Assert.NotSame(field.GetValue(first), value);
                if (expected != null && !expected.Equals(field.GetValue(first)))
                    ++differ;
            }
            Assert.True(differ >= 10, $"{differ} fields differ between the two limits");
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void FailureAtTheDefaultLimit_UnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 mesh = Bellows(16, 16, 8, 1, 0, 3);
            var moved = new DMesh3(mesh);
            foreach (int v in moved.VertexIndices())
                moved.SetVertex(v, s.Apply(moved.GetVertex(v)));
            UVAtlasGenerator atlas = RunRetry(moved, 32, 32, 128);
            AssertAtlas(moved, atlas);
            Assert.Equal(128, atlas.ChartLimit);
            if (s.IsExact)
                AssertSameAtlas(RunRetry(mesh, 32, 32, 128), atlas);
        }

        // a caller's own limit is kept; so is the result where the try with more charts fails too, and where most charts
        // are over the limits there is no try
        [Theory]
        [InlineData(8, 48, 10, 0, 12, 1024, 48)]      // (12 is not the default)
        [InlineData(8, 48, 10, 0, 12, 12, 13)]        // 13 charts are not enough either
        [InlineData(8, 48, 10, 0.004, 8, 8, 32)]      // 7 of 8 charts over
        public void FailureAtALimit_KeepsItsAtlas(int ridges, int around, int perRidge, double noise, int limit, int from, int more)
        {
            DMesh3 mesh = Bellows(ridges, around, perRidge, 1, noise, 3);
            UVAtlasGenerator plain = Run(mesh, limit);
            Assert.Equal(UVAtlasStatus.DistortionLimitExceeded, plain.Status);
            UVAtlasGenerator atlas = RunRetry(mesh, limit, from, more);
            Assert.Equal(limit, atlas.ChartLimit);
            Assert.Equal(plain.Error, atlas.Error);
            Assert.Equal(plain.ChartsOverLimit, atlas.ChartsOverLimit);
            AssertSameAtlas(plain, atlas);
        }

        // as on Thingi10K 56621: the large part takes all but one chart and ends with fewer in its second pass, the small
        // part is left with one chart over the limits. The result holds fewer charts than the limit; it still stopped it
        [Fact]
        public void PartStarvedByAnEarlierOne_IsTriedWithMoreCharts()
        {
            DMesh3 mesh = Bellows(9, 12, 6, 1, 0.004, 37), small = Bellows(2, 8, 4);
            MeshTransforms.Translate(small, new Vector3d(5, 0, 0));
            MeshEditor.Append(mesh, small);
            // With chart merging enabled, the first part frees enough charts for the second part to succeed at 60.
            UVAtlasGenerator plain = Run(mesh, 60, useChartMerge: false);
            Assert.Equal(UVAtlasStatus.DistortionLimitExceeded, plain.Status);
            Assert.True(plain.ChartCount < 60, $"{plain.ChartCount} charts");
            UVAtlasGenerator atlas = RunRetry(mesh, 60, 60, 240, useChartMerge: false);
            AssertAtlas(mesh, atlas);
            Assert.Equal(240, atlas.ChartLimit);
        }

        [Fact]
        public void SuccessAtTheDefaultLimit_IsNotTriedAgain()
        {
            DMesh3 mesh = Bellows(8, 48, 10);
            UVAtlasGenerator atlas = RunRetry(mesh, 128, 128, 512);
            AssertAtlas(mesh, atlas);
            Assert.Equal(128, atlas.ChartLimit);
            Assert.Equal(1024, new UVAtlasGenerator(mesh).MaxCharts);
        }

        static void AssertAtlas(DMesh3 mesh, UVAtlasGenerator atlas)
        {
            Assert.Equal(UVAtlasStatus.Success, atlas.Status);
            Assert.Equal(0, atlas.ChartsOverLimit);
            Assert.Equal(mesh.TriangleCount, atlas.AtlasMesh.TriangleCount);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out string why), why);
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

        // an odd limit: the second pass starts with the larger half of the charts (13 of 25); with 12 two charts stay over
        // the limits
        [Fact]
        public void BindingLimit_Odd_SecondPassTakesTheLargerHalf()
        {
            DMesh3 mesh = Bellows(4, 14, 6, 0.8, 0.012, 33);
            // Pins pre-merge second-pass chart count (with merging enabled it succeeds with 12 charts).
            UVAtlasGenerator atlas = Run(mesh, 25, useChartMerge: false);
            AssertSuccess(mesh, atlas);
            Assert.Equal(25, atlas.ChartCount);
        }
    }
}
