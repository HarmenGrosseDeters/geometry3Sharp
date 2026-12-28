using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for splitting very long charts (long side &gt; 1.0 * sqrt(total surface area)) before final
    /// packing in UVAtlasGenerator (#4508). All meshes are procedural.
    /// </summary>
    public class UVAtlasLongChartSplitTests
    {
        static DMesh3 Strip(double length, double width, int nx, int ny, double waveAmp = 0)
        {
            var mesh = new DMesh3();
            for (int i = 0; i <= nx; ++i) {
                double x = length * i / nx;
                for (int j = 0; j <= ny; ++j) {
                    double y = width * j / ny + waveAmp * Math.Sin(2.0 * Math.PI * i / nx);
                    mesh.AppendVertex(new Vector3d(x, y, 0));
                }
            }
            int stride = ny + 1;
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    int a = i * stride + j;
                    int b = (i + 1) * stride + j;
                    int c = (i + 1) * stride + j + 1;
                    int d = i * stride + j + 1;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            return mesh;
        }

        static DMesh3 Scaled(DMesh3 src, double factor)
        {
            var dst = new DMesh3(src);
            foreach (int vid in dst.VertexIndices())
                dst.SetVertex(vid, dst.GetVertex(vid) * factor);
            return dst;
        }

        [Fact]
        public void LongStrip_IsCutIntoMoreChartsWithHigherCoverageAndCleanAtlas()
        {
            DMesh3 strip = Strip(length: 20.0, width: 1.0, nx: 40, ny: 2);
            var atlas = new UVAtlasGenerator(strip);
            Assert.True(atlas.Compute(), atlas.Error);

            // Without splitting, a 20x1 flat strip covers ~1/20 = 0.05 of the unit square.
            Assert.InRange(atlas.ChartCount, 2, 6);
            Assert.True(atlas.Coverage > 0.20, $"expected coverage > 0.20 after splitting 20x1 strip, got {atlas.Coverage:F4}");
            Assert.Equal(strip.TriangleCount, atlas.AtlasMesh.TriangleCount);
            Assert.True(atlas.AtlasMesh.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out string why), why);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
            Assert.Equal(0, atlas.CollapsedTriangleCount);
            Assert.True(atlas.Distortion.MeanConformal <= 1.001, $"mean conformal={atlas.Distortion.MeanConformal}");
            Assert.True(atlas.SeamLength > 0);
            foreach (int v in atlas.AtlasMesh.VertexIndices()) {
                Assert.InRange(atlas.UV[v].x, 0, 1);
                Assert.InRange(atlas.UV[v].y, 0, 1);
            }
        }

        [Fact]
        public void NearSquareStrip_WhereCutCoversLess_IsDropped()
        {
            // Area = 1.05, sqrt(area) = 1.0247, long side = 1.05 / 1.0247 = 1.0247 > 1.0.
            // Splitting into two 0.525 x 1.0 pieces adds a padding gap along the cut, so coverage drops.
            DMesh3 rect = Strip(length: 1.05, width: 1.0, nx: 8, ny: 8);
            var atlas = new UVAtlasGenerator(rect) { Padding = 0.02 };
            Assert.True(atlas.Compute(), atlas.Error);

            Assert.Equal(1, atlas.ChartCount);
            Assert.Equal(0.0, atlas.SeamLength, 12);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
        }

        [Fact]
        public void LongStrip_ExplicitSingleChartConesOrUnpacked_DoesNotSplit()
        {
            DMesh3 strip = Strip(length: 20.0, width: 1.0, nx: 20, ny: 2);

            var single = new UVAtlasGenerator(strip) { Method = UVAtlasGenerator.Methods.SingleChart };
            Assert.True(single.Compute(), single.Error);
            Assert.Equal(1, single.ChartCount);

            var cones = new UVAtlasGenerator(strip) { Method = UVAtlasGenerator.Methods.Cones };
            Assert.True(cones.Compute(), cones.Error);
            Assert.Equal(1, cones.ChartCount);

            var unpacked = new UVAtlasGenerator(strip) { Pack = false };
            Assert.True(unpacked.Compute(), unpacked.Error);
            Assert.Equal(1, unpacked.ChartCount);

            var capped = new UVAtlasGenerator(strip) { MaxCharts = 1 };
            Assert.True(capped.Compute(), capped.Error);
            Assert.Equal(1, capped.ChartCount);
        }

        [Fact]
        public void LongStrip_IsDeterministicAndPowerOfTwoScaleInvariant()
        {
            DMesh3 strip = Strip(length: 18.0, width: 1.0, nx: 24, ny: 2, waveAmp: 1.2);
            var a = new UVAtlasGenerator(strip);
            var b = new UVAtlasGenerator(strip);
            Assert.True(a.Compute(), a.Error);
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(a.ChartCount, b.ChartCount);
            Assert.Equal(a.Coverage, b.Coverage);
            Assert.Equal(a.SeamLength, b.SeamLength);
            Assert.Equal(a.TriangleChart, b.TriangleChart);
            Assert.Equal(a.UV, b.UV);

            // Reusing the same generator instance produces identical bits.
            Assert.True(a.Compute(), a.Error);
            Assert.Equal(b.ChartCount, a.ChartCount);
            Assert.Equal(b.Coverage, a.Coverage);
            Assert.Equal(b.UV, a.UV);

            // Power-of-two scaling leaves the dimensionless long-side split and UVs identical.
            DMesh3 scaled = Scaled(strip, 1024.0);
            var c = new UVAtlasGenerator(scaled);
            Assert.True(c.Compute(), c.Error);
            Assert.Equal(a.ChartCount, c.ChartCount);
            Assert.Equal(a.Coverage, c.Coverage);
            Assert.Equal(a.SeamLength * 1024.0, c.SeamLength, 9);
            Assert.Equal(a.UV, c.UV);
        }
    }
}
