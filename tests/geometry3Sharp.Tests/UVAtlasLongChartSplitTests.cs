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

        static DMesh3 HalfFlatHalfBumpedStrip(double length, double width, int nx, int ny, double bumpHeight)
        {
            var mesh = new DMesh3();
            for (int i = 0; i <= nx; ++i) {
                double x = length * i / nx;
                for (int j = 0; j <= ny; ++j) {
                    double y = width * j / ny;
                    double z = 0;
                    if (i >= nx / 2) {
                        double u = (i - nx / 2.0) / (nx / 2.0);
                        double v = j / (double)ny;
                        z = bumpHeight * Math.Sin(Math.PI * u) * Math.Sin(Math.PI * v);
                    }
                    mesh.AppendVertex(new Vector3d(x, y, z));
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

        static void AppendTranslated(DMesh3 dst, DMesh3 src, Vector3d shift)
        {
            var map = new Dictionary<int, int>(src.VertexCount);
            foreach (int vid in src.VertexIndices())
                map[vid] = dst.AppendVertex(src.GetVertex(vid) + shift);
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                dst.AppendTriangle(map[t.a], map[t.b], map[t.c]);
            }
        }

        [Fact]
        public void LongStrip_DistortionLimitGuard_SkipsBadChartWithoutBlockingCleanStrip()
        {
            // Left half is flat (conformal ~1.0); right half is strongly bumped (higher conformal distortion).
            // With bumpHeight=1.5, whole mean conformal is ~1.037 while the bumped half is ~1.052.
            // Setting MaxConformalDistortion to wholeMean + 0.005 makes splitting push the bumped half over
            // the limit (deltaOver > 0). The clean second strip must still be split.
            DMesh3 mixed = HalfFlatHalfBumpedStrip(length: 20.0, width: 1.0, nx: 24, ny: 4, bumpHeight: 1.5);
            var single = new UVAtlasGenerator(mixed) { Method = UVAtlasGenerator.Methods.SingleChart };
            Assert.True(single.Compute(), single.Error);
            double wholeMean = single.Charts[0].Distortion.MeanConformal;
            Assert.True(wholeMean > 1.02, $"expected bumped strip mean conformal > 1.02, got {wholeMean}");

            double limit = wholeMean + 0.005;
            var solo = new UVAtlasGenerator(mixed) { MaxConformalDistortion = limit };
            Assert.True(solo.Compute(), solo.Error);
            Assert.Equal(UVAtlasStatus.Success, solo.Status);
            Assert.Equal(0, solo.ChartsOverLimit);
            Assert.Equal(1, solo.ChartCount);

            // Place a longer clean flat strip alongside: the mixed strip must be skipped without blocking it.
            var both = new DMesh3();
            AppendTranslated(both, mixed, Vector3d.Zero);
            AppendTranslated(both, Strip(length: 40.0, width: 1.0, nx: 40, ny: 2), new Vector3d(0, 5.0, 0));
            var atlas = new UVAtlasGenerator(both) { MaxConformalDistortion = limit };
            Assert.True(atlas.Compute(), atlas.Error);
            Assert.Equal(UVAtlasStatus.Success, atlas.Status);
            Assert.Equal(0, atlas.ChartsOverLimit);
            Assert.True(atlas.ChartCount >= 3, $"expected clean strip to split even when mixed strip is skipped, got {atlas.ChartCount} charts");
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
        }

        [Fact]
        public void LongStrip_ShortestPathCut_ProducesShortSmoothSeam()
        {
            DMesh3 strip = Strip(length: 20.0, width: 1.0, nx: 40, ny: 2, waveAmp: 0.35);
            var atlas = new UVAtlasGenerator(strip);
            Assert.True(atlas.Compute(), atlas.Error);
            Assert.True(atlas.ChartCount >= 2);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
            Assert.Equal(0, atlas.CollapsedTriangleCount);
            // Shortest edge-path cut across a unit-width strip adds ~1 unit of seam per cut, not a saw-tooth.
            double maxExpectedSeam = (atlas.ChartCount - 1) * 1.6;
            Assert.True(atlas.SeamLength <= maxExpectedSeam, $"expected smooth short seam <= {maxExpectedSeam:F3}, got {atlas.SeamLength:F3} for {atlas.ChartCount} charts");
        }

        [Fact]
        public void LongStrip_OverlapGate_DropsSplitWithCollapsedTriangles()
        {
            // Pinched diamond inside the left half (len=25.96, dy=1e-16, dz=1e-4) stays clean when packed
            // as one chart, yet collapses 2 non-degenerate triangles in UVPacker when split and repacked.
            // Removing the overlap/inversion/collapsed gate in trySplitLongCharts causes this test to fail.
            const double len = 25.96, y = 0.5, dy = 1e-16, dz = 1e-4;
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(len * 0.5, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(len * 0.5, 1, 0));
            int v3 = m.AppendVertex(new Vector3d(0, 1, 0));
            int a = m.AppendVertex(new Vector3d(0.2, y, 0));
            int b = m.AppendVertex(new Vector3d(0.5, y + dy, dz));
            int c = m.AppendVertex(new Vector3d(0.8, y, 0));
            int d = m.AppendVertex(new Vector3d(0.5, y + 2 * dy, 0));
            m.AppendTriangle(a, c, b);
            m.AppendTriangle(a, b, d);
            m.AppendTriangle(b, c, d);
            m.AppendTriangle(v0, v1, c);
            m.AppendTriangle(v0, c, a);
            m.AppendTriangle(v1, v2, c);
            m.AppendTriangle(v2, d, c);
            m.AppendTriangle(v2, v3, d);
            m.AppendTriangle(v3, a, d);
            m.AppendTriangle(v3, v0, a);
            int r1 = m.AppendVertex(new Vector3d(len, 0, 0));
            int r2 = m.AppendVertex(new Vector3d(len, 1, 0));
            m.AppendTriangle(v1, r1, r2);
            m.AppendTriangle(v1, r2, v2);

            var uv = new Vector2d[m.MaxVertexID];
            foreach (int vid in m.VertexIndices())
                uv[vid] = new Vector2d(m.GetVertex(vid).x, m.GetVertex(vid).y);

            var gen = new UVAtlasGenerator(m);
            int chartCount; double coverage; UVOverlap ov;
            bool accepted = gen.TrySplitChartForTest(m, uv, out chartCount, out coverage, out ov);
            Assert.False(accepted);
            Assert.Equal(1, chartCount);
            Assert.Equal(0, ov.OverlappingPairs);
            Assert.Equal(0, ov.InvertedTriangles);
            Assert.Equal(0, UVAtlasGenerator.CollapsedTriangles(m, ov));
        }
    }
}
