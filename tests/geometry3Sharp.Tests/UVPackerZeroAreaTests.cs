// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class UVPackerZeroAreaTests
    {
        // A 3-triangle chart with one strictly collinear (exact zero-area) vertical triangle sharing an edge
        // with two non-degenerate triangles shaped so ContMinBox2 rotates the chart by a non-90-degree angle.
        // Without catching s == 0 in UVPacker.roundingDefects, rounding turns the zero-area triangle negative
        // and overlapping its sibling (as on Thingi10K 84131.stl, chart 223).
        static bool FindAxisAlignedFlipCase(out DMesh3 mesh, out Vector2d[] uv, out int zeroTriId)
        {
            mesh = null; uv = null; zeroTriId = -1;
            double[] ys = { 0.37, 0.45, 0.61, 0.73, 0.89, 1.13, 1.231232 };
            double[] xs = { 0.08, 0.13, 0.19, 0.27, 0.34, 0.41 };
            double[] yTips = { 0.11, 0.23, 0.39, 0.57, 0.71, 0.93 };
            foreach (double y1 in ys)
            foreach (double y2 in ys) {
                if (y2 <= y1 + 0.1) continue;
                foreach (double x in xs)
                foreach (double yt in yTips) {
                    var m = new DMesh3();
                    // Collinear triangle on x = 0: (0,0), (0,y2), (0,y1) -> Orient2d == 0
                    int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
                    int v1 = m.AppendVertex(new Vector3d(0, y1, 0));
                    int v2 = m.AppendVertex(new Vector3d(0, y2, 0));
                    int v3 = m.AppendVertex(new Vector3d(x, yt, 0));
                    int v4 = m.AppendVertex(new Vector3d(x * 0.4, y2 + 0.17, 0));
                    int t0 = m.AppendTriangle(v0, v2, v1); // zero area, on x = 0
                    m.AppendTriangle(v0, v3, v2);
                    m.AppendTriangle(v2, v3, v4);
                    var uvs = new[] {
                        new Vector2d(-27.44880401, -0.42624640),
                        new Vector2d(-27.44880401, -0.42624640 + y1),
                        new Vector2d(-27.44880401, -0.42624640 + y2),
                        new Vector2d(-27.44880401 + x, -0.42624640 + yt),
                        new Vector2d(-27.44880401 + x * 0.4, -0.42624640 + y2 + 0.17)
                    };
                    if (ExactPredicates.Orient2d(uvs[v0], uvs[v2], uvs[v1]) != 0)
                        continue;
                    if (ExactPredicates.Orient2d(uvs[v0], uvs[v3], uvs[v2]) <= 0)
                        continue;
                    if (ExactPredicates.Orient2d(uvs[v2], uvs[v3], uvs[v4]) <= 0)
                        continue;
                    // Check whether ContMinBox2 rotates this chart so that the zero-area triangle turns negative.
                    var box = new ContMinBox2(uvs, 1e-10, QueryNumberType.QT_DOUBLE, false).MinBox;
                    Vector2d ax = box.Extent.y > box.Extent.x ? box.AxisY : box.AxisX;
                    ax = ax.Normalized;
                    if (ax.y == 0 && ax.x > 0) continue;
                    Vector2d Rot(Vector2d p) => new Vector2d(p.x * ax.x + p.y * ax.y, -p.x * ax.y + p.y * ax.x);
                    if (ExactPredicates.Orient2d(Rot(uvs[v0]), Rot(uvs[v2]), Rot(uvs[v1])) < 0) {
                        mesh = m; uv = uvs; zeroTriId = t0;
                        return true;
                    }
                }
            }
            return false;
        }

        [Fact]
        public void UVPacker_AxisAlignedZeroAreaTriangle_UnrotatesAndStaysOverlapFree()
        {
            Assert.True(FindAxisAlignedFlipCase(out DMesh3 mesh, out Vector2d[] uv, out int zeroTri), "setup failed to construct a rotating collinear case");
            Assert.Equal(0, ExactPredicates.Orient2d(uv[0], uv[2], uv[1]));

            var packer = new UVPacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            ParameterizationResult pr = packer.Compute();
            Assert.True(pr.Succeeded, pr.Error);
            Assert.Equal(1, packer.ZeroAreaInputTriangles);
            Assert.True(packer.UnrotatedCharts >= 1, $"expected unrotated chart, got {packer.UnrotatedCharts}");
            Assert.Equal(0, packer.RemainingDefects);

            UVOverlap ov = UVOverlap.Compute(mesh, pr.UV);
            Assert.Equal(0, ov.OverlappingPairs);
            Assert.Equal(0, ov.InvertedTriangles);
            Assert.Equal(0, ExactPredicates.Orient2d(pr.UV[0], pr.UV[2], pr.UV[1]));
            Assert.Equal(0, UVAtlasGenerator.CollapsedTriangles(mesh, ov));
            Assert.Equal(1, ov.DegenerateTriangles);
            Assert.Contains(zeroTri, ov.DegenerateTriangleIds);
        }

        [Fact]
        public void UVPacker_DiagonalZeroAreaTriangle_ReportsAndStaysClean()
        {
            // Construct a diagonal zero-area cap (p0, p2, p1) sharing edge (p0, p2) with a CCW triangle (p0, p3, p2)
            // so scaling rounds the collinear vertex slightly off the line.
            bool foundFlip = false;
            DMesh3 foundMesh = null;
            Vector2d[] foundUV = null;
            double foundPad = 0.005;
            for (int k = 1; k <= 40 && !foundFlip; ++k) {
                var m = new DMesh3();
                Vector2d p0 = new Vector2d(0, 0), p2 = new Vector2d(1.0, 2.0), p1 = new Vector2d(0.5, 1.0);
                Vector2d p3 = new Vector2d(1.7, 0.3 + 0.03 * k);
                // Check exact collinearity of (p0, p2, p1)
                if (ExactPredicates.Orient2d(p0, p2, p1) != 0) continue;
                int v0 = m.AppendVertex(new Vector3d(p0.x, p0.y, 0));
                int v1 = m.AppendVertex(new Vector3d(p1.x, p1.y, 0));
                int v2 = m.AppendVertex(new Vector3d(p2.x, p2.y, 0));
                int v3 = m.AppendVertex(new Vector3d(p3.x, p3.y, 0));
                m.AppendTriangle(v0, v2, v1); // zero area
                m.AppendTriangle(v0, v3, v2); // positive CCW
                // Second chart to force non-power-of-two scaling
                int b0 = m.AppendVertex(new Vector3d(10, 0, 0));
                int b1 = m.AppendVertex(new Vector3d(10 + 1.37 + 0.11 * k, 0, 0));
                int b2 = m.AppendVertex(new Vector3d(10, 1.19 + 0.07 * k, 0));
                m.AppendTriangle(b0, b1, b2);
                var uvs = new[] {
                    p0, p1, p2, p3,
                    new Vector2d(10, 0), new Vector2d(10 + 1.37 + 0.11 * k, 0), new Vector2d(10, 1.19 + 0.07 * k)
                };
                // Test with AllowRotation = false so we hit scaling+translation rounding directly.
                var probe = new UVPacker(m) { UV = uvs, Padding = 0.005, AllowRotation = false, ExactCheck = false };
                var prProbe = probe.Compute();
                if (prProbe.Succeeded && ExactPredicates.Orient2d(prProbe.UV[v0], prProbe.UV[v2], prProbe.UV[v1]) < 0) {
                    foundFlip = true;
                    foundMesh = m;
                    foundUV = uvs;
                }
            }
            Assert.True(foundFlip, "setup failed to trigger diagonal scaling flip");

            var packer = new UVPacker(foundMesh) { UV = foundUV, Padding = foundPad, AllowRotation = false };
            ParameterizationResult pr = packer.Compute();
            Assert.True(pr.Succeeded, pr.Error);
            Assert.Equal(1, packer.ZeroAreaInputTriangles);
            Assert.Equal(0, packer.RemainingDefects);
            UVOverlap ov = UVOverlap.Compute(foundMesh, pr.UV);
            Assert.Equal(0, ov.OverlappingPairs);
            Assert.Equal(0, ov.InvertedTriangles);
            Assert.Equal(0, UVAtlasGenerator.CollapsedTriangles(foundMesh, ov));
        }

        [Fact]
        public void UVPacker_PositiveAreaOverlapsAndInversions_AreNotLoosened()
        {
            // Two overlapping positive-area triangles and one inverted triangle in input UVs.
            var mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int v4 = mesh.AppendVertex(new Vector3d(1.0, 0.2, 0));
            int v5 = mesh.AppendVertex(new Vector3d(0.2, 1.0, 0));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v0, v4, v5); // shares v0 (same chart) and overlaps triangle 0
            // Third triangle connected to v0 so all share one chart, with clockwise (inverted) UVs
            int v6 = mesh.AppendVertex(new Vector3d(-1, 0, 0));
            int v7 = mesh.AppendVertex(new Vector3d(-1, 1, 0));
            mesh.AppendTriangle(v0, v6, v7);
            var uvs = new[] {
                new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0, 1),
                new Vector2d(1.0, 0.2), new Vector2d(0.2, 1.0),
                new Vector2d(-1, 0), new Vector2d(-1, 1)
            };
            // Verify input has positive area for triangles 0 and 1, negative for 2, and overlaps.
            Assert.True(ExactPredicates.Orient2d(uvs[v0], uvs[v1], uvs[v2]) > 0);
            Assert.True(ExactPredicates.Orient2d(uvs[v0], uvs[v4], uvs[v5]) > 0);
            Assert.True(ExactPredicates.Orient2d(uvs[v0], uvs[v6], uvs[v7]) < 0);

            var packer = new UVPacker(mesh) { UV = uvs, Padding = 0.005, AllowRotation = false };
            ParameterizationResult pr = packer.Compute();
            Assert.True(pr.Succeeded, pr.Error);
            Assert.Equal(0, packer.ZeroAreaInputTriangles);
            UVOverlap ov = UVOverlap.Compute(mesh, pr.UV);
            Assert.True(ov.OverlappingPairs >= 1);
            Assert.True(ov.InvertedTriangles >= 1);
        }

        [Fact]
        public void UVPacker_ExactCheckOff_ReportsZeroZeroAreaInputTriangles()
        {
            var mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            mesh.AppendVertex(new Vector3d(1, 0, 0));
            mesh.AppendVertex(new Vector3d(2, 0, 0));
            mesh.AppendTriangle(0, 1, 2);
            var uvs = new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0) };
            var packer = new UVPacker(mesh) { UV = uvs, ExactCheck = false };
            Assert.True(packer.Compute().Succeeded);
            Assert.Equal(0, packer.ZeroAreaInputTriangles);
        }

        [Fact]
        public void UVAtlasGenerator_ChartWithCollinearCap_SucceedsAndReportsZeroArea()
        {
            // A rotating chart with a collinear cap plus a stray collinear triangle (guaranteed point chart,
            // exact zero UV area entering UVPacker), run with Pack = true.
            Assert.True(FindAxisAlignedFlipCase(out DMesh3 m, out _, out _));
            int s0 = m.AppendVertex(new Vector3d(5, 0, 0));
            int s1 = m.AppendVertex(new Vector3d(6, 0, 0));
            int s2 = m.AppendVertex(new Vector3d(7, 0, 0));
            m.AppendTriangle(s0, s1, s2);
            var g1 = new UVAtlasGenerator(m) { Method = UVAtlasGenerator.Methods.Charts, Pack = true };
            var g2 = new UVAtlasGenerator(m) { Method = UVAtlasGenerator.Methods.Charts, Pack = true };
            Assert.True(g1.Compute(), g1.Error);
            Assert.True(g2.Compute(), g2.Error);
            Assert.Equal(UVAtlasStatus.Success, g1.Status);
            Assert.True(g1.ZeroAreaInputTriangles >= 1, $"expected >= 1 zero-area input tri, got {g1.ZeroAreaInputTriangles}");
            Assert.Equal(0, g1.Overlap.OverlappingPairs);
            Assert.Equal(0, g1.Overlap.InvertedTriangles);
            Assert.Equal(0, g1.CollapsedTriangleCount);
            Assert.Equal(g1.UV, g2.UV);
        }

        [Fact]
        public void UVOutlinePacker_SlantedZeroAreaCap_RepairsAndImprovesCoverage()
        {
            // L-shaped chart with an exact collinear zero-area cap on its slanted edge (0,0)-(1,2)
            // plus a small square that fits inside the concave notch. At the outline packer's final scale
            // the collinear cap rounds negative unless UVOutlinePacker runs UVPacker.repairRounding.
            var m = new DMesh3();
            Vector2d p0 = new Vector2d(0, 0), pm = new Vector2d(0.5, 1.0), p5 = new Vector2d(1.0, 2.0);
            Vector2d p4 = new Vector2d(1.25, 2.0), p3 = new Vector2d(0.75, 0.35), p1 = new Vector2d(2.03, 0), p2 = new Vector2d(2.03, 0.35);
            Assert.Equal(0, ExactPredicates.Orient2d(p0, p5, pm));
            int a0 = m.AppendVertex(new Vector3d(p0.x, p0.y, 0));
            int a1 = m.AppendVertex(new Vector3d(p1.x, p1.y, 0));
            int a2 = m.AppendVertex(new Vector3d(p2.x, p2.y, 0));
            int a3 = m.AppendVertex(new Vector3d(p3.x, p3.y, 0));
            int a4 = m.AppendVertex(new Vector3d(p4.x, p4.y, 0));
            int a5 = m.AppendVertex(new Vector3d(p5.x, p5.y, 0));
            int am = m.AppendVertex(new Vector3d(pm.x, pm.y, 0));
            m.AppendTriangle(a0, a1, a3);
            m.AppendTriangle(a1, a2, a3);
            m.AppendTriangle(a0, a3, a4);
            m.AppendTriangle(a0, a4, a5);
            m.AppendTriangle(a0, a5, am);
            double s = 0.65;
            int b0 = m.AppendVertex(new Vector3d(10, 0, 0));
            int b1 = m.AppendVertex(new Vector3d(10 + s, 0, 0));
            int b2 = m.AppendVertex(new Vector3d(10 + s, s, 0));
            int b3 = m.AppendVertex(new Vector3d(10, s, 0));
            m.AppendTriangle(b0, b1, b2);
            m.AppendTriangle(b0, b2, b3);
            var uvs = new[] { p0, p1, p2, p3, p4, p5, pm, new Vector2d(10, 0), new Vector2d(10 + s, 0), new Vector2d(10 + s, s), new Vector2d(10, s) };

            var baseline = new UVPacker(m) { UV = uvs, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            ParameterizationResult baseRes = baseline.Compute();
            Assert.True(baseRes.Succeeded, baseRes.Error);
            Assert.Equal(1, baseline.ZeroAreaInputTriangles);
            int repBefore = baseline.RepairedVertices;

            var outline = new UVOutlinePacker(m) { UV = uvs, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            ParameterizationResult outRes = outline.ComputeWithBaseline(baseline, baseRes, false);
            Assert.True(outRes.Succeeded, outRes.Error);
            Assert.False(outline.UsedFallback, outline.FallbackReason);
            Assert.True(outline.Coverage > baseline.Coverage);
            Assert.True(baseline.RepairedVertices > repBefore, "expected outline packer to invoke rounding repair");
            Assert.Equal(0, outline.FinalOverlap.OverlappingPairs);
            Assert.Equal(0, outline.FinalOverlap.InvertedTriangles);
            Assert.Equal(0, UVAtlasGenerator.CollapsedTriangles(m, outline.FinalOverlap));
        }

        [Fact]
        public void UVPacker_SingleZeroAreaTriangleWithoutPair_UnrotatesWhenRoundedNegative()
        {
            // M1: collinear triangle joined to a disjoint non-degenerate triangle only at v0,
            // so rounding negative produces 0 overlapping pairs and 1 inverted triangle.
            double y1 = 0.37, y2 = 0.61, x = 0.08;
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(0, y1, 0));
            int v2 = m.AppendVertex(new Vector3d(0, y2, 0));
            int v3 = m.AppendVertex(new Vector3d(x, -0.5, 0));
            int v4 = m.AppendVertex(new Vector3d(x + 0.5, -0.2, 0));
            m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v0, v3, v4);
            var uvs = new[] {
                new Vector2d(-27.44880401, -0.42624640),
                new Vector2d(-27.44880401, -0.42624640 + y1),
                new Vector2d(-27.44880401, -0.42624640 + y2),
                new Vector2d(-27.44880401 + x, -0.42624640 - 0.5),
                new Vector2d(-27.44880401 + x + 0.5, -0.42624640 - 0.2)
            };
            Assert.Equal(0, ExactPredicates.Orient2d(uvs[0], uvs[2], uvs[1]));

            var probe = new UVPacker(m) { UV = uvs, Padding = 0.005, ScaleChartsToSurfaceArea = true, ExactCheck = false };
            ParameterizationResult prProbe = probe.Compute();
            Assert.True(prProbe.Succeeded, prProbe.Error);
            Assert.True(ExactPredicates.Orient2d(prProbe.UV[0], prProbe.UV[2], prProbe.UV[1]) < 0);
            Assert.Equal(0, UVOverlap.Compute(m, prProbe.UV).OverlappingPairs);

            var packer = new UVPacker(m) { UV = uvs, Padding = 0.005, ScaleChartsToSurfaceArea = true, ExactCheck = true };
            ParameterizationResult pr = packer.Compute();
            Assert.True(pr.Succeeded, pr.Error);
            Assert.Equal(1, packer.ZeroAreaInputTriangles);
            Assert.True(packer.UnrotatedCharts >= 1);
            Assert.Equal(0, packer.RemainingDefects);
            Assert.Equal(0, UVOverlap.Compute(m, pr.UV).InvertedTriangles);
        }

        [Fact]
        public void UVPacker_And_UVAtlasGenerator_ReuseResetsZeroAreaInputTriangles()
        {
            // M4: UVPacker.ZeroAreaInputTriangles reset on reuse
            var dirty = new DMesh3();
            dirty.AppendVertex(new Vector3d(0, 0, 0));
            dirty.AppendVertex(new Vector3d(1, 0, 0));
            dirty.AppendVertex(new Vector3d(2, 0, 0));
            dirty.AppendTriangle(0, 1, 2);
            var dirtyUv = new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0) };

            var clean = new DMesh3();
            clean.AppendVertex(new Vector3d(0, 0, 0));
            clean.AppendVertex(new Vector3d(1, 0, 0));
            clean.AppendVertex(new Vector3d(0, 1, 0));
            clean.AppendTriangle(0, 1, 2);
            var cleanUv = new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0, 1) };

            var packer = new UVPacker(dirty) { UV = dirtyUv, Padding = 0.005 };
            Assert.True(packer.Compute().Succeeded);
            Assert.Equal(1, packer.ZeroAreaInputTriangles);
            packer.Mesh = clean;
            packer.UV = cleanUv;
            ParameterizationResult cleanRes = packer.Compute();
            Assert.True(cleanRes.Succeeded, cleanRes.Error);
            Assert.Equal(0, packer.ZeroAreaInputTriangles);
            var freshPacker = new UVPacker(clean) { UV = cleanUv, Padding = 0.005 };
            Assert.Equal(freshPacker.Compute().UV, cleanRes.UV);

            // M8: UVAtlasGenerator.ZeroAreaInputTriangles reset on reuse (including early failure)
            var gen = new UVAtlasGenerator(dirty) { Method = UVAtlasGenerator.Methods.Charts, Pack = true };
            Assert.True(gen.Compute(), gen.Error);
            Assert.Equal(1, gen.ZeroAreaInputTriangles);
            gen.Mesh = new DMesh3();
            Assert.False(gen.Compute());
            Assert.Equal(0, gen.ZeroAreaInputTriangles);
            gen.Mesh = clean;
            Assert.True(gen.Compute(), gen.Error);
            Assert.Equal(0, gen.ZeroAreaInputTriangles);
            var freshGen = new UVAtlasGenerator(clean) { Method = UVAtlasGenerator.Methods.Charts, Pack = true };
            Assert.True(freshGen.Compute(), freshGen.Error);
            Assert.Equal(freshGen.UV, gen.UV);
        }

        [Fact]
        public void UVAtlasGenerator_LongChartSplit_ForwardsZeroAreaInputTriangles()
        {
            // M5: flat L-strip (splits only in trySplitLongCharts) plus stray collinear triangle.
            int n = 10;
            var m = new DMesh3();
            for (int i = 0; i <= n; ++i) {
                m.AppendVertex(new Vector3d(i, 0, 0));
                m.AppendVertex(new Vector3d(i, 1, 0));
            }
            for (int i = 0; i < n; ++i) {
                int p0 = 2 * i, p1 = 2 * i + 1, p2 = 2 * i + 2, p3 = 2 * i + 3;
                m.AppendTriangle(p0, p2, p3);
                m.AppendTriangle(p0, p3, p1);
            }
            int bl = 2 * (n - 1) + 1, br = 2 * n + 1;
            for (int j = 1; j <= n; ++j) {
                int nl = m.AppendVertex(new Vector3d(n - 1, 1 + j, 0));
                int nr = m.AppendVertex(new Vector3d(n, 1 + j, 0));
                m.AppendTriangle(bl, br, nr);
                m.AppendTriangle(bl, nr, nl);
                bl = nl; br = nr;
            }
            int s0 = m.AppendVertex(new Vector3d(50, 0, 0));
            int s1 = m.AppendVertex(new Vector3d(51, 0, 0));
            int s2 = m.AppendVertex(new Vector3d(52, 0, 0));
            m.AppendTriangle(s0, s1, s2);

            var g = new UVAtlasGenerator(m) { Method = UVAtlasGenerator.Methods.Charts, Pack = true };
            Assert.True(g.Compute(), g.Error);
            Assert.True(g.ChartCount > 2, $"expected long-chart split to increase charts above 2, got {g.ChartCount}");
            Assert.Equal(1, g.ZeroAreaInputTriangles);
            Assert.Equal(0, g.Overlap.OverlappingPairs);
            Assert.Equal(0, g.Overlap.InvertedTriangles);
        }

        [Fact]
        public void UVAtlasGenerator_UnpackedAndTake_PreserveZeroAreaInputTriangles()
        {
            // M6: Pack = false branch reports zero-area triangles (Overlap.DegenerateTriangles - CollapsedTriangleCount).
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0));
            m.AppendVertex(new Vector3d(1, 0, 0));
            m.AppendVertex(new Vector3d(2, 0, 0));
            m.AppendTriangle(0, 1, 2);
            var unpacked = new UVAtlasGenerator(m) { Pack = false };
            Assert.True(unpacked.Compute(), unpacked.Error);
            Assert.Equal(1, unpacked.Overlap.DegenerateTriangles);
            Assert.Equal(0, unpacked.CollapsedTriangleCount);
            Assert.Equal(1, unpacked.ZeroAreaInputTriangles);

            // M7: take() copies ZeroAreaInputTriangles when adopting another generator's result.
            var dst = new UVAtlasGenerator(m) { ZeroAreaInputTriangles = 0 };
            var src = new UVAtlasGenerator(m) { ZeroAreaInputTriangles = 3 };
            dst.take(src);
            Assert.Equal(3, dst.ZeroAreaInputTriangles);
        }

        [Fact]
        public void UVAtlasGenerator_ZeroAreaChart_IsInvariantOverExactSimilarities()
        {
            Assert.True(FindAxisAlignedFlipCase(out DMesh3 m, out _, out _));
            int s0 = m.AppendVertex(new Vector3d(5, 0, 0));
            int s1 = m.AppendVertex(new Vector3d(6, 0, 0));
            int s2 = m.AppendVertex(new Vector3d(7, 0, 0));
            m.AppendTriangle(s0, s1, s2);
            var baseGen = new UVAtlasGenerator(m) { Method = UVAtlasGenerator.Methods.Charts, Pack = true };
            Assert.True(baseGen.Compute(), baseGen.Error);
            foreach (var sim in System.Linq.Enumerable.Where(Similarity.All(), x => x.IsExact)) {
                var g = new UVAtlasGenerator(Invariance.Transformed(m, sim)) { Method = UVAtlasGenerator.Methods.Charts, Pack = true };
                Assert.True(g.Compute(), g.Error);
                Assert.Equal(baseGen.ZeroAreaInputTriangles, g.ZeroAreaInputTriangles);
                Assert.Equal(baseGen.UV, g.UV);
            }
        }
    }
}
