using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Procedural tests for <see cref="UVOutlinePacker"/> and its integration in <see cref="UVAtlasGenerator"/> (#4508).
    /// All test meshes are generated procedurally.
    /// </summary>
    public class UVOutlinePackerTests
    {
        static void AddQuad(DMesh3 mesh, List<Vector2d> uv, Vector2d p0, Vector2d p1, Vector2d p2, Vector2d p3, double z = 0)
        {
            int a = mesh.AppendVertex(new Vector3d(p0.x, p0.y, z));
            int b = mesh.AppendVertex(new Vector3d(p1.x, p1.y, z));
            int c = mesh.AppendVertex(new Vector3d(p2.x, p2.y, z));
            int d = mesh.AppendVertex(new Vector3d(p3.x, p3.y, z));
            uv.Add(p0); uv.Add(p1); uv.Add(p2); uv.Add(p3);
            mesh.AppendTriangle(a, b, c);
            mesh.AppendTriangle(a, c, d);
        }

        // Single connected flat square frame [0, outer]^2 with inner square hole [inset, outer - inset]^2.
        static void AddSquareFrameWithHole(DMesh3 mesh, List<Vector2d> uv, double outer, double inset, Vector2d offset, double z = 0)
        {
            double[] x = { 0, inset, outer - inset, outer };
            double[] y = { 0, inset, outer - inset, outer };
            int[,] vid = new int[4, 4];
            for (int iy = 0; iy < 4; ++iy) {
                for (int ix = 0; ix < 4; ++ix) {
                    if ((ix == 1 || ix == 2) && (iy == 1 || iy == 2)) {
                        // Inner corners are needed by the outer ring cells.
                    }
                    Vector2d p = new Vector2d(x[ix] + offset.x, y[iy] + offset.y);
                    vid[ix, iy] = mesh.AppendVertex(new Vector3d(p.x, p.y, z));
                    uv.Add(p);
                }
            }
            for (int iy = 0; iy < 3; ++iy) {
                for (int ix = 0; ix < 3; ++ix) {
                    if (ix == 1 && iy == 1) continue; // hole
                    int a = vid[ix, iy];
                    int b = vid[ix + 1, iy];
                    int c = vid[ix + 1, iy + 1];
                    int d = vid[ix, iy + 1];
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            }
        }

        // Connected L-shaped chart in the XY plane (leg length L, thickness t).
        static void AddLShape(DMesh3 mesh, List<Vector2d> uv, double length, double thickness, Vector2d offset, double z = 0)
        {
            int v0 = mesh.AppendVertex(new Vector3d(offset.x, offset.y, z));
            int v1 = mesh.AppendVertex(new Vector3d(offset.x + length, offset.y, z));
            int v2 = mesh.AppendVertex(new Vector3d(offset.x + length, offset.y + thickness, z));
            int v3 = mesh.AppendVertex(new Vector3d(offset.x + thickness, offset.y + thickness, z));
            int v4 = mesh.AppendVertex(new Vector3d(offset.x + thickness, offset.y + length, z));
            int v5 = mesh.AppendVertex(new Vector3d(offset.x, offset.y + length, z));
            uv.Add(new Vector2d(offset.x, offset.y));
            uv.Add(new Vector2d(offset.x + length, offset.y));
            uv.Add(new Vector2d(offset.x + length, offset.y + thickness));
            uv.Add(new Vector2d(offset.x + thickness, offset.y + thickness));
            uv.Add(new Vector2d(offset.x + thickness, offset.y + length));
            uv.Add(new Vector2d(offset.x, offset.y + length));
            // 4 CCW triangles covering the L-shape cleanly with shared interior vertices
            mesh.AppendTriangle(v0, v1, v3);
            mesh.AppendTriangle(v1, v2, v3);
            mesh.AppendTriangle(v0, v3, v4);
            mesh.AppendTriangle(v0, v4, v5);
        }

        static void AssertValidLayout(DMesh3 mesh, Vector2d[] uv, double reqPadding)
        {
            Assert.NotNull(uv);
            Assert.True(uv.Length >= mesh.MaxVertexID);
            foreach (int vid in mesh.VertexIndices()) {
                Vector2d p = uv[vid];
                Assert.True(MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y));
                Vector2f f = (Vector2f)p;
                Assert.True(MathUtil.IsFinite(f.x) && MathUtil.IsFinite(f.y));
                Assert.InRange(f.x, 0f, 1f);
                Assert.InRange(f.y, 0f, 1f);
            }
            UVOverlap ov = UVOverlap.Compute(mesh, uv);
            Assert.Equal(0, ov.OverlappingPairs);
            Assert.Equal(0, ov.InvertedTriangles);
            Assert.Equal(0, UVAtlasGenerator.CollapsedTriangles(mesh, ov));
            if (reqPadding > 0) {
                foreach (int vid in mesh.VertexIndices()) {
                    Vector2d p = uv[vid];
                    Assert.True(p.x >= reqPadding - 1e-9 && p.x <= 1.0 - reqPadding + 1e-9,
                        $"vertex {vid} x={p.x} violates border padding {reqPadding}");
                    Assert.True(p.y >= reqPadding - 1e-9 && p.y <= 1.0 - reqPadding + 1e-9,
                        $"vertex {vid} y={p.y} violates border padding {reqPadding}");
                }
            }
        }

        static Vector2d[] SnapshotUV(IList<Vector2d> uv)
        {
            var copy = new Vector2d[uv.Count];
            for (int i = 0; i < uv.Count; ++i) copy[i] = uv[i];
            return copy;
        }

        [Fact]
        public void ChartWithHole_TucksSmallChartInsideAndBeatsUVPacker()
        {
            var mesh = new DMesh3();
            var uv = new List<Vector2d>();
            AddSquareFrameWithHole(mesh, uv, outer: 10.0, inset: 1.5, offset: Vector2d.Zero, z: 0.0);
            AddQuad(mesh, uv, new Vector2d(20, 0), new Vector2d(24, 0), new Vector2d(24, 4), new Vector2d(20, 4), z: 2.0);
            Vector2d[] srcBefore = SnapshotUV(uv);

            var basePacker = new UVPacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            Assert.True(basePacker.Compute().Succeeded);

            var outPacker = new UVOutlinePacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            ParameterizationResult res = outPacker.Compute();
            Assert.True(res.Succeeded);
            Assert.False(outPacker.UsedFallback, outPacker.FallbackReason);
            Assert.True(outPacker.Coverage > basePacker.Coverage + 0.05,
                $"expected hole packing gain > 0.05, got base={basePacker.Coverage:F4} out={outPacker.Coverage:F4}");
            Assert.True(outPacker.MinBorderDistance >= 0.005 - 1e-12);
            Assert.True(outPacker.MinChartGap >= 0.005 - 1e-12);
            Assert.Equal(0, outPacker.FinalOverlap.OverlappingPairs);
            Assert.Equal(0, outPacker.FinalOverlap.InvertedTriangles);
            Assert.Equal(0, outPacker.CollapsedCount);
            AssertValidLayout(mesh, res.UV, 0.005);

            // Input UV must not be mutated.
            for (int i = 0; i < srcBefore.Length; ++i)
                Assert.Equal(srcBefore[i], uv[i]);
        }

        [Fact]
        public void InterlockingLShapes_RotateAndBeatUVPacker()
        {
            var mesh = new DMesh3();
            var uv = new List<Vector2d>();
            AddLShape(mesh, uv, length: 10.0, thickness: 1.5, offset: Vector2d.Zero, z: 0.0);
            AddLShape(mesh, uv, length: 10.0, thickness: 1.5, offset: new Vector2d(20.0, 0.0), z: 2.0);

            var basePacker = new UVPacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            Assert.True(basePacker.Compute().Succeeded);

            var outPacker = new UVOutlinePacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            ParameterizationResult res = outPacker.Compute();
            Assert.True(res.Succeeded);
            Assert.False(outPacker.UsedFallback, outPacker.FallbackReason);
            Assert.True(outPacker.Coverage > basePacker.Coverage + 0.05,
                $"expected L-shape interlocking gain > 0.05, got base={basePacker.Coverage:F4} out={outPacker.Coverage:F4}");
            Assert.True(outPacker.MinBorderDistance >= 0.005 - 1e-12);
            Assert.True(outPacker.MinChartGap >= 0.005 - 1e-12);
            AssertValidLayout(mesh, res.UV, 0.005);
        }

        [Fact]
        public void VeryThinCharts_StayValidWithExactPadding()
        {
            var mesh = new DMesh3();
            var uv = new List<Vector2d>();
            for (int i = 0; i < 6; ++i) {
                double y0 = i * 3.0;
                AddQuad(mesh, uv, new Vector2d(0, y0), new Vector2d(10.0, y0), new Vector2d(10.0, y0 + 0.2), new Vector2d(0, y0 + 0.2), z: i);
            }
            AddLShape(mesh, uv, length: 10.0, thickness: 0.25, offset: new Vector2d(20, 0), z: 10.0);

            var outPacker = new UVOutlinePacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            ParameterizationResult res = outPacker.Compute();
            Assert.True(res.Succeeded);
            AssertValidLayout(mesh, res.UV, 0.005);
            Assert.True(outPacker.AchievedPadding >= 0.005 - 1e-12);
        }

        [Fact]
        public void SingleChart_SkipsOutlineSearchImmediately()
        {
            var mesh = new DMesh3();
            var uv = new List<Vector2d>();
            AddLShape(mesh, uv, length: 10.0, thickness: 1.5, offset: Vector2d.Zero, z: 0.0);

            var basePacker = new UVPacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            ParameterizationResult baseRes = basePacker.Compute();
            Assert.True(baseRes.Succeeded);

            var outPacker = new UVOutlinePacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            ParameterizationResult res = outPacker.Compute();
            Assert.True(res.Succeeded);
            Assert.True(outPacker.UsedFallback);
            Assert.Equal("single chart", outPacker.FallbackReason);
            Assert.Equal(0, outPacker.BinarySearchSteps);
            Assert.Equal(basePacker.Coverage, outPacker.Coverage);
            Assert.Equal(baseRes.UV, res.UV);
        }

        [Fact]
        public void ScaleCappedChart_SkipsOutlineSearchImmediately()
        {
            var mesh = new DMesh3();
            var uv = new List<Vector2d>();
            // Extremely long thin strip forces UVPacker's longest side to 0.990 > 190/192 = 0.98958.
            AddQuad(mesh, uv, new Vector2d(0, 0), new Vector2d(100.0, 0), new Vector2d(100.0, 0.2), new Vector2d(0, 0.2), z: 0.0);
            AddQuad(mesh, uv, new Vector2d(0, 5), new Vector2d(2.0, 5), new Vector2d(2.0, 7.0), new Vector2d(0, 7.0), z: 1.0);

            var basePacker = new UVPacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            ParameterizationResult baseRes = basePacker.Compute();
            Assert.True(baseRes.Succeeded);

            var outPacker = new UVOutlinePacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            ParameterizationResult res = outPacker.Compute();
            Assert.True(res.Succeeded);
            Assert.True(outPacker.UsedFallback);
            Assert.Equal(0, outPacker.BinarySearchSteps);
            Assert.Equal(basePacker.Coverage, outPacker.Coverage);
            Assert.Equal(baseRes.UV, res.UV);
        }

        [Fact]
        public void ZeroPadding_DoesNotOverlapCharts()
        {
            var mesh = new DMesh3();
            var uv = new List<Vector2d>();
            AddLShape(mesh, uv, length: 10.0, thickness: 1.5, offset: Vector2d.Zero, z: 0.0);
            AddLShape(mesh, uv, length: 10.0, thickness: 1.5, offset: new Vector2d(20.0, 0.0), z: 2.0);

            var outPacker = new UVOutlinePacker(mesh) { UV = uv, Padding = 0.0, ScaleChartsToSurfaceArea = true };
            ParameterizationResult res = outPacker.Compute();
            Assert.True(res.Succeeded);
            AssertValidLayout(mesh, res.UV, 0.0);
            if (!outPacker.UsedFallback) {
                Assert.True(outPacker.MinBorderDistance >= -1e-12);
                Assert.True(outPacker.MinChartGap >= -1e-12);
            }
        }

        [Fact]
        public void NonUnitPadding_UsesGeneralDilationAndKeepsGap()
        {
            var mesh = new DMesh3();
            var uv = new List<Vector2d>();
            AddSquareFrameWithHole(mesh, uv, outer: 10.0, inset: 1.5, offset: Vector2d.Zero, z: 0.0);
            AddQuad(mesh, uv, new Vector2d(20, 0), new Vector2d(23.5, 0), new Vector2d(23.5, 3.5), new Vector2d(20, 3.5), z: 2.0);

            var outPacker = new UVOutlinePacker(mesh) { UV = uv, Padding = 0.01, ScaleChartsToSurfaceArea = true, GridResolution = 192 };
            ParameterizationResult res = outPacker.Compute();
            Assert.True(res.Succeeded);
            AssertValidLayout(mesh, res.UV, 0.01);
            Assert.True(outPacker.AchievedPadding >= 0.01 - 1e-12);
        }

        [Fact]
        public void ReuseAndDeterminism_IdenticalAcrossCallsAndResetsFields()
        {
            var mesh2 = new DMesh3();
            var uv2 = new List<Vector2d>();
            AddLShape(mesh2, uv2, length: 10.0, thickness: 1.5, offset: Vector2d.Zero, z: 0.0);
            AddLShape(mesh2, uv2, length: 10.0, thickness: 1.5, offset: new Vector2d(20.0, 0.0), z: 2.0);

            var packer = new UVOutlinePacker(mesh2) { UV = uv2, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            ParameterizationResult r1 = packer.Compute();
            double cov1 = packer.Coverage;
            double pad1 = packer.AchievedPadding;
            int steps1 = packer.BinarySearchSteps;
            int checks1 = packer.PlacementChecks;
            Vector2d[] uvCopy1 = SnapshotUV(r1.UV);

            ParameterizationResult r2 = packer.Compute();
            Assert.Equal(cov1, packer.Coverage);
            Assert.Equal(pad1, packer.AchievedPadding);
            Assert.Equal(steps1, packer.BinarySearchSteps);
            Assert.Equal(checks1, packer.PlacementChecks);
            Assert.Equal(uvCopy1, r2.UV);

            // Reusing the same instance for a single-chart mesh must reset previous run's fields.
            var singleMesh = new DMesh3();
            var singleUV = new List<Vector2d>();
            AddQuad(singleMesh, singleUV, new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4));
            packer.Mesh = singleMesh;
            packer.UV = singleUV;
            ParameterizationResult r3 = packer.Compute();
            Assert.True(r3.Succeeded);
            Assert.True(packer.UsedFallback);
            Assert.Equal(0, packer.BinarySearchSteps);
            Assert.Equal(0, packer.PlacementChecks);
            Assert.Equal(0.0, packer.ScaleUsed);
            Assert.Equal(0.0, packer.MinBorderDistance);
            Assert.Equal(0.0, packer.MinChartGap);
        }

        [Fact]
        public void UVAtlasGenerator_UsesOutlinePackerAndIsScaleInvariant()
        {
            var mesh = new DMesh3();
            var uvUnused = new List<Vector2d>();
            AddSquareFrameWithHole(mesh, uvUnused, outer: 10.0, inset: 1.5, offset: Vector2d.Zero, z: 0.0);
            AddQuad(mesh, uvUnused, new Vector2d(20, 0), new Vector2d(24, 0), new Vector2d(24, 4), new Vector2d(20, 4), z: 2.0);
            var meshScaled = new DMesh3(mesh);
            foreach (int vid in meshScaled.VertexIndices())
                meshScaled.SetVertex(vid, meshScaled.GetVertex(vid) * 1024.0);
            int vCountBefore = mesh.VertexCount;
            int tCountBefore = mesh.TriangleCount;

            var gen = new UVAtlasGenerator(mesh);
            Assert.True(gen.Compute(), gen.Error);
            Assert.Equal(vCountBefore, mesh.VertexCount);
            Assert.Equal(tCountBefore, mesh.TriangleCount);
            Assert.Equal(0, gen.Overlap.OverlappingPairs);
            Assert.Equal(0, gen.Overlap.InvertedTriangles);
            Assert.Equal(0, gen.CollapsedTriangleCount);
            Assert.False(gen.PaddingLowered);
            Assert.True(gen.AchievedPadding >= gen.Padding - 1e-9);
            AssertValidLayout(gen.AtlasMesh, gen.UV, gen.Padding);

            // Compare against plain UVPacker on the exact same flattened charts: coverage must improve.
            var rectOnly = new UVPacker(gen.AtlasMesh) { UV = gen.UV, Padding = gen.Padding, ScaleChartsToSurfaceArea = true };
            Assert.True(rectOnly.Compute().Succeeded);
            Assert.True(gen.Coverage >= rectOnly.Coverage,
                $"expected atlas coverage >= UVPacker, got atlas={gen.Coverage:F4} rect={rectOnly.Coverage:F4}");

            // Reuse on the same generator yields identical output.
            double covFirst = gen.Coverage;
            Vector2d[] uvFirst = SnapshotUV(gen.UV);
            Assert.True(gen.Compute(), gen.Error);
            Assert.Equal(covFirst, gen.Coverage);
            Assert.Equal(uvFirst, gen.UV);

            // Power-of-two scale invariance.
            var genScaled = new UVAtlasGenerator(meshScaled);
            Assert.True(genScaled.Compute(), genScaled.Error);
            Assert.Equal(covFirst, genScaled.Coverage);
            Assert.Equal(uvFirst, genScaled.UV);
        }
    }
}
