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

            var genOff = new UVAtlasGenerator(mesh) { UseOutlinePacking = false };
            Assert.True(genOff.Compute(), genOff.Error);
            Assert.False(genOff.UsedOutlinePacking);

            var gen = new UVAtlasGenerator(mesh);
            Assert.True(gen.Compute(), gen.Error);
            Assert.True(gen.UsedOutlinePacking);
            Assert.Equal(vCountBefore, mesh.VertexCount);
            Assert.Equal(tCountBefore, mesh.TriangleCount);
            Assert.Equal(0, gen.Overlap.OverlappingPairs);
            Assert.Equal(0, gen.Overlap.InvertedTriangles);
            Assert.Equal(0, gen.CollapsedTriangleCount);
            Assert.False(gen.PaddingLowered);
            Assert.True(gen.AchievedPadding >= gen.Padding - 1e-9);
            AssertValidLayout(gen.AtlasMesh, gen.UV, gen.Padding);

            // Coverage must strictly beat the same generator run with UseOutlinePacking = false.
            Assert.True(gen.Coverage > genOff.Coverage,
                $"expected outline atlas coverage > UseOutlinePacking=false, got on={gen.Coverage:F6} off={genOff.Coverage:F6}");

            // Reuse on the same generator yields identical output.
            double covFirst = gen.Coverage;
            Vector2d[] uvFirst = SnapshotUV(gen.UV);
            Assert.True(gen.Compute(), gen.Error);
            Assert.True(gen.UsedOutlinePacking);
            Assert.Equal(covFirst, gen.Coverage);
            Assert.Equal(uvFirst, gen.UV);

            // Power-of-two scale invariance.
            var genScaled = new UVAtlasGenerator(meshScaled);
            Assert.True(genScaled.Compute(), genScaled.Error);
            Assert.True(genScaled.UsedOutlinePacking);
            Assert.Equal(covFirst, genScaled.Coverage);
            Assert.Equal(uvFirst, genScaled.UV);
        }

        static void AddCellShape(DMesh3 mesh, List<Vector2d> uv, bool[,] occ, double cell, double z)
        {
            int W = occ.GetLength(0), H = occ.GetLength(1);
            int[,] vid = new int[W + 1, H + 1];
            for (int ix = 0; ix <= W; ++ix)
                for (int iy = 0; iy <= H; ++iy)
                    vid[ix, iy] = -1;
            int V(int ix, int iy)
            {
                if (vid[ix, iy] < 0) {
                    var p = new Vector2d(ix * cell, iy * cell);
                    vid[ix, iy] = mesh.AppendVertex(new Vector3d(p.x, p.y, z));
                    uv.Add(p);
                }
                return vid[ix, iy];
            }
            for (int ix = 0; ix < W; ++ix)
                for (int iy = 0; iy < H; ++iy)
                    if (occ[ix, iy]) {
                        int a = V(ix, iy), b = V(ix + 1, iy), c = V(ix + 1, iy + 1), d = V(ix, iy + 1);
                        mesh.AppendTriangle(a, b, c);
                        mesh.AppendTriangle(a, c, d);
                    }
        }

        static void AddPolyChart(DMesh3 mesh, List<Vector2d> uv, Vector2d[] outer, Vector2d[] inner, double z)
        {
            int n = outer.Length;
            var ov = new int[n];
            for (int i = 0; i < n; ++i) {
                ov[i] = mesh.AppendVertex(new Vector3d(outer[i].x, outer[i].y, z));
                uv.Add(outer[i]);
            }
            if (inner == null) {
                for (int i = 1; i + 1 < n; ++i)
                    mesh.AppendTriangle(ov[0], ov[i], ov[i + 1]);
            } else {
                var iv = new int[n];
                for (int i = 0; i < n; ++i) {
                    iv[i] = mesh.AppendVertex(new Vector3d(inner[i].x, inner[i].y, z));
                    uv.Add(inner[i]);
                }
                for (int i = 0; i < n; ++i) {
                    int j = (i + 1) % n;
                    mesh.AppendTriangle(ov[i], ov[j], iv[j]);
                    mesh.AppendTriangle(ov[i], iv[j], iv[i]);
                }
            }
        }

        static (DMesh3 Mesh, List<Vector2d> UV) MakeRandomScene(int seed)
        {
            var rng = new Random(seed);
            var m = new DMesh3();
            var uv = new List<Vector2d>();
            int n = rng.Next(2, 9);
            for (int i = 0; i < n; ++i) {
                int kind = rng.Next(5);
                double ang = rng.NextDouble() * Math.PI * 2.0;
                Vector2d off = new Vector2d(i * 30.0, 0);
                double z = i * 5.0;
                if (kind == 0) {
                    double ro = 2.0 + rng.NextDouble() * 8.0;
                    double ri = ro * (0.3 + rng.NextDouble() * 0.55);
                    int segs = 8 + rng.Next(8);
                    var outer = new Vector2d[segs];
                    var inner = new Vector2d[segs];
                    for (int k = 0; k < segs; ++k) {
                        double a = 2.0 * Math.PI * k / segs;
                        outer[k] = new Vector2d(off.x + ro * Math.Cos(a), off.y + ro * Math.Sin(a));
                        inner[k] = new Vector2d(off.x + ri * Math.Cos(a), off.y + ri * Math.Sin(a));
                    }
                    AddPolyChart(m, uv, outer, inner, z);
                } else if (kind == 1) {
                    double ro = 2.0 + rng.NextDouble() * 8.0;
                    double ri = ro * (0.3 + rng.NextDouble() * 0.55);
                    double a1 = 0.6 + rng.NextDouble() * 4.5;
                    int segs = 6 + rng.Next(8);
                    var ov = new int[segs + 1];
                    var iv = new int[segs + 1];
                    for (int k = 0; k <= segs; ++k) {
                        double a = ang + a1 * k / segs;
                        var po = new Vector2d(off.x + ro * Math.Cos(a), off.y + ro * Math.Sin(a));
                        var pi = new Vector2d(off.x + ri * Math.Cos(a), off.y + ri * Math.Sin(a));
                        ov[k] = m.AppendVertex(new Vector3d(po.x, po.y, z)); uv.Add(po);
                        iv[k] = m.AppendVertex(new Vector3d(pi.x, pi.y, z)); uv.Add(pi);
                    }
                    for (int k = 0; k < segs; ++k) {
                        m.AppendTriangle(ov[k], ov[k + 1], iv[k + 1]);
                        m.AppendTriangle(ov[k], iv[k + 1], iv[k]);
                    }
                } else if (kind == 2) {
                    double w = 3.0 + rng.NextDouble() * 12.0;
                    double h = 0.05 + rng.NextDouble() * 0.4;
                    double c = Math.Cos(ang), s = Math.Sin(ang);
                    Vector2d R(double x, double y) => new Vector2d(off.x + x * c - y * s, off.y + x * s + y * c);
                    AddPolyChart(m, uv, new[] { R(0, 0), R(w, 0), R(w, h), R(0, h) }, null, z);
                } else if (kind == 3) {
                    double w = 0.5 + rng.NextDouble() * 6.0;
                    double h = 0.5 + rng.NextDouble() * 6.0;
                    double c = Math.Cos(ang), s = Math.Sin(ang);
                    Vector2d R(double x, double y) => new Vector2d(off.x + x * c - y * s, off.y + x * s + y * c);
                    AddPolyChart(m, uv, new[] { R(0, 0), R(w, 0), R(w, h), R(0, h) }, null, z);
                } else {
                    double len = 2.0 + rng.NextDouble() * 8.0;
                    double th = len * (0.1 + rng.NextDouble() * 0.35);
                    double c = Math.Cos(ang), s = Math.Sin(ang);
                    Vector2d R(double x, double y) => new Vector2d(off.x + x * c - y * s, off.y + x * s + y * c);
                    var pts = new[] { R(0, 0), R(len, 0), R(len, th), R(th, th), R(th, len), R(0, len) };
                    int[] v = new int[6];
                    for (int k = 0; k < 6; ++k) { v[k] = m.AppendVertex(new Vector3d(pts[k].x, pts[k].y, z)); uv.Add(pts[k]); }
                    m.AppendTriangle(v[0], v[1], v[3]);
                    m.AppendTriangle(v[1], v[2], v[3]);
                    m.AppendTriangle(v[0], v[3], v[4]);
                    m.AppendTriangle(v[0], v[4], v[5]);
                }
            }
            return (m, uv);
        }

        [Fact]
        public void CoverageGuard_FallsBackWhenOutlineCoversLessThanUVPacker()
        {
            var (mesh, uv) = MakeRandomScene(seed: 9);
            var basePacker = new UVPacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            ParameterizationResult baseRes = basePacker.Compute();
            Assert.True(baseRes.Succeeded);

            var outPacker = new UVOutlinePacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            ParameterizationResult res = outPacker.Compute();
            Assert.True(res.Succeeded);
            Assert.True(outPacker.UsedFallback);
            Assert.StartsWith("outline coverage", outPacker.FallbackReason);
            Assert.Equal(basePacker.Coverage, outPacker.Coverage);
            Assert.Equal(baseRes.UV, res.UV);
        }

        [Fact]
        public void ExactOverlapGuard_FallsBackAtZeroPadding()
        {
            var (mesh, uv) = MakeRandomScene(seed: 94);
            var basePacker = new UVPacker(mesh) { UV = uv, Padding = 0.0, ScaleChartsToSurfaceArea = true };
            ParameterizationResult baseRes = basePacker.Compute();
            Assert.True(baseRes.Succeeded);

            var outPacker = new UVOutlinePacker(mesh) { UV = uv, Padding = 0.0, ScaleChartsToSurfaceArea = true };
            ParameterizationResult res = outPacker.Compute();
            Assert.True(res.Succeeded);
            Assert.True(outPacker.UsedFallback);
            Assert.StartsWith("exact check failed", outPacker.FallbackReason);
            Assert.Equal(baseRes.UV, res.UV);
            AssertValidLayout(mesh, res.UV, 0.0);
        }

        [Fact]
        public void StampDilatedUnit_CarriesBit0IntoLeftWordBit63()
        {
            Type packerType = typeof(UVOutlinePacker);
            Type maskType = packerType.GetNestedType("Mask", System.Reflection.BindingFlags.NonPublic);
            Type nzwType = packerType.GetNestedType("NonZeroWord", System.Reflection.BindingFlags.NonPublic);
            var stampMethod = packerType.GetMethod("StampDilatedUnit", System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);
            Assert.NotNull(stampMethod);

            object nzw = Activator.CreateInstance(nzwType);
            nzwType.GetField("Row").SetValue(nzw, 0);
            nzwType.GetField("Word").SetValue(nzw, 0);
            nzwType.GetField("Bits").SetValue(nzw, 1UL);
            Array nzwArr = Array.CreateInstance(nzwType, 1);
            nzwArr.SetValue(nzw, 0);

            object mask = Activator.CreateInstance(maskType);
            maskType.GetField("W").SetValue(mask, 1);
            maskType.GetField("H").SetValue(mask, 1);
            maskType.GetField("WordsPerRow").SetValue(mask, 1);
            maskType.GetField("NonZero").SetValue(mask, nzwArr);

            const int G = 192;
            const int atlasWords = 3;
            var atlas = new ulong[G * atlasWords];
            // Placing bit 0 at ox=64 (word 1, shift 0) must dilate left into word 0 bit 63 (column 63) across rows 9..11.
            stampMethod.Invoke(null, new object[] { atlas, atlasWords, G, mask, 64, 10 });
            for (int y = 9; y <= 11; ++y) {
                Assert.Equal(1UL << 63, atlas[y * atlasWords + 0]);
                Assert.Equal(3UL, atlas[y * atlasWords + 1]);
                Assert.Equal(0UL, atlas[y * atlasWords + 2]);
            }
            Assert.Equal(0UL, atlas[8 * atlasWords + 0]);
            Assert.Equal(0UL, atlas[12 * atlasWords + 0]);
        }

        [Fact]
        public void Proper90DegreeRotation_IsNotMirroredAndPacksChiralPocket()
        {
            Type packerType = typeof(UVOutlinePacker);
            Type maskType = packerType.GetNestedType("Mask", System.Reflection.BindingFlags.NonPublic);
            var finalizeMethod = packerType.GetMethod("FinalizeMask", System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);
            var rotateMethod = packerType.GetMethod("RotateMask", System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);
            Assert.NotNull(finalizeMethod);
            Assert.NotNull(rotateMethod);

            // Pixel (2, 0) in a 3x2 mask rotates under proper 90 deg CCW (x, y) -> (H - 1 - y, x) to (1, 2) in 2x3.
            object src = finalizeMethod.Invoke(null, new object[] { 3, 2, 1, new ulong[] { 1UL << 2, 0UL } });
            object rot1 = rotateMethod.Invoke(null, new object[] { src, 1 });
            Assert.Equal(2, (int)maskType.GetField("W").GetValue(rot1));
            Assert.Equal(3, (int)maskType.GetField("H").GetValue(rot1));
            ulong[] rData = (ulong[])maskType.GetField("Data").GetValue(rot1);
            Assert.Equal(0UL, rData[0]);
            Assert.Equal(0UL, rData[1]);
            Assert.Equal(2UL, rData[2]);

            // Tight chiral pocket shaped around rot=1 CCW of an asymmetric F-like chart.
            bool[,] occF = new bool[10, 6];
            for (int y = 0; y < 6; ++y) { occF[0, y] = true; occF[1, y] = true; }
            for (int x = 0; x < 10; ++x) { occF[x, 4] = true; occF[x, 5] = true; }
            for (int x = 4; x < 6; ++x) { occF[x, 2] = true; occF[x, 3] = true; }
            bool[,] frame = new bool[24, 24];
            for (int x = 0; x < 24; ++x)
                for (int y = 0; y < 24; ++y)
                    frame[x, y] = true;
            for (int x = 0; x < 10; ++x)
                for (int y = 0; y < 6; ++y)
                    if (occF[x, y])
                        frame[9 + (5 - y), 7 + x] = false;

            var mesh = new DMesh3();
            var uv = new List<Vector2d>();
            AddCellShape(mesh, uv, frame, 1.0, 0.0);
            int startV = mesh.VertexCount;
            AddCellShape(mesh, uv, occF, 0.7, 5.0);
            for (int i = startV; i < uv.Count; ++i)
                uv[i] += new Vector2d(50, 0);

            var basePacker = new UVPacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true };
            Assert.True(basePacker.Compute().Succeeded);

            var outPacker = new UVOutlinePacker(mesh) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true, AllowFourRotations = true };
            ParameterizationResult res = outPacker.Compute();
            Assert.True(res.Succeeded);
            Assert.False(outPacker.UsedFallback, outPacker.FallbackReason);
            Assert.True(outPacker.Coverage > basePacker.Coverage + 0.05);
            AssertValidLayout(mesh, res.UV, 0.005);
        }

        [Fact]
        public void InputTriangleChart_TooShort_ThrowsArgumentException()
        {
            var mesh = new DMesh3();
            var uv = new List<Vector2d>();
            AddQuad(mesh, uv, new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4), z: 0.0);
            AddQuad(mesh, uv, new Vector2d(10, 0), new Vector2d(14, 0), new Vector2d(14, 4), new Vector2d(10, 4), z: 2.0);
            var outPacker = new UVOutlinePacker(mesh) {
                UV = uv,
                Padding = 0.005,
                InputTriangleChart = new int[mesh.MaxTriangleID - 1]
            };
            Assert.Throws<ArgumentException>(() => outPacker.Compute());
        }

        [Fact]
        public void LoweredBaselinePadding_IsPreservedOnFallback()
        {
            var mesh = new DMesh3();
            var uv = new List<Vector2d>();
            for (int i = 0; i < 10; ++i)
                AddQuad(mesh, uv, new Vector2d(i * 5, 0), new Vector2d(i * 5 + 1, 0), new Vector2d(i * 5 + 1, 1), new Vector2d(i * 5, 1), z: i);

            var gen = new UVAtlasGenerator(mesh) { Padding = 0.20 };
            Assert.True(gen.Compute(), gen.Error);
            Assert.False(gen.UsedOutlinePacking);
            Assert.True(gen.PaddingLowered);
            Assert.True(gen.AchievedPadding > 0 && gen.AchievedPadding < 0.20);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void UVAtlasGenerator_OutlinePacking_UnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            var mesh = new DMesh3();
            var uvUnused = new List<Vector2d>();
            AddSquareFrameWithHole(mesh, uvUnused, outer: 10.0, inset: 1.5, offset: Vector2d.Zero, z: 0.0);
            AddQuad(mesh, uvUnused, new Vector2d(20, 0), new Vector2d(24, 0), new Vector2d(24, 4), new Vector2d(20, 4), z: 2.0);

            var gen = new UVAtlasGenerator(Invariance.Transformed(mesh, s));
            Assert.True(gen.Compute(), $"{s.Name}: {gen.Error}");
            Assert.True(gen.UsedOutlinePacking, s.Name);
            Assert.False(gen.PaddingLowered, s.Name);
            Assert.True(gen.AchievedPadding >= gen.Padding - 1e-9, s.Name);
            AssertValidLayout(gen.AtlasMesh, gen.UV, gen.Padding);

            if (s.IsExact) {
                var id = new UVAtlasGenerator(mesh);
                Assert.True(id.Compute(), id.Error);
                Assert.Equal(id.Coverage, gen.Coverage);
                Assert.Equal(id.AchievedPadding, gen.AchievedPadding);
                Assert.Equal(id.UV, gen.UV);
            }
        }
    }
}
