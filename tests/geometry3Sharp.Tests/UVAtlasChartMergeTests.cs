using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for deterministic neighbouring-chart merging inside UVAtlasGenerator (#4727).
    /// All test meshes are generated procedurally.
    /// </summary>
    public class UVAtlasChartMergeTests
    {
        static DMesh3 ClosedCylinder(int sectors, int stacks, double radius, double height)
        {
            var mesh = new DMesh3();
            for (int j = 0; j <= stacks; ++j) {
                double z = height * j / stacks;
                for (int i = 0; i < sectors; ++i) {
                    double a = 2.0 * Math.PI * i / sectors;
                    mesh.AppendVertex(new Vector3d(radius * Math.Cos(a), radius * Math.Sin(a), z));
                }
            }
            int botC = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int topC = mesh.AppendVertex(new Vector3d(0, 0, height));
            for (int j = 0; j < stacks; ++j) {
                int r0 = j * sectors;
                int r1 = (j + 1) * sectors;
                for (int i = 0; i < sectors; ++i) {
                    int ni = (i + 1) % sectors;
                    mesh.AppendTriangle(r0 + i, r0 + ni, r1 + ni);
                    mesh.AppendTriangle(r0 + i, r1 + ni, r1 + i);
                }
            }
            int topRow = stacks * sectors;
            for (int i = 0; i < sectors; ++i) {
                int ni = (i + 1) % sectors;
                mesh.AppendTriangle(botC, ni, i);
                mesh.AppendTriangle(topC, topRow + i, topRow + ni);
            }
            return mesh;
        }

        static DMesh3 SubdividedBox(double sx, double sy, double sz, int sub, bool normalizeToSphere = false)
        {
            var mesh = new DMesh3();
            int n = Math.Max(1, sub);
            var faces = new (Vector3d O, Vector3d U, Vector3d V)[] {
                (new Vector3d(-1, -1,  1), new Vector3d( 2,  0,  0), new Vector3d( 0,  2,  0)),
                (new Vector3d( 1, -1, -1), new Vector3d(-2,  0,  0), new Vector3d( 0,  2,  0)),
                (new Vector3d( 1, -1,  1), new Vector3d( 0,  0, -2), new Vector3d( 0,  2,  0)),
                (new Vector3d(-1, -1, -1), new Vector3d( 0,  0,  2), new Vector3d( 0,  2,  0)),
                (new Vector3d(-1,  1,  1), new Vector3d( 2,  0,  0), new Vector3d( 0,  0, -2)),
                (new Vector3d(-1, -1, -1), new Vector3d( 2,  0,  0), new Vector3d( 0,  0,  2)),
            };
            var vmap = new System.Collections.Generic.Dictionary<(long, long, long), int>();
            int GetV(Vector3d p)
            {
                var key = ((long)Math.Round(p.x * 1e6), (long)Math.Round(p.y * 1e6), (long)Math.Round(p.z * 1e6));
                int id;
                if (vmap.TryGetValue(key, out id)) return id;
                Vector3d q = normalizeToSphere ? p.Normalized : new Vector3d(0.5 * sx * p.x, 0.5 * sy * p.y, 0.5 * sz * p.z);
                id = mesh.AppendVertex(q);
                vmap[key] = id;
                return id;
            }
            foreach (var f in faces) {
                var grid = new int[n + 1, n + 1];
                for (int i = 0; i <= n; ++i)
                    for (int j = 0; j <= n; ++j)
                        grid[i, j] = GetV(f.O + f.U * ((double)i / n) + f.V * ((double)j / n));
                for (int i = 0; i < n; ++i)
                    for (int j = 0; j < n; ++j) {
                        mesh.AppendTriangle(grid[i, j], grid[i + 1, j], grid[i + 1, j + 1]);
                        mesh.AppendTriangle(grid[i, j], grid[i + 1, j + 1], grid[i, j + 1]);
                    }
            }
            return mesh;
        }

        static DMesh3 ScaledBox(double sx, double sy, double sz, int sub)
        {
            return SubdividedBox(sx, sy, sz, sub, false);
        }

        static DMesh3 StripWithStrayCollinear(int nx, int ny)
        {
            var mesh = new DMesh3();
            for (int i = 0; i <= nx; ++i) {
                for (int j = 0; j <= ny; ++j) {
                    double a = 0.9 * i / nx;
                    double b = 0.9 * j / ny;
                    double z = 0.15 * Math.Sin(Math.PI * i / nx);
                    mesh.AppendVertex(new Vector3d(a, b, z));
                }
            }
            int stride = ny + 1;
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    int v0 = i * stride + j;
                    int v1 = (i + 1) * stride + j;
                    int v2 = (i + 1) * stride + j + 1;
                    int v3 = i * stride + j + 1;
                    mesh.AppendTriangle(v0, v1, v2);
                    mesh.AppendTriangle(v0, v2, v3);
                }
            }
            // Add a stray collinear triangle sharing an edge with the first boundary edge.
            int p0 = 0;
            int p1 = stride;
            int pm = mesh.AppendVertex(0.5 * (mesh.GetVertex(p0) + mesh.GetVertex(p1)));
            mesh.AppendTriangle(p1, p0, pm);
            return mesh;
        }

        static DMesh3 FacetedIcoSphere(int subdivisions)
        {
            return SubdividedBox(2.0, 2.0, 2.0, subdivisions, true);
        }

        [Fact]
        public void ClosedCylinder_MergesChartsAndReducesSeamLength()
        {
            DMesh3 cyl = ClosedCylinder(24, 6, 1.0, 2.5);
            var unmerged = new UVAtlasGenerator(cyl) { Method = UVAtlasGenerator.Methods.Charts, UseChartMerge = false };
            var merged = new UVAtlasGenerator(cyl) { Method = UVAtlasGenerator.Methods.Charts };

            Assert.True(unmerged.Compute(), unmerged.Error);
            Assert.True(merged.Compute(), merged.Error);

            Assert.True(merged.MergedChartCount > 0, $"expected at least one merge, got {merged.MergedChartCount}");
            Assert.True(merged.ChartCount < unmerged.ChartCount, $"expected fewer charts: {merged.ChartCount} vs {unmerged.ChartCount}");
            Assert.True(merged.SeamLength < unmerged.SeamLength, $"expected shorter seams: {merged.SeamLength:F6} vs {unmerged.SeamLength:F6}");

            Assert.Equal(cyl.TriangleCount, merged.AtlasMesh.TriangleCount);
            Assert.True(merged.AtlasMesh.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(MeshDiscCut.IsDiscs(merged.AtlasMesh, out string why), why);
            Assert.Equal(0, merged.Overlap.OverlappingPairs);
            Assert.Equal(0, merged.Overlap.InvertedTriangles);
            Assert.Equal(0, merged.CollapsedTriangleCount);
            Assert.True(merged.Distortion.MeanConformal <= 1.05, $"mean conformal={merged.Distortion.MeanConformal:F6}");
            Assert.True(merged.Distortion.MeanAreaDistortion <= 0.10, $"mean area={merged.Distortion.MeanAreaDistortion:F6}");
        }

        [Fact]
        public void ChartMerge_IsBitIdenticalAcrossRepeatedRuns()
        {
            DMesh3 mesh = FacetedIcoSphere(5);
            var a = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 35 };
            var b = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 35 };

            Assert.True(a.Compute(), a.Error);
            Assert.True(b.Compute(), b.Error);
            Assert.True(a.MergedChartCount > 0);
            Assert.Equal(a.ChartCount, b.ChartCount);
            Assert.Equal(a.MergedChartCount, b.MergedChartCount);
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.SeamLength), BitConverter.DoubleToInt64Bits(b.SeamLength));
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.Coverage), BitConverter.DoubleToInt64Bits(b.Coverage));
            Assert.Equal(a.TriangleChart, b.TriangleChart);
            Assert.Equal(a.UV.Length, b.UV.Length);
            for (int i = 0; i < a.UV.Length; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.UV[i].x), BitConverter.DoubleToInt64Bits(b.UV[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.UV[i].y), BitConverter.DoubleToInt64Bits(b.UV[i].y));
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ChartMerge_UnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 baseMesh = ScaledBox(1.5, 1.0, 2.0, 3);
            DMesh3 mesh = Invariance.Transformed(baseMesh, s);

            var baseline = new UVAtlasGenerator(baseMesh) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 45 };
            var gen = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 45 };
            Assert.True(baseline.Compute(), baseline.Error);
            Assert.True(gen.Compute(), gen.Error);

            Assert.Equal(0, gen.Overlap.OverlappingPairs);
            Assert.Equal(0, gen.Overlap.InvertedTriangles);
            Assert.Equal(0, gen.CollapsedTriangleCount);
            Assert.True(MeshDiscCut.IsDiscs(gen.AtlasMesh, out string why), why);
            Assert.Equal(baseline.ChartCount, gen.ChartCount);
            Assert.Equal(baseline.MergedChartCount, gen.MergedChartCount);
            Assert.Equal(baseline.Coverage, gen.Coverage, 6);
            if (s.IsExact) {
                Assert.Equal(baseline.Coverage, gen.Coverage);
                Assert.Equal(baseline.UV, gen.UV);
            }
        }

        [Fact]
        public void ChartMerge_RespectsTightUserDistortionLimits()
        {
            DMesh3 sphere = FacetedIcoSphere(5);
            // User caps tighter than internal MergeMaxConformal (1.05) / MergeMaxArea (0.10) must clamp merging.
            var gen = new UVAtlasGenerator(sphere) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxNormalAngle = 35,
                MaxConformalDistortion = 1.005,
                MaxAreaDistortion = 0.005
            };
            Assert.True(gen.Compute(), gen.Error);
            Assert.Equal(UVAtlasStatus.Success, gen.Status);
            Assert.Equal(0, gen.Overlap.OverlappingPairs);
            Assert.Equal(0, gen.Overlap.InvertedTriangles);
            foreach (var info in gen.Charts) {
                if (info.Distortion != null && info.Distortion.Triangles > 0) {
                    Assert.True(info.Distortion.MeanConformal <= 1.005, $"chart meanC={info.Distortion.MeanConformal:F6}");
                    Assert.True(info.Distortion.MeanAreaDistortion <= 0.005, $"chart meanA={info.Distortion.MeanAreaDistortion:F6}");
                }
            }

            // Negative/impossible merge caps disable merging cleanly without error.
            var unmerged = new UVAtlasGenerator(sphere) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 35, UseChartMerge = false };
            var clampedOff = new UVAtlasGenerator(sphere) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 35, MergeMaxConformal = 0.9 };
            Assert.True(unmerged.Compute(), unmerged.Error);
            Assert.True(clampedOff.Compute(), clampedOff.Error);
            Assert.Equal(0, clampedOff.MergedChartCount);
            Assert.Equal(unmerged.ChartCount, clampedOff.ChartCount);
            Assert.Equal(BitConverter.DoubleToInt64Bits(unmerged.SeamLength), BitConverter.DoubleToInt64Bits(clampedOff.SeamLength));
        }

        [Fact]
        public void ChartMerge_DoesNotMergePointChartsOrBreakCollinearTriangles()
        {
            DMesh3 mesh = StripWithStrayCollinear(6, 6);
            var gen = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 20 };
            Assert.True(gen.Compute(), gen.Error);
            Assert.Equal(UVAtlasStatus.Success, gen.Status);
            Assert.Equal(0, gen.Overlap.OverlappingPairs);
            Assert.Equal(0, gen.Overlap.InvertedTriangles);
            Assert.Equal(0, gen.CollapsedTriangleCount);
            Assert.True(MeshDiscCut.IsDiscs(gen.AtlasMesh, out string why), why);
            Assert.Equal(mesh.TriangleCount, gen.AtlasMesh.TriangleCount);
        }

        [Fact]
        public void ChartMerge_LineageSkipMatchesCleanAtlasOnFacetedBox()
        {
            DMesh3 box = ScaledBox(2.0, 1.0, 3.0, 4);
            var unmerged = new UVAtlasGenerator(box) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 45, UseChartMerge = false };
            var merged = new UVAtlasGenerator(box) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 45 };

            Assert.True(unmerged.Compute(), unmerged.Error);
            Assert.True(merged.Compute(), merged.Error);
            Assert.True(merged.MergedChartCount > 0);
            Assert.True(merged.ChartCount < unmerged.ChartCount);
            Assert.True(merged.SeamLength < unmerged.SeamLength);
            Assert.True(MeshDiscCut.IsDiscs(merged.AtlasMesh, out string why), why);
            Assert.Equal(0, merged.Overlap.OverlappingPairs);
            Assert.Equal(0, merged.Overlap.InvertedTriangles);
            Assert.Equal(0, merged.CollapsedTriangleCount);
        }

        [Fact]
        public void ChartMerge_NeverIncreasesSeamLengthOnCurvedRing()
        {
            // Open ring/sleeve where merging two halves creates an internal disc cut; seam length must not worsen.
            DMesh3 mesh = new DMesh3();
            int sectors = 24, stacks = 3;
            for (int j = 0; j <= stacks; ++j) {
                double z = 0.4 * j / stacks;
                for (int i = 0; i < sectors; ++i) {
                    double a = 2.0 * Math.PI * i / sectors;
                    mesh.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), z));
                }
            }
            for (int j = 0; j < stacks; ++j) {
                int r0 = j * sectors, r1 = (j + 1) * sectors;
                for (int i = 0; i < sectors; ++i) {
                    int ni = (i + 1) % sectors;
                    mesh.AppendTriangle(r0 + i, r0 + ni, r1 + ni);
                    mesh.AppendTriangle(r0 + i, r1 + ni, r1 + i);
                }
            }
            var unmerged = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 45, UseChartMerge = false };
            var merged = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 45 };
            Assert.True(unmerged.Compute(), unmerged.Error);
            Assert.True(merged.Compute(), merged.Error);
            Assert.True(merged.SeamLength <= unmerged.SeamLength + 1e-12, $"seam increased: {merged.SeamLength:F6} vs {unmerged.SeamLength:F6}");
            Assert.Equal(0, merged.Overlap.OverlappingPairs);
            Assert.Equal(0, merged.Overlap.InvertedTriangles);
            Assert.True(MeshDiscCut.IsDiscs(merged.AtlasMesh, out string why), why);
        }

        [Fact]
        public void ChartMerge_FloatGuardRejectsMergeCausingFloatRoundingDefects()
        {
            // Gently arched 3x3 patch with a thin sliver triangle (eps = 4e-8) in the middle quad.
            // Double UVs stay injective, but merging pushes the sliver across a float-rounding threshold.
            const double eps = 4e-8;
            DMesh3 mesh = new DMesh3();
            int nx = 3, ny = 3;
            var g = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j) {
                    double x = (double)i / nx, y = (double)j / ny;
                    double z = 0.35 * Math.Sin(Math.PI * x);
                    g[i, j] = mesh.AppendVertex(new Vector3d(x, y, z));
                }
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    if (i == 1 && j == 1) {
                        Vector3d p0 = mesh.GetVertex(g[1, 1]), p1 = mesh.GetVertex(g[2, 1]), p3 = mesh.GetVertex(g[1, 2]);
                        int vm = mesh.AppendVertex(0.5 * (p0 + p1) + eps * (p3 - p0).Normalized);
                        mesh.AppendTriangle(g[1, 1], g[2, 1], vm);
                        mesh.AppendTriangle(g[1, 1], vm, g[1, 2]);
                        mesh.AppendTriangle(g[2, 1], g[2, 2], vm);
                        mesh.AppendTriangle(vm, g[2, 2], g[1, 2]);
                    } else {
                        mesh.AppendTriangle(g[i, j], g[i + 1, j], g[i + 1, j + 1]);
                        mesh.AppendTriangle(g[i, j], g[i + 1, j + 1], g[i, j + 1]);
                    }
                }

            // Isolate the real-place float-rounding merge guard from the per-triangle distortion guard and flatMerge.
            var unguarded = new UVAtlasGenerator(mesh) {
                Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 15,
                UseTwoMapSelection = false, UseMergeTriDistortionGuard = false, UseMergeFloatGuard = false
            };
            var guarded = new UVAtlasGenerator(mesh) {
                Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 15,
                UseTwoMapSelection = false, UseMergeTriDistortionGuard = false, UseMergeFloatGuard = true
            };

            Assert.True(unguarded.Compute(), unguarded.Error);
            Assert.True(guarded.Compute(), guarded.Error);

            Assert.True(unguarded.FloatRoundingDefects > 0 || unguarded.UnfoldedChartCount > 0,
                $"expected unguarded merge to introduce float defects (or trigger unfolding), got FRD={unguarded.FloatRoundingDefects}, unfold={unguarded.UnfoldedChartCount}");
            Assert.Equal(0, guarded.FloatRoundingDefects);
            Assert.Equal(0, guarded.UnfoldedChartCount);
            Assert.True(guarded.MergedChartCount < unguarded.MergedChartCount);
            Assert.Equal(0, guarded.Overlap.OverlappingPairs);
            Assert.Equal(0, guarded.Overlap.InvertedTriangles);
            Assert.Equal(0, guarded.CollapsedTriangleCount);
            Assert.True(MeshDiscCut.IsDiscs(guarded.AtlasMesh, out string why), why);
        }

        [Fact]
        public void ChartMerge_FloatGuard_ReuseIsBitIdentical()
        {
            DMesh3 mesh = FacetedIcoSphere(5);
            var gen = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 35 };

            Assert.True(gen.Compute(), gen.Error);
            int charts1 = gen.ChartCount;
            int merged1 = gen.MergedChartCount;
            int frd1 = gen.FloatRoundingDefects;
            long seam1 = BitConverter.DoubleToInt64Bits(gen.SeamLength);
            long cov1 = BitConverter.DoubleToInt64Bits(gen.Coverage);
            var uv1 = (Vector2d[])gen.UV.Clone();

            Assert.True(gen.Compute(), gen.Error);
            Assert.Equal(charts1, gen.ChartCount);
            Assert.Equal(merged1, gen.MergedChartCount);
            Assert.Equal(frd1, gen.FloatRoundingDefects);
            Assert.Equal(seam1, BitConverter.DoubleToInt64Bits(gen.SeamLength));
            Assert.Equal(cov1, BitConverter.DoubleToInt64Bits(gen.Coverage));
            Assert.Equal(uv1.Length, gen.UV.Length);
            for (int i = 0; i < uv1.Length; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(uv1[i].x), BitConverter.DoubleToInt64Bits(gen.UV[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(uv1[i].y), BitConverter.DoubleToInt64Bits(gen.UV[i].y));
            }
        }

        [Fact]
        public void ChartMerge_FloatGuard_SerialMatchesParallel()
        {
            DMesh3 mesh = FacetedIcoSphere(5);
            var par = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 35 };
            Assert.True(par.Compute(), par.Error);

            var ser = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, MaxNormalAngle = 35 };
            gParallel.SerialOnThisThread = true;
            try { Assert.True(ser.Compute(), ser.Error); }
            finally { gParallel.SerialOnThisThread = false; }

            Assert.Equal(par.ChartCount, ser.ChartCount);
            Assert.Equal(par.MergedChartCount, ser.MergedChartCount);
            Assert.Equal(par.FloatRoundingDefects, ser.FloatRoundingDefects);
            Assert.Equal(BitConverter.DoubleToInt64Bits(par.SeamLength), BitConverter.DoubleToInt64Bits(ser.SeamLength));
            Assert.Equal(BitConverter.DoubleToInt64Bits(par.Coverage), BitConverter.DoubleToInt64Bits(ser.Coverage));
            Assert.Equal(par.UV.Length, ser.UV.Length);
            for (int i = 0; i < par.UV.Length; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(par.UV[i].x), BitConverter.DoubleToInt64Bits(ser.UV[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(par.UV[i].y), BitConverter.DoubleToInt64Bits(ser.UV[i].y));
            }
        }

        [Fact]
        public void ChartMerge_ScaleCapGuardPreventsAtlasCoverageCollapse()
        {
            // Disconnected 1x1x1 box plus a slender hinged 16-panel ribbon (1.0 x 0.05 panels, alternating 25 deg folds).
            // Merging the ribbon panels creates a long strip whose area-normalized length exceeds 1.25 * usableSide and
            // caps the scale of the entire atlas (lowering coverage well below the guarded layout).
            DMesh3 mesh = ScaledBox(1.0, 1.0, 1.0, 2);
            double panelLen = 1.0, panelW = 0.05, x = 3.0, z = 0.0;
            int prev0 = mesh.AppendVertex(new Vector3d(x, 0.0, z));
            int prev1 = mesh.AppendVertex(new Vector3d(x, panelW, z));
            for (int p = 0; p < 16; ++p) {
                double ang = (p % 2 == 0 ? 1.0 : -1.0) * 25.0 * Math.PI / 180.0;
                x += panelLen * Math.Cos(ang);
                z += panelLen * Math.Sin(ang);
                int next0 = mesh.AppendVertex(new Vector3d(x, 0.0, z));
                int next1 = mesh.AppendVertex(new Vector3d(x, panelW, z));
                mesh.AppendTriangle(prev0, next0, next1);
                mesh.AppendTriangle(prev0, next1, prev1);
                prev0 = next0;
                prev1 = next1;
            }

            var unguarded = new UVAtlasGenerator(mesh) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxNormalAngle = 20,
                UseMergeScaleGuard = false
            };
            var guarded = new UVAtlasGenerator(mesh) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxNormalAngle = 20,
                UseMergeScaleGuard = true
            };

            Assert.True(unguarded.Compute(), unguarded.Error);
            Assert.True(guarded.Compute(), guarded.Error);

            Assert.True(guarded.Coverage > unguarded.Coverage + 0.05,
                $"expected scale-cap guard to prevent coverage collapse: guarded={guarded.Coverage:F4} vs unguarded={unguarded.Coverage:F4}");
            Assert.Equal(0, guarded.Overlap.OverlappingPairs);
            Assert.Equal(0, guarded.Overlap.InvertedTriangles);
            Assert.Equal(0, guarded.CollapsedTriangleCount);
            Assert.True(MeshDiscCut.IsDiscs(guarded.AtlasMesh, out string why), why);
        }
    }
}
