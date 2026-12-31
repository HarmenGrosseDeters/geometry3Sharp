// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class UVAtlasUnfoldFallbackTests
    {
        static DMesh3 ScaledBox(double sx, double sy, double sz, int sub = 4)
        {
            var m = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(sx, sy, sz)),
                EdgeVertices = sub + 1
            }.Generate().MakeDMesh();
            return m;
        }

        // Closed box with one triangle reversed (inconsistent winding) plus a separate clean box.
        static DMesh3 FlippedTriBoxPlusCleanBox()
        {
            DMesh3 bad = ScaledBox(1, 1, 1, 2);
            // Reverse one interior triangle so MeshDiscCut/flattener cannot cleanly cut the bad component as a manifold disc.
            Index3i f = bad.GetTriangle(0);
            bad.RemoveTriangle(0, false, false);
            bad.AppendTriangle(f.a, f.c, f.b);

            DMesh3 clean = ScaledBox(1, 1, 1, 2);
            foreach (int v in clean.VertexIndices())
                clean.SetVertex(v, clean.GetVertex(v) + new Vector3d(3.0, 0.0, 0.0));
            MeshEditor.Append(bad, clean);
            return bad;
        }

        // Cube with 4 zero-area poked cap triangles (in Charts mode, triggers stored-float rounding defects without repair).
        static DMesh3 CubeWithCaps(int n = 4)
        {
            DMesh3 cube = ScaledBox(1, 1, 1, n);
            foreach (int tid in new[] { 3, 20, 41, 77 }) {
                DMesh3.PokeTriangleInfo info;
                Assert.Equal(MeshResult.Ok, cube.PokeTriangle(tid, new Vector3d(0.5, 0.5, 0), out info));
            }
            return cube;
        }

        [Fact]
        public void ChartCannotBeCutOrFlattened_UnfoldsOnlyFailedChart_ReturnsValidMap()
        {
            // Force Chart segmentation with a tight budget so the flipped-triangle box hits the cut/flatten failure path,
            // while the disconnected clean box remains a separate normal component.
            DMesh3 mesh = FlippedTriBoxPlusCleanBox();
            // Add a pinched non-orientable strip of 3 faces joined with inconsistent winding to guarantee cut/flatten fallback.
            int a = mesh.AppendVertex(new Vector3d(-2, 0, 0));
            int b = mesh.AppendVertex(new Vector3d(-1, 0, 0));
            int c = mesh.AppendVertex(new Vector3d(-1, 1, 0));
            int d = mesh.AppendVertex(new Vector3d(-2, 1, 0));
            mesh.AppendTriangle(a, b, c);
            mesh.AppendTriangle(a, d, c); // reversed winding relative to (a,b,c) across edge (a,c)

            var atlas = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Auto };
            bool ok = atlas.Compute();
            Assert.True(ok, atlas.Status + ": " + atlas.Error);
            Assert.Equal(UVAtlasStatus.Success, atlas.Status);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
            Assert.Equal(0, atlas.CollapsedTriangleCount);
            Assert.Equal(0, atlas.StoredOverlap.OverlappingPairs);
            Assert.Equal(0, atlas.StoredOverlap.InvertedTriangles);
            Assert.Equal(0, atlas.FloatRoundingDefects);
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out string why), why);
            // The clean disconnected box component (x >= 2.5) must keep normal non-unfolded charts.
            int cleanCharts = 0;
            for (int at = 0; at < atlas.AtlasMesh.TriangleCount; ++at) {
                Index3i tri = atlas.AtlasMesh.GetTriangle(at);
                if (atlas.AtlasMesh.GetVertex(tri.a).x > 2.5) {
                    string m = atlas.Charts[atlas.TriangleChart[at]].Method;
                    if (m != "unfold" && m != "point")
                        cleanCharts++;
                }
            }
            Assert.True(cleanCharts > 0, "expected the clean box component to keep non-unfolded charts");
        }

        [Fact]
        public void ChartCannotBeFlattened_ScaleJumpStrip_UnfoldsOnlyFailedChart()
        {
            // Two-component mesh: a clean box plus a 36-triangle non-degenerate strip scaling from 1e-10
            // to 1e8 along one boundary loop. BFF, LSCM and SLIM all return SolverFailed and Tutte
            // collapses the tiny boundary edges in double precision (1e8 + 1e-10 == 1e8), so
            // makeInjective() returns null inside splitCharts (the exact same path hit by 0317/0358).
            // Pack = false guarantees assemble()'s packed-float repair cannot mask this path.
            DMesh3 mesh = ScaledBox(1, 1, 1, 2);
            double s = 1e-10;
            double ox = 10.0;
            int a = mesh.AppendVertex(new Vector3d(ox, 0, 0));
            int b = mesh.AppendVertex(new Vector3d(ox + s, 0, 0));
            for (int k = 0; k < 18; ++k) {
                double sNext = s * 10.0;
                int c = mesh.AppendVertex(new Vector3d(ox, sNext, 0));
                mesh.AppendTriangle(a, b, c);
                int d = mesh.AppendVertex(new Vector3d(ox + sNext, sNext, 0));
                mesh.AppendTriangle(b, d, c);
                a = c; b = d; s = sNext;
            }

            var atlas = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, MaxCharts = 2, Pack = false };
            atlas.Compute();
            Assert.NotEqual(UVAtlasStatus.Failed, atlas.Status);
            Assert.NotNull(atlas.AtlasMesh);
            Assert.True(atlas.UnfoldedChartCount > 0, $"expected UnfoldedChartCount > 0, got {atlas.UnfoldedChartCount} ({atlas.Status})");
            Assert.Contains(atlas.Charts, c => c.Method != "unfold");
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
            Assert.Equal(0, atlas.CollapsedTriangleCount);
            Assert.Equal(0, atlas.StoredOverlap.OverlappingPairs);
            Assert.Equal(0, atlas.StoredOverlap.InvertedTriangles);
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out string why), why);
        }

        [Fact]
        public void FloatRoundingDefect_RepairedToZeroDefects()
        {
            DMesh3 caps = CubeWithCaps(4);
            var atlas = new UVAtlasGenerator(caps) { Method = UVAtlasGenerator.Methods.Charts, MaxFloatRepairOutlineRatio = 2.0 };
            Assert.True(atlas.Compute(), atlas.Status + ": " + atlas.Error);
            Assert.Equal(UVAtlasStatus.Success, atlas.Status);
            Assert.Equal(0, atlas.FloatRoundingDefects);
            Assert.Equal(0, atlas.StoredOverlap.OverlappingPairs);
            Assert.Equal(0, atlas.StoredOverlap.InvertedTriangles);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
            Assert.True(atlas.UnfoldedChartCount > 0, "expected stored-float rounding repair to invoke greedy unfolding");
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out string why), why);
        }

        [Fact]
        public void UnfoldFallback_DeterministicAcrossRepeatsAndReuse()
        {
            DMesh3 caps = CubeWithCaps(4);
            DMesh3 clean = ScaledBox(1, 1, 1, 3);

            var gen = new UVAtlasGenerator(caps) { Method = UVAtlasGenerator.Methods.Charts, MaxFloatRepairOutlineRatio = 2.0 };
            Assert.True(gen.Compute(), gen.Error);
            Assert.True(gen.UnfoldedChartCount > 0);
            var uv1 = (Vector2d[])gen.UV.Clone();
            int ch1 = gen.ChartCount;
            int unf1 = gen.UnfoldedChartCount;

            // Second run on the same instance must give bit-identical UVs.
            Assert.True(gen.Compute(), gen.Error);
            Assert.Equal(ch1, gen.ChartCount);
            Assert.Equal(unf1, gen.UnfoldedChartCount);
            Assert.Equal(uv1.Length, gen.UV.Length);
            for (int i = 0; i < uv1.Length; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(uv1[i].x), BitConverter.DoubleToInt64Bits(gen.UV[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(uv1[i].y), BitConverter.DoubleToInt64Bits(gen.UV[i].y));
            }

            // Reusing the same instance for a clean mesh must reset UnfoldedChartCount to 0.
            var genClean = new UVAtlasGenerator(clean) { Method = UVAtlasGenerator.Methods.Auto };
            Assert.True(genClean.Compute(), genClean.Error);
            Assert.Equal(0, genClean.UnfoldedChartCount);
            Assert.Equal(0, genClean.FloatRoundingDefects);

            // Serial vs fresh instance must match bit-for-bit.
            bool oldSerial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                var ser = new UVAtlasGenerator(caps) { Method = UVAtlasGenerator.Methods.Charts, MaxFloatRepairOutlineRatio = 2.0 };
                Assert.True(ser.Compute(), ser.Error);
                Assert.Equal(ch1, ser.ChartCount);
                Assert.Equal(unf1, ser.UnfoldedChartCount);
                for (int i = 0; i < uv1.Length; ++i) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(uv1[i].x), BitConverter.DoubleToInt64Bits(ser.UV[i].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(uv1[i].y), BitConverter.DoubleToInt64Bits(ser.UV[i].y));
                }
            } finally {
                gParallel.SerialOnThisThread = oldSerial;
            }
        }

        [Fact]
        public void UnfoldFallback_AlreadyValidMeshes_Unchanged()
        {
            DMesh3[] meshes = {
                ScaledBox(1, 1, 1, 4),
                new Sphere3Generator_NormalizedCube { EdgeVertices = 6 }.Generate().MakeDMesh(),
                new TrivialBox3Generator().Generate().MakeDMesh(),
            };
            foreach (DMesh3 m in meshes) {
                var g = new UVAtlasGenerator(m) { Method = UVAtlasGenerator.Methods.Auto };
                Assert.True(g.Compute(), g.Status + ": " + g.Error);
                Assert.Equal(0, g.UnfoldedChartCount);
                Assert.Equal(0, g.FloatRoundingDefects);
                Assert.Equal(0, g.StoredOverlap.OverlappingPairs);
                Assert.Equal(0, g.StoredOverlap.InvertedTriangles);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void UnfoldFallback_SimilarityInvariance(string name)
        {
            DMesh3 baseMesh = CubeWithCaps(4);
            var refAtlas = new UVAtlasGenerator(baseMesh) { Method = UVAtlasGenerator.Methods.Charts, MaxFloatRepairOutlineRatio = 2.0 };
            Assert.True(refAtlas.Compute(), refAtlas.Error);
            Assert.True(refAtlas.UnfoldedChartCount > 0);

            DMesh3 moved = Invariance.Transformed(baseMesh, Similarity.ByName(name));
            var atlas = new UVAtlasGenerator(moved) { Method = UVAtlasGenerator.Methods.Charts, MaxFloatRepairOutlineRatio = 2.0 };
            Assert.True(atlas.Compute(), $"{name}: {atlas.Error}");
            Assert.Equal(UVAtlasStatus.Success, atlas.Status);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
            Assert.Equal(0, atlas.CollapsedTriangleCount);
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out string why), $"{name}: {why}");
            if (atlas.FloatRoundingDefects == 0) {
                Assert.Equal(0, atlas.StoredOverlap.OverlappingPairs);
                Assert.Equal(0, atlas.StoredOverlap.InvertedTriangles);
                Assert.Null(atlas.Error);
            } else {
                Assert.NotNull(atlas.Error);
                Assert.Contains(atlas.FloatRoundingDefects.ToString(), atlas.Error);
                Assert.Contains("rounding defect", atlas.Error);
            }
            if (name == "identity" || name.StartsWith("scale 2^")) {
                Assert.Equal(0, atlas.FloatRoundingDefects);
                Assert.Equal(refAtlas.ChartCount, atlas.ChartCount);
                Assert.Equal(refAtlas.UnfoldedChartCount, atlas.UnfoldedChartCount);
                Assert.Equal(refAtlas.UV.Length, atlas.UV.Length);
                for (int i = 0; i < refAtlas.UV.Length; ++i) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refAtlas.UV[i].x), BitConverter.DoubleToInt64Bits(atlas.UV[i].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refAtlas.UV[i].y), BitConverter.DoubleToInt64Bits(atlas.UV[i].y));
                }
            }
        }

        // ---- Direct UVGreedyUnfolder whole-mesh tests & mutant killers ----

        static DMesh3 SaddleStrip(int cols = 45)
        {
            var m = new DMesh3();
            var bot = new int[cols + 1];
            var top = new int[cols + 1];
            for (int i = 0; i <= cols; ++i) {
                double t = i / (double)cols;
                double a = t * 3.0 * Math.PI;
                double r = 1.0 + 0.15 * Math.Sin(4.0 * a);
                double z = 0.6 * Math.Sin(2.0 * a);
                bot[i] = m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z));
                top[i] = m.AppendVertex(new Vector3d((r + 0.45) * Math.Cos(a), (r + 0.45) * Math.Sin(a), -z));
            }
            for (int i = 0; i < cols; ++i) {
                m.AppendTriangle(bot[i], bot[i + 1], top[i + 1]);
                m.AppendTriangle(bot[i], top[i + 1], top[i]);
            }
            return m;
        }

        static DMesh3 InconsistentlyWoundStrip(int tris = 83)
        {
            var m = new DMesh3();
            var vs = new int[tris + 2];
            for (int i = 0; i < vs.Length; ++i) {
                double x = (i / 2) * 0.8 + (i % 2) * 0.35;
                double y = (i % 2) * 1.0;
                double z = 0.25 * Math.Sin(i * 0.3);
                vs[i] = m.AppendVertex(new Vector3d(x, y, z));
            }
            for (int i = 0; i < tris; ++i) {
                if (i % 3 == 1)
                    m.AppendTriangle(vs[i], vs[i + 2], vs[i + 1]); // reversed winding relative to neighbours
                else
                    m.AppendTriangle(vs[i], vs[i + 1], vs[i + 2]);
            }
            return m;
        }

        static DMesh3 LargeAndTinyCurveMesh(int largeCount = 1)
        {
            // Tiny seed T0 (edge ~0.01 => cellH ~0.023), bridge T1 and fat large T2 (normal +Z, spans > 400
            // grid cells so T2 enters TriGrid.large and covers [0.05..0.45] x [0.05..0.35]).
            // A tiny planar C-strip attached to (v0, v1) is hinged by 60 deg into plane P (cost = 0.5 > T1/T2 cost),
            // so T1 and T2 are inserted into TriGrid.large first; the smooth non-twisting strip stays coplanar in P
            // and curves from (0,0) -> (0,-0.06) -> (0.27,-0.06) -> (0.27,+0.21) strictly inside T2.
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = m.AppendVertex(new Vector3d(0.01, 0.0, 0.0));
            int v2 = m.AppendVertex(new Vector3d(0.0, 0.01, 0.0));
            m.AppendTriangle(v0, v1, v2);

            int v3 = m.AppendVertex(new Vector3d(0.5, 0.0, 0.0));
            m.AppendTriangle(v1, v3, v2);
            int prevA = v3, prevB = v2;
            for (int k = 0; k < largeCount; ++k) {
                int tip = m.AppendVertex(new Vector3d(0.5 + 0.15 * k, 0.5 + 0.05 * k, 0.0));
                m.AppendTriangle(prevA, tip, prevB);
                prevA = tip;
            }

            double c60 = 0.5, s60 = Math.Sqrt(3.0) * 0.5;
            Func<double, double, Vector3d> inPlane = (x, s) => new Vector3d(x, -s * c60, s * s60);
            var left = new List<Vector2d> { new Vector2d(0.0, 0.0) };
            var right = new List<Vector2d> { new Vector2d(0.01, 0.0) };
            for (int i = 1; i <= 4; ++i) { left.Add(new Vector2d(0.0, 0.01 * i)); right.Add(new Vector2d(0.01, 0.01 * i)); }
            for (int i = 1; i <= 6; ++i) {
                double a = i * Math.PI / 12.0;
                left.Add(new Vector2d(0.03 - 0.03 * Math.Cos(a), 0.04 + 0.03 * Math.Sin(a)));
                right.Add(new Vector2d(0.03 - 0.02 * Math.Cos(a), 0.04 + 0.02 * Math.Sin(a)));
            }
            for (int i = 1; i <= 10; ++i) { double x = 0.03 + 0.022 * i; left.Add(new Vector2d(x, 0.07)); right.Add(new Vector2d(x, 0.06)); }
            for (int i = 1; i <= 6; ++i) {
                double a = i * Math.PI / 12.0;
                left.Add(new Vector2d(0.25 + 0.03 * Math.Sin(a), 0.04 + 0.03 * Math.Cos(a)));
                right.Add(new Vector2d(0.25 + 0.02 * Math.Sin(a), 0.04 + 0.02 * Math.Cos(a)));
            }
            for (int i = 1; i <= 25; ++i) { double s = 0.04 - 0.01 * i; left.Add(new Vector2d(0.28, s)); right.Add(new Vector2d(0.27, s)); }

            int pA = v0, pB = v1;
            for (int i = 1; i < left.Count; ++i) {
                int nA = m.AppendVertex(inPlane(left[i].x, left[i].y));
                int nB = m.AppendVertex(inPlane(right[i].x, right[i].y));
                m.AppendTriangle(pA, nA, pB);
                m.AppendTriangle(pB, nA, nB);
                pA = nA; pB = nB;
            }
            return m;
        }

        static DMesh3 LBracketMesh()
        {
            var m = new DMesh3();
            double[,] pts = { { 0, 0 }, { 2, 0 }, { 2, 0.5 }, { 0.5, 0.5 }, { 0.5, 2 }, { 0, 2 } };
            var bot = new int[6];
            var top = new int[6];
            for (int i = 0; i < 6; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(pts[i, 0], pts[i, 1], 0));
                top[i] = m.AppendVertex(new Vector3d(pts[i, 0], pts[i, 1], 0.6));
            }
            int[] tris = { 0, 1, 3, 1, 2, 3, 0, 3, 5, 3, 4, 5 };
            for (int i = 0; i < tris.Length; i += 3) {
                m.AppendTriangle(bot[tris[i + 2]], bot[tris[i + 1]], bot[tris[i]]);
                m.AppendTriangle(top[tris[i]], top[tris[i + 1]], top[tris[i + 2]]);
            }
            for (int i = 0; i < 6; ++i) {
                int j = (i + 1) % 6;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            return m;
        }

        static void AssertValidUnfoldedResult(DMesh3 mesh, List<UVGreedyUnfolder.UnfoldedChart> charts, string label)
        {
            var seen = new HashSet<int>();
            for (int ci = 0; ci < charts.Count; ++ci) {
                var uc = charts[ci];
                Assert.True(uc.Disc.TriangleCount > 0, $"{label}: empty chart {ci}");
                foreach (int dt in uc.Disc.TriangleIndices()) {
                    int wt = uc.ToWorkT[dt];
                    Assert.True(seen.Add(wt), $"{label}: duplicate triangle {wt}");
                }
                if (!uc.IsPoint) {
                    Assert.True(MeshDiscCut.IsDiscs(uc.Disc, out string why), $"{label} chart {ci}: {why}");
                    UVOverlap ov = UVOverlap.Compute(uc.Disc, uc.UV);
                    Assert.Equal(0, ov.OverlappingPairs);
                    Assert.Equal(0, ov.InvertedTriangles);
                    Assert.Equal(0, UVAtlasGenerator.CollapsedTriangles(uc.Disc, ov));
                }
            }
            Assert.Equal(mesh.TriangleCount, seen.Count);
        }

        [Fact]
        public void GreedyUnfolder_WholeMeshes_ValidDiscsNoOverlap()
        {
            var cyl = new CappedCylinderGenerator { BaseRadius = 1, TopRadius = 1, Height = 2, Slices = 16 }.Generate().MakeDMesh();
            var torus = new DMesh3();
            int nu = 16, nv = 8;
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    double u = 2 * Math.PI * i / nu, v = 2 * Math.PI * j / nv;
                    torus.AppendVertex(new Vector3d((2 + 0.6 * Math.Cos(v)) * Math.Cos(u), (2 + 0.6 * Math.Cos(v)) * Math.Sin(u), 0.6 * Math.Sin(v)));
                }
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    int a = i * nv + j, b = ((i + 1) % nu) * nv + j, c = ((i + 1) % nu) * nv + (j + 1) % nv, d = i * nv + (j + 1) % nv;
                    torus.AppendTriangle(a, b, c);
                    torus.AppendTriangle(a, c, d);
                }
            var fan = new DMesh3();
            int pole = fan.AppendVertex(new Vector3d(0, 0, 0));
            for (int i = 0; i < 8; ++i) {
                double a = 2 * Math.PI * i / 8;
                fan.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), 0.3 * (i % 2)));
            }
            for (int i = 0; i < 8; ++i) fan.AppendTriangle(pole, 1 + i, 1 + (i + 1) % 8);

            var twoBoxes = ScaledBox(1, 1, 1, 2);
            var secondBox = ScaledBox(1, 1, 1, 2);
            foreach (int v in secondBox.VertexIndices()) secondBox.SetVertex(v, secondBox.GetVertex(v) + new Vector3d(3, 0, 0));
            MeshEditor.Append(twoBoxes, secondBox);

            var cases = new (string Name, DMesh3 Mesh)[] {
                ("box", ScaledBox(1, 1, 1, 3)),
                ("sphere", new Sphere3Generator_NormalizedCube { EdgeVertices = 5 }.Generate().MakeDMesh()),
                ("torus", torus),
                ("cylinder", cyl),
                ("saddle90", SaddleStrip(45)),
                ("lbracket", LBracketMesh()),
                ("twoBoxes", twoBoxes),
                ("cubeCaps", CubeWithCaps(4)),
                ("inconsistent83", InconsistentlyWoundStrip(83)),
                ("fan", fan),
            };

            foreach (var (name, mesh) in cases) {
                var tids = new List<int>(mesh.TriangleIndices());
                long steps1 = 0, steps2 = 0;
                var c1 = UVGreedyUnfolder.Unfold(mesh, tids, 1.2, ref steps1);
                var c2 = UVGreedyUnfolder.Unfold(mesh, tids, 1.2, ref steps2);
                AssertValidUnfoldedResult(mesh, c1, name);
                Assert.Equal(steps1, steps2);
                Assert.Equal(c1.Count, c2.Count);
                for (int i = 0; i < c1.Count; ++i) {
                    Assert.Equal(c1[i].UV.Length, c2[i].UV.Length);
                    for (int v = 0; v < c1[i].UV.Length; ++v) {
                        Assert.Equal(BitConverter.DoubleToInt64Bits(c1[i].UV[v].x), BitConverter.DoubleToInt64Bits(c2[i].UV[v].x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(c1[i].UV[v].y), BitConverter.DoubleToInt64Bits(c2[i].UV[v].y));
                    }
                }
            }
        }

        [Fact]
        public void GreedyUnfolder_LargeTriangleInLargeList_CheckedForOverlap()
        {
            // Direct check of TriGrid.large (huge triangle spanning > 16 tiny cells) plus a 90-tri saddle strip.
            DMesh3 mixed = LargeAndTinyCurveMesh(1);
            var tids = new List<int>(mixed.TriangleIndices());
            long steps = 0;
            var charts = UVGreedyUnfolder.Unfold(mixed, tids, 1.2, ref steps);
            AssertValidUnfoldedResult(mixed, charts, "largeAndTiny");

            DMesh3 saddle = SaddleStrip(45);
            long sSteps = 0;
            var sCharts = UVGreedyUnfolder.Unfold(saddle, new List<int>(saddle.TriangleIndices()), 1.2, ref sSteps);
            AssertValidUnfoldedResult(saddle, sCharts, "saddle90");
        }

        [Fact]
        public void GreedyUnfolder_InconsistentlyWoundSoup_NoInversion()
        {
            DMesh3 soup = InconsistentlyWoundStrip(83);
            long steps = 0;
            var charts = UVGreedyUnfolder.Unfold(soup, new List<int>(soup.TriangleIndices()), 1.2, ref steps);
            AssertValidUnfoldedResult(soup, charts, "soup83");
            Assert.True(charts.Count > 1, "expected reversed triangles to split into separate charts");
        }

        [Fact]
        public void GreedyUnfolder_StepAndTriLimits_Enforced()
        {
            // 6x6 planar grid (72 triangles)
            var grid = new DMesh3();
            int N = 7;
            var vid = new int[N, N];
            for (int r = 0; r < N; ++r)
                for (int c = 0; c < N; ++c)
                    vid[r, c] = grid.AppendVertex(new Vector3d(c, r, 0));
            for (int r = 0; r < N - 1; ++r)
                for (int c = 0; c < N - 1; ++c) {
                    grid.AppendTriangle(vid[r, c], vid[r, c + 1], vid[r + 1, c + 1]);
                    grid.AppendTriangle(vid[r, c], vid[r + 1, c + 1], vid[r + 1, c]);
                }
            var tids = new List<int>(grid.TriangleIndices());

            long stTri = 0;
            var cTri = UVGreedyUnfolder.Unfold(grid, tids, 1.2, ref stTri, maxTrisPerChart: 5);
            AssertValidUnfoldedResult(grid, cTri, "maxTris5");
            Assert.True(cTri.Count > 1);
            Assert.All(cTri, c => Assert.True(c.Disc.TriangleCount <= 5));

            long stStep = 0;
            var cStep = UVGreedyUnfolder.Unfold(grid, tids, 1.2, ref stStep, maxStepsPerChart: 2);
            AssertValidUnfoldedResult(grid, cStep, "maxSteps2");
            Assert.True(cStep.Count > 10);

            long stGlob = 0;
            var cGlob = UVGreedyUnfolder.Unfold(grid, tids, 1.2, ref stGlob, maxGlobalSteps: 3);
            AssertValidUnfoldedResult(grid, cGlob, "maxGlobal3");
            Assert.True(stGlob <= 50 && cGlob.Count > 20, $"expected global step cap to stop early (steps={stGlob}, charts={cGlob.Count})");

            // Large-triangle cap: tiny seed + 2 large triangles spanning > 16 cells.
            DMesh3 large2 = LargeAndTinyCurveMesh(2);
            var ltids = new List<int>(large2.TriangleIndices());
            long stL1 = 0, stL10 = 0;
            var cL1 = UVGreedyUnfolder.Unfold(large2, ltids, 1.2, ref stL1, maxLargeTrisPerChart: 1);
            var cL10 = UVGreedyUnfolder.Unfold(large2, ltids, 1.2, ref stL10, maxLargeTrisPerChart: 10);
            AssertValidUnfoldedResult(large2, cL1, "maxLarge1");
            AssertValidUnfoldedResult(large2, cL10, "maxLarge10");
            Assert.True(cL1.Count > cL10.Count, $"expected maxLargeTrisPerChart=1 ({cL1.Count}) to split more than 10 ({cL10.Count})");
        }

        // ---- Findings 1-5 & repair mutant killers ----

        [Fact]
        public void FloatRoundingRepair_CoverageLossOrRegression_RejectedAndOriginalRestored()
        {
            // Rotated CubeWithCaps(4) hits stored-float rounding defects on pass 0; Phase B tries to repair
            // them and must restore the pre-repair snapshot rather than accepting a worse or lower-coverage state.
            DMesh3 rot = CubeWithCaps(4);
            Quaterniond q = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37);
            foreach (int v in rot.VertexIndices())
                rot.SetVertex(v, q * rot.GetVertex(v));
            foreach (double pad in new[] { 0.005, 0.07, 0.09 }) {
                var baseline = new UVAtlasGenerator(rot) { Method = UVAtlasGenerator.Methods.Charts, Padding = pad, MaxFloatRepairPasses = 0 };
                Assert.True(baseline.Compute(), baseline.Status + ": " + baseline.Error);
                Assert.True(baseline.FloatRoundingDefects > 0, $"pad={pad}: expected baseline FloatRoundingDefects > 0");
                double preCov = baseline.Coverage;

                var atlas = new UVAtlasGenerator(rot) { Method = UVAtlasGenerator.Methods.Charts, Padding = pad, MaxFloatRepairOutlineRatio = 2.0 };
                Assert.True(atlas.Compute(), atlas.Status + ": " + atlas.Error);
                Assert.Equal(UVAtlasStatus.Success, atlas.Status);
                Assert.True(atlas.RepairPasses > 0, $"pad={pad}: expected Phase B to attempt at least one repair pass");
                Assert.True(atlas.Coverage >= UVAtlasGenerator.MinFloatRepairCoverageRatio * preCov,
                    $"pad={pad}: coverage dropped below 95%: {atlas.Coverage:F4} < {0.95 * preCov:F4}");
                Assert.Equal(baseline.ChartCount, atlas.ChartCount);
                Assert.Equal(baseline.UnfoldedChartCount, atlas.UnfoldedChartCount);
                Assert.Equal(baseline.FloatRoundingDefects, atlas.FloatRoundingDefects);
                Assert.NotNull(atlas.Error);
                Assert.Contains(atlas.FloatRoundingDefects.ToString(), atlas.Error);
                Assert.Contains("rounding defect", atlas.Error);
            }

            // PureOverlapNotch solo at Padding=0.08: repairing its 3 stored-float defects succeeds cleanly in
            // double precision (frd -> 0, no padding regression) but drops coverage from 0.6921 to 0.2995
            // (ratio 0.43 < 0.95), so the coverage gate alone rejects it and restores the original chart.
            DMesh3 notch = PureOverlapNotch(0);
            var notchBase = new UVAtlasGenerator(notch) { Method = UVAtlasGenerator.Methods.Charts, Padding = 0.08, MaxFloatRepairPasses = 0 };
            Assert.True(notchBase.Compute(), notchBase.Status + ": " + notchBase.Error);
            Assert.Equal(3, notchBase.FloatRoundingDefects);
            Assert.False(notchBase.PaddingLowered);
            double notchPreCov = notchBase.Coverage;

            var notchAtlas = new UVAtlasGenerator(notch) { Method = UVAtlasGenerator.Methods.Charts, Padding = 0.08, MaxFloatRepairOutlineRatio = 2.0 };
            Assert.True(notchAtlas.Compute(), notchAtlas.Status + ": " + notchAtlas.Error);
            Assert.Equal(UVAtlasStatus.Success, notchAtlas.Status);
            Assert.True(notchAtlas.RepairPasses > 0);
            Assert.True(notchAtlas.Coverage >= UVAtlasGenerator.MinFloatRepairCoverageRatio * notchPreCov,
                $"notch coverage dropped below 95%: {notchAtlas.Coverage:F4} < {0.95 * notchPreCov:F4}");
            Assert.Equal(notchBase.ChartCount, notchAtlas.ChartCount);
            Assert.Equal(0, notchAtlas.UnfoldedChartCount);
            Assert.Equal(3, notchAtlas.FloatRoundingDefects);
            Assert.NotNull(notchAtlas.Error);
            Assert.Contains("3", notchAtlas.Error);
            Assert.Contains("rounding defect", notchAtlas.Error);
        }

        [Fact]
        public void FloatRoundingRepair_PassCap_Enforced()
        {
            DMesh3 rot = Invariance.Transformed(CubeWithCaps(4), Similarity.ByName("rotated"));
            var atlas1 = new UVAtlasGenerator(rot) { Method = UVAtlasGenerator.Methods.Charts, MaxFloatRepairPasses = 1 };
            atlas1.Compute();
            Assert.Equal(1, atlas1.RepairPasses);

            // 10 scaled PureOverlapNotch components at Padding=0.010 perform 3 accepted float-repair passes
            // when uncapped (MaxFloatRepairPasses=5) but must stop at 2 under the default cap.
            DMesh3 chain = PureOverlapNotch(0, 1.58e-10);
            for (int i = 1; i < 10; ++i) {
                double sc = 1.0 + 0.17 * i;
                DMesh3 nm = PureOverlapNotch(0, 1.58e-10 * Math.Pow(10, i % 3));
                foreach (int v in nm.VertexIndices()) nm.SetVertex(v, nm.GetVertex(v) * sc + new Vector3d(i * 4.0, 0, 0));
                MeshEditor.Append(chain, nm);
            }
            var capped = new UVAtlasGenerator(chain) { Method = UVAtlasGenerator.Methods.Charts, Padding = 0.010, MaxFloatRepairOutlineRatio = 2.0 };
            capped.Compute();
            Assert.Equal(2, capped.RepairPasses);

            var higher = new UVAtlasGenerator(chain) { Method = UVAtlasGenerator.Methods.Charts, Padding = 0.010, MaxFloatRepairPasses = 5, MaxFloatRepairOutlineRatio = 2.0 };
            higher.Compute();
            Assert.True(higher.RepairPasses >= 3, $"expected >= 3 passes with cap 5, got {higher.RepairPasses}");
        }

        static DMesh3 PureOverlapNotch(double ox, double gap = 1.581208403879458E-10)
        {
            double y0 = 0.4224079261638261, slope = -0.05039427845058696, xMid = 0.3347791351539917;
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(ox + 0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(ox + 1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(ox + 1, y0 + slope * 0.8, 0));
            int v3 = m.AppendVertex(new Vector3d(ox + 0.2, y0, 0));
            int v4 = m.AppendVertex(new Vector3d(ox + xMid, y0 + slope * (xMid - 0.2) + gap, 0));
            int v5 = m.AppendVertex(new Vector3d(ox + 1, y0 + slope * 0.8 + 0.05, 0));
            int v6 = m.AppendVertex(new Vector3d(ox + 1, 1, 0));
            int v7 = m.AppendVertex(new Vector3d(ox + 0, 1, 0));
            m.AppendTriangle(v0, v1, v3); m.AppendTriangle(v1, v2, v3);
            m.AppendTriangle(v0, v3, v7); m.AppendTriangle(v3, v4, v7);
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7);
            return m;
        }

        [Fact]
        public void TruncatedOverlapPairs_RepairsAllDefectiveCharts()
        {
            // Two separated pure-overlap Notch components: each has 3 stored-float overlapping pairs,
            // 0 inverted triangles, and 0 degenerate triangles. With OverlapMaxReportedPairs = 1, only one
            // pair is reported in StoredOverlap.Pairs, so repairing both components requires the truncated-pair
            // per-chart inspection fallback.
            DMesh3 two = PureOverlapNotch(0);
            MeshEditor.Append(two, PureOverlapNotch(3));

            var baseline = new UVAtlasGenerator(two) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxCharts = 64,
                OverlapMaxReportedPairs = 1,
                Pack = false,
                MaxFloatRepairPasses = 0
            };
            Assert.True(baseline.Compute(), baseline.Status + ": " + baseline.Error);
            Assert.True(baseline.StoredOverlap.OverlappingPairs > baseline.StoredOverlap.Pairs.Count,
                $"expected truncated pairs ({baseline.StoredOverlap.OverlappingPairs} > {baseline.StoredOverlap.Pairs.Count})");
            Assert.Equal(0, baseline.StoredOverlap.InvertedTriangles);
            Assert.Equal(0, baseline.StoredOverlap.DegenerateTriangles);

            var atlas = new UVAtlasGenerator(two) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxCharts = 64,
                OverlapMaxReportedPairs = 1,
                Pack = false,
                MaxFloatRepairPasses = 1,
                MaxFloatRepairOutlineRatio = 2.0
            };
            Assert.True(atlas.Compute(), atlas.Status + ": " + atlas.Error);
            Assert.Equal(1, atlas.RepairPasses);
            Assert.Equal(0, atlas.FloatRoundingDefects);
            Assert.Equal(0, atlas.StoredOverlap.OverlappingPairs);
            Assert.Equal(0, atlas.StoredOverlap.InvertedTriangles);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
        }

        [Fact]
        public void Retry4096_ExcludesUnfoldedChartsFromDenominator()
        {
            // 4-component mesh: a sphere (2 charts over distortion limits) plus 3 ScaleJumpStrips (6 unfolded
            // charts), total ChartCount = 8, UnfoldedChartCount = 6, ChartsOverLimit = 2.
            // Without subtracting UnfoldedChartCount: 4*2 = 8 <= 8 triggers a retry (Retries == 1).
            // With subtraction: 4*2 = 8 > (8 - 6) = 2 skips the retry (Retries == 0).
            DMesh3 mesh = new Sphere3Generator_NormalizedCube { EdgeVertices = 5 }.Generate().MakeDMesh();
            for (int i = 0; i < 3; ++i) {
                double s = 1e-10;
                double ox = 10.0 + i * 5.0;
                int a = mesh.AppendVertex(new Vector3d(ox, 0, 0));
                int b = mesh.AppendVertex(new Vector3d(ox + s, 0, 0));
                for (int k = 0; k < 18; ++k) {
                    double sNext = s * 10.0;
                    int c = mesh.AppendVertex(new Vector3d(ox, sNext, 0));
                    mesh.AppendTriangle(a, b, c);
                    int d = mesh.AppendVertex(new Vector3d(ox + sNext, sNext, 0));
                    mesh.AppendTriangle(b, d, c);
                    a = c; b = d; s = sNext;
                }
            }

            var atlas = new UVAtlasGenerator(mesh) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxCharts = 5,
                RetryLimitFrom = 5,
                RetryLimit = 24,
                Pack = false
            };
            Assert.False(atlas.Compute());
            Assert.Equal(UVAtlasStatus.DistortionLimitExceeded, atlas.Status);
            Assert.Equal(8, atlas.ChartCount);
            Assert.Equal(6, atlas.UnfoldedChartCount);
            Assert.Equal(2, atlas.ChartsOverLimit);
            Assert.Equal(0, atlas.Retries);
        }

        [Fact]
        public void MaxCharts_EnforcedInFloatRepair_NeverExceedsBudget()
        {
            DMesh3 caps = CubeWithCaps(4);
            var atlas = new UVAtlasGenerator(caps) { Method = UVAtlasGenerator.Methods.Charts, MaxCharts = 4 };
            Assert.True(atlas.Compute(), atlas.Status + ": " + atlas.Error);
            Assert.Equal(UVAtlasStatus.Success, atlas.Status);
            Assert.True(atlas.ChartCount <= 4, $"expected ChartCount <= 4, got {atlas.ChartCount}");
            Assert.Equal(0, atlas.UnfoldedChartCount);
            Assert.True(atlas.FloatRoundingDefects > 0);
            Assert.NotNull(atlas.Error);
            Assert.Contains(atlas.FloatRoundingDefects.ToString(), atlas.Error);
            Assert.Contains("rounding defect", atlas.Error);

            // With MaxCharts = 5, Phase B enters (4 < 5) and must still refuse expanding past 5 charts.
            var atlas5 = new UVAtlasGenerator(caps) { Method = UVAtlasGenerator.Methods.Charts, MaxCharts = 5, MaxFloatRepairOutlineRatio = 2.0 };
            Assert.True(atlas5.Compute(), atlas5.Status + ": " + atlas5.Error);
            Assert.Equal(UVAtlasStatus.Success, atlas5.Status);
            Assert.True(atlas5.ChartCount <= 5, $"expected ChartCount <= 5, got {atlas5.ChartCount}");
        }

        [Fact]
        public void MaxCharts_ExceededBySplitChartsFallback_ReturnsChartLimitExceeded()
        {
            // Single-component ScaleJumpStrip: BFF/LSCM/SLIM/Tutte cannot flatten it, so splitCharts unfolds
            // it into multiple isometric charts (ChartsOverLimit == 0). With MaxCharts = 1, ChartCount > 1
            // and Status MUST be ChartLimitExceeded (never Success).
            DMesh3 strip = new DMesh3();
            double s = 1e-10;
            int a = strip.AppendVertex(new Vector3d(0, 0, 0));
            int b = strip.AppendVertex(new Vector3d(s, 0, 0));
            for (int k = 0; k < 18; ++k) {
                double sNext = s * 10.0;
                int c = strip.AppendVertex(new Vector3d(0, sNext, 0));
                strip.AppendTriangle(a, b, c);
                int d = strip.AppendVertex(new Vector3d(sNext, sNext, 0));
                strip.AppendTriangle(b, d, c);
                a = c; b = d; s = sNext;
            }

            var okAtlas = new UVAtlasGenerator(strip) { Method = UVAtlasGenerator.Methods.Charts, MaxCharts = 1024, Pack = false };
            Assert.True(okAtlas.Compute(), okAtlas.Status + ": " + okAtlas.Error);
            Assert.Equal(UVAtlasStatus.Success, okAtlas.Status);
            Assert.True(okAtlas.UnfoldedChartCount > 0);

            var over = new UVAtlasGenerator(strip) { Method = UVAtlasGenerator.Methods.Charts, MaxCharts = 1, Pack = false };
            Assert.False(over.Compute());
            Assert.Equal(UVAtlasStatus.ChartLimitExceeded, over.Status);
            Assert.True(over.ChartCount > 1);
            Assert.Equal(0, over.ChartsOverLimit);
            Assert.Equal(0, over.Overlap.OverlappingPairs);
            Assert.Equal(0, over.Overlap.InvertedTriangles);
            Assert.NotNull(over.Error);
            Assert.Contains("MaxCharts", over.Error);
        }

        [Fact]
        public void LeftoverRoundingDefects_NamedInError_BothSuccessAndLimitExceeded()
        {
            // Success with leftover defects: rotated CubeWithCaps(4).
            DMesh3 rot = Invariance.Transformed(CubeWithCaps(4), Similarity.ByName("rotated"));
            var ok = new UVAtlasGenerator(rot) { Method = UVAtlasGenerator.Methods.Charts };
            Assert.True(ok.Compute(), ok.Status + ": " + ok.Error);
            Assert.Equal(UVAtlasStatus.Success, ok.Status);
            Assert.True(ok.FloatRoundingDefects > 0);
            Assert.NotNull(ok.Error);
            Assert.Contains(ok.FloatRoundingDefects.ToString(), ok.Error);
            Assert.Contains("rounding defect", ok.Error);

            // DistortionLimitExceeded with leftover defects: rotated CubeWithCaps(4) plus a sphere, MaxCharts = 5.
            DMesh3 rotSp = new DMesh3(rot);
            DMesh3 sp = new Sphere3Generator_NormalizedCube { EdgeVertices = 5 }.Generate().MakeDMesh();
            foreach (int v in sp.VertexIndices()) sp.SetVertex(v, sp.GetVertex(v) + new Vector3d(5, 0, 0));
            MeshEditor.Append(rotSp, sp);
            var lim = new UVAtlasGenerator(rotSp) { Method = UVAtlasGenerator.Methods.Charts, MaxCharts = 5 };
            Assert.False(lim.Compute());
            Assert.Equal(UVAtlasStatus.DistortionLimitExceeded, lim.Status);
            Assert.True(lim.FloatRoundingDefects > 0);
            Assert.NotNull(lim.Error);
            Assert.Contains(lim.FloatRoundingDefects.ToString(), lim.Error);
            Assert.Contains("rounding defect", lim.Error);
        }

        [Fact]
        public void SqueezedLastResortChart_ConformalCutoff_UnfoldedInsteadOfKept()
        {
            // Bumpy closed sphere forced to MaxCharts = 1: BFF/LSCM fold so makeInjective falls back to "slim"
            // (MeanConformal > 2). With a high cutoff it stays as "slim" (0 unfolded); with MaxLastResortConformal
            // below its distortion, splitCharts rejects the squeezed last-resort chart and unfolds it instead.
            var rng = new Random(110);
            DMesh3 mesh = new Sphere3Generator_NormalizedCube { EdgeVertices = 4 }.Generate().MakeDMesh();
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(v);
                double k = 0.25 + 1.8 * Math.Abs(Math.Sin(11.0 * p.x * 2.5 + p.y * 1.9));
                if (rng.NextDouble() < 0.3) k *= 3.0;
                mesh.SetVertex(v, p * k);
            }

            var loose = new UVAtlasGenerator(mesh) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxCharts = 1,
                MaxLastResortConformal = 1e6,
                Pack = false
            };
            loose.Compute();
            Assert.NotNull(loose.AtlasMesh);
            Assert.Contains(loose.Charts, c => c.Method == "slim" || c.Method == "tutte");
            Assert.Equal(0, loose.UnfoldedChartCount);
            double lastResortConf = loose.Charts[0].Distortion.MeanConformal;
            Assert.True(lastResortConf > 2.0, $"expected squeezed conformal > 2, got {lastResortConf}");

            var strict = new UVAtlasGenerator(mesh) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxCharts = 1,
                MaxLastResortConformal = 2.0,
                Pack = false
            };
            strict.Compute();
            Assert.NotNull(strict.AtlasMesh);
            Assert.True(strict.UnfoldedChartCount > 0, $"expected fallback unfolding when MeanConformal ({lastResortConf:E2}) > cutoff (2.0)");
            Assert.DoesNotContain(strict.Charts, c => (c.Method == "slim" || c.Method == "tutte")
                && c.Distortion != null && (!MathUtil.IsFinite(c.Distortion.MeanConformal) || c.Distortion.MeanConformal > 2.0));
            Assert.Equal(0, strict.Overlap.OverlappingPairs);
            Assert.Equal(0, strict.Overlap.InvertedTriangles);
        }

        [Fact]
        public void FloatRoundingRepair_DefaultSeamLimit_RefusesExcessiveOutlineGrowth()
        {
            // Both CubeWithCaps(4) (~1.40x outline) and PureOverlapNotch(0) Pack=false (~1.22x outline) exceed the
            // default 1.10x MaxFloatRepairOutlineRatio, so Phase B refuses the repair and restores the exact baseline.
            DMesh3[] inputs = { CubeWithCaps(4), PureOverlapNotch(0) };
            bool[] packs = { true, false };
            for (int k = 0; k < inputs.Length; ++k) {
                var baseline = new UVAtlasGenerator(inputs[k]) {
                    Method = UVAtlasGenerator.Methods.Charts,
                    Pack = packs[k],
                    MaxFloatRepairPasses = 0
                };
                Assert.True(baseline.Compute(), baseline.Status + ": " + baseline.Error);
                Assert.True(baseline.FloatRoundingDefects > 0);

                var atlas = new UVAtlasGenerator(inputs[k]) {
                    Method = UVAtlasGenerator.Methods.Charts,
                    Pack = packs[k]
                };
                Assert.True(atlas.Compute(), atlas.Status + ": " + atlas.Error);
                Assert.Equal(UVAtlasStatus.Success, atlas.Status);
                Assert.True(atlas.RepairPasses > 0, $"case {k}: expected Phase B to attempt a repair pass");
                Assert.Equal(0, atlas.UnfoldedChartCount);
                Assert.Equal(baseline.ChartCount, atlas.ChartCount);
                Assert.Equal(baseline.FloatRoundingDefects, atlas.FloatRoundingDefects);
                Assert.Equal(BitConverter.DoubleToInt64Bits(baseline.SeamLength), BitConverter.DoubleToInt64Bits(atlas.SeamLength));
                Assert.Equal(baseline.UV.Length, atlas.UV.Length);
                for (int i = 0; i < baseline.UV.Length; ++i) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseline.UV[i].x), BitConverter.DoubleToInt64Bits(atlas.UV[i].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseline.UV[i].y), BitConverter.DoubleToInt64Bits(atlas.UV[i].y));
                }
                Assert.NotNull(atlas.Error);
                Assert.Contains(atlas.FloatRoundingDefects.ToString(), atlas.Error);
                Assert.Contains("rounding defect", atlas.Error);
            }

            // Sanity contrast: raising MaxFloatRepairOutlineRatio allows CubeWithCaps(4) to repair to 0 defects.
            var raised = new UVAtlasGenerator(CubeWithCaps(4)) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxFloatRepairOutlineRatio = 2.0
            };
            Assert.True(raised.Compute(), raised.Status + ": " + raised.Error);
            Assert.Equal(0, raised.FloatRoundingDefects);
            Assert.True(raised.ChartCount > 4);
        }

        // Procedural deep corrugated pocket from review #6576215369: triggers Phase A double-defect repair in ~0.3 s.
        static DMesh3 Pocket(int k, int rings, double amp, double dz, int seed)
        {
            var r = new Random(seed);
            var m = new DMesh3();
            for (int i = 0; i <= rings; ++i)
                for (int j = 0; j < k; ++j) {
                    double q = 2 * Math.PI * (j + 0.3 * r.NextDouble()) / k, rr = 1 + amp * (2 * r.NextDouble() - 1);
                    m.AppendVertex(new Vector3d(rr * Math.Cos(q), rr * Math.Sin(q), -dz * i + dz * 0.4 * r.NextDouble()));
                }
            int p = m.AppendVertex(new Vector3d(0, 0, -dz * (rings + 1)));
            for (int i = 0; i < rings; ++i)
                for (int j = 0; j < k; ++j) {
                    int a = i * k + j, b = i * k + (j + 1) % k, c = b + k, d = a + k;
                    m.AppendTriangle(a, c, b);
                    m.AppendTriangle(a, d, c);
                }
            for (int j = 0; j < k; ++j)
                m.AppendTriangle(rings * k + j, p, rings * k + (j + 1) % k);
            return m;
        }

        [Fact]
        public void PhaseA_DeepPocket_RepairsDoubleDefects_ReturnsChartLimitExceeded()
        {
            DMesh3 pocket = Pocket(12, 80, 0.5, 0.1, 0);
            var atlas = new UVAtlasGenerator(pocket) { Method = UVAtlasGenerator.Methods.Charts, MaxCharts = 1 };
            Assert.False(atlas.Compute());
            Assert.Equal(UVAtlasStatus.ChartLimitExceeded, atlas.Status);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
            Assert.Equal(0, atlas.CollapsedTriangleCount);
            Assert.True(atlas.UnfoldedChartCount > 1, $"expected UnfoldedChartCount > 1, got {atlas.UnfoldedChartCount}");
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out string why), why);
        }

        [Fact]
        public void PhaseA_DeepPocket_SinglePass_ForcesSingleTriangles()
        {
            // With MaxDoubleRepairPasses = 1, pass 0 is the final pass so forceSingle splits all 1,932 triangles.
            DMesh3 pocket = Pocket(12, 80, 0.5, 0.1, 0);
            Assert.Equal(1932, pocket.TriangleCount);
            var atlas = new UVAtlasGenerator(pocket) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxCharts = 1,
                MaxDoubleRepairPasses = 1
            };
            Assert.False(atlas.Compute());
            Assert.Equal(UVAtlasStatus.ChartLimitExceeded, atlas.Status);
            Assert.Equal(1932, atlas.ChartCount);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
            Assert.Equal(0, atlas.CollapsedTriangleCount);
        }

        [Fact]
        public void PhaseA_CubePlusDeepPocket_UnfoldsOnlyPocketNotCube()
        {
            // Rotated CubeWithCaps(4) translated to x = 20 first, then the pocket appended. The cube has only
            // stored-float rounding defects (clean in double), so Phase A must unfold only the pocket and leave
            // the cube's 4 charts untouched.
            DMesh3 cube = CubeWithCaps(4);
            Quaterniond rot = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37);
            foreach (int v in cube.VertexIndices())
                cube.SetVertex(v, rot * cube.GetVertex(v) + new Vector3d(20, 0, 0));
            int cubeTriCount = cube.TriangleCount;

            DMesh3 combined = new DMesh3(cube);
            MeshEditor.Append(combined, Pocket(12, 80, 0.5, 0.1, 0));

            var atlas = new UVAtlasGenerator(combined) { Method = UVAtlasGenerator.Methods.Charts, MaxCharts = 5 };
            Assert.False(atlas.Compute());
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
            Assert.Equal(0, atlas.CollapsedTriangleCount);
            Assert.True(atlas.UnfoldedChartCount > 1, $"expected UnfoldedChartCount > 1, got {atlas.UnfoldedChartCount}");

            var cubeCharts = new HashSet<int>();
            foreach (int at in atlas.AtlasMesh.TriangleIndices()) {
                if (atlas.AtlasToInputTriangle[at] < cubeTriCount) {
                    int ci = atlas.TriangleChart[at];
                    cubeCharts.Add(ci);
                    Assert.NotEqual("unfold", atlas.Charts[ci].Method);
                }
            }
            Assert.Equal(4, cubeCharts.Count);
        }
    }
}
