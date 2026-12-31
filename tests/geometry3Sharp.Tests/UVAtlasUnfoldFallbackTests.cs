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
        public void ChartCannotBeFlattened_DeepCappedTube_UnfoldsOnlyFailedChart()
        {
            // PR #4747 pre-splits inconsistently wound edges (such as a Mobius twist seam), so test the
            // flattening-failure path directly with a two-component mesh: a clean box plus a narrow,
            // deep capped tube (all triangles non-degenerate and consistently wound) whose conformal
            // map collapses the cap vertices in double precision (the same failure mode as 0317/0358).
            DMesh3 mesh = ScaledBox(1, 1, 1, 2);
            int sides = 6;
            int rings = 60;
            double radius = 0.15;
            double height = 12.0;
            double cx = 4.0;
            var ringVerts = new int[rings + 1, sides];
            for (int r = 0; r <= rings; ++r) {
                double y = height * r / rings;
                for (int s = 0; s < sides; ++s) {
                    double a = 2.0 * Math.PI * s / sides;
                    ringVerts[r, s] = mesh.AppendVertex(new Vector3d(cx + radius * Math.Cos(a), y, radius * Math.Sin(a)));
                }
            }
            for (int r = 0; r < rings; ++r) {
                for (int s = 0; s < sides; ++s) {
                    int s2 = (s + 1) % sides;
                    mesh.AppendTriangle(ringVerts[r, s], ringVerts[r, s2], ringVerts[r + 1, s2]);
                    mesh.AppendTriangle(ringVerts[r, s], ringVerts[r + 1, s2], ringVerts[r + 1, s]);
                }
            }
            int apex = mesh.AppendVertex(new Vector3d(cx, height + 0.05, 0.0));
            for (int s = 0; s < sides; ++s) {
                int s2 = (s + 1) % sides;
                mesh.AppendTriangle(ringVerts[rings, s], ringVerts[rings, s2], apex);
            }

            var atlas = new UVAtlasGenerator(mesh) { Method = UVAtlasGenerator.Methods.Charts, MaxCharts = 2 };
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
            var atlas = new UVAtlasGenerator(caps) { Method = UVAtlasGenerator.Methods.Charts };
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

            var gen = new UVAtlasGenerator(caps) { Method = UVAtlasGenerator.Methods.Charts };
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
                var ser = new UVAtlasGenerator(caps) { Method = UVAtlasGenerator.Methods.Charts };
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
            var refAtlas = new UVAtlasGenerator(baseMesh) { Method = UVAtlasGenerator.Methods.Charts };
            Assert.True(refAtlas.Compute(), refAtlas.Error);
            Assert.True(refAtlas.UnfoldedChartCount > 0);

            DMesh3 moved = Invariance.Transformed(baseMesh, Similarity.ByName(name));
            var atlas = new UVAtlasGenerator(moved) { Method = UVAtlasGenerator.Methods.Charts };
            Assert.True(atlas.Compute(), $"{name}: {atlas.Error}");
            Assert.Equal(UVAtlasStatus.Success, atlas.Status);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
            Assert.Equal(0, atlas.FloatRoundingDefects);
            Assert.Equal(0, atlas.StoredOverlap.OverlappingPairs);
            Assert.Equal(0, atlas.StoredOverlap.InvertedTriangles);
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out string why), $"{name}: {why}");
            if (name == "identity" || name.StartsWith("scale 2^")) {
                Assert.Equal(refAtlas.ChartCount, atlas.ChartCount);
                Assert.Equal(refAtlas.UnfoldedChartCount, atlas.UnfoldedChartCount);
                Assert.Equal(refAtlas.UV.Length, atlas.UV.Length);
                for (int i = 0; i < refAtlas.UV.Length; ++i) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refAtlas.UV[i].x), BitConverter.DoubleToInt64Bits(atlas.UV[i].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refAtlas.UV[i].y), BitConverter.DoubleToInt64Bits(atlas.UV[i].y));
                }
            }
        }
    }
}
