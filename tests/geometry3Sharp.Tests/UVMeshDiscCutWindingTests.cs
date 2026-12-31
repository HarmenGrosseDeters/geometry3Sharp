using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for MeshDiscCut and UVAtlasGenerator on meshes with inconsistently wound triangles
    /// (including flipped faces and Mobius strips) (#4727). All test meshes are generated procedurally.
    /// </summary>
    public class UVMeshDiscCutWindingTests
    {
        static DMesh3 GridPatch(int nx, int ny, int flipTriangleAt = -1)
        {
            var mesh = new DMesh3();
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j)
                    mesh.AppendVertex(new Vector3d(i, j, 0));
            int stride = ny + 1;
            int idx = 0;
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    int a = i * stride + j;
                    int b = (i + 1) * stride + j;
                    int c = (i + 1) * stride + j + 1;
                    int d = i * stride + j + 1;
                    if (idx == flipTriangleAt) mesh.AppendTriangle(a, c, b);
                    else mesh.AppendTriangle(a, b, c);
                    idx++;
                    if (idx == flipTriangleAt) mesh.AppendTriangle(a, d, c);
                    else mesh.AppendTriangle(a, c, d);
                    idx++;
                }
            return mesh;
        }

        static DMesh3 MobiusStrip(int nu, int nv)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < nu; ++i) {
                double u = 2.0 * Math.PI * i / nu;
                for (int j = 0; j <= nv; ++j) {
                    double v = -0.3 + 0.6 * j / nv;
                    double r = 1.0 + v * Math.Cos(0.5 * u);
                    mesh.AppendVertex(new Vector3d(r * Math.Cos(u), r * Math.Sin(u), v * Math.Sin(0.5 * u)));
                }
            }
            int stride = nv + 1;
            for (int i = 0; i < nu; ++i) {
                bool wrap = i == nu - 1;
                for (int j = 0; j < nv; ++j) {
                    int a = i * stride + j;
                    int d = i * stride + j + 1;
                    int b = wrap ? (nv - j) : ((i + 1) * stride + j);
                    int c = wrap ? (nv - (j + 1)) : ((i + 1) * stride + j + 1);
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            }
            return mesh;
        }

        static DMesh3 GridWithHoleFlippingBoundaryEndEdge(out int expectedInconsistent)
        {
            // 3x3 grid with center cell removed (creates a hole): flipping triangle 0 puts an
            // inconsistent interior edge between (0,0) (outer boundary) and (1,1) (hole boundary).
            var mesh = new DMesh3();
            int nx = 3, ny = 3, stride = ny + 1;
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j)
                    mesh.AppendVertex(new Vector3d(i, j, 0));
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    if (i == 1 && j == 1) continue;
                    int a = i * stride + j;
                    int b = (i + 1) * stride + j;
                    int c = (i + 1) * stride + j + 1;
                    int d = i * stride + j + 1;
                    if (i == 0 && j == 0) mesh.AppendTriangle(a, c, b);
                    else mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            expectedInconsistent = 0;
            bool sawBothBoundary = false;
            foreach (int eid in mesh.EdgeIndices()) {
                if (!MeshDiscCut.HasInconsistentWinding(mesh, eid)) continue;
                expectedInconsistent++;
                Index2i ev = mesh.GetEdgeV(eid);
                if (mesh.IsBoundaryVertex(ev.a) && mesh.IsBoundaryVertex(ev.b))
                    sawBothBoundary = true;
            }
            Assert.True(sawBothBoundary, "expected an inconsistent interior edge with both endpoints on the boundary");
            return mesh;
        }

        static void AssertSeamAndMappingIntegrity(DMesh3 input, MeshDiscCut cut)
        {
            // Every SeamEdges entry must be a unique valid interior edge of the input mesh.
            var seen = new System.Collections.Generic.HashSet<(int, int)>();
            double expectedLen = 0.0;
            foreach (Index2i e in cut.SeamEdges) {
                int eid = input.FindEdge(e.a, e.b);
                Assert.True(eid != DMesh3.InvalidID, $"seam edge ({e.a}, {e.b}) is not an input edge");
                Assert.False(input.IsBoundaryEdge(eid), $"seam edge ({e.a}, {e.b}) is a boundary edge");
                var key = e.a < e.b ? (e.a, e.b) : (e.b, e.a);
                Assert.True(seen.Add(key), $"duplicate seam edge ({e.a}, {e.b})");
                expectedLen += input.GetVertex(e.a).Distance(input.GetVertex(e.b));
            }
            Assert.Equal(expectedLen, cut.SeamLength, 12);

            // CutToInputVertex and CutToInputTriangle must match positions and corner order exactly.
            DMesh3 cm = cut.CutMesh;
            Assert.Equal(input.TriangleCount, cm.TriangleCount);
            Assert.Equal(cm.MaxVertexID, cut.CutToInputVertex.Length);
            Assert.Equal(cm.MaxTriangleID, cut.CutToInputTriangle.Length);
            foreach (int cv in cm.VertexIndices()) {
                int iv = cut.CutToInputVertex[cv];
                Assert.Equal(input.GetVertex(iv), cm.GetVertex(cv));
            }
            var mappedInputTris = new System.Collections.Generic.HashSet<int>();
            foreach (int ct in cm.TriangleIndices()) {
                int it = cut.CutToInputTriangle[ct];
                Assert.True(mappedInputTris.Add(it));
                Index3i ctri = cm.GetTriangle(ct);
                Index3i itri = input.GetTriangle(it);
                Assert.Equal(itri.a, cut.CutToInputVertex[ctri.a]);
                Assert.Equal(itri.b, cut.CutToInputVertex[ctri.b]);
                Assert.Equal(itri.c, cut.CutToInputVertex[ctri.c]);
            }
        }

        [Fact]
        public void IsDiscs_RejectsInconsistentWindingDirectly()
        {
            DMesh3 patch = GridPatch(3, 3, flipTriangleAt: 0);
            Assert.False(MeshDiscCut.IsDiscs(patch, out string why));
            Assert.Contains("inconsistent triangle winding", why);
        }

        [Fact]
        public void MeshDiscCut_And_UVAtlas_HandleFlippedBoundaryAndInteriorTriangles()
        {
            foreach (int flip in new[] { 0, 8 }) {
                DMesh3 patch = GridPatch(3, 3, flipTriangleAt: flip);
                var cut = new MeshDiscCut(patch);
                Assert.True(cut.Compute(), cut.Error);
                Assert.Equal(2, cut.Components);
                Assert.True(cut.InconsistentWindingEdges > 0);
                Assert.True(cut.SeamLength > 0);
                Assert.NotEmpty(cut.SeamEdges);
                Assert.True(MeshDiscCut.IsDiscs(cut.CutMesh, out string why), why);
                AssertSeamAndMappingIntegrity(patch, cut);

                var atlas = new UVAtlasGenerator(patch);
                Assert.True(atlas.Compute(), atlas.Error);
                Assert.Equal(UVAtlasStatus.Success, atlas.Status);
                Assert.Equal(cut.InconsistentWindingEdges, atlas.InconsistentWindingEdges);
                Assert.Equal(patch.TriangleCount, atlas.AtlasMesh.TriangleCount);
                Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out why), why);
                Assert.Equal(0, atlas.Overlap.OverlappingPairs);
                Assert.Equal(0, atlas.Overlap.InvertedTriangles);
                Assert.Equal(0, atlas.CollapsedTriangleCount);
                Assert.True(atlas.SeamLength > 0);

                // Finding 1: kills UVAtlasGenerator.compute() leaving isCut = null (normal-based splitting
                // cannot separate turned triangles when budget is 1 or in SingleChart mode).
                var budgetOne = new UVAtlasGenerator(patch) { MaxCharts = 1 };
                Assert.True(budgetOne.Compute(), budgetOne.Error);
                Assert.Equal(UVAtlasStatus.Success, budgetOne.Status);
                Assert.Equal(cut.InconsistentWindingEdges, budgetOne.InconsistentWindingEdges);
                Assert.Equal(0, budgetOne.Overlap.OverlappingPairs);
                Assert.Equal(0, budgetOne.Overlap.InvertedTriangles);
                Assert.True(MeshDiscCut.IsDiscs(budgetOne.AtlasMesh, out why), why);

                var single = new UVAtlasGenerator(patch) { Method = UVAtlasGenerator.Methods.SingleChart };
                Assert.True(single.Compute(), single.Error);
                Assert.Equal(UVAtlasStatus.Success, single.Status);
                Assert.Equal(cut.InconsistentWindingEdges, single.InconsistentWindingEdges);
                Assert.Equal(0, single.Overlap.OverlappingPairs);
                Assert.Equal(0, single.Overlap.InvertedTriangles);
                Assert.True(MeshDiscCut.IsDiscs(single.AtlasMesh, out why), why);
            }
        }

        [Fact]
        public void MeshDiscCut_And_UVAtlas_HandleHoleWithBoundaryEndInconsistentEdge()
        {
            DMesh3 mesh = GridWithHoleFlippingBoundaryEndEdge(out int expectedInconsistent);
            var cut = new MeshDiscCut(mesh);
            Assert.True(cut.Compute(), cut.Error);
            Assert.Equal(expectedInconsistent, cut.InconsistentWindingEdges);
            Assert.True(MeshDiscCut.IsDiscs(cut.CutMesh, out string why), why);
            AssertSeamAndMappingIntegrity(mesh, cut);

            var atlas = new UVAtlasGenerator(mesh) { MaxCharts = 1 };
            Assert.True(atlas.Compute(), atlas.Error);
            Assert.Equal(expectedInconsistent, atlas.InconsistentWindingEdges);
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out why), why);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
        }

        [Fact]
        public void ConeFlattening_NamesInconsistentWindingWhenSplitIntoMultipleComponents()
        {
            DMesh3 patch = GridPatch(3, 3, flipTriangleAt: 8);
            var cf = new ConeFlattening(patch);
            ParameterizationResult res = cf.Compute();
            Assert.False(res.Succeeded);
            Assert.Equal(ParameterizationStatus.InvalidTopology, res.Status);
            Assert.Contains("inconsistently wound", res.Error);
        }

        [Fact]
        public void UVAtlas_RetryCopiesInconsistentWindingEdges()
        {
            // 3 flat single triangles + 1 flipped 2-triangle quad (2 components after winding split)
            // + 1 sphere (needs splitting) = 6 components total.
            var mesh = new DMesh3();
            for (int k = 0; k < 3; ++k) {
                double x = 10 + 3 * k;
                int a = mesh.AppendVertex(new Vector3d(x, 0, 0));
                int b = mesh.AppendVertex(new Vector3d(x + 1, 0, 0));
                int c = mesh.AppendVertex(new Vector3d(x, 1, 0));
                mesh.AppendTriangle(a, b, c);
            }
            int q0 = mesh.AppendVertex(new Vector3d(25, 0, 0));
            int q1 = mesh.AppendVertex(new Vector3d(26, 0, 0));
            int q2 = mesh.AppendVertex(new Vector3d(26, 1, 0));
            int q3 = mesh.AppendVertex(new Vector3d(25, 1, 0));
            mesh.AppendTriangle(q0, q1, q2);
            mesh.AppendTriangle(q0, q3, q2); // flipped relative to first triangle
            var sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 5 }.Generate().MakeDMesh();
            MeshEditor.Append(mesh, sphere);

            var atlas = new UVAtlasGenerator(mesh) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxCharts = 6,
                RetryLimitFrom = 6,
                RetryLimit = 40
            };
            Assert.True(atlas.Compute(), atlas.Error);
            Assert.Equal(40, atlas.ChartLimit);
            Assert.Equal(1, atlas.InconsistentWindingEdges);
        }

        [Fact]
        public void MeshDiscCut_And_UVAtlas_HandleMobiusStrip()
        {
            DMesh3 mobius = MobiusStrip(16, 2);
            var cut = new MeshDiscCut(mobius);
            Assert.True(cut.Compute(), cut.Error);
            Assert.Equal(1, cut.Components);
            Assert.True(cut.InconsistentWindingEdges > 0);
            Assert.True(cut.SeamLength > 0);
            Assert.True(MeshDiscCut.IsDiscs(cut.CutMesh, out string why), why);
            AssertSeamAndMappingIntegrity(mobius, cut);

            var atlas = new UVAtlasGenerator(mobius);
            Assert.True(atlas.Compute(), atlas.Error);
            Assert.Equal(UVAtlasStatus.Success, atlas.Status);
            Assert.Equal(cut.InconsistentWindingEdges, atlas.InconsistentWindingEdges);
            Assert.Equal(mobius.TriangleCount, atlas.AtlasMesh.TriangleCount);
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out why), why);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
            Assert.Equal(0, atlas.CollapsedTriangleCount);
        }

        [Fact]
        public void MeshDiscCut_And_UVAtlas_HandleClosedBoxWithOneFlippedTriangle()
        {
            var box = new DMesh3();
            Vector3d[] pts = {
                new Vector3d(0,0,0), new Vector3d(1,0,0), new Vector3d(1,1,0), new Vector3d(0,1,0),
                new Vector3d(0,0,1), new Vector3d(1,0,1), new Vector3d(1,1,1), new Vector3d(0,1,1)
            };
            foreach (var p in pts) box.AppendVertex(p);
            int[,] tris = {
                {0,3,2},{0,2,1}, {4,5,6},{4,6,7},
                {0,1,5},{0,5,4}, {2,3,7},{2,7,6},
                {0,4,7},{0,7,3}, {1,2,6},{1,6,5}
            };
            for (int i = 0; i < 12; ++i) {
                if (i == 0) box.AppendTriangle(tris[i, 0], tris[i, 2], tris[i, 1]);
                else box.AppendTriangle(tris[i, 0], tris[i, 1], tris[i, 2]);
            }

            var cut = new MeshDiscCut(box);
            Assert.True(cut.Compute(), cut.Error);
            Assert.Equal(2, cut.Components);
            Assert.Equal(3, cut.InconsistentWindingEdges);
            Assert.True(MeshDiscCut.IsDiscs(cut.CutMesh, out string why), why);
            AssertSeamAndMappingIntegrity(box, cut);

            var atlas = new UVAtlasGenerator(box);
            Assert.True(atlas.Compute(), atlas.Error);
            Assert.Equal(UVAtlasStatus.Success, atlas.Status);
            Assert.Equal(3, atlas.InconsistentWindingEdges);
            Assert.Equal(12, atlas.AtlasMesh.TriangleCount);
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out why), why);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
        }

        [Fact]
        public void MeshDiscCut_And_UVAtlas_ReuseResetsInconsistentWindingEdges()
        {
            DMesh3 dirty = GridPatch(3, 3, flipTriangleAt: 8);
            DMesh3 clean = GridPatch(3, 3);

            var cut = new MeshDiscCut(dirty);
            Assert.True(cut.Compute(), cut.Error);
            Assert.True(cut.InconsistentWindingEdges > 0);
            cut.Mesh = clean;
            Assert.True(cut.Compute(), cut.Error);
            Assert.Equal(0, cut.InconsistentWindingEdges);
            var freshCut = new MeshDiscCut(clean);
            Assert.True(freshCut.Compute(), freshCut.Error);
            Assert.Equal(freshCut.Components, cut.Components);
            Assert.Equal(freshCut.SeamLength, cut.SeamLength);

            var atlas = new UVAtlasGenerator(dirty);
            Assert.True(atlas.Compute(), atlas.Error);
            Assert.True(atlas.InconsistentWindingEdges > 0);
            atlas.Mesh = clean;
            Assert.True(atlas.Compute(), atlas.Error);
            Assert.Equal(0, atlas.InconsistentWindingEdges);
            var freshAtlas = new UVAtlasGenerator(clean);
            Assert.True(freshAtlas.Compute(), freshAtlas.Error);
            Assert.Equal(freshAtlas.UV, atlas.UV);
            Assert.Equal(freshAtlas.SeamLength, atlas.SeamLength);
        }

        [Fact]
        public void MeshDiscCut_FlippedPatch_IsDeterministicAndScaleInvariant()
        {
            DMesh3 patch = GridPatch(4, 3, flipTriangleAt: 5);
            var a = new UVAtlasGenerator(patch);
            var b = new UVAtlasGenerator(patch);
            Assert.True(a.Compute(), a.Error);
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(a.ChartCount, b.ChartCount);
            Assert.Equal(a.UV, b.UV);
            Assert.Equal(a.SeamLength, b.SeamLength);
            Assert.Equal(a.InconsistentWindingEdges, b.InconsistentWindingEdges);

            foreach (var s in System.Linq.Enumerable.Where(Similarity.All(), x => x.IsExact)) {
                DMesh3 transformed = Invariance.Transformed(patch, s);
                var tAtlas = new UVAtlasGenerator(transformed);
                Assert.True(tAtlas.Compute(), tAtlas.Error);
                Assert.Equal(a.InconsistentWindingEdges, tAtlas.InconsistentWindingEdges);
                Assert.Equal(a.ChartCount, tAtlas.ChartCount);
                Assert.Equal(a.UV, tAtlas.UV);
            }
        }
    }
}
