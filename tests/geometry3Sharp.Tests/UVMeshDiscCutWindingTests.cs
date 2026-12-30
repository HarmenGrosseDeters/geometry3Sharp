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
                Assert.True(cut.SeamLength > 0);
                Assert.NotEmpty(cut.SeamEdges);
                Assert.True(MeshDiscCut.IsDiscs(cut.CutMesh, out string why), why);
                Assert.Equal(patch.TriangleCount, cut.CutMesh.TriangleCount);

                var atlas = new UVAtlasGenerator(patch);
                Assert.True(atlas.Compute(), atlas.Error);
                Assert.Equal(UVAtlasStatus.Success, atlas.Status);
                Assert.Equal(patch.TriangleCount, atlas.AtlasMesh.TriangleCount);
                Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out why), why);
                Assert.Equal(0, atlas.Overlap.OverlappingPairs);
                Assert.Equal(0, atlas.Overlap.InvertedTriangles);
                Assert.Equal(0, atlas.CollapsedTriangleCount);
                Assert.True(atlas.SeamLength > 0);
            }
        }

        [Fact]
        public void MeshDiscCut_And_UVAtlas_HandleMobiusStrip()
        {
            DMesh3 mobius = MobiusStrip(16, 2);
            var cut = new MeshDiscCut(mobius);
            Assert.True(cut.Compute(), cut.Error);
            Assert.Equal(1, cut.Components);
            Assert.True(cut.SeamLength > 0);
            Assert.True(MeshDiscCut.IsDiscs(cut.CutMesh, out string why), why);
            Assert.Equal(mobius.TriangleCount, cut.CutMesh.TriangleCount);

            var atlas = new UVAtlasGenerator(mobius);
            Assert.True(atlas.Compute(), atlas.Error);
            Assert.Equal(UVAtlasStatus.Success, atlas.Status);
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
            Assert.True(MeshDiscCut.IsDiscs(cut.CutMesh, out string why), why);
            Assert.Equal(12, cut.CutMesh.TriangleCount);

            var atlas = new UVAtlasGenerator(box);
            Assert.True(atlas.Compute(), atlas.Error);
            Assert.Equal(UVAtlasStatus.Success, atlas.Status);
            Assert.Equal(12, atlas.AtlasMesh.TriangleCount);
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out why), why);
            Assert.Equal(0, atlas.Overlap.OverlappingPairs);
            Assert.Equal(0, atlas.Overlap.InvertedTriangles);
        }

        [Fact]
        public void MeshDiscCut_FlippedPatch_IsDeterministic()
        {
            DMesh3 patch = GridPatch(4, 3, flipTriangleAt: 5);
            var a = new UVAtlasGenerator(patch);
            var b = new UVAtlasGenerator(patch);
            Assert.True(a.Compute(), a.Error);
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(a.ChartCount, b.ChartCount);
            Assert.Equal(a.UV, b.UV);
            Assert.Equal(a.SeamLength, b.SeamLength);
        }
    }
}
