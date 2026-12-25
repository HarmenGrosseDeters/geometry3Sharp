using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.OpenContract.PlaneA
{
    [Trait("BugHunt", "OpenContract")]
    public class PlaneATests
    {

        // 0/0 in the UVs of a rect without width or height; the UV rectangle has no width there, so the UV is 0.5
        [Theory]
        [InlineData(0f, 2f)]
        [InlineData(2f, 0f)]
        public void RoundRect_CollapsedSide_UVsAreFinite(float width, float height)
        {
            var gen = new RoundRectGenerator() { Width = width, Height = height, Radius = 0,
                UVMode = RoundRectGenerator.UVModes.CenteredUVRectangle };
            gen.Generate();
            for (int i = 0; i < gen.vertices.Count; ++i) {
                double collapsed = width == 0 ? gen.uv[i].x : gen.uv[i].y;
                Assert.True(Math.Abs(collapsed - 0.5) < 1e-6, "UV of vertex " + i + " is " + collapsed);
            }
        }

        // the winding is fixed, so for these maps the triangles face against the vertex normals
        [Theory]
        [InlineData(3, 1, false)]
        [InlineData(3, 1, true)]
        [InlineData(1, 2, false)]
        [InlineData(2, 3, false)]
        public void IndicesMap_CyclicAxes_TrianglesFaceAlongNormal(int a, int b, bool gridded)
        {
            TrivialRectGenerator gen = gridded ? new GriddedRectGenerator() { EdgeVertices = 3 } : new TrivialRectGenerator();
            gen.Width = 2;
            gen.Height = 3;
            gen.IndicesMap = new Index2i(a, b);
            int axis = 6 - a - b;    // the axis that is left, 1-based; 2 is the default Normal
            gen.Normal = new Vector3f(axis == 1 ? 1 : 0, axis == 2 ? 1 : 0, axis == 3 ? 1 : 0);
            gen.Generate();
            for (int t = 0; t < gen.triangles.Count; ++t) {
                double facing = AreaVector(gen, t)[axis - 1];
                Assert.True(facing > 0, "triangle " + t + " faces against Normal: " + facing);
            }
        }

        static Vector3d AreaVector(MeshGenerator gen, int t)
        {
            Index3i tri = gen.triangles[t];
            Vector3d a = gen.vertices[tri.a], b = gen.vertices[tri.b], c = gen.vertices[tri.c];
            return 0.5 * (b - a).Cross(c - a);
        }
    }
}
