using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.Confirmed.PlaneA
{
    [Trait("BugHunt", "Confirmed")]
    public class PlaneATests
    {
        // "Set values to negative to mirror on that axis", but Generate() refuses negative values
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void IndicesMap_NegativeValue_MirrorsThatAxis(bool gridded)
        {
            TrivialRectGenerator gen = gridded ? new GriddedRectGenerator() { EdgeVertices = 4 } : new TrivialRectGenerator();
            gen.Width = 3;
            gen.Height = 5;
            gen.IndicesMap = new Index2i(-1, 3);
            gen.Generate();
            Assert.Equal(gridded ? 16 : 4, gen.vertices.Count);
            for (int i = 0; i < gen.vertices.Count; ++i) {
                Vector3d v = gen.vertices[i];
                Vector2f uv = gen.uv[i];
                Assert.True(Math.Abs(v.x - (1.5 - 3.0 * uv.x)) < 1e-5, "x of vertex " + i + " is " + v.x);
                Assert.True(v.y == 0, "y of vertex " + i + " is " + v.y);
                Assert.True(Math.Abs(v.z - (-2.5 + 5.0 * uv.y)) < 1e-5, "z of vertex " + i + " is " + v.z);
            }
        }

        // the corner arcs take radius and angle from differences of positions rounded to float at the size of Width
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void RoundRect_LongStrip_CornersKeepTheirHeight(bool sharp)
        {
            var gen = new RoundRectGenerator() { Width = 1e6f, Height = 1, Radius = 0.01f, CornerSteps = 1 };
            if (sharp)
                gen.SharpCorners = RoundRectGenerator.Corner.BottomLeft | RoundRectGenerator.Corner.BottomRight
                    | RoundRectGenerator.Corner.TopRight | RoundRectGenerator.Corner.TopLeft;
            gen.Generate();
            Assert.Equal(16, gen.vertices.Count);
            // one vertex per corner after the 12 of the inner cross: bottom left, bottom right, top right, top left
            double height = sharp ? 0.5 : 0.49 + 0.01 * Math.Sqrt(0.5);
            for (int j = 0; j < 4; ++j) {
                double expected = j < 2 ? -height : height;
                double z = gen.vertices[12 + j].z;
                Assert.True(Math.Abs(z - expected) < 1e-5, "corner " + j + ": z is " + z + ", expected " + expected);
            }
        }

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

        // O1: the default radius on a rect of height 0.1; a refusal would be fine too
        [Fact]
        public void RoundRect_RadiusAboveHalfSide_NoTurnedTriangles()
        {
            var gen = new RoundRectGenerator() { Width = 1, Height = 0.1f, Radius = 0.1f };
            try {
                gen.Generate();
            } catch (Exception) {
                return;
            }
            for (int t = 0; t < gen.triangles.Count; ++t) {
                double facing = AreaVector(gen, t).y;
                Assert.True(facing > -1e-7, "triangle " + t + " is turned over: " + facing);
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
