using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_08_UvAroundReachesOne
    {
        // With NoSharedVertices the seam gets its own vertices (MeshGenerators.cs, class comment), at the angle 2 pi, so that
        // the texture coordinate around runs from 0 to 1, as in the cylinder generators (k / Slices): vertex j has j / Slices.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SeamVertex_HasUvOneAround(bool curveAxis)
        {
            var profile = new[] { new Vector3d(1, 0, 0), new Vector3d(1, 2, 0) };
            MeshGenerator gen = curveAxis
                ? (MeshGenerator)new Curve3Curve3RevolveGenerator() { Curve = profile, Axis = new[] { Vector3d.Zero, new Vector3d(0, 2, 0) }, Slices = 4 }
                : new Curve3Axis3RevolveGenerator() { Curve = profile, Slices = 4 };
            gen.Generate();
            Assert.True(gen.vertices[4].Distance(gen.vertices[0]) < 1e-5);     // the doubled seam vertex
            for (int j = 0; j <= 4; ++j)
                Assert.Equal(j / 4.0, gen.uv[j].y, 5);
        }
    }
}
