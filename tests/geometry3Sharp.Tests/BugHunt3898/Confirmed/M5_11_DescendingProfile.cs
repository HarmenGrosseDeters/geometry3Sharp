using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_11_DescendingProfile
    {
        // MeshGenerators.cs:15: "By default triangles are counter-clockwise seen from outside, ie normals point outward and
        // closed generated meshes have positive volume." Prism over a regular octagon with r = 1, height 2:
        // volume = 2 * (8 / 2) * sin(45 deg) = 5.65685, whichever end of the profile comes first.
        [Theory]
        [InlineData(0.0, 2.0)]
        [InlineData(2.0, 0.0)]
        public void ClosedMesh_HasPositiveVolume(double y0, double y1)
        {
            DMesh3 mesh = new Curve3Axis3RevolveGenerator() {
                Curve = new[] { new Vector3d(1, y0, 0), new Vector3d(1, y1, 0) }, Slices = 8, NoSharedVertices = false
            }.Generate().MakeDMesh();
            Assert.True(mesh.IsClosed());
            double volume = 0;
            foreach (Index3i t in mesh.Triangles())
                volume += mesh.GetVertex(t.a).Dot(mesh.GetVertex(t.b).Cross(mesh.GetVertex(t.c))) / 6;
            Assert.Equal(8 * Math.Sin(Math.PI / 4), volume, 4);
        }
    }
}
