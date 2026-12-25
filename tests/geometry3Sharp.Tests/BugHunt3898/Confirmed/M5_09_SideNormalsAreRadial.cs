using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_09_SideNormalsAreRadial
    {
        // MeshGenerators.cs: "generated per-vertex normals". A profile parallel to the axis gives a cylinder; the normal of
        // its side at the point (x, y, z) is (x, 0, z) / r.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void CylinderSide_NormalIsRadial(bool curveAxis)
        {
            var profile = new[] { new Vector3d(1, 5, 0), new Vector3d(1, 10, 0) };
            MeshGenerator gen = curveAxis
                ? (MeshGenerator)new Curve3Curve3RevolveGenerator() { Curve = profile, Axis = new[] { Vector3d.Zero, new Vector3d(0, 5, 0) }, Slices = 8 }
                : new Curve3Axis3RevolveGenerator() { Curve = profile, Slices = 8 };
            gen.Generate();
            for (int k = 0; k < 2 * 9; ++k) {
                Vector3d v = gen.vertices[k], n = (Vector3d)gen.normals[k];
                double dot = n.Dot(new Vector3d(v.x, 0, v.z).Normalized);
                Assert.True(dot > 0.999, "vertex " + v + " has normal " + n);
            }
        }
    }
}
