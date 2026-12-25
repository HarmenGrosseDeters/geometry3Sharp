using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.OpenContract.CylinderB
{
    [Trait("BugHunt", "OpenContract")]
    public class CylinderBTests
    {
        static MeshGenerator.CircularSection Section(float radius, float y)
        {
            return new MeshGenerator.CircularSection(radius, y);
        }

        // signed volume of the generated triangles (positive: counter-clockwise seen from outside)
        static double SignedVolume(MeshGenerator gen)
        {
            double sum = 0;
            for (int i = 0; i < gen.triangles.Count; ++i) {
                Index3i t = gen.triangles[i];
                Vector3d a = gen.vertices[t.a], b = gen.vertices[t.b], c = gen.vertices[t.c];
                sum += a.Dot(b.Cross(c)) / 6;
            }
            return sum;
        }

        // 5 slices make 4 panels in a wedge, so ring vertex 4 is the end of the surface and has u = 1. The code gives 4/5.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Wedge_TextureReachesTheEnd(bool capped)
        {
            MeshGenerator gen = capped
                ? (MeshGenerator)new CappedCylinderGenerator() { EndAngleDeg = 90, Slices = 5, NoSharedVertices = true }
                : new OpenCylinderGenerator() { EndAngleDeg = 90, Slices = 5, NoSharedVertices = true };
            gen.Generate();
            Assert.True(gen.vertices[4].Distance(new Vector3d(0, 0, 1)) < 1e-5, "vertex 4 is the end of the base arc");
            Assert.Equal(0.0, (double)gen.uv[0].x, 5);
            Assert.Equal(1.0, (double)gen.uv[4].x, 5);
        }
    }
}
