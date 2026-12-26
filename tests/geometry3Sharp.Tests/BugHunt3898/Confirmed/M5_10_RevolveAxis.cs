using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_10_RevolveAxis
    {
        // RevolveAxis is the index of the frame axis to revolve about (0 = X, 1 = Y, 2 = Z, as in Frame3f.GetAxis).
        // Revolving about Z keeps the z coordinate and the distance to the Z axis of each profile point.
        [Fact]
        public void RevolveAxisTwo_RevolvesAboutZ()
        {
            var gen = new Curve3Axis3RevolveGenerator() {
                Curve = new[] { new Vector3d(2, 0, 0), new Vector3d(2, 0, 3) }, RevolveAxis = 2, Slices = 8, Capped = false
            };
            gen.Generate();
            for (int k = 0; k < gen.vertices.Count; ++k) {
                Vector3d v = gen.vertices[k];
                double z = k < 9 ? 0 : 3;
                Assert.True(Math.Abs(v.z - z) < 1e-5 && Math.Abs(Math.Sqrt(v.x * v.x + v.y * v.y) - 2) < 1e-5, "vertex " + k + ": " + v);
            }
        }
    }
}
