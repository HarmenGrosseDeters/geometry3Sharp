using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_13_RepeatedAxisPoint
    {
        // The axis curve (0,0,0), (0,0,0), (5,0,0) is the segment on the X axis. Revolving the profile z = 1, x = 0 .. 5
        // about it gives a cylinder: every vertex has the distance 1 to the X axis.
        [Fact]
        public void RepeatedFirstAxisPoint_StillRevolvesAboutTheAxis()
        {
            var gen = new Curve3Curve3RevolveGenerator() {
                Curve = new[] { new Vector3d(0, 0, 1), new Vector3d(5, 0, 1) },
                Axis = new[] { Vector3d.Zero, Vector3d.Zero, new Vector3d(5, 0, 0) }, Slices = 8, Capped = false
            };
            gen.Generate();
            for (int k = 0; k < gen.vertices.Count; ++k) {
                Vector3d v = gen.vertices[k];
                Assert.True(Math.Abs(Math.Sqrt(v.y * v.y + v.z * v.z) - 1) < 1e-4, "vertex " + k + ": " + v);
            }
        }
    }
}
