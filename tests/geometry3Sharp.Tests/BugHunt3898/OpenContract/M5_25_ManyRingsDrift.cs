using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M5_25_ManyRingsDrift
    {
        // Revolving by the angle 0 leaves a point where it is, so the first vertex of ring i is the profile point Curve[i].
        // Coordinates are below 20, where single precision resolves 2e-6; the same helix must not get worse with more points.
        [Theory]
        [InlineData(200)]
        [InlineData(10000)]
        public void FirstVertexOfEachRing_IsTheProfilePoint(int rings)
        {
            var axis = new Vector3d[rings];
            var curve = new Vector3d[rings];
            for (int i = 0; i < rings; ++i) {
                double t = 12.0 * i / (rings - 1);
                axis[i] = new Vector3d(3 * Math.Cos(t), 3 * Math.Sin(t), t);
                curve[i] = new Vector3d(3.5 * Math.Cos(t), 3.5 * Math.Sin(t), t);
            }
            var gen = new Curve3Curve3RevolveGenerator() { Curve = curve, Axis = axis, Slices = 3, NoSharedVertices = false, Capped = false };
            gen.Generate();
            double worst = 0;
            for (int i = 0; i < rings; ++i)
                worst = Math.Max(worst, gen.vertices[3 * i].Distance(curve[i]));
            Assert.True(worst < 1e-4, "largest distance " + worst);
        }

    }
}
