using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Picking a short curve segment from far away (issue 3916, wave 3 package 2: L7) </summary>
    public class CurveUtilsRayTests
    {
        [Fact]
        public void TwoMillimetreSegment_PickedFrom100Kilometres()
        {
            var r = new Random(7);
            for (int i = 0; i < 500; i++) {
                var a = new Vector3d(10 * r.NextDouble(), 10 * r.NextDouble(), 10 * r.NextDouble());
                var curve = new DCurve3(new List<Vector3d> { a, a + new Vector3d(0.002, 0, 0) }, false);
                Vector3d aim = a + new Vector3d(0.002 * r.NextDouble(), 0.0004, 0);
                Vector3d dir = new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, 1).Normalized;
                var ray = new Ray3d(aim - 100000 * dir, dir);
                Assert.True(CurveUtils.FindClosestRayIntersection(curve, 0.0006, ray, out double t), $"pick {i}");
                Assert.InRange(t, 99999.99, 100000.01);
            }
        }
    }
}
