using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G3_R2_OpenContractTests
    {
        [Fact]
        public void Line3Ray3_ZeroDirectionRayFarAlongLine()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Ray3d ray = new Ray3d(new Vector3d(1e6, 5e-3, 0.0), Vector3d.Zero);
            DistLine3Ray3 q = new DistLine3Ray3(ray, line).Compute();
            double dist = q.Get();
            Assert.True(Math.Abs(dist - 5e-3) <= 1e-9);
            Assert.True(Math.Abs(q.DistanceSquared - q.LineClosest.DistanceSquared(q.RayClosest)) <= 1e-9);
        }
}
}
