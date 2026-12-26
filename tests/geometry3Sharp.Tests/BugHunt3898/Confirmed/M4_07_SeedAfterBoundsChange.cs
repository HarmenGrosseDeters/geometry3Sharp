using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M4_07_SeedAfterBoundsChange
    {
        // AddSeedPoint(x, y) takes a point of the field, like the bounds and the stroke. Setting Bounds afterwards does not move the point:
        // the result must be the same as with the bounds given first. The curve is the circle with (1-d^2)^3 = 0.5 around (10,10),
        // radius sqrt(1 - 0.5^(1/3)), and the seed is its center.
        [Fact]
        public void SeedStaysWhereItWasPut()
        {
            var mq = new MarchingQuads(64, new AxisAlignedBox2f(0, 0, 4, 4), 0.5f);
            mq.AddSeedPoint(10, 10);
            mq.Bounds = new AxisAlignedBox2f(8, 8, 12, 12);
            mq.Polygonize(new ImplicitPoint2d(10, 10, 1));

            double radius = Math.Sqrt(1 - Math.Pow(0.5, 1.0 / 3.0)), length = 0;
            foreach (var e in mq.Stroke.Edges) {
                var a = mq.Stroke.GetVertex(e.v1); var b = mq.Stroke.GetVertex(e.v2);
                length += Math.Sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y));
            }
            Assert.InRange(length, 0.99 * 2 * Math.PI * radius, 1.01 * 2 * Math.PI * radius);
        }
    }
}
