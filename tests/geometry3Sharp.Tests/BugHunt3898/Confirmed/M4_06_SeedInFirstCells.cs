using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M4_06_SeedInFirstCells
    {
        class Line : ImplicitField2d
        {
            public bool Horizontal;
            public float Value(float x, float y) { return (Horizontal ? y : x) - 0.05f; }
            public void Gradient(float x, float y, ref float gx, ref float gy) { gx = Horizontal ? 0 : 1; gy = Horizontal ? 1 : 0; }
            public AxisAlignedBox2f Bounds { get { return new AxisAlignedBox2f(0, 0, 1, 1); } }
        }

        // The iso curve is the line y = 0.05 (or x = 0.05), which crosses the bounds [0,1]^2 from side to side; the seed (0.5, 0.05)
        // lies exactly on it and inside the bounds. MarchingQuads is documented as "polyline extraction from scalar field", so the
        // stroke must be that line, with a length of 1 (cells of 0.1: the line is in the first row or column of cells).
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void SeedOnTheCurveInTheFirstRowOrColumn_GivesTheCurve(bool horizontal)
        {
            var mq = new MarchingQuads(10, new AxisAlignedBox2f(0, 0, 1, 1), 0);
            if (horizontal) mq.AddSeedPoint(0.5f, 0.05f); else mq.AddSeedPoint(0.05f, 0.5f);
            mq.Polygonize(new Line() { Horizontal = horizontal });
            double length = 0;
            foreach (var e in mq.Stroke.Edges) {
                var a = mq.Stroke.GetVertex(e.v1); var b = mq.Stroke.GetVertex(e.v2);
                length += Math.Sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y));
            }
            Assert.Equal(1.0, length, 3);
        }
    }
}
