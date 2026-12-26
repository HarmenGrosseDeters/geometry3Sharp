using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M4_08_StrokeLeavesBounds
    {
        class LineX : ImplicitField2d
        {
            public float Value(float x, float y) { return x - 1.55f; }
            public void Gradient(float x, float y, ref float gx, ref float gy) { gx = 1; gy = 0; }
            public AxisAlignedBox2f Bounds { get { return new AxisAlignedBox2f(0, 0, 4, 1); } }
        }

        // MarchingQuads gets the bounds to work in. Bounds [0,4]x[0,1], curve x = 1.55: the part of the curve inside the bounds has y from 0
        // to 1. No documentation says that the bounds are extended to a square, so no vertex may be more than one cell (0.1) outside.
        [Fact]
        public void BoundsThatAreNotSquare_LimitTheStroke()
        {
            var mq = new MarchingQuads(40, new AxisAlignedBox2f(0, 0, 4, 1), 0);
            mq.AddSeedPoint(1.55f, 0.5f);
            mq.Polygonize(new LineX());
            Assert.True(mq.Stroke.VertexCount > 0);
            foreach (var v in mq.Stroke.Vertices)
                Assert.True(v.y >= -0.10001 && v.y <= 1.10001, $"vertex ({v.x}, {v.y}) is outside of the bounds");
        }
    }
}
