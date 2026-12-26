using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> A triangle with collinear corners, and reuse (issue 3916, wave 3 package 2: L1; C32) </summary>
    public class IntrLine2Triangle2Tests
    {
        static readonly Triangle2d Flat = new Triangle2d(new Vector2d(0, 0), new Vector2d(1, 1), new Vector2d(5, 5));

        [Fact]
        public void LineAcrossACollinearTriangle_IsAPoint()
        {
            var q = new IntrLine2Triangle2(new Line2d(new Vector2d(2, 2), new Vector2d(0.6, 0.8)), Flat);
            Assert.True(q.Find());
            Assert.Equal(IntersectionType.Point, q.Type);
            Assert.Equal(1, q.Quantity);
            Assert.True(q.Point0.Distance(new Vector2d(2, 2)) < 1e-12);
        }

        [Fact]
        public void LineAlongACollinearTriangle_IsTheWholeSegment()
        {
            var q = new IntrLine2Triangle2(new Line2d(Vector2d.Zero, new Vector2d(1, 1).Normalized), Flat);
            Assert.True(q.Find());
            Assert.Equal(IntersectionType.Segment, q.Type);
            Assert.True(System.Math.Abs(q.Point0.Distance(q.Point1) - Flat.V0.Distance(Flat.V2)) < 1e-12);
        }

        [Fact]
        public void InvalidQueryAfterAHit_LeavesNoQuantity()
        {
            var q = new IntrLine2Triangle2(new Line2d(Vector2d.Zero, Vector2d.AxisX),
                new Triangle2d(new Vector2d(1, -1), new Vector2d(2, -1), new Vector2d(1, 1)));
            Assert.True(q.Find());
            Assert.Equal(2, q.Quantity);
            q.Line = new Line2d(new Vector2d(double.NaN, 0), Vector2d.AxisX);
            Assert.False(q.Find());
            Assert.Equal(0, q.Quantity);
        }
    }
}
