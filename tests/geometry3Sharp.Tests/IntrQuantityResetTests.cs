using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> An invalid query leaves no intersection count behind (issue 3916, wave 2 package 5: C32) </summary>
    public class IntrQuantityResetTests
    {
        [Fact]
        public void EveryIntersectionClass_InvalidQuery_HasQuantityZero()
        {
            var bad2 = new Line2d(new Vector2d(double.NaN, 0), Vector2d.AxisX);
            var bad3 = new Vector3d(double.NaN, 0, 0);
            var seg2 = new Segment2d(Vector2d.Zero, Vector2d.AxisX);
            var badSeg2 = new Segment2d(new Vector2d(double.NaN, 0), Vector2d.AxisX, 1);
            var tri2 = new Triangle2d(Vector2d.Zero, Vector2d.AxisX, Vector2d.AxisY);
            var box = new Box3d(new AxisAlignedBox3d(-Vector3d.One, Vector3d.One));
            var aabb = new AxisAlignedBox3d(-Vector3d.One, Vector3d.One);

            var a = new IntrLine2Line2(bad2, bad2) { Quantity = 7 };
            var b = new IntrLine2Segment2(bad2, seg2) { Quantity = 7 };
            var c = new IntrLine2Triangle2(bad2, tri2) { Quantity = 7 };
            var d = new IntrSegment2Segment2(badSeg2, seg2) { Quantity = 7 };
            var e = new IntrSegment2Triangle2(badSeg2, tri2) { Quantity = 7 };
            var f = new IntrLine3AxisAlignedBox3(new Line3d(bad3, Vector3d.AxisX), aabb) { Quantity = 7 };
            var g = new IntrLine3Box3(new Line3d(bad3, Vector3d.AxisX), box) { Quantity = 7 };
            var h = new IntrRay3AxisAlignedBox3(new Ray3d(bad3, Vector3d.AxisX), aabb) { Quantity = 7 };
            var i = new IntrRay3Box3(new Ray3d(bad3, Vector3d.AxisX), box) { Quantity = 7 };
            var j = new IntrSegment3Box3(new Segment3d(bad3, Vector3d.AxisX, 1), box, true) { Quantity = 7 };

            a.Find(); b.Find(); c.Find(); d.Find(); e.Find(); f.Find(); g.Find(); h.Find(); i.Find(); j.Find();
            Assert.Equal(new int[10], new[] { a.Quantity, b.Quantity, c.Quantity, d.Quantity, e.Quantity,
                                              f.Quantity, g.Quantity, h.Quantity, i.Quantity, j.Quantity });
            Assert.All(new[] { a.Result, b.Result, c.Result, d.Result, e.Result, f.Result, g.Result, h.Result, i.Result, j.Result },
                       r => Assert.Equal(IntersectionResult.InvalidQuery, r));
        }
    }
}
