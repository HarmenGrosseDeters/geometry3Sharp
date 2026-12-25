using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> An empty box, the bounds of an empty mesh, is hit by nothing (issue 3916, wave 3 package 2: L4) </summary>
    public class IntrLine3AxisAlignedBox3Tests
    {
        [Theory]
        [InlineData(1, 1, 1)]
        [InlineData(1, 0, 0)]
        [InlineData(-1, 2, -3)]
        public void EmptyBox_TestFindAndRayEntrySayNo(double x, double y, double z)
        {
            var dir = new Vector3d(x, y, z).Normalized;
            var empty = new DMesh3().CachedBounds;
            var line = new IntrLine3AxisAlignedBox3(new Line3d(Vector3d.Zero, dir), empty);
            Assert.False(line.Test());
            Assert.False(line.Find());
            var ray = new Ray3d(new Vector3d(1, 2, 3), dir);
            Assert.False(IntrRay3AxisAlignedBox3.Intersects(ref ray, ref empty));
            Assert.False(IntrRay3AxisAlignedBox3.FindRayIntersectT(ref ray, ref empty, out double entry));
            var q = new IntrRay3AxisAlignedBox3(ray, empty);
            Assert.False(q.Test());
            Assert.False(q.Find());
        }

        [Fact]
        public void BoxOfOnePoint_IsStillHit()
        {
            var box = new AxisAlignedBox3d(new Vector3d(1, 1, 1), new Vector3d(1, 1, 1));
            Assert.True(new IntrLine3AxisAlignedBox3(new Line3d(Vector3d.Zero, Vector3d.One.Normalized), new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)).Test());
            Assert.True(new IntrLine3AxisAlignedBox3(new Line3d(new Vector3d(0, 1, 1), Vector3d.AxisX), box).Test());
        }
    }
}
