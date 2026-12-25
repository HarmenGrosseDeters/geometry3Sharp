using System.Globalization;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.OpenContract
{
    public class AxisAlignedBox2dOpenContractTests
    {
        [Fact]
        public void Contains_PointOnBoundary_ReturnsFalseDueToStrictInequality()
        {
            AxisAlignedBox2d box = AxisAlignedBox2d.UnitPositive;
            Vector2d corner = box.GetCorner(0);

            // SampleT(0,0) is documented as "Point inside box where t,s are in range [0,1]",
            // and AxisAlignedBox3d / AxisAlignedBox2i treat Contains as closed [Min, Max].
            Assert.True(box.Contains(corner));
        }

        [Fact]
        public void Contains_SelfBox_ReturnsFalseDueToStrictInequality()
        {
            AxisAlignedBox2d box = AxisAlignedBox2d.UnitPositive;

            // Containment is reflexive for closed boxes (matching AxisAlignedBox3d / AxisAlignedBox2i).
            Assert.True(box.Contains(box));
        }

        [Fact]
        public void Contract_RadiusExceedingHalfDimension_InvertsBox()
        {
            AxisAlignedBox2d box = new AxisAlignedBox2d(0.0, 0.0, 2.0, 2.0);
            box.Contract(2.0);

            // AxisAlignedBox3d.Contract (same comment) clamps to Center so Min <= Max is preserved.
            Assert.True(box.Min.x <= box.Max.x && box.Min.y <= box.Max.y,
                string.Format(CultureInfo.InvariantCulture,
                    "Contract(2.0) inverted [0,2]x[0,2] to Min=({0:R},{1:R}), Max=({2:R},{3:R})",
                    box.Min.x, box.Min.y, box.Max.x, box.Max.y));
        }

        [Fact]
        public void Scale_NegativeFactor_InvertsBox()
        {
            AxisAlignedBox2d box = new AxisAlignedBox2d(1.0, 2.0, 4.0, 6.0);
            box.Scale(-1.0);

            // Scaling [1,4]x[2,6] by -1 maps it to [-4,-1]x[-6,-2] (Width=3, Height=4), not an inverted box.
            Assert.Equal(-4.0, box.Min.x);
            Assert.Equal(-6.0, box.Min.y);
            Assert.Equal(-1.0, box.Max.x);
            Assert.Equal(-2.0, box.Max.y);
        }

        [Fact]
        public void Contain_NaNPoint_SilentlyIgnoresNaN()
        {
            AxisAlignedBox2d box = AxisAlignedBox2d.UnitPositive;
            box.Contain(new Vector2d(double.NaN, double.NaN));

            // AxisAlignedBox2f.Contain, AxisAlignedBox3d.Contain, and AxisAlignedBox2d(Vector2d, Vector2d)
            // all propagate NaN via Math.Min/Max instead of silently leaving the box unchanged.
            Assert.True(double.IsNaN(box.Min.x) && double.IsNaN(box.Max.x),
                string.Format(CultureInfo.InvariantCulture,
                    "Expected NaN propagation, got Min=({0:R},{1:R}), Max=({2:R},{3:R})",
                    box.Min.x, box.Min.y, box.Max.x, box.Max.y));
        }

        [Fact]
        public void Intersect_FlatBoxOverlappingBox_ReturnsEmptyWhileIntersectsIsTrue()
        {
            AxisAlignedBox2d segBox = new AxisAlignedBox2d(0.0, 5.0, 10.0, 5.0);
            AxisAlignedBox2d box = new AxisAlignedBox2d(2.0, 0.0, 8.0, 10.0);

            Assert.True(segBox.Intersects(box));

            AxisAlignedBox2d overlap = segBox.Intersect(box);

            // Intersects reports true for closed overlap, yet Intersect discards zero-height overlap as Empty.
            Assert.Equal(2.0, overlap.Min.x);
            Assert.Equal(5.0, overlap.Min.y);
            Assert.Equal(8.0, overlap.Max.x);
            Assert.Equal(5.0, overlap.Max.y);
        }
    }
}
