using System;
using System.Globalization;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.Confirmed
{
    public class AxisAlignedBox3dConfirmedTests
    {
        [Fact]
        public void DistanceSquared_PointWithNaN_DoesNotReturnZero()
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.UnitPositive;
            double d2 = box.DistanceSquared(new Vector3d(double.NaN, 0.5, 0.5));
            Assert.True(double.IsNaN(d2), "Expected NaN for NaN query point, got " + d2.ToString("R", CultureInfo.InvariantCulture));
        }

        [Fact]
        public void Distance_PointWithNaN_DoesNotReturnZero()
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.UnitPositive;
            double d = box.Distance(new Vector3d(double.NaN, 0.5, 0.5));
            Assert.True(double.IsNaN(d), "Expected NaN for NaN query point, got " + d.ToString("R", CultureInfo.InvariantCulture));
        }

        [Fact]
        public void SignedDistance_PointWithNaN_DoesNotReturnZero()
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.UnitPositive;
            double sd = box.SignedDistance(new Vector3d(double.NaN, 0.5, 0.5));
            Assert.True(double.IsNaN(sd), "Expected NaN for NaN query point, got " + sd.ToString("R", CultureInfo.InvariantCulture));
        }

        [Fact]
        public void Intersects_NaNBox_ReturnsFalse()
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.UnitPositive;
            AxisAlignedBox3d nanBox = new AxisAlignedBox3d(double.NaN, 0, 0, double.NaN, 1, 1);
            Assert.False(box.Intersects(nanBox));
        }

        [Fact]
        public void Intersects_InfiniteSpanBoxWithEmpty_ReturnsFalse()
        {
            AxisAlignedBox3d allSpace = new AxisAlignedBox3d(
                double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity,
                double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
            Assert.False(allSpace.Intersects(AxisAlignedBox3d.Empty));
        }

        [Fact]
        public void Intersects_FlatAxisAlignedBoxWithItself_ReturnsTrue()
        {
            // AABB of a unit square / axis-aligned triangle in the z = 0 plane.
            AxisAlignedBox3d flat = new AxisAlignedBox3d(0, 0, 0, 1, 1, 0);
            AxisAlignedBox3d enclosing = new AxisAlignedBox3d(-1, -1, -1, 2, 2, 2);
            Assert.True(flat.Contains(flat));
            Assert.True(enclosing.Intersects(flat));
            Assert.True(flat.Intersects(flat));
        }

        [Fact]
        public void DistanceSquared_RefBox_StrictlyContainedBox_ReturnsZero()
        {
            AxisAlignedBox3d big = new AxisAlignedBox3d(-1e9, 0, 0, 5e-8, 1, 1);
            AxisAlignedBox3d inside = new AxisAlignedBox3d(4e-8, 0, 0, 5e-8, 1, 1);
            Assert.True(big.Contains(inside));
            Assert.True(big.Intersects(inside));
            double d2 = big.DistanceSquared(ref inside);
            Assert.Equal(0.0, d2);
        }

        [Fact]
        public void Contract_EmptyBox_RemainsEmpty()
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            box.Contract(1.0);
            Assert.Equal(AxisAlignedBox3d.Empty, box);
        }

        [Fact]
        public void Contracted_EmptyBox_RemainsEmpty()
        {
            AxisAlignedBox3d contracted = AxisAlignedBox3d.Empty.Contracted(1.0);
            Assert.Equal(AxisAlignedBox3d.Empty, contracted);
        }

        [Fact]
        public void Contract_LargeBoxByHalfWidth_DoesNotInvert()
        {
            AxisAlignedBox3d box = new AxisAlignedBox3d(-7e-8, 0, 0, 1e9, 1, 1);
            double r = box.Extents.x;
            box.Contract(r);
            Assert.True(box.Min.x <= box.Max.x,
                "Contract inverted x-interval: Min.x=" + box.Min.x.ToString("R", CultureInfo.InvariantCulture)
                + " > Max.x=" + box.Max.x.ToString("R", CultureInfo.InvariantCulture));
        }

        [Fact]
        public void ImplicitFromBox3f_Empty_EqualsEmpty()
        {
            AxisAlignedBox3d converted = AxisAlignedBox3f.Empty;
            Assert.Equal(AxisAlignedBox3d.Empty, converted);
        }

        [Fact]
        public void CompareTo_BoxWithNaN_IsReflexiveAndAntisymmetric()
        {
            AxisAlignedBox3d nanBox = new AxisAlignedBox3d(double.NaN, 0, 0, 1, 1, 1);
            AxisAlignedBox3d unit = AxisAlignedBox3d.UnitPositive;
            Assert.Equal(0, nanBox.CompareTo(nanBox));
            int ab = nanBox.CompareTo(unit);
            int ba = unit.CompareTo(nanBox);
            Assert.Equal(-ab, ba);
        }
    }
}
