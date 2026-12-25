using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.OpenContract
{
    public class AxisAlignedBox3dOpenContractTests
    {
        [Fact]
        public void Intersect_FlatBoxStrictlyInsideBox_PreservesFlatIntersection()
        {
            AxisAlignedBox3d big = new AxisAlignedBox3d(-1, -1, -1, 1, 1, 1);
            AxisAlignedBox3d flat = new AxisAlignedBox3d(0, 0, 0, 0.5, 0.5, 0);
            Assert.True(big.Contains(flat));
            Assert.True(big.Intersects(flat));
            AxisAlignedBox3d inter = big.Intersect(flat);
            Assert.Equal(flat, inter);
        }

        [Fact]
        public void Equals_BoxWithNaN_IsReflexive()
        {
            AxisAlignedBox3d nanBox = new AxisAlignedBox3d(double.NaN, 0, 0, 1, 1, 1);
            Assert.True(nanBox.Equals(nanBox));
            var set = new HashSet<AxisAlignedBox3d> { nanBox };
            Assert.Contains(nanBox, set);
        }

        [Fact]
        public void Empty_Center_DoesNotReturnFiniteOrigin()
        {
            Vector3d center = AxisAlignedBox3d.Empty.Center;
            bool isFinite = !double.IsNaN(center.x) && !double.IsInfinity(center.x)
                         && !double.IsNaN(center.y) && !double.IsInfinity(center.y)
                         && !double.IsNaN(center.z) && !double.IsInfinity(center.z);
            Assert.False(isFinite, "Empty.Center returned finite point " + center.ToString());
        }

        [Fact]
        public void Scale_NegativeFactors_DoesNotInvertBox()
        {
            AxisAlignedBox3d box = new AxisAlignedBox3d(0, 0, 0, 2, 2, 2);
            box.Scale(-1.0, -1.0, -1.0);
            Assert.True(box.Min.x <= box.Max.x && box.Min.y <= box.Max.y && box.Min.z <= box.Max.z,
                "Scale(-1,-1,-1) inverted box: Min=" + box.Min.ToString() + ", Max=" + box.Max.ToString());
        }

        [Fact]
        public void Contains_EmptyBox_IsConsistentAcrossValidBoxes()
        {
            bool unitContainsEmpty = AxisAlignedBox3d.UnitPositive.Contains(AxisAlignedBox3d.Empty);
            bool infContainsEmpty = AxisAlignedBox3d.Infinite.Contains(AxisAlignedBox3d.Empty);
            Assert.Equal(unitContainsEmpty, infContainsEmpty);
        }

        [Fact]
        public void Expand_NegativeRadiusExceedingHalfExtent_DoesNotInvertBox()
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.UnitPositive;
            box.Expand(-1.0);
            Assert.True(box.Min.x <= box.Max.x && box.Min.y <= box.Max.y && box.Min.z <= box.Max.z,
                "Expand(-1.0) inverted box: Min=" + box.Min.ToString() + ", Max=" + box.Max.ToString());
        }
    }
}
