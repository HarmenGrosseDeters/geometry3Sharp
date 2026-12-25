using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.OpenContract
{
    // Promise: "Length" of an interval, Interval1d.Empty is the empty interval (IntersectionWith returns it for disjoint intervals).
    // The length of the empty set is 0; AxisAlignedBox2d/3d.Width/Height/Depth clamp the same sentinel with Math.Max(.., 0).
    // Input: [0,1] and [2,3], no common point. Exact: length 0, squared length 0.
    // Returned: Length = -MaxValue - MaxValue = -infinity, LengthSquared = +infinity.
    public class IntervalA_01_EmptyLength
    {
        [Fact]
        public void DisjointIntersection_HasLengthZero()
        {
            Interval1d second = new Interval1d(2.0, 3.0);
            Interval1d common = new Interval1d(0.0, 1.0).IntersectionWith(ref second);
            Assert.True(common.Length == 0 && common.LengthSquared == 0,
                "expected Length 0 and LengthSquared 0, actual " + common.Length + " and " + common.LengthSquared);
        }

        [Fact]
        public void ExtentsOfEmptyMesh_HaveLengthZero()
        {
            Interval1d extents = MeshMeasurements.ExtentsOnAxis(new DMesh3(), new Vector3d(1, 0, 0));
            Assert.True(extents.Length == 0, "expected 0, actual " + extents.Length);
        }
    }
}
