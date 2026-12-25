using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
    public class WindA_02_TransformedEmptyBox
    {
        // Promise: "AABB of transformed AABB (corners)"; AxisAlignedBox3d.Empty is the "Inverted empty-box sentinel".
        // Input: the bounds of a mesh without vertices, moved by (1,0,0). A moved empty set is empty (Max < Min).
        // The code takes the 8 corners of the inverted box, at +-MaxValue: [-MaxValue, MaxValue]^3, which contains every point.
        [Fact]
        public void MovedBoundsOfEmptyMeshAreEmpty()
        {
            AxisAlignedBox3d empty = new DMesh3().GetBounds();
            Func<Vector3d, Vector3d> move = (v) => v + new Vector3d(1, 0, 0);
            AxisAlignedBox3d r = BoundsUtil.Bounds(ref empty, move);
            Assert.False(r.Contains(new Vector3d(5, 0, 0)),
                "expected an empty box, actual one that contains (5,0,0): min.x " + r.Min.x.ToString("R") + " max.x " + r.Max.x.ToString("R"));
        }
    }
}
