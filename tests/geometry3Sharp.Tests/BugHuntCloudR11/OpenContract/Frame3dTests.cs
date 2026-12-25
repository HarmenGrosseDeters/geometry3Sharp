using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.OpenContract
{
    // Promise: ToFrameP "Map a point from world coordinates into the local coordinates of the frame", FromFrameP the way back, so the pair
    // is the identity; class comment: for results "whose origin must keep double precision (eg a point on a mesh at UTM coordinates".
    // Input: a float frame at the origin, turned by 45 degrees about Z, widened to Frame3d; point (1e6, 2e6, 0).
    // Exact: the point itself. Whatever rotation the float quaternion stands for, a rotation and its inverse cancel.
    // Expected from the code: (1000000.161, 1999999.919, 0), 0.18 off. Double rounding is 1e-9, limit 1e-6.
    // Cause: the float quaternion has length^2 = 1 - 5.7e-8, rotation * v assumes length 1.
    public class XformA_06_WidenedFrameRoundTrip
    {
        [Fact]
        public void ToFrameUndoesFromFrame()
        {
            Frame3f ff = new Frame3f(Vector3f.Zero, Quaternionf.AxisAngleD(Vector3f.AxisZ, 45f));
            Frame3d f = ff;
            Vector3d p = new Vector3d(1e6, 2e6, 0);
            Vector3d back = f.ToFrameP(f.FromFrameP(p));
            double err = (back - p).Length;
            Assert.True(err < 1e-6, "expected (1000000, 2000000, 0), got (" + back.x + ", " + back.y + ", " + back.z + "), off by " + err);
        }
    }
}
