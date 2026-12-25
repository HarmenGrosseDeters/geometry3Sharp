using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.OpenContract
{
    // Promise: the fields "bNoChange" and "maxEdgeLenSqr" (a squared length, so >= 0). When the brush did not move, SculptCurveMove.Apply returns
    // bNoChange = true, maxEdgeLenSqr = 0. Input: the brush moves by 1, but the curve is 100 away (radius 0.5): no vertex changes.
    // Exact: nothing changed: bNoChange = true (or at least max 0). Returned: bNoChange = false, maxEdgeLenSqr = -MaxValue (Interval1d.Empty.b).
    public class IntervalA_06_SculptNothingInBrush
    {
        [Fact]
        public void NoVertexInBrush_IsNoChange()
        {
            DCurve3 curve = new DCurve3(new List<Vector3d>() { new Vector3d(100, 0, 0), new Vector3d(101, 0, 0) }, false);
            SculptCurveMove op = new SculptCurveMove() { Curve = curve, Radius = 0.5 };
            op.BeginDeformation(new Frame3f(new Vector3d(0, 0, 0)));
            SculptCurveDeformation.DeformInfo info = op.UpdateDeformation(new Frame3f(new Vector3d(0, 1, 0)));
            Assert.True(info.bNoChange || info.maxEdgeLenSqr >= 0,
                "expected bNoChange = true or maxEdgeLenSqr >= 0, actual bNoChange = " + info.bNoChange + ", maxEdgeLenSqr = " + info.maxEdgeLenSqr);
        }
    }
}
