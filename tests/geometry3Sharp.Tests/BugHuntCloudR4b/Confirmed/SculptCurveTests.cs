using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.Confirmed
{
    public class Frame3fB_10_SculptMoveEdgeLengths
    {
        // SculptCurveMove.Apply: "returns max edge length of moved vertices, after deformation".
        // Input: open curve (0,0,0),(1,0,0),(2,0,0), brush radius 100 with weight 1 everywhere, moved by (0,3,0): a rigid move.
        // Exact: both edges keep length 1, min = max = 1 (squared). The code measures from the moved vertex to the old position
        // of its neighbour: 1 + 9 = 10 for both.
        [Fact]
        public void RigidMoveKeepsEdgeLengths()
        {
            DCurve3 curve = new DCurve3();
            curve.AppendVertex(new Vector3d(0, 0, 0));
            curve.AppendVertex(new Vector3d(1, 0, 0));
            curve.AppendVertex(new Vector3d(2, 0, 0));
            SculptCurveMove op = new SculptCurveMove() { Curve = curve, Radius = 100, WeightFunc = (d, r) => 1.0 };
            op.BeginDeformation(new Frame3f(new Vector3f(1.0f, 0.0f, 0.0f)));
            SculptCurveDeformation.DeformInfo info = op.UpdateDeformation(new Frame3f(new Vector3f(1.0f, 3.0f, 0.0f)));
            for (int i = 0; i < 3; ++i)
                Assert.True((curve[i] - new Vector3d(i, 3, 0)).Length < 1e-6, "setup: vertex " + i + " is at " + curve[i]);
            Assert.True(Math.Abs(info.maxEdgeLenSqr - 1) < 1e-5 && Math.Abs(info.minEdgeLenSqr - 1) < 1e-5,
                "expected min = max = 1, got min = " + info.minEdgeLenSqr + ", max = " + info.maxEdgeLenSqr);
        }
    }

    public class Frame3fB_11_SculptMoveSlowBrush
    {
        // SculptCurveMove.Apply: "if we did not move brush far enough, don't do anything". The brush has moved far enough once
        // the small steps add up.
        // Input: the curve of test 10, 100 steps of 5e-5 along Y (5e-3 in all, 50 times the threshold of 1e-4).
        // Exact: the curve follows to y = 5e-3 (up to the threshold of 1e-4). UpdateDeformation sets the previous position also
        // when nothing was done, so every step is dropped: y = 0.
        [Fact]
        public void SmallStepsAddUp()
        {
            DCurve3 curve = new DCurve3();
            curve.AppendVertex(new Vector3d(0, 0, 0));
            curve.AppendVertex(new Vector3d(1, 0, 0));
            curve.AppendVertex(new Vector3d(2, 0, 0));
            SculptCurveMove op = new SculptCurveMove() { Curve = curve, Radius = 100, WeightFunc = (d, r) => 1.0 };
            op.BeginDeformation(new Frame3f(new Vector3f(1.0f, 0.0f, 0.0f)));
            for (int k = 1; k <= 100; ++k)
                op.UpdateDeformation(new Frame3f(new Vector3f(1.0, k * 5e-5, 0.0)));
            Assert.True(Math.Abs(curve[1].y - 5e-3) < 2e-4, "expected y = 0.005 (within 1e-4), got " + curve[1].y);
        }
    }

    // Promise (SculptCurveMove.Apply): "returns max edge length of moved vertices, after deformation".
    // Input: closed curve x = 0,1,2,3, only vertex 0 is in the brush and moves to (0,0,1). Its edges: to vertex 1 with 1 + 1 = 2, to vertex 3 with 9 + 1 = 10.
    // Exact: 10. Returned: 2, the closing edge is skipped (i > 0 and i < N-1, without looking at Closed).
    public class IntervalA_05_SculptClosingEdge
    {
        [Fact]
        public void ClosedCurve_MeasuresTheClosingEdge()
        {
            DCurve3 curve = new DCurve3(new List<Vector3d>() {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(2, 0, 0), new Vector3d(3, 0, 0) }, true);
            SculptCurveMove op = new SculptCurveMove() { Curve = curve, Radius = 0.5, WeightFunc = (d, r) => 1.0 };
            op.BeginDeformation(new Frame3f(new Vector3d(0, 0, 0)));
            SculptCurveDeformation.DeformInfo info = op.UpdateDeformation(new Frame3f(new Vector3d(0, 0, 1)));
            Assert.True(Math.Abs(info.maxEdgeLenSqr - 10) < 1e-5, "expected 10, actual " + info.maxEdgeLenSqr);
        }
    }
}
