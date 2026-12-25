using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
    // Promise (class comment of TransformSequence2): "if you have a hierarchy of objects with relative transformations and want
    // to "save" the nested transform sequence without having to hold references to the original objects."
    // Input: inner = move by (1,0); outer appends inner; afterwards inner gets another move by (10,0).
    // Exact: outer was saved with the move (1,0), so (0,0) -> (1,0). Expected from the code: (11,0).
    // The 3D sibling TransformSequence.Append copies the operations and passes the first assert.
    public class XformA_01_AppendKeepsReference
    {
        [Fact]
        public void AppendedSequenceIsSaved()
        {
            TransformSequence inner3 = new TransformSequence();
            inner3.AppendTranslation(1, 0, 0);
            TransformSequence outer3 = new TransformSequence();
            outer3.Append(inner3);
            inner3.AppendTranslation(10, 0, 0);
            Vector3d p3 = outer3.TransformP(Vector3d.Zero);
            Assert.True(p3.x == 1, "3D sibling: expected x = 1, got " + p3.x);

            TransformSequence2 inner = new TransformSequence2().Translation(1, 0);
            TransformSequence2 outer = new TransformSequence2().Append(inner);
            inner.Translation(10, 0);
            Vector2d p = outer.TransformP(Vector2d.Zero);
            Assert.True(p.x == 1 && p.y == 0, "2D: expected (1,0), got (" + p.x + "," + p.y + ")");
        }
    }

    // OpenContract: the limit "uniform scale" stands only in a debug assert (run in Release; a Debug build stops in Util.gDevAssert).
    public class QueryB_04_SegmentNonUniformScale
    {
        // Promise (TransformSequence2.cs): TransformScalar: "Apply transforms to scalar dimension, eg a length or radius";
        // Segment2d.IsTransformable is true.
        // The segment (0,0)-(0,2) under Scale(3,1): (0*3,0*1) = (0,0) and (0*3,2*1) = (0,2), so it stays.
        // The code scales the half length 1 with Scale.x = 3 and gives (0,-2)-(0,4).
        [Fact]
        public void SegmentEndpointsFollowTheTransform()
        {
            var xform = new TransformSequence2().Scale(new Vector2d(3, 1));
            var segment = new Segment2d(new Vector2d(0, 0), new Vector2d(0, 2));
            segment.Transform(xform);
            Vector2d p0 = segment.P0, p1 = segment.P1;
            double error = Math.Max(p0.Distance(new Vector2d(0, 0)), p1.Distance(new Vector2d(0, 2)));
            Assert.True(error < 1e-9, "expected (0,0)-(0,2), actual (" + p0.x + "," + p0.y + ")-(" + p1.x + "," + p1.y + ")");
        }
    }
}
