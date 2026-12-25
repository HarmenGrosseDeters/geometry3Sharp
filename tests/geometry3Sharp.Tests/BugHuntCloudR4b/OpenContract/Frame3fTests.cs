using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.OpenContract
{
    public class Frame3fA_02_SmallAngleNotAligned
    {
        // Promise: "finds minimal rotation that aligns source frame with axes of target frame".
        // Input: source = 0.05 degrees about Z, target = identity. Exact result: the identity, X = (1,0,0).
        // sin(0.05 deg) = 8.7266e-4, squared 7.6e-7 < 1e-6, so PlaneAngleSignedD gives 0 and the code returns X.y = 8.7266e-4.
        // The tolerance 2e-4 leaves room for the known acos error (6e-8 / 8.7e-4 = 7e-5).
        [Fact]
        public void SolveMinRotationAlignsSmallAngle()
        {
            Frame3f source = new Frame3f(Vector3f.Zero, Quaternionf.AxisAngleD(Vector3f.AxisZ, 0.05f));
            Frame3f r = Frame3f.SolveMinRotation(source, Frame3f.Identity);
            Assert.True(Math.Abs(r.X.y) < 2e-4f, "expected X.y = 0, actual " + r.X.y);
        }

        // Promise: the name ConstrainedAlignAxis: the axis is turned onto vTo.
        // Input: identity, axis X, vTo = (1, 8e-4, 0), about Z. Exact: X.y = 8e-4 / sqrt(1 + 6.4e-7) = 8.0000e-4.
        // 6.4e-7 < 1e-6: the code turns by 0 and leaves X.y = 0.
        [Fact]
        public void ConstrainedAlignAxisTurnsSmallAngle()
        {
            Frame3f f = Frame3f.Identity;
            f.ConstrainedAlignAxis(0, new Vector3f(1.0f, 8e-4f, 0.0f), Vector3f.AxisZ);
            Assert.True(Math.Abs(f.X.y - 8e-4f) < 2e-4f, "expected X.y = 8e-4, actual " + f.X.y);
        }
    }

    public class Frame3fA_03_ConstrainedAlignAxisLongAxis
    {
        // OpenContract: no text says that vAround must have unit length (vTo is normalized inside).
        // Input: identity, axis X, vTo = (0,1,0), vAround = (0,0,2). Exact: 90 degrees about Z, X = (0,1,0).
        // The code: q = (0, 0, 2 sin 45, cos 45) = (0, 0, 1.41421, 0.70711), X = (1 - 2 zz, 2 wz, 0) = (-3, 2, 0).
        [Fact]
        public void AxisOfLengthTwo()
        {
            Frame3f f = Frame3f.Identity;
            f.ConstrainedAlignAxis(0, Vector3f.AxisY, new Vector3f(0.0f, 0.0f, 2.0f));
            Assert.True(f.X.EpsilonEqual(Vector3f.AxisY, 1e-4f), "expected X = (0,1,0), actual " + f.X);
        }
    }
}
