using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b
{
    public class Frame3fA_01_EpsilonEqualSign
    {
        // Promise: the name EpsilonEqual on a frame, and Quaternionf.SetToSlerp: "q and -q are the same rotation".
        // Input: the identity turned 4 times by 90 degrees about Z. 4 * 90 = 360 degrees: the same frame, the quaternion is (0,0,0,-1).
        // Exact: X = (1,0,0), Y = (0,1,0), Z = (0,0,1), so equal. The code compares w = -1 with w = 1: false.
        [Fact]
        public void FourQuarterTurnsEqualIdentity()
        {
            Frame3f f = Frame3f.Identity;
            for (int i = 0; i < 4; ++i)
                f.Rotate(Quaternionf.AxisAngleD(Vector3f.AxisZ, 90.0f));
            Assert.True(f.X.EpsilonEqual(Vector3f.AxisX, 1e-5f) && f.Y.EpsilonEqual(Vector3f.AxisY, 1e-5f) && f.Z.EpsilonEqual(Vector3f.AxisZ, 1e-5f),
                "precondition: the axes are those of the identity, actual " + f);
            Assert.True(f.EpsilonEqual(Frame3f.Identity, 1e-4f), "expected true (same origin and axes), actual false, rotation " + f.Rotation);
        }

        // Input: 270 degrees about Z, q = (0,0,sin 135,cos 135) = (0,0,0.7071,-0.7071), and the frame built from its own three axes,
        // which has q = (0,0,-0.7071,0.7071). Same axes, so equal. The code returns false.
        [Fact]
        public void FrameRebuiltFromItsAxesIsEqual()
        {
            Frame3f f = new Frame3f(new Vector3f(1.0f, 2.0f, 3.0f), Quaternionf.AxisAngleD(Vector3f.AxisZ, 270.0f));
            Frame3f g = new Frame3f(f.Origin, f.X, f.Y, f.Z);
            Assert.True(f.X.EpsilonEqual(g.X, 1e-5f) && f.Y.EpsilonEqual(g.Y, 1e-5f) && f.Z.EpsilonEqual(g.Z, 1e-5f),
                "precondition: same axes, actual " + f + " and " + g);
            Assert.True(f.EpsilonEqual(g, 1e-4f), "expected true (same origin and axes), actual false, rotations " + f.Rotation + " and " + g.Rotation);
        }
    }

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

    public class Frame3fA_04_RayPlaneBehind
    {
        // Promise: "Compute intersection of ray with plane passing through frame origin"; Vector3f.Invalid if there is none.
        // Input: plane z = 0, ray from (0,0,1) in direction (0,0,1). Exact: z = 1 + t with t >= 0 is never 0, no intersection.
        // The code: t = -1, returns (0,0,0), a point behind the ray.
        [Fact]
        public void RayPointingAwayHasNoIntersection()
        {
            Vector3f hit = Frame3f.Identity.RayPlaneIntersection(new Vector3f(0.0f, 0.0f, 1.0f), Vector3f.AxisZ, 2);
            Assert.True(hit == Vector3f.Invalid, "expected Vector3f.Invalid (ray points away from the plane), actual " + hit);
        }
    }

    public class Frame3fA_05_RayPlaneShortDirection
    {
        // Promise: "If the ray is parallel to the plane, no intersection can be found, and we return Vector3f.Invalid".
        // Input: plane z = 0, ray from (0,0,2e-6) in direction (0,0,-1e-6), perpendicular to the plane. Exact: t = 2, hit (0,0,0).
        // The code: |direction . N| = 1e-6 <= 1e-6 counts as parallel, returns Invalid (3.4e38 in each component).
        [Fact]
        public void PerpendicularShortDirectionHits()
        {
            Vector3f hit = Frame3f.Identity.RayPlaneIntersection(new Vector3f(0.0f, 0.0f, 2e-6f), new Vector3f(0.0f, 0.0f, -1e-6f), 2);
            Assert.True(hit.EpsilonEqual(Vector3f.Zero, 1e-9f), "expected (0,0,0), actual " + hit);
        }
    }

    public class Frame3fA_06_SetZNearOpposite
    {
        // Promise: the parameter name setZ, and Frame3d: "Frame at origin with the Z axis along setZ".
        // Input: setZ = (0.0104, 0.0013, -1). Exact: length = sqrt(1 + 1.0816e-4 + 1.69e-6) = 1.0000549235,
        // Z = (0.01039943, 0.00129993, -0.99994508). The code gives Z.x = 0.0103835, off by 1.6e-5 (one ulp of 1 is 6e-8 to 1.2e-7).
        // |from + to| = 0.01048 is just above the 0.01 below which SetFromTo uses its exact form (error there 5e-7).
        [Fact]
        public void ZIsAlongSetZ()
        {
            Frame3f f = new Frame3f(Vector3f.Zero, new Vector3f(0.0104f, 0.0013f, -1.0f));
            double len = Math.Sqrt(0.0104 * 0.0104 + 0.0013 * 0.0013 + 1.0);
            double ex = 0.0104 / len;
            double err = Math.Abs(f.Z.x - ex);
            Assert.True(err < 6e-6, "expected Z.x = " + ex + ", actual " + f.Z.x + ", error " + err);
        }
    }
}
