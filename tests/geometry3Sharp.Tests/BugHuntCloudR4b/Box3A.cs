using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b
{
    // Promise (comment above Box3d.Corner): "corners [ (-x,-y), (x,-y), (x,y), (-x,y) ], -z, then +z" and
    // "want to keep consistency w/ ComputeVertices()".
    public class Box3A_01_CornerOrder
    {
        // Input: center 0, half-extents (1,2,3). By the comment corner 2 is (+x,+y,-z) = (1,2,-3), corner 3 is (-1,2,-3),
        // corner 6 is (1,2,3), corner 7 is (-1,2,3). The code is expected to return 2 and 3, and 6 and 7, swapped.
        [Fact]
        public void CornersFollowTheDocumentedOrder()
        {
            Box3d box = new Box3d(Vector3d.Zero, new Vector3d(1, 2, 3));
            Vector3d[] expected = new Vector3d[] {
                new Vector3d(-1, -2, -3), new Vector3d(1, -2, -3), new Vector3d(1, 2, -3), new Vector3d(-1, 2, -3),
                new Vector3d(-1, -2, 3), new Vector3d(1, -2, 3), new Vector3d(1, 2, 3), new Vector3d(-1, 2, 3)
            };
            for (int i = 0; i < 8; ++i) {
                Vector3d actual = box.Corner(i);
                Assert.True(actual.EpsilonEqual(expected[i], 1e-12), "Corner(" + i + "): expected " + expected[i] + ", actual " + actual);
            }
        }

        // Consequence in TrivialBox3Generator ("Generate a minimal box ... is closed"). Input: the same box, sides 2 x 4 x 6.
        // Exact volume 2*4*6 = 48. With the swapped corners the faces are twisted and the signed volume is 0.
        [Fact]
        public void TrivialBoxMeshHasTheBoxVolume()
        {
            DMesh3 mesh = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 2, 3)) }.Generate().MakeDMesh();
            double six = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                six += a.Dot(b.Cross(c));
            }
            double volume = Math.Abs(six / 6);
            Assert.True(Math.Abs(volume - 48) < 1e-9, "volume: expected 48, actual " + volume);
        }
    }


    // Promise (summary of Box3d): Extent holds the half-extents along AxisX, AxisY, AxisZ. Scale(s) scales Center and the axes in world
    // space, so the box must become the scaled box.
    public class Box3A_02_ScaleRotatedBox
    {
        // Input: center 0, AxisX = +y, AxisY = -x, AxisZ = +z, half-extents (1,2,3): spans x +-2, y +-1, z +-3. Scale (2,1,1).
        // Exact: x +-4, y +-1, z +-3 (the image is again a box). Expected from the code: Extent (2,2,3), ie x +-2, y +-2, z +-3.
        [Fact]
        public void DoubleBoxTurnedBy90Degrees()
        {
            Box3d box = new Box3d(Vector3d.Zero, new Vector3d(0, 1, 0), new Vector3d(-1, 0, 0), new Vector3d(0, 0, 1), new Vector3d(1, 2, 3));
            box.Scale(new Vector3d(2, 1, 1));
            AxisAlignedBox3d b = box.ToAABB();
            Vector3d expected = new Vector3d(4, 1, 3);
            Assert.True(b.Max.EpsilonEqual(expected, 1e-12) && b.Min.EpsilonEqual(-expected, 1e-12),
                "bounds: expected +-" + expected + ", actual " + b.Min + " .. " + b.Max);
        }

        // The same input in float.
        [Fact]
        public void FloatBoxTurnedBy90Degrees()
        {
            Box3f box = new Box3f(Vector3f.Zero, new Vector3f(0f, 1f, 0f), new Vector3f(-1f, 0f, 0f), new Vector3f(0f, 0f, 1f), new Vector3f(1f, 2f, 3f));
            box.Scale(new Vector3f(2f, 1f, 1f));
            AxisAlignedBox3f b = box.ToAABB();
            Vector3f expected = new Vector3f(4f, 1f, 3f);
            Assert.True(b.Max.EpsilonEqual(expected, 1e-5f) && b.Min.EpsilonEqual(-expected, 1e-5f),
                "bounds: expected +-" + expected + ", actual " + b.Min + " .. " + b.Max);
        }
    }


    // Promise (summary of Box3d and Box3f): "nonnegative half-extents"; "A point ... is inside or on the box whenever |y[i]| <= e[i]".
    public class Box3A_03_ScaleMirror
    {
        // Input: center (2,0,0), half-extents (1,1,1), Scale (-1,1,1) (mirror at x = 0). Exact: center (-2,0,0), half-extents (1,1,1),
        // volume 8, the center is inside. Expected from the code: Extent.x = -1, volume -8, Contains(Center) false.
        [Fact]
        public void DoubleBoxStaysValid()
        {
            Box3d box = new Box3d(new Vector3d(2, 0, 0), new Vector3d(1, 1, 1));
            box.Scale(new Vector3d(-1, 1, 1));
            Assert.True(box.Extent.EpsilonEqual(new Vector3d(1, 1, 1), 1e-12), "Extent: expected 1 1 1, actual " + box.Extent);
            Assert.True(Math.Abs(box.Volume - 8) < 1e-12, "Volume: expected 8, actual " + box.Volume);
            Assert.True(box.Contains(new Vector3d(-2, 0, 0)), "Contains(center): expected True, actual False");
        }

        // The same input in float.
        [Fact]
        public void FloatBoxStaysValid()
        {
            Box3f box = new Box3f(new Vector3f(2f, 0f, 0f), new Vector3f(1f, 1f, 1f));
            box.Scale(new Vector3f(-1f, 1f, 1f));
            Assert.True(box.Extent.EpsilonEqual(new Vector3f(1f, 1f, 1f), 1e-6f), "Extent: expected 1 1 1, actual " + box.Extent);
            Assert.True(box.Contains(new Vector3f(-2f, 0f, 0f)), "Contains(center): expected True, actual False");
        }
    }


    // Promise (summary of Box3d and Box3f): "orthonormal axes". Scale normalizes s * axis with an epsilon, which gives a zero axis.
    public class Box3A_04_ScaleLosesAxes
    {
        // Input: Box3f, center 0, half-extents 1e7 (nanometres), Scale 1e-9 (to metres). Exact: half-extents 0.01, axes unchanged.
        // Expected from the code: |s * axis| = 1e-9 is below the float epsilon 1.19e-7, so all axes are (0,0,0) and ToAABB is a point.
        [Fact]
        public void FloatUnitConversion()
        {
            Box3f box = new Box3f(Vector3f.Zero, new Vector3f(1e7f, 1e7f, 1e7f));
            box.Scale(new Vector3f(1e-9f, 1e-9f, 1e-9f));
            Vector3f max = box.ToAABB().Max;
            Assert.True(max.EpsilonEqual(new Vector3f(0.01f, 0.01f, 0.01f), 1e-6f), "ToAABB().Max: expected 0.01 0.01 0.01, actual " + max);
        }

        // Input: Box3d, center 0, half-extents (1,1,1), Scale (1,1,0) (flatten to z = 0). Exact: the square |x|,|y| <= 1, z = 0, so (0,0,5) is
        // outside. Expected from the code: AxisZ = (0,0,0), so the z test is 0 <= 0 and Contains is true.
        [Fact]
        public void DoubleFlattenToPlane()
        {
            Box3d box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1));
            box.Scale(new Vector3d(1, 1, 0));
            Assert.False(box.Contains(new Vector3d(0, 0, 5)), "Contains((0,0,5)): expected False, actual True; AxisZ = " + box.AxisZ);
        }
    }


    // Promise (summary of Box3d): "orthonormal axes".
    public class Box3A_05_ZeroLengthSegment
    {
        // Input: Segment3d from (1,2,3) to (1,2,3). Exact: the box is that point, so (1,2,8) is outside at squared distance 5*5 = 25.
        // Expected from the code: Direction (0,0,0) becomes AxisZ, so Contains is true and DistanceSquared 0.
        [Fact]
        public void BoxOfPointSegmentIsAPoint()
        {
            Vector3d p = new Vector3d(1, 2, 3);
            Box3d box = new Box3d(new Segment3d(p, p));
            Vector3d q = new Vector3d(1, 2, 8);
            double d2 = box.DistanceSquared(q);
            Assert.True(Math.Abs(d2 - 25) < 1e-12, "DistanceSquared: expected 25, actual " + d2 + "; AxisZ = " + box.AxisZ);
            Assert.False(box.Contains(q), "Contains: expected False, actual True");
        }
    }


    // Promise (summary): "update the box to contain set of input points. More efficient tha ncalling Contain() many times".
    public class Box3A_06_ContainPointsDropsOldBox
    {
        // Input: center 0, half-extents (1,1,1), points { (3,0,0) }. Exact: x from -1 to 3, y and z from -1 to 1, so Center (1,0,0), Extent (2,1,1),
        // the same as Contain((3,0,0)). Expected from the code: Center (3,0,0), Extent (0,0,0).
        [Fact]
        public void OldBoxStaysInside()
        {
            Box3d box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1));
            box.Contain(new List<Vector3d>() { new Vector3d(3, 0, 0) });
            Assert.True(box.Center.EpsilonEqual(new Vector3d(1, 0, 0), 1e-12) && box.Extent.EpsilonEqual(new Vector3d(2, 1, 1), 1e-12),
                "expected Center 1 0 0, Extent 2 1 1, actual Center " + box.Center + ", Extent " + box.Extent);
        }
    }
}
