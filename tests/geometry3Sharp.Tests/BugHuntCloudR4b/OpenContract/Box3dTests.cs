using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.OpenContract
{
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
}
