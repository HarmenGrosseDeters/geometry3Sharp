using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b
{
    public class Box3B_01_CornerOrder
    {
        // Promise (comment above Box3d.Corner): "corners [ (-x,-y), (x,-y), (x,y), (-x,y) ], -z, then +z" and
        // "want to keep consistency w/ ComputeVertices()".
        // Input: center 0, world axes, extent (1,2,3). Exact: corner 2 = (x,y,-z) = (1,2,-3), corner 3 = (-x,y,-z) = (-1,2,-3).
        // Expected from the code: corner 2 = (-1,2,-3), corner 3 = (1,2,-3); 6 and 7 are swapped the same way.
        [Fact]
        public void CornersFollowTheDocumentedOrder()
        {
            Box3d box = new Box3d(Vector3d.Zero, new Vector3d(1, 2, 3));
            Vector3d[] expected = new Vector3d[] {
                new Vector3d(-1, -2, -3), new Vector3d(1, -2, -3), new Vector3d(1, 2, -3), new Vector3d(-1, 2, -3),
                new Vector3d(-1, -2, 3), new Vector3d(1, -2, 3), new Vector3d(1, 2, 3), new Vector3d(-1, 2, 3) };
            for (int i = 0; i < 8; ++i) {
                Vector3d c = box.Corner(i);
                Assert.True(c.Distance(expected[i]) < 1e-12, "Corner(" + i + "): expected " + expected[i] + ", actual " + c);
            }
        }

        // Promise (TrivialBox3Generator): "Generate a minimal box: 12 triangles ... is closed". It takes its vertices from Box3d.Corner.
        // Input: the same box. Exact volume: 2*4*6 = 48. Expected from the code: 0 (crossed faces).
        [Fact]
        public void TrivialBoxMeshHasTheVolumeOfTheBox()
        {
            Box3d box = new Box3d(Vector3d.Zero, new Vector3d(1, 2, 3));
            DMesh3 mesh = new TrivialBox3Generator() { Box = box }.Generate().MakeDMesh();
            double sum = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                sum += mesh.GetVertex(t.a).Dot(mesh.GetVertex(t.b).Cross(mesh.GetVertex(t.c)));
            }
            double volume = Math.Abs(sum) / 6;
            Assert.True(Math.Abs(volume - 48) < 1e-9, "volume: expected 48, actual " + volume);
        }
    }


    public class Box3B_02_ContainPointsDropsBox
    {
        // Promise (summary of Contain(IEnumerable)): "update the box to contain set of input points. More efficient tha ncalling Contain() many times".
        // Input: center 0, extent (1,1,1), one point (3,0,0). Exact: x range [-1,1] with 3 is [-1,3], so center (1,0,0), extent (2,1,1).
        // Expected from the code: center (3,0,0), extent (0,0,0); the origin is outside.
        [Fact]
        public void SetOverloadKeepsTheBoxLikeRepeatedContain()
        {
            Box3d box = new Box3d(Vector3d.Zero, Vector3d.One);
            box.Contain(new List<Vector3d>() { new Vector3d(3, 0, 0) });
            Assert.True(box.Center.Distance(new Vector3d(1, 0, 0)) < 1e-12 && box.Extent.Distance(new Vector3d(2, 1, 1)) < 1e-12,
                "expected center (1,0,0) extent (2,1,1), actual center " + box.Center + " extent " + box.Extent);
            Assert.True(box.Contains(Vector3d.Zero), "the old box center (0,0,0) must stay inside");
        }
    }


    public class Box3B_03_ScaleRotatedBox
    {
        // Promise: the name Scale(Vector3d s); Center and the axes are multiplied by s in world coordinates.
        // Input: center 0, AxisX=(0,1,0), AxisY=(-1,0,0), AxisZ=(0,0,1), extent (1,2,3): world half-size (2,1,3). Scale (2,1,1).
        // Exact: world half-size (4,1,3), size 8 x 2 x 6. Expected from the code: extent (2,2,3), size 4 x 4 x 6.
        [Fact]
        public void DoubleBoxTurnedBy90Degrees()
        {
            Box3d box = new Box3d(Vector3d.Zero, new Vector3d(0, 1, 0), new Vector3d(-1, 0, 0), new Vector3d(0, 0, 1), new Vector3d(1, 2, 3));
            box.Scale(new Vector3d(2, 1, 1));
            AxisAlignedBox3d b = box.ToAABB();
            Assert.True(Math.Abs(b.Width - 8) < 1e-9 && Math.Abs(b.Height - 2) < 1e-9 && Math.Abs(b.Depth - 6) < 1e-9,
                "expected size 8 x 2 x 6, actual " + b.Width + " x " + b.Height + " x " + b.Depth);
        }

        // The same with floats.
        [Fact]
        public void FloatBoxTurnedBy90Degrees()
        {
            Box3f box = new Box3f(Vector3f.Zero, new Vector3f(0f, 1f, 0f), new Vector3f(-1f, 0f, 0f), new Vector3f(0f, 0f, 1f), new Vector3f(1f, 2f, 3f));
            box.Scale(new Vector3f(2f, 1f, 1f));
            AxisAlignedBox3f b = box.ToAABB();
            Assert.True(Math.Abs(b.Width - 8) < 1e-4 && Math.Abs(b.Height - 2) < 1e-4 && Math.Abs(b.Depth - 6) < 1e-4,
                "expected size 8 x 2 x 6, actual " + b.Width + " x " + b.Height + " x " + b.Depth);
        }

        // Promise (class summary): "nonnegative half-extents". Same line of code.
        // Input: center 0, world axes, extent (1,2,3), Scale (-1,-1,-1), which maps the box onto itself.
        // Exact: extent (1,2,3). Expected from the code: extent (-1,-2,-3), and the box does not contain its center.
        [Fact]
        public void MirroredBoxKeepsNonnegativeExtents()
        {
            Box3d box = new Box3d(Vector3d.Zero, new Vector3d(1, 2, 3));
            box.Scale(new Vector3d(-1, -1, -1));
            Assert.True(box.Extent.Distance(new Vector3d(1, 2, 3)) < 1e-12, "expected extent (1,2,3), actual " + box.Extent);
            Assert.True(box.Contains(box.Center), "a box must contain its center");
        }
    }


    public class Box3B_04_ScaleLosesAxes
    {
        // Promise (class summary): "orthonormal axes".
        // Input: Box3f center 0, extent 1e6, uniform Scale 1e-7. Exact: extent 0.1, size 0.2, the axes unchanged.
        // Expected from the code: the axes have length 1e-7 <= Epsilonf = 1.19e-7, Normalize() sets them to 0, size 0.
        [Fact]
        public void SmallUniformFloatScaleKeepsTheAxes()
        {
            Box3f box = new Box3f(Vector3f.Zero, new Vector3f(1e6f, 1e6f, 1e6f));
            box.Scale(new Vector3f(1e-7f, 1e-7f, 1e-7f));
            AxisAlignedBox3f b = box.ToAABB();
            Assert.True(Math.Abs(b.Width - 0.2) < 1e-5 && Math.Abs(b.Height - 0.2) < 1e-5 && Math.Abs(b.Depth - 0.2) < 1e-5,
                "expected size 0.2 x 0.2 x 0.2, actual " + b.Width + " x " + b.Height + " x " + b.Depth);
        }

        // Input: Box3d center 0, extent (1,1,1), flattened with Scale (1,1,0). Exact: the square |x|,|y| <= 1 at z = 0,
        // so (0,0,1000) is outside at squared distance 1000^2 = 1e6. Expected from the code: AxisZ = 0, inside, distance 0.
        [Fact]
        public void FlattenedBoxIsNotInfiniteAlongZ()
        {
            Box3d box = new Box3d(Vector3d.Zero, Vector3d.One);
            box.Scale(new Vector3d(1, 1, 0));
            Vector3d p = new Vector3d(0, 0, 1000);
            double d = box.DistanceSquared(p);
            Assert.True(box.Contains(p) == false && Math.Abs(d - 1e6) < 1e-3,
                "expected outside at squared distance 1e6, actual Contains " + box.Contains(p) + ", squared distance " + d + ", AxisZ " + box.AxisZ);
        }
    }


    public class Box3B_05_ZeroLengthSegment
    {
        // Promise (class summary): "orthonormal axes".
        // Input: segment from (1,2,3) to (1,2,3), so the box is that point. Exact for q = (1,2,50): outside, squared distance 47^2 = 2209.
        // Expected from the code: AxisZ = Direction = (0,0,0), Contains true, squared distance 0.
        [Fact]
        public void PointSegmentGivesAPointBox()
        {
            Vector3d p = new Vector3d(1, 2, 3);
            Box3d box = new Box3d(new Segment3d(p, p));
            Vector3d q = new Vector3d(1, 2, 50);
            double d = box.DistanceSquared(q);
            Assert.True(box.Contains(q) == false && Math.Abs(d - 2209) < 1e-9,
                "expected outside at squared distance 2209, actual Contains " + box.Contains(q) + ", squared distance " + d + ", AxisZ " + box.AxisZ);
        }
    }
}
