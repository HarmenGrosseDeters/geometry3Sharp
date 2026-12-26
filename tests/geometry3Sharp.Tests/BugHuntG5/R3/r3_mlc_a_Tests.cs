using System;
using System.Collections.Generic;
using Xunit;

namespace g3.Tests.BugHuntG5.R3
{
    public class R3_MeshLoopClosure_A_Tests
    {
        private static DMesh3 BuildOpenBox(Vector3d origin, Vector3d u, Vector3d v, Vector3d n, double s)
        {
            DMesh3 mesh = new DMesh3();
            int b0 = mesh.AppendVertex(origin);
            int b1 = mesh.AppendVertex(origin + s * u);
            int b2 = mesh.AppendVertex(origin + s * u + s * v);
            int b3 = mesh.AppendVertex(origin + s * v);
            int t0 = mesh.AppendVertex(origin + s * n);
            int t1 = mesh.AppendVertex(origin + s * u + s * n);
            int t2 = mesh.AppendVertex(origin + s * u + s * v + s * n);
            int t3 = mesh.AppendVertex(origin + s * v + s * n);

            mesh.AppendTriangle(t0, t1, t2);
            mesh.AppendTriangle(t0, t2, t3);

            mesh.AppendTriangle(b0, b1, t1);
            mesh.AppendTriangle(b0, t1, t0);

            mesh.AppendTriangle(b1, b2, t2);
            mesh.AppendTriangle(b1, t2, t1);

            mesh.AppendTriangle(b2, b3, t3);
            mesh.AppendTriangle(b2, t3, t2);

            mesh.AppendTriangle(b3, b0, t0);
            mesh.AppendTriangle(b3, t0, t3);

            return mesh;
        }

        private static DMesh3 BuildSlantedOpenPrism()
        {
            DMesh3 mesh = new DMesh3();
            int b0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int b1 = mesh.AppendVertex(new Vector3d(1.0, 0.5, 0.0));
            int b2 = mesh.AppendVertex(new Vector3d(1.0, 0.5, 1.0));
            int b3 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            int t0 = mesh.AppendVertex(new Vector3d(0.0, 0.4, 0.0));
            int t1 = mesh.AppendVertex(new Vector3d(1.0, 0.9, 0.0));
            int t2 = mesh.AppendVertex(new Vector3d(1.0, 0.9, 1.0));
            int t3 = mesh.AppendVertex(new Vector3d(0.0, 0.4, 1.0));

            mesh.AppendTriangle(b1, b0, t0);
            mesh.AppendTriangle(b1, t0, t1);

            mesh.AppendTriangle(b2, b1, t1);
            mesh.AppendTriangle(b2, t1, t2);

            mesh.AppendTriangle(b3, b2, t2);
            mesh.AppendTriangle(b3, t2, t3);

            mesh.AppendTriangle(b0, b3, t3);
            mesh.AppendTriangle(b0, t3, t0);

            return mesh;
        }

        private static void AssertAllVerticesFinite(DMesh3 mesh)
        {
            foreach (int vid in mesh.VertexIndices())
            {
                Assert.True(mesh.GetVertex(vid).IsFinite);
            }
        }

        [Fact]
        public void Close_FillGroupMatchingMaxGroupID_PreservesFillGroupOnCap()
        {
            DMesh3 mesh = BuildOpenBox(new Vector3d(0.0, 1.0, 0.0), Vector3d.AxisX, -Vector3d.AxisZ, Vector3d.AxisY, 1.0);
            mesh.EnableTriangleGroups(0);
            Assert.Equal(1, mesh.MaxGroupID);

            MeshBoundaryLoops loops = new MeshBoundaryLoops(mesh);
            Assert.Equal(1, loops.Count);

            MeshLoopClosure closure = new MeshLoopClosure(mesh, loops[0]);
            closure.FlatClosePlane = new Frame3f(Vector3f.Zero);
            closure.FillGroup = 1;

            Assert.Equal(ValidationStatus.Ok, closure.Validate());
            Assert.True(closure.Close());
            Assert.True(mesh.IsClosed());
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
            AssertAllVerticesFinite(mesh);

            int fillGroupCount = 0;
            foreach (int tid in mesh.TriangleIndices())
            {
                if (mesh.GetTriangleGroup(tid) == 1)
                {
                    fillGroupCount++;
                }
            }
            Assert.True(fillGroupCount > 0);
        }

        [Fact]
        public void Close_ExplicitExtrudeGroup_DoesNotOverwriteExistingMeshGroupsToZero()
        {
            DMesh3 mesh = BuildOpenBox(new Vector3d(0.0, 1.0, 0.0), Vector3d.AxisX, -Vector3d.AxisZ, Vector3d.AxisY, 1.0);
            mesh.EnableTriangleGroups(2);

            MeshBoundaryLoops loops = new MeshBoundaryLoops(mesh);
            Assert.Equal(1, loops.Count);

            MeshLoopClosure closure = new MeshLoopClosure(mesh, loops[0]);
            closure.FlatClosePlane = new Frame3f(Vector3f.Zero);
            closure.ExtrudeGroup = 2;
            closure.FillGroup = 3;

            Assert.Equal(ValidationStatus.Ok, closure.Validate());
            Assert.True(closure.Close());
            Assert.True(mesh.IsClosed());
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
            AssertAllVerticesFinite(mesh);

            int group2Count = 0;
            int fillGroup3Count = 0;
            foreach (int tid in mesh.TriangleIndices())
            {
                int gid = mesh.GetTriangleGroup(tid);
                if (gid == 2)
                {
                    group2Count++;
                }
                if (gid == 3)
                {
                    fillGroup3Count++;
                }
            }
            Assert.True(group2Count > 0);
            Assert.True(fillGroup3Count > 0);
        }

        [Fact]
        public void Close_SlantedOpenPrism_ClosesCleanlyWithoutFalseWallRejection()
        {
            DMesh3 mesh = BuildSlantedOpenPrism();
            MeshBoundaryLoops loops = new MeshBoundaryLoops(mesh);
            Assert.Equal(2, loops.Count);

            EdgeLoop bottomLoop = null;
            double bestAvgY = double.MaxValue;
            for (int i = 0; i < loops.Count; ++i)
            {
                double sumY = 0.0;
                int[] verts = loops[i].Vertices;
                for (int j = 0; j < verts.Length; ++j)
                {
                    sumY += mesh.GetVertex(verts[j]).y;
                }
                double avgY = sumY / verts.Length;
                if (avgY < bestAvgY)
                {
                    bestAvgY = avgY;
                    bottomLoop = loops[i];
                }
            }

            MeshLoopClosure closure = new MeshLoopClosure(mesh, bottomLoop);
            closure.FlatClosePlane = new Frame3f(new Vector3f(0.0f, -1.0f, 0.0f));

            Assert.Equal(ValidationStatus.Ok, closure.Validate());
            Assert.True(closure.Close());
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
            AssertAllVerticesFinite(mesh);

            MeshBoundaryLoops afterLoops = new MeshBoundaryLoops(mesh);
            Assert.Equal(1, afterLoops.Count);
            Assert.Equal(4, afterLoops[0].VertexCount);

            double minY = double.MaxValue;
            foreach (int vid in mesh.VertexIndices())
            {
                double y = mesh.GetVertex(vid).y;
                if (y < minY)
                {
                    minY = y;
                }
            }
            Assert.True(Math.Abs(minY - (-1.0)) <= 1e-4);
        }

        [Fact]
        public void Close_SmallOpenBoxAtLargeOrdinaryCoordinates_DoesNotReportFalseSelfIntersection()
        {
            Frame3f plane = new Frame3f(Vector3f.Zero, new Vector3f(1.0f, 1.0f, -2.0f).Normalized, 1);
            Vector3d n = plane.GetAxis(1);
            n.Normalize();
            Vector3d u = Vector3d.Zero;
            Vector3d v = Vector3d.Zero;
            Vector3d.MakePerpVectors(ref n, out u, out v);
            if (u.Cross(v).Dot(n) < 0.0)
            {
                v = -v;
            }

            Vector3d rawOrigin = new Vector3d(9e6, 9e6, 9e6);
            Vector3d planePoint = rawOrigin - rawOrigin.Dot(n) * n;
            double s = 5e-6;

            DMesh3 mesh = BuildOpenBox(planePoint + s * n, u, v, n, s);
            MeshBoundaryLoops loops = new MeshBoundaryLoops(mesh);
            Assert.Equal(1, loops.Count);

            MeshLoopClosure closure = new MeshLoopClosure(mesh, loops[0]);
            closure.FlatClosePlane = plane;

            Assert.Equal(ValidationStatus.Ok, closure.Validate());
            Assert.True(closure.Close());
            Assert.True(mesh.IsClosed());
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
            AssertAllVerticesFinite(mesh);

            double minPlaneDist = double.MaxValue;
            foreach (int vid in mesh.VertexIndices())
            {
                double d = Math.Abs((mesh.GetVertex(vid) - (Vector3d)plane.Origin).Dot(n));
                if (d < minPlaneDist)
                {
                    minPlaneDist = d;
                }
            }
            Assert.True(minPlaneDist <= 0.25 * s + 1e-9);
        }
    }
}
