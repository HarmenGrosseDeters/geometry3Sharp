using System;
using System.Threading.Tasks;
using Xunit;

namespace g3.Tests.BugHuntG5.R3
{
    public class R3_MeshLoopClosure_B_Tests
    {
        [Fact]
        public void Close_ExplicitExtrudeGroup_PreservesExistingGroupAndAssignsWall()
        {
            DMesh3 mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0.0, 1000.0, 1.0));
            mesh.AppendVertex(new Vector3d(1.0, 1000.0, 1.0));
            mesh.AppendVertex(new Vector3d(1.0, 1000.0, 0.0));
            mesh.AppendVertex(new Vector3d(0.0, 1000.0, 0.0));
            mesh.AppendVertex(new Vector3d(0.0, 1001.0, 1.0));
            mesh.AppendVertex(new Vector3d(1.0, 1001.0, 1.0));
            mesh.AppendVertex(new Vector3d(1.0, 1001.0, 0.0));
            mesh.AppendVertex(new Vector3d(0.0, 1001.0, 0.0));

            int[] origTris = new int[] {
                mesh.AppendTriangle(0, 1, 5),
                mesh.AppendTriangle(0, 5, 4),
                mesh.AppendTriangle(1, 2, 6),
                mesh.AppendTriangle(1, 6, 5),
                mesh.AppendTriangle(2, 3, 7),
                mesh.AppendTriangle(2, 7, 6),
                mesh.AppendTriangle(3, 0, 4),
                mesh.AppendTriangle(3, 4, 7),
                mesh.AppendTriangle(4, 5, 6),
                mesh.AppendTriangle(4, 6, 7)
            };
            mesh.EnableTriangleGroups(5);

            EdgeLoop loop = EdgeLoop.FromVertices(mesh, new int[] { 0, 1, 2, 3 });
            MeshLoopClosure closure = new MeshLoopClosure(mesh, loop) {
                FlatClosePlane = new Frame3f(Vector3f.Zero, Vector3f.AxisY, 1),
                ExtrudeGroup = 5,
                FillGroup = 6
            };

            Assert.Equal(ValidationStatus.Ok, closure.Validate());
            Assert.True(closure.Close());
            Assert.True(mesh.CheckValidity());

            for (int i = 0; i < origTris.Length; ++i)
                Assert.Equal(5, mesh.GetTriangleGroup(origTris[i]));

            int group0Count = 0;
            int group5Count = 0;
            int group6Count = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                int gid = mesh.GetTriangleGroup(tid);
                if (gid == 0)
                    group0Count++;
                else if (gid == 5)
                    group5Count++;
                else if (gid == 6)
                    group6Count++;
            }
            Assert.Equal(0, group0Count);
            Assert.True(group5Count > origTris.Length);
            Assert.True(group6Count > 0);
        }

        [Fact]
        public void Close_OverhangPiercingWallNearSharedVertex_DoesNotReturnSelfIntersectingMesh()
        {
            DMesh3 mesh = new DMesh3();
            Vector3d p8 = new Vector3d(2.0, 999.98, -1.0);
            Vector3d p9 = new Vector3d(2.0, 999.98, 1.0);

            mesh.AppendVertex(new Vector3d(0.0, 1000.0, 10.0));
            mesh.AppendVertex(new Vector3d(10.0, 1000.0, 10.0));
            mesh.AppendVertex(new Vector3d(10.0, 1000.0, 0.0));
            mesh.AppendVertex(new Vector3d(0.0, 1000.0, 0.0));
            mesh.AppendVertex(new Vector3d(0.0, 1005.0, 10.0));
            mesh.AppendVertex(new Vector3d(10.0, 1005.0, 10.0));
            mesh.AppendVertex(new Vector3d(10.0, 1005.0, 0.0));
            mesh.AppendVertex(new Vector3d(-2.0, 1005.0, -2.0));
            mesh.AppendVertex(p8);
            mesh.AppendVertex(p9);

            mesh.AppendTriangle(0, 1, 5);
            mesh.AppendTriangle(0, 5, 4);
            mesh.AppendTriangle(1, 2, 6);
            mesh.AppendTriangle(1, 6, 5);
            mesh.AppendTriangle(3, 0, 4);
            mesh.AppendTriangle(3, 4, 7);
            mesh.AppendTriangle(3, 7, 8);
            mesh.AppendTriangle(3, 8, 9);
            mesh.AppendTriangle(2, 3, 9);
            mesh.AppendTriangle(2, 9, 6);

            EdgeLoop loop = EdgeLoop.FromVertices(mesh, new int[] { 0, 1, 2, 3 });
            MeshLoopClosure closure = new MeshLoopClosure(mesh, loop) {
                FlatClosePlane = new Frame3f(Vector3f.Zero, Vector3f.AxisY, 1),
                TargetEdgeLen = 1.0
            };

            Assert.Equal(ValidationStatus.Ok, closure.Validate());
            bool closed = closure.Close();

            if (closed) {
                Assert.True(mesh.CheckValidity());
                Triangle3d segTri = new Triangle3d(p8, p9, p9);
                foreach (int tid in mesh.TriangleIndices()) {
                    Triangle3d tri = new Triangle3d();
                    mesh.GetTriVertices(tid, ref tri.V0, ref tri.V1, ref tri.V2);
                    if (tri.V0 == p8 || tri.V1 == p8 || tri.V2 == p8 || tri.V0 == p9 || tri.V1 == p9 || tri.V2 == p9)
                        continue;
                    Assert.False(IntrTriangle3Triangle3.Intersects(ref segTri, ref tri));
                }
            }
        }

        [Fact]
        public void Close_CollapsedSingleTriangleAwayFromPlane_ReturnsFalseWithoutMutating()
        {
            DMesh3 mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            mesh.AppendTriangle(0, 1, 2);

            EdgeLoop loop = EdgeLoop.FromVertices(mesh, new int[] { 0, 1, 2 });
            MeshLoopClosure closure = new MeshLoopClosure(mesh, loop) {
                FlatClosePlane = new Frame3f(Vector3f.Zero, Vector3f.AxisY, 1),
                TargetEdgeLen = 0.0
            };

            Assert.Equal(ValidationStatus.Ok, closure.Validate());
            Task<bool> closeTask = Task.Run(() => closure.Close());
            Assert.True(closeTask.Wait(TimeSpan.FromSeconds(5)));
            bool closed = closeTask.Result;

            Assert.False(closed);
            Assert.Equal(1, mesh.TriangleCount);
            Assert.Equal(3, mesh.VertexCount);
        }

        [Fact]
        public void Close_SlantedShortTubeWithUpwardWallTriangles_ClosesCleanly()
        {
            DMesh3 mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0.0, 10.0, 1.0));
            mesh.AppendVertex(new Vector3d(1.0, 12.0, 1.0));
            mesh.AppendVertex(new Vector3d(1.0, 12.0, 0.0));
            mesh.AppendVertex(new Vector3d(0.0, 10.0, 0.0));
            mesh.AppendVertex(new Vector3d(0.0, 11.0, 1.0));
            mesh.AppendVertex(new Vector3d(1.0, 13.0, 1.0));
            mesh.AppendVertex(new Vector3d(1.0, 13.0, 0.0));
            mesh.AppendVertex(new Vector3d(0.0, 11.0, 0.0));

            mesh.AppendTriangle(0, 1, 4);
            mesh.AppendTriangle(1, 5, 4);
            mesh.AppendTriangle(1, 2, 6);
            mesh.AppendTriangle(1, 6, 5);
            mesh.AppendTriangle(2, 3, 7);
            mesh.AppendTriangle(2, 7, 6);
            mesh.AppendTriangle(3, 0, 4);
            mesh.AppendTriangle(3, 4, 7);

            EdgeLoop loop = EdgeLoop.FromVertices(mesh, new int[] { 0, 1, 2, 3 });
            MeshLoopClosure closure = new MeshLoopClosure(mesh, loop) {
                FlatClosePlane = new Frame3f(Vector3f.Zero, Vector3f.AxisY, 1)
            };

            Assert.Equal(ValidationStatus.Ok, closure.Validate());
            Assert.True(closure.Close());
            Assert.True(mesh.CheckValidity());
            Assert.Equal(1, new MeshBoundaryLoops(mesh).Count);
            Assert.True(mesh.CachedBounds.Min.y <= 1e-6);
        }

        [Fact]
        public void Close_EmptyMeshAndEmptyLoop_ReturnsFalseWithoutThrowing()
        {
            DMesh3 mesh = new DMesh3();
            EdgeLoop loop = new EdgeLoop(mesh, new int[0], new int[0], false);
            MeshLoopClosure closure = new MeshLoopClosure(mesh, loop) {
                FlatClosePlane = new Frame3f(Vector3f.Zero, Vector3f.AxisY, 1)
            };

            bool closed = closure.Close();

            Assert.False(closed);
            Assert.Equal(0, mesh.TriangleCount);
            Assert.Equal(0, mesh.VertexCount);
        }
    }
}
