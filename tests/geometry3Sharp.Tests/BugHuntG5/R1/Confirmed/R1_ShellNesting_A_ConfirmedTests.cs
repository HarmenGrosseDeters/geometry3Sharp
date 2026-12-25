using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R1.Confirmed
{
    public class R1_ShellNesting_A_ConfirmedTests
    {
        static void AppendBox(DMesh3 mesh, double x0, double y0, double z0, double x1, double y1, double z1, int sharedCorner000 = -1)
        {
            int v0 = sharedCorner000 >= 0 ? sharedCorner000 : mesh.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = mesh.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = mesh.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = mesh.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = mesh.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = mesh.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = mesh.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = mesh.AppendVertex(new Vector3d(x0, y1, z1));

            mesh.AppendTriangle(v0, v3, v2);
            mesh.AppendTriangle(v0, v2, v1);
            mesh.AppendTriangle(v4, v5, v6);
            mesh.AppendTriangle(v4, v6, v7);
            mesh.AppendTriangle(v0, v1, v5);
            mesh.AppendTriangle(v0, v5, v4);
            mesh.AppendTriangle(v3, v7, v6);
            mesh.AppendTriangle(v3, v6, v2);
            mesh.AppendTriangle(v0, v4, v7);
            mesh.AppendTriangle(v0, v7, v3);
            mesh.AppendTriangle(v1, v2, v6);
            mesh.AppendTriangle(v1, v6, v5);
        }

        static void AppendTetrahedron(DMesh3 mesh, int v0, int v1, int v2, int v3)
        {
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v0, v3, v1);
            mesh.AppendTriangle(v1, v3, v2);
            mesh.AppendTriangle(v2, v3, v0);
        }

        [Fact]
        public void LiesInside_AllVerticesOnOuterAndFirstTriOnTopFace_IsDetected()
        {
            var mesh = new DMesh3();
            AppendBox(mesh, 0.0, 0.0, 0.0, 4.0, 4.0, 4.0);
            int a0 = mesh.AppendVertex(new Vector3d(1.0, 1.0, 4.0));
            int a1 = mesh.AppendVertex(new Vector3d(3.0, 1.0, 4.0));
            int a2 = mesh.AppendVertex(new Vector3d(2.0, 3.0, 4.0));
            int a3 = mesh.AppendVertex(new Vector3d(2.0, 2.0, 0.0));
            AppendTetrahedron(mesh, a0, a1, a2, a3);

            ShellNesting nesting = ShellNesting.Of(mesh);
            Assert.Equal(1, nesting.PairCount);
        }

        [Fact]
        public void SameCountsAs_SingleClosedShellMatchesWithIgnoredOpenTriangle()
        {
            var closedOnly = new DMesh3();
            int a0 = closedOnly.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int a1 = closedOnly.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int a2 = closedOnly.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int a3 = closedOnly.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            AppendTetrahedron(closedOnly, a0, a1, a2, a3);

            var closedPlusOpen = new DMesh3(closedOnly);
            int b0 = closedPlusOpen.AppendVertex(new Vector3d(5.0, 0.0, 0.0));
            int b1 = closedPlusOpen.AppendVertex(new Vector3d(6.0, 0.0, 0.0));
            int b2 = closedPlusOpen.AppendVertex(new Vector3d(5.0, 1.0, 0.0));
            closedPlusOpen.AppendTriangle(b0, b1, b2);

            ShellNesting n1 = ShellNesting.Of(closedOnly);
            ShellNesting n2 = ShellNesting.Of(closedPlusOpen);
            Assert.True(n1.SameCountsAs(n2));
        }

        [Fact]
        public void RayCrossing_PointOnTiltedTriangleEdge_MatchesMovedRay()
        {
            Vector3d a = new Vector3d(0.0, 0.0, 0.0);
            Vector3d b = new Vector3d(2.0, 2.0, 0.0);
            Vector3d c = new Vector3d(0.0, 0.0, 2.0);
            Vector3d p = new Vector3d(0.0, 0.0, 1.0);

            int crossing = ShellNesting.RayCrossing(ref a, ref b, ref c, ref p);
            Assert.Equal(1, crossing);
        }
    }
}
