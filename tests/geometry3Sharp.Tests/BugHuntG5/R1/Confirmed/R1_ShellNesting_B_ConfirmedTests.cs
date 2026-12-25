using Xunit;

namespace g3.Tests.BugHuntG5.R1.Confirmed
{
    public class R1_ShellNesting_B_ConfirmedTests
    {
        static void AppendBox(DMesh3 mesh, double x0, double y0, double z0, double x1, double y1, double z1)
        {
            int c000 = mesh.AppendVertex(new Vector3d(x0, y0, z0));
            int c100 = mesh.AppendVertex(new Vector3d(x1, y0, z0));
            int c110 = mesh.AppendVertex(new Vector3d(x1, y1, z0));
            int c010 = mesh.AppendVertex(new Vector3d(x0, y1, z0));
            int c001 = mesh.AppendVertex(new Vector3d(x0, y0, z1));
            int c101 = mesh.AppendVertex(new Vector3d(x1, y0, z1));
            int c111 = mesh.AppendVertex(new Vector3d(x1, y1, z1));
            int c011 = mesh.AppendVertex(new Vector3d(x0, y1, z1));

            mesh.AppendTriangle(c000, c001, c011);
            mesh.AppendTriangle(c000, c011, c010);
            mesh.AppendTriangle(c100, c110, c111);
            mesh.AppendTriangle(c100, c111, c101);
            mesh.AppendTriangle(c000, c100, c101);
            mesh.AppendTriangle(c000, c101, c001);
            mesh.AppendTriangle(c010, c011, c111);
            mesh.AppendTriangle(c010, c111, c110);
            mesh.AppendTriangle(c000, c010, c110);
            mesh.AppendTriangle(c000, c110, c100);
            mesh.AppendTriangle(c001, c101, c111);
            mesh.AppendTriangle(c001, c111, c011);
        }

        static DMesh3 MakeClosedTetrahedron()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            mesh.AppendTriangle(v0, v2, v1);
            mesh.AppendTriangle(v0, v1, v3);
            mesh.AppendTriangle(v1, v2, v3);
            mesh.AppendTriangle(v2, v0, v3);
            return mesh;
        }

        [Fact]
        public void Of_AllVerticesAndFirstTriangleOnOuterShell_StillFindsNesting()
        {
            DMesh3 mesh = new DMesh3();
            AppendBox(mesh, 0.0, 0.0, 0.0, 2.0, 2.0, 2.0);

            int v0 = mesh.AppendVertex(new Vector3d(0.5, 0.5, 2.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.5, 0.5, 2.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.5, 1.5, 2.0));
            int v3 = mesh.AppendVertex(new Vector3d(2.0, 1.0, 1.0));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v0, v3, v1);
            mesh.AppendTriangle(v1, v3, v2);
            mesh.AppendTriangle(v2, v3, v0);

            ShellNesting nesting = ShellNesting.Of(mesh);
            Assert.Equal(1, nesting.PairCount);
        }

        [Fact]
        public void RayCrossing_OriginOnTiltedTriangleVertex_MatchesPerturbedRay()
        {
            Vector3d a = new Vector3d(0.0, 0.0, 0.0);
            Vector3d b = new Vector3d(1.0, 1.0, 0.0);
            Vector3d c = new Vector3d(0.0, 0.0, 1.0);
            Vector3d p = new Vector3d(0.0, 0.0, 0.0);

            int crossing = ShellNesting.RayCrossing(ref a, ref b, ref c, ref p);
            Assert.Equal(1, crossing);
        }

        [Fact]
        public void SameCountsAs_SingleClosedComponent_DistinguishedFromEmptyAndMatchesWithOpenSheet()
        {
            DMesh3 empty = new DMesh3();
            DMesh3 oneClosed = MakeClosedTetrahedron();
            DMesh3 oneClosedPlusOpen = MakeClosedTetrahedron();
            int u0 = oneClosedPlusOpen.AppendVertex(new Vector3d(5.0, 0.0, 0.0));
            int u1 = oneClosedPlusOpen.AppendVertex(new Vector3d(6.0, 0.0, 0.0));
            int u2 = oneClosedPlusOpen.AppendVertex(new Vector3d(5.0, 1.0, 0.0));
            oneClosedPlusOpen.AppendTriangle(u0, u1, u2);

            ShellNesting nEmpty = ShellNesting.Of(empty);
            ShellNesting nClosed = ShellNesting.Of(oneClosed);
            ShellNesting nClosedPlusOpen = ShellNesting.Of(oneClosedPlusOpen);

            Assert.False(nClosed.SameCountsAs(nEmpty));
            Assert.True(nClosed.SameCountsAs(nClosedPlusOpen));
        }
    }
}
